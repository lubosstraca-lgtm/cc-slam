#pragma once
// SLAM normals: per-point surface normals for SLAM point clouds, oriented toward the scanner
// position at capture time (trajectory + per-point GPS time), with edge-preserving estimation.
//
// Pure C++17, no CloudCompare / Qt dependency, so the engine can be tested on its own.
//
// Two methods (Params::method):
//   Pyramid (default)  voxels of several sizes, PyramidNormals.cpp - see the comment there
//   Neighbours         the original k-nearest-neighbours pipeline below, kept for comparison
//
// Neighbours pipeline (validated against the Python reference in test/ on real OmniSLAM data):
//   1. working cloud: one representative point per `workSpacing` voxel (0 = every point)
//   2. PCA on the k nearest working points -> normal, curvature (l0/sum l), sigma (sqrt l0)
//   3. "shifted neighbourhood" for suspect points (curvature > curvThresh, dilated): take the
//      normal of the candidate neighbour with the flattest neighbourhood whose plane passes
//      through the point -> sharp normals at edges and corners
//   4. orientation toward the interpolated scanner position at the point's GPS time
//   5. sign consensus among coplanar neighbours (removes isolated wrong signs: mixed pixels at
//      edges, grazing views)
//   6. transfer to every input point from the working point whose plane fits it best

#include <cstddef>
#include <cstdint>
#include <functional>

#include "Progress.h"
#include "Trajectory.h"
#include <string>
#include <vector>

namespace slamnrm
{

enum class Method
{
	Pyramid,
	Neighbours
};

struct Params
{
	Method method = Method::Pyramid;
	// ---- Pyramid
	float cell = 0.02f;       //!< finest voxel (m); the plane is estimated from 3 x 3 x 3 voxels
	float maxCell = 0.08f;    //!< coarsest voxel (m); sizes double from `cell` up to this one
	bool cylinders = true;    //!< recognise poles and pipes and take the normal of the fitted cylinder
	float maxNoise = 0.010f;  //!< (m) surface thickness that still counts as flat
	//! how much thicker the surface may get in a larger voxel before it counts as another surface: 2.5 averages the
	//! noise best on roads and walls, 2 keeps narrow profiles (door frames, rails)
	float growth = 2.5f;
	// ---- Neighbours
	float workSpacing = 0.01f; //!< working cloud voxel (m); 0 = use every input point
	int k = 50;                //!< PCA neighbours
	float curvThresh = 0.005f; //!< suspect (edge / mixed) if curvature above this
	int dilateK = 10;          //!< suspect flag spreads to this many nearest points (incl. itself)
	int candK = 100;           //!< candidate pool for the shifted neighbourhood
	float tolMult = 3.0f;      //!< candidate plane must pass the point within max(tolMin, tolMult*sigma)
	float tolMin = 0.002f;     //!< (m)
	bool consensus = true;     //!< sign consensus after orientation
	int consensusIters = 3;           //!< later passes only revisit the neighbourhoods of flipped points
	int consensusK = 0;               //!< voting neighbours (0 = k)
	float consensusAngleDeg = 30.0f;
	float consensusCoplanar = 0.003f; //!< (m) only neighbours on the same plane vote
	int transferK = 8;                //!< working points examined per input point
	double maxRange = 150.0;          //!< plausibility limit of the point-scanner distance (m)
	double minTimeInside = 0.99;      //!< fraction of point times that must fall inside the trajectory
	int threads = 0;                  //!< 0 = hardware concurrency
};

enum class Quality
{
	Fine,   //!< 1 cm voxels: door frames, rails and other profiles of a few centimetres
	Normal, //!< 2 cm: roads, walls, terrain
	Fast    //!< 4 cm: a quick look, edges less sharp
};
//! voxel sizes and growth of the Pyramid method; the rest of the parameters stays
inline void setQuality(Params& p, Quality q)
{
	p.cell = q == Quality::Fine ? 0.01f : q == Quality::Normal ? 0.02f : 0.04f;
	p.maxCell = 0.08f;
	p.growth = q == Quality::Fine ? 2.0f : 2.5f;
}

//! scanner trajectory, in the SAME local frame as the cloud coordinates; any time order
//! (slamkit/core/Trajectory.h; only t, x, y, z are used here)
using Trajectory = slamkit::Trajectory;

struct Input
{
	const float* xyz = nullptr; //!< n x 3, packed (CloudCompare local coordinates)
	size_t n = 0;
	//! per-point GPS time (same unit as the trajectory). An accessor rather than an array: only the
	//! working points (and a sample for the checks) are ever asked, so the caller can read straight
	//! from its scalar field without an n x 8 byte copy. Must be thread-safe (read-only).
	std::function<double(size_t)> time;
	//! points that must not influence the normals of the others (noise classes); they still get a normal. Pyramid only
	std::function<bool(size_t)> skip;
	//! points of the neighbouring tiles along the border (borderPoints), same frame as xyz: they complete the
	//! neighbourhoods and get no output. Pyramid only
	const float* context = nullptr;
	size_t nContext = 0;
	const Trajectory* trajectory = nullptr; //!< null: orientation from GPS-time bins (if `time` is set) or from the geometry
};

struct Output
{
	std::vector<float> normals;   //!< n x 3, unit, oriented
	std::vector<float> curvature; //!< n, l0/(l0+l1+l2) of the source working point (edge indicator)
	std::vector<float> viewCos;   //!< n, |cos| between normal and the ray to the scanner (1 = head-on)
	//! n, 0..1: how far the normal can be trusted (1 = clean surface, 0 = foliage, noise, lonely points). Pyramid only
	std::vector<float> reliability;
};

enum class ErrorCode
{
	None,
	MissingInput,  //!< no points / time / trajectory
	BadTrajectory, //!< < 2 samples or no time span
	ConstantTime,  //!< point GPS time carries no signal
	TimeBase,      //!< point times outside the trajectory time range
	Range,         //!< implausible point-scanner distances (frame / global shift mismatch)
	TooFewPoints,
	Cancelled,
	OutOfMemory
};

struct Report
{
	bool ok = false;
	ErrorCode code = ErrorCode::None;
	std::string error; //!< English text (the plugin builds its own localized message from `code`)
	size_t nCylinder = 0;   //!< points on recognised poles and pipes
	size_t nUnreliable = 0; //!< points with reliability below 0.5
	size_t nSkipped = 0;    //!< points left out by Input::skip
	size_t nInput = 0, nWork = 0, nSuspect = 0, nConsensusFlips = 0;
	double timeInside = 0, rangeP50 = 0, rangeP99 = 0;
	int trajParts = 0; //!< scans found in a merged trajectory (0 = one)
	int pointRuns = 0; //!< runs of points of one scan in the cloud order (0 = not in scan order)
	double trajDtMedian = 0, pointTimeSpan = 0, trajTimeSpan = 0;
	double timeUnits = 0;    //!< GPS-time units per second the stand-in positions were made with (0 = not needed)
	double seconds = 0;
	std::string orientation; //!< "trajectory", "time" (scanner positions from GPS-time bins) or "geometry"
	std::vector<std::pair<std::string, double>> stageSeconds;
};

//! progress(stage, fraction 0..1); return false to cancel
using Progress = slamkit::Progress;

bool compute(const Input& in, const Params& p, Output& out, Report& rep, const Progress& progress = {});

//! Points of a neighbouring tile within `strip` (m) of the cloud's own points, moved by `shift` into its frame.
//! Empty when the clouds overlap by more than a border (two scans of one place, a copy): only tiles are joined.
std::vector<float> borderPoints(const float* own, size_t n, const float* other, size_t m, const double shift[3], float strip = 0.25f,
                                const std::function<bool(size_t)>& skipOther = {}, double* overlap = nullptr);

//! one representative point (lowest index) per `spacing` voxel, in a deterministic spatial order
std::vector<uint32_t> voxelRepresentatives(const float* xyz, size_t n, float spacing, int threads = 0);

//! only the time-base checks (cheap, sampled) -- lets a UI warn before the long run
bool checkTimeBase(const Input& in, const Params& p, Report& rep);

} // namespace slamnrm
