#pragma once
// SLAM intensity normalisation (pure C++17, no CloudCompare / Qt).
//
// The intensity of a SLAM cloud (OmniSLAM R8 = Hesai XT32 on a rotating head) is the raw reflectivity
// of the lidar: the same surface seen in several passes differs by 30-40 % (log std 0.36-0.46), the
// sensor noise is only ~15 %. The difference is systematic and is estimated from the cloud itself:
//  - pairs of points on the same spot (<= 2 cm) from different passes (dt > 30 s), on planar surfaces;
//  - log(I_a) - log(I_b) = f(R_a) - f(R_b) + k(cos_a) - k(cos_b) + e(el_a) - e(el_b) + a(az_a) - a(az_b)
//    R = range from the trajectory, cos = incidence (voxel normal), el = elevation of the beam,
//    az = azimuth of the XT32 head from the raw data (shading of the housing), optional;
//  - smooth curves (hat functions + 2nd differences), robust (Huber IRLS), 25 % of the pairs held out.
// The curves depend on the scene (interior / terrain), so they are fitted for every project; the
// azimuth table is a property of the scanner. See docs / claude/intensity-norm-analysis.md.

#include "HesaiRaw.h"
#include "Progress.h"
#include "Trajectory.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace intnorm
{

struct Params
{
	double unitsPerSecond = 1e6;   //!< GPS time units per second (OmniSLAM: microseconds)
	// geometry
	double voxel = 0.15;           //!< voxel of the local planes (normal, planarity) [m]
	int minVoxelPoints = 20;
	double minPlanarity = 0.5;     //!< (l2 - l1) / l3
	double maxThickness = 0.012;   //!< sqrt(l1) [m]
	// pairs
	double pairRadius = 0.02;      //!< same spot [m]
	double minPassGap = 30.0;      //!< two passes [s]
	size_t maxSample = 12000000;   //!< planar points in the pair search
	size_t maxPairs = 1500000;
	float minIntensity = 1.0f;     //!< fit only (0 = no return energy, >= 150 = retro-reflective)
	float maxIntensity = 150.0f;
	double holdout = 0.25;         //!< share of the pairs used only for the check
	int irls = 4;
	double smooth = 0.1;           //!< smoothness of the curves
	bool useAzimuth = true;        //!< needs the raw data
	// apply
	double maxGain = 3.0;          //!< the correction is capped to [1 / maxGain, maxGain]
	double edgeLo = 65.0, edgeHi = 300.0; //!< XT32 azimuth near the housing [deg]
	int threads = 0;               //!< 0 = all cores
	unsigned seed = 1;
};

//! one cloud
struct CloudData
{
	size_t n = 0;
	const float* xyz = nullptr;           //!< packed x y z (local coordinates of the cloud)
	double shift[3] = {0, 0, 0};          //!< local -> common frame of all clouds: common = local + shift
	std::function<double(size_t)> time;   //!< GPS time of point i (cloud units)
	const float* intensity = nullptr;     //!< n values
	const slamkit::Trajectory* traj = nullptr; //!< prepared, in the local frame of the cloud, cloud time units
};

//! local planes of a cloud
struct Geometry
{
	std::vector<uint32_t> voxel;  //!< voxel of every point
	std::vector<float> normal;    //!< 3 per voxel
	std::vector<uint8_t> planar;  //!< per voxel
	size_t planarPoints = 0;
};

//! the fitted correction: log(I_true) = log(I) - corr
struct Model
{
	std::vector<double> kR, kC, kE, kA;  //!< knots (R as log range)
	std::vector<double> cR, cC, cE, cA;  //!< values at the knots
	bool hasAz = false;
	double cosRef = 0.6;                 //!< incidence used for non-planar points (no correction)
	double scale = 1.0;                  //!< keeps the median intensity
	double maxGain = 3.0;
	//! log correction of a point (0 for a reference point); az < 0 = unknown, cos < 0 = not planar
	double correction(double R, double el, double cos, double az) const;
	//! human readable curves (factors relative to 3 m, perpendicular, horizontal, az 180 deg)
	std::string describe() const;
};

struct Report
{
	size_t sample = 0, queries = 0, pairs = 0, samePairs = 0, train = 0, test = 0;
	double noise = 0;        //!< robust std of dlogI on the same spot in the same pass (sensor noise)
	double before = 0;       //!< ... between passes, holdout, uncorrected
	double after = 0;        //!< ... corrected
	double azCoverage = 0;   //!< share of the pairs with the azimuth of both points
	std::string log;
	//! share of the systematic (above noise) variance removed
	double explained() const;
};

struct Output
{
	std::vector<float> intensity; //!< normalised (before the global scale)
	std::vector<float> azimuth;   //!< XT32 azimuth [deg], NaN = unknown
	std::vector<uint8_t> edge;    //!< 1 = near the housing (azimuth outside edgeLo..edgeHi)
	size_t posed = 0;             //!< points with a trajectory pose (others keep their intensity)
	size_t edgeCount = 0;
};

//! voxel planes (normal + planarity) of a cloud
bool computeGeometry(const CloudData& c, const Params& p, Geometry& g, std::string& error, const slamkit::Progress& progress = {});

//! fits the model from pairs of points of all clouds (raw: optional)
bool fit(const std::vector<CloudData>& clouds, const std::vector<Geometry>& geom, const RawLidar* raw, const Params& p, Model& model,
         Report& report, std::string& error, const slamkit::Progress& progress = {});

//! corrected intensity of a cloud (without the global scale)
void apply(const CloudData& c, const Geometry& g, const RawLidar* raw, const Model& m, const Params& p, Output& out,
           const slamkit::Progress& progress = {});

//! the global scale keeping the median of the intensity (all outputs), applied to the outputs
double finishScale(const std::vector<CloudData>& clouds, std::vector<Output>& outs, Model& m);

//! robust std (1.4826 * MAD)
double robustStd(std::vector<double> v);

} // namespace intnorm
