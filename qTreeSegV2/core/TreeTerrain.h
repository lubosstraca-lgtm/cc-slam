#pragma once
// Terrain of TreeSeg V2: the SLAM terrain engine (qSlamGround/core/GroundCore) as it was before 23 Dec 2026.
// The trees were tuned on it. With the newer engine some measured stems were lost on the park cloud, so moving
// to it needs a check of the trees first.
//
// Same idea as in the TreeSeg plugin (robust lowest-surface grid + window filter), tuned for
// buildings and helped by the normals: points of steep surfaces (walls, curbs, the foot of a
// facade) are never terrain even when they are close to it.
//
// Pure C++17 (no CloudCompare / Qt).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace treeterrain
{

struct Params
{
	double cell = 0.25;        //!< (m) terrain model grid
	double window = 6.0;       //!< (m) window of the robust filter (cars, kiosks smaller than about half of it are removed)
	double maxStep = 0.30;     //!< (m) a cell higher than this above its surroundings is not terrain (cars, benches, plinths)
	double maxDrop = 1.00;     //!< (m) a cell lower than this below its surroundings is noise (reflections, ghosts)
	double tolerance = 0.08;   //!< (m) points up to this above the terrain model are terrain
	double below = 0.20;       //!< (m) ... and down to this below it
	double maxSlopeDeg = 40.0; //!< steeper surfaces (by the normal) are not terrain
	bool useNormals = true;
	int threads = 0;
	//! levels: a separate terrain surface (terrace, yard behind a retaining wall) is terrain when it
	//! is at least this large (m^2), or when the scanner was carried over it
	double minLevelArea = 25.0;
	//! second chance (idea: Patchwork++ temporal ground revert): cells rejected by the window filter
	//! become terrain again when they connect to accepted terrain through a smooth surface (no step
	//! between neighbours above stepTol) - ramps, steep driveways, edges of slopes
	bool secondChance = true;
	double stepTol = 0.0;      //!< (m) between neighbouring cells; 0 = automatic (35 % of the cell, min 4 cm)
	//! scanner positions (trajectory, local coordinates of the cloud); optional
	const std::vector<std::array<double, 3>>* trajectory = nullptr;
	//! points to leave out (e.g. noise: reflections / ghosts of Classification 7 or 18): they do not
	//! shape the terrain model and are never terrain (their height above ground is still computed)
	std::function<bool(size_t)> skip;
};

//! terrain from another source (e.g. classified airborne lidar), same coordinates as the cloud
struct External
{
	const float* xyz = nullptr; //!< n x 3
	size_t n = 0;
	bool alignHeight = true;    //!< estimate and remove the vertical offset to the SLAM terrain
};

struct Raster
{
	double x0 = 0, y0 = 0, cell = 1; //!< cell (i,j) centre = (x0 + (i+0.5)*cell, y0 + (j+0.5)*cell)
	int nx = 0, ny = 0;
	std::vector<float> z;
	std::vector<uint8_t> mask;       //!< 0 = no data, 1 = inside the data, 2 = terrain observed
	std::vector<int32_t> level;      //!< terrain level (connected surface) of every cell
	float height(double x, double y) const; //!< bilinear
	bool valid() const { return nx > 0 && ny > 0; }
};

struct Result
{
	bool ok = false;
	bool cancelled = false;
	std::string error;
	std::string log;
	std::vector<uint8_t> ground; //!< per point: 1 = terrain
	std::vector<float> hag;      //!< per point: height above the terrain model (m)
	Raster dtm;
	size_t groundCount = 0;
	bool externalUsed = false;
	double externalOffset = 0;   //!< (m) added to the external terrain (SLAM - external)
};

//! progress(stage, fraction 0..1) -> false to cancel
using Progress = std::function<bool(const char*, double)>;

//! z component of the normal of point i (empty function: the cloud has no normals)
using NormalZ = std::function<float(size_t)>;

//! xyz: n x 3 floats
Result classify(const float* xyz, size_t n, const NormalZ& normalZ, const Params& p, const External* ext = nullptr,
                const Progress& progress = {});

} // namespace treeterrain
