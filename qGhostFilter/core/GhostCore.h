#pragma once
// Ghost filter core: removes reflection ghosts (mirrors, water) from SLAM point clouds.
// A point is a ghost when the straight segment from the scanner position at the point's
// capture time to the point crosses a user polygon lying in a plane (the mirror).
// No CloudCompare dependency (built and tested standalone).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace ghost
{

//! progress callback: stage text, fraction 0..1; returns false to cancel
using Progress = std::function<bool(const char* stage, double fraction)>;

//! scanner trajectory: positions over time, in the local frame of the cloud
struct Trajectory
{
	std::vector<double> t, x, y, z;
	//! a gap longer than this (time units) is not interpolated; set by prepare()
	double maxGap = 0.0;

	//! sorts by time, drops duplicate times, sets maxGap (20x the median step); false if < 2 poses
	bool prepare();
	//! interpolated position at time tq; hint speeds up nearly ordered queries; false outside / in a gap
	bool poseAt(double tq, size_t& hint, double out[3]) const;
	size_t size() const { return t.size(); }
};

//! plane with an orthonormal frame: o origin, u / v in-plane axes, n normal
struct Plane
{
	double o[3] = {0, 0, 0};
	double u[3] = {1, 0, 0};
	double v[3] = {0, 1, 0};
	double n[3] = {0, 0, 1};

	//! vertical plane through a and b (u horizontal along a->b, v = +Z), origin at their midpoint
	static bool vertical(const double a[3], const double b[3], Plane& out);
	//! horizontal plane through a (u = +X, v = +Y)
	static Plane horizontal(const double a[3]);
	//! plane through three points, origin at their centroid, u along a->b
	static bool fromThree(const double a[3], const double b[3], const double c[3], Plane& out);

	//! moves the plane along its normal
	void shift(double d);
	//! signed distance along n
	double dist(const double p[3]) const;
	//! in-plane coordinates of p
	void toUV(const double p[3], double& pu, double& pv) const;
	//! 3D point of in-plane coordinates (pu, pv)
	void fromUV(double pu, double pv, double out[3]) const;
};

//! the cloud: float coordinates (packed xyz) + time accessor
struct Input
{
	const float* xyz = nullptr;
	size_t n = 0;
	std::function<double(size_t)> time;
	const Trajectory* traj = nullptr;
	unsigned threads = 0; //!< 0 = hardware concurrency
};

//! ray-crossing map on the plane
struct MapParams
{
	double cell = 0.02;              //!< grid cell (m)
	double uMin = -3, uMax = 3;      //!< map window in plane coordinates
	double vMin = -3, vMax = 3;
	double eps = 0.03;               //!< scanner and point must be farther than this from the plane
	double sectionHalf = 0.05;       //!< points this close to the plane form the section (context)
};

struct CrossMap
{
	int nu = 0, nv = 0;
	double u0 = 0, v0 = 0, cell = 0.02;
	//! crossings per cell: [0] scanner on the +n side, [1] scanner on the -n side
	std::vector<uint32_t> side[2];
	//! points near the plane per cell (wall, mirror frame)
	std::vector<uint32_t> section;
	uint64_t posed = 0, noPose = 0;
	uint64_t crossings[2] = {0, 0};

	size_t index(int iu, int iv) const { return size_t(iv) * size_t(nu) + size_t(iu); }
	double cellU(int iu) const { return u0 + (iu + 0.5) * cell; }
	double cellV(int iv) const { return v0 + (iv + 0.5) * cell; }
};

bool computeMap(const Input& in, const Plane& plane, const MapParams& p, CrossMap& out, const Progress& progress = nullptr);

//! polygon in plane coordinates (u, v)
using Polygon = std::vector<std::array<double, 2>>;

//! inside the polygon, or within `buffer` of its outline
bool insideOrNear(const Polygon& poly, double u, double v, double buffer);
//! crossings inside the polygon (cell centers) per side
std::array<uint64_t, 2> polygonSums(const CrossMap& map, const Polygon& poly);
//! the dense crossing region around (u, v): connected cells above relThreshold x the local maximum,
//! returned as their convex hull, or as the bounding rectangle in (u, v) when `rectangle`
//! (mirrors are mostly rectangles aligned with the plane axes); side -1 = both sides summed.
//! Empty if nothing found.
Polygon autoRegion(const CrossMap& map, int side, double u, double v, double relThreshold = 0.2, bool rectangle = false);
//! side with more crossings inside the polygon (0 or 1), -1 if none
int dominantSide(const CrossMap& map, const Polygon& poly);

struct FilterParams
{
	double eps = 0.03;    //!< scanner and point must be farther than this from the plane
	double buffer = 0.05; //!< polygon grown by this (lever arm, pose noise)
	int side = -1;        //!< 0 / 1 = only rays from that side (see CrossMap::side), -1 = both
};

struct FilterResult
{
	std::vector<uint32_t> ghosts; //!< sorted point indices
	uint64_t posed = 0, noPose = 0;
	double depthMedian = 0, depthMax = 0; //!< distance of the ghosts behind the plane
};

bool filterGhosts(const Input& in, const Plane& plane, const Polygon& poly, const FilterParams& p, FilterResult& out,
                  const Progress& progress = nullptr);

} // namespace ghost
