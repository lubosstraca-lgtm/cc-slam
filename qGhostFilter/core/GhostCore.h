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
	//! plane through o with normal n; u horizontal when possible (for a vertical plane: v = +Z)
	static bool fromPointNormal(const double o[3], const double n[3], Plane& out);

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
//! returned as their convex hull, or as a rectangle in (u, v) when `rectangle` (mirrors are mostly
//! rectangles aligned with the plane axes; the outermost 1 % of the cells per side is ignored).
//! side -1 = both sides summed. For side 0 / 1, cells where the other side reaches more than
//! maxOtherRatio x this side are excluded (lit from both sides = an opening next to the mirror).
//! Empty if nothing found.
Polygon autoRegion(const CrossMap& map, int side, double u, double v, double relThreshold = 0.2, bool rectangle = false,
                   double maxOtherRatio = 0.5);
//! convex hull of points (counter-clockwise)
Polygon hullOf(const std::vector<std::array<double, 2>>& pts);
//! side with more crossings inside the polygon (0 or 1), -1 if none
int dominantSide(const CrossMap& map, const Polygon& poly);

//! one mirror outline in the plane
struct Region
{
	Polygon poly;
	int side = -1; //!< 0 / 1 = only rays from that side (see CrossMap::side), -1 = both
};

struct FilterParams
{
	double eps = 0.03;    //!< scanner and point must be farther than this from the plane
	double buffer = 0.05; //!< polygon grown by this (lever arm, pose noise)
	int side = -1;        //!< single-polygon filterGhosts only: see Region::side
	//! clean-up of leftovers at the outline edges: a point whose ray crossed the plane from the
	//! region's side within `growMargin` outside the outline (+ buffer) and that lies within
	//! `growRadius` of a ghost of that region becomes a ghost too (repeated a few times). 0 = off
	double growRadius = 0.0;
	double growMargin = 0.10;
};

struct FilterResult
{
	std::vector<uint32_t> ghosts; //!< sorted point indices
	std::vector<uint16_t> region; //!< region index of each ghost (same order as ghosts)
	std::vector<uint64_t> perRegion; //!< ghosts per region (clean-up included)
	std::vector<uint64_t> grownPerRegion; //!< of which added by the clean-up
	uint64_t posed = 0, noPose = 0;
	double depthMedian = 0, depthMax = 0; //!< distance of the ghosts behind the plane
};

//! all regions in one pass over the cloud; a point crossing several outlines goes to the first one
bool filterRegions(const Input& in, const Plane& plane, const std::vector<Region>& regions, const FilterParams& p, FilterResult& out,
                   const Progress& progress = nullptr);
//! single polygon (side from p.side)
bool filterGhosts(const Input& in, const Plane& plane, const Polygon& poly, const FilterParams& p, FilterResult& out,
                  const Progress& progress = nullptr);

//! lit areas of the map: connected cells crossed by rays from one side (candidate outlines)
struct Suggestion
{
	Region region;
	uint64_t crossings = 0; //!< from the region's side
	double oneSided = 0;    //!< crossings of the region's side / all crossings inside
	double support = -1;    //!< see scoreRegions (-1 = not scored)
	uint64_t samples = 0, informative = 0;
};
struct SuggestParams
{
	double relThreshold = 0.2; //!< cell density relative to the 99th percentile of lit cells
	double minArea = 0.04;     //!< m2
	double minOneSided = 0.5;
	bool rectangle = true;     //!< rectangles (else convex hulls)
	double maxSupport = 0.5;   //!< suggestMirrors: keep regions whose points behind are mostly unsupported
	double voxel = 0.05;       //!< support neighbourhood
};
std::vector<Suggestion> suggestRegions(const CrossMap& map, const SuggestParams& p = SuggestParams());

//! Is a region a mirror or an opening? A point seen through an opening (door, window) is real:
//! other measurements confirm it where it is. A point "seen" through a mirror is the virtual image
//! of real geometry on the scanner's side: it is confirmed only after reflecting it back across
//! the plane. For sampled points behind the region both hypotheses are tested against the points
//! whose rays did not pass through any region (within about one voxel); points confirmed both ways
//! or neither (e.g. floors symmetric to the plane) say nothing.
//! support = confirmed-in-place / (confirmed-in-place + confirmed-reflected): ~1 opening, ~0 mirror
struct RegionScore
{
	uint64_t samples = 0;
	uint64_t informative = 0;
	double support = 0;
};
bool scoreRegions(const Input& in, const Plane& plane, const std::vector<Region>& regions, double eps, double voxel,
                  std::vector<RegionScore>& out, const Progress& progress = nullptr);

//! suggestRegions + scoreRegions: only the mirror-like regions (support <= maxSupport, at least 20
//! informative samples)
bool suggestMirrors(const Input& in, const Plane& plane, const CrossMap& map, const SuggestParams& p, std::vector<Suggestion>& out,
                    std::vector<Suggestion>* rejected = nullptr, const Progress& progress = nullptr);

//! Mirror plane from a few points known to be ghosts (clicked by the user). The rays to the ghosts
//! pass through the mirror, which sits on the first real surface they cross (a wall, a cabinet front,
//! a water surface); that surface surrounds the place where the rays cross it. Vertical planes (every
//! 2 deg, refined) and the horizontal one are tested at offsets between the scanners and the ghosts; a plane
//! scores by how much of a 30 cm ring around the crossings of the ghost samples' rays (samples =
//! points around the seeds) is covered by real points on it. A point counts only if its own ray does
//! not cross the plane (ghosts behind a mirror fill the space behind it). Of the strong offsets of the
//! best normal, the one nearest to the scanners is taken.
struct EstimateParams
{
	double seedRadius = 0.3;    //!< samples = points within this radius of the seeds
	size_t maxSamples = 3000;
	double minDepth = 0.15;     //!< a ghost lies at least this far behind the mirror
	double excludeRadius = 0.5; //!< points this close to a seed are not "real" support
	size_t maxSupport = 600000; //!< support points kept (subsampled above)
};
struct PlaneEstimate
{
	bool ok = false;
	Plane plane;              //!< origin = centre of the crossings, extent in (u, v) below
	bool horizontal = false;
	double score = 0;         //!< ring coverage 0..1 (weighted by the share of samples in front)
	double second = 0;        //!< best clearly different plane (confidence = score vs second)
	uint64_t samples = 0, confirmed = 0; //!< samples / samples with the plane between scanner and ghost
	double u0 = 0, u1 = 0, v0 = 0, v1 = 0; //!< extent of the confirmed crossings
};
bool estimateMirrorPlane(const Input& in, const std::vector<uint32_t>& seeds, const EstimateParams& p, PlaneEstimate& out,
                         const Progress& progress = nullptr);

//! refines a vertical plane drawn roughly along a wall (two points of a line in plan view):
//! rotation (+-maxAngleDeg) and offset (+-band) so that the plane lies on the wall face nearest
//! to the drawn line. Only the coordinates are used (no trajectory).
struct SnapInfo
{
	bool snapped = false;
	double offset = 0;      //!< m, along the normal of the drawn plane
	double angleDeg = 0;
	uint64_t bandPoints = 0;
	uint64_t facePoints = 0;
};
bool snapVerticalPlane(const float* xyz, size_t n, const double a[3], const double b[3], double band, double maxAngleDeg, Plane& out,
                       SnapInfo& info, unsigned threads = 0, const Progress& progress = nullptr);

} // namespace ghost
