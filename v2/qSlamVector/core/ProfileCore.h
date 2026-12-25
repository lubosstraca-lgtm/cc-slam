#pragma once
// Drawn (vector) profiles: the cross-section of a kerb, a concrete jersey barrier, a guardrail...
// as a polyline in the section plane (x across, y up, [0, 0] = the followed point), drawn by hand,
// typed into a table or imported from DXF. Some dimensions may vary along the object within a
// range (a kerb lowered at a driveway: its height varies, its width does not): vertices of one
// "group" move together by (dx, dy) inside the group's limits.
//
// Tracing fits the polyline to the cross-section points station by station (position across and
// up + the group offsets, truncated least squares) and outputs a 3D line for every followed vertex.

#include "LineCore.h"

#include <array>
#include <string>
#include <vector>

namespace edgecore
{

struct VecVertex
{
	double x = 0, y = 0; //!< across, up (m)
	bool follow = false; //!< a 3D line is made along this vertex
	int group = 0;       //!< 0 = fixed shape, k = moves with group k
};
struct VecGroup
{
	double dxMin = 0, dxMax = 0; //!< allowed offset across (m)
	double dyMin = 0, dyMax = 0; //!< allowed offset up (m)
	std::string name;
};
struct VecProfile
{
	std::string name;
	std::vector<VecVertex> v;
	std::vector<VecGroup> groups; //!< groups[k - 1] for group k
	bool closed = false;
	//! vertices followed: the flagged ones, or the origin-nearest one when none is flagged
	std::vector<size_t> followed() const;
	//! the profile seen from the other side (tracing backwards): x mirrored
	VecProfile mirrored() const;
	//! bounding half size (max |x|, |y|)
	double extent() const;
};

std::string vecProfileToText(const VecProfile& p);
bool vecProfileFromText(const std::string& s, VecProfile& p);
//! the first polyline (LWPOLYLINE / POLYLINE / chain of LINEs) of a DXF file, as profile vertices
//! (DXF x -> across, DXF y -> up); the origin is moved to the lowest-left vertex
bool vecProfileFromDxf(const std::string& path, VecProfile& p, std::string& error);

struct VecFit
{
	bool ok = false;
	double da = 0, db = 0;       //!< shift of the profile origin in the section (m)
	std::vector<double> gx, gy;  //!< offsets of the groups
	double rms = 0;              //!< of the points near the profile (m)
	double coverage = 0;         //!< share of the profile's length with points on it (0..1)
	size_t near = 0;             //!< points near the profile
};
//! profile vertices with a fit applied (section frame)
std::vector<std::array<double, 2>> vecApply(const VecProfile& P, const VecFit& f);
//! fits the profile to section points: start from `init` (shift and group offsets), the shift
//! searched within +-searchA / +-searchB (grid first when `grid`), groups within their limits
VecFit fitVecProfile(const std::vector<SectionPt>& pts, const VecProfile& P, const VecFit& init, double searchA, double searchB, double tol, bool grid);

struct VecTraceParams
{
	double step = 0.10;       //!< (m) between stations
	double slab = 0.05;       //!< (m) half thickness of a station's section
	double search = 0.06;     //!< (m) shift per station
	double tol = 0.015;       //!< (m) points within this of the profile fit it
	double minCoverage = 0.35; //!< below this share of the profile seen, the station is lost
	double maxGap = 0.6;      //!< (m) lost stretches bridged
	double maxLength = 500;   //!< (m) per direction
	double maxTurnDeg = 25;   //!< per station
	double placeSearch = 0.3; //!< (m) search at the clicks
};
struct VecTraceResult
{
	bool ok = false;
	std::string error;
	bool mirrored = false;                  //!< the profile was found the other way round
	std::vector<Vertex> origin;             //!< per station, in travel order
	std::vector<std::vector<Vertex>> lines; //!< per followed vertex, per station
	std::vector<size_t> followed;           //!< vertex indices of `lines`
	std::vector<double> rms, coverage;
	std::vector<std::vector<double>> groupDy, groupDx; //!< per station, per group
	std::string stopA, stopB;
	double length = 0;
	double placeCoverage = 0;
};
//! the profile placed at click b (section across a -> b) and traced from it; `both` = also back
//! beyond a
VecTraceResult traceVecProfile(const PointSource& src, const VecProfile& P, const Vertex& a, const Vertex& b, bool both, const VecTraceParams& p);

} // namespace edgecore
