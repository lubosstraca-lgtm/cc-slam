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
#include <memory>
#include <string>
#include <vector>

namespace edgecore
{

struct VecRef;

struct VecVertex
{
	double x = 0, y = 0; //!< across, up (m)
	bool follow = false; //!< a 3D line is made along this vertex
	int group = 0;       //!< 0 = fixed shape, k = moves with group k
	bool gap = false;    //!< no surface from this vertex to the next one (two rails of a track, its axis)
	std::string name = {}; //!< what the vertex is ("horná hrana"), for the results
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
	//! rotation of the whole shape about its origin (radians): a track with cant, a barrier standing on a
	//! road with a cross slope; both 0 = always upright
	double tiltMin = 0, tiltMax = 0;
	//! the object is normally seen only in part (the far side of a barrier, a rail foot in the ballast):
	//! what is seen where it is placed is what has to be seen on the way
	bool partial = false;
	//! the profile is cut off at its open ends while the surface goes on there as it runs (a road before a
	//! kerb, the web of a rail): what lies beyond an end does not pull it
	bool cutEnds = false;
	//! places beside the profile where nothing may be (x0, x1, y0, y1): beside the head of a rail there is air,
	//! which tells it from a strip of ballast
	std::vector<std::array<double, 4>> empty;
	//! the group (1, 2...) whose dy (0 and below) lowers the top of the profile: everything higher is cut off there, as
	//! at the sloping end pieces of a concrete barrier; no vertices belong to it. 0 = none
	int cutGroup = 0;
	// not saved, set where the profile is placed (partial): segments not seen there, the share seen of the rest
	std::vector<char> unseen;
	double expect = 1;
	//! more of the object, drawn beside the profile but not fitted (the web and the foot of a rail): the outline to
	//! compare with the points when the profile is placed by hand; pairs of points = segments
	std::vector<std::array<double, 2>> ghost;
	// placed by hand (not saved): what the object really looks like in the cloud round the placed profile, followed
	// instead of the drawn shape ...
	std::shared_ptr<const VecRef> ref;
	// ... or the drawn shape is followed and the hand-placed profile is this much off it (shift, rotation)
	std::array<double, 3> hand{0, 0, 0};

	size_t segments() const { return v.size() < 2 ? 0 : (closed ? v.size() : v.size() - 1); }
	bool segGap(size_t k) const { return v[k].gap; }
	bool segUnseen(size_t k) const { return k < unseen.size() && unseen[k]; }
	//! the vertex was not measured (only unseen segments at it): known from the shape alone
	bool vertexUnseen(size_t k) const;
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
	double rot = 0;              //!< rotation about the profile origin (radians, counterclockwise)
	double rms = 0;              //!< of the points near the profile (m)
	double coverage = 0;         //!< share of the profile's length with points on it (0..1)
	double cost = 0;             //!< mean squared distance of the points in reach (cut off at 3 tol)
	size_t near = 0;             //!< points near the profile
};
//! profile vertices with a fit applied (section frame)
std::vector<std::array<double, 2>> vecApply(const VecProfile& P, const VecFit& f);
//! share of every segment seen in the section (0..1; a gap: 1); a point counts for the segment nearest to
//! it and its neighbours (the two sides of a rail's web are only 14 mm apart)
std::vector<double> vecSegmentsSeen(const std::vector<SectionPt>& pts, const VecProfile& P, const VecFit& f, double tol);
//! the fit seen from the other side (of the mirrored profile)
VecFit vecFlip(VecFit f);
//! fits the profile to section points: start from `init` (shift, group offsets, rotation), the shift
//! searched within +-searchA / +-searchB (grid first when `grid`), groups and rotation within their limits
VecFit fitVecProfile(const std::vector<SectionPt>& pts, const VecProfile& P, const VecFit& init, double searchA, double searchB, double tol, bool grid);

//! The points of an object in the frame of the profile placed on it by hand. A scan often lacks parts of a thin
//! object or draws it thinner than it is (the head of a rail filtered away): the drawn shape then fits badly, but
//! the next section looks like this one.
struct VecRef
{
	std::vector<std::array<float, 2>> pts; //!< thinned to one per cell
	double cell = 0.003;                   //!< (m)
	double tol = 0.012;                    //!< (m) farther points do not count
	double x0 = 0, y0 = 0;                 //!< the grid round the points
	int nx = 0, ny = 0;
	std::vector<float> near;               //!< per cell: 1 on a point ... 0 at `tol` and beyond
	double expect = 1;                     //!< the match reached at the places it was learnt from
	bool turns = false;                    //!< large enough to measure its rotation too
};
//! from sections round hand-placed profiles (points relative to the profile's origin at each place, `fits`: shape and
//! rotation there); null when there is too little on the profile
std::shared_ptr<const VecRef> makeVecRef(const VecProfile& P, const std::vector<std::vector<SectionPt>>& sections, const std::vector<VecFit>& fits);
std::shared_ptr<const VecRef> mirroredRef(const VecRef& r);
struct RefFit
{
	bool ok = false;
	double da = 0, db = 0, rot = 0;
	double score = 0; //!< how much of the reference is there and how little else (0..1)
	double sharp = 0; //!< against the same shifted aside (0..1)
};
//! the reference found in a section near `init` (within +-gate)
RefFit fitVecRef(const std::vector<SectionPt>& pts, const VecRef& R, const VecFit& init, double gate);

//! the placed profile (with its `ghost`) pulled onto the points round it: for the button "to the points" when it is
//! placed by hand. The points say where, also when only one side or a part of the object is there; false: too few
bool snapToPoints(const std::vector<SectionPt>& pts, const VecProfile& P, VecFit& f, double reach = 0.03);

//! a first guess for it: the click (at 0, 0 of the section) may be on any part of the object, also on its `ghost`;
//! false: nothing like it there
bool guessPlace(const std::vector<SectionPt>& pts, const VecProfile& P, VecFit& f);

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
