#pragma once
// Edges as intersections of two planes grown from clicked seed points.
//
// Pure C++17 (no CloudCompare / Qt). Works on a "working cloud" (one representative point per
// voxel, with its normal) so that one kd-tree serves every click of an interactive session.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace edgecore
{

struct GrowParams
{
	float angleDeg = 10.0f;   //!< normal of an accepted point within this of the plane normal
	float distTol = 0.02f;    //!< (m) accepted point within this of the current plane
	float stepRadius = 0.0f;  //!< (m) neighbourhood used to grow; 0 = 3 x working spacing
	float maxRange = 0.0f;    //!< (m) max distance from the seed; 0 = unlimited
	bool signedNormals = true; //!< normals are oriented: the two faces of a thin wall stay apart
	size_t maxPoints = 0;      //!< 0 = unlimited
	//! follow a bent / sagging surface: a neighbour is tested against the tangent plane of the point
	//! it is reached from (smooth growth), not against one plane for the whole surface
	bool followShape = false;
};

struct Plane
{
	bool ok = false;
	std::string error;
	double n[3] = {0, 0, 1}; //!< unit normal (oriented like the seed normal)
	double c[3] = {0, 0, 0}; //!< centroid
	double rms = 0;           //!< residual RMS (m)
	std::vector<uint32_t> members; //!< working-cloud indices of the plane's points
	//! not a plane but the terrain (classified ground points) clicked at `c`; n = (0,0,1),
	//! members = terrain points around the click (for the preview)
	bool terrain = false;
	int parts = 1; //!< number of surfaces merged into this plane
};

struct EdgeParams
{
	float band = 0.10f;     //!< (m) points of each plane within this of the line give support
	float bin = 0.05f;      //!< (m) support histogram resolution along the line
	float maxGap = 0.30f;   //!< (m) gaps up to this are bridged; longer ones split the edge
	float minLength = 0.10f; //!< (m) shorter pieces are dropped
	float minAngleDeg = 15.0f; //!< planes closer to parallel than this are refused
	bool split = true;       //!< false = one segment over the whole support
};

struct Segment
{
	double a[3], b[3];
	double length() const;
};

//! traced edge: real edge points measured along the line, simplified into a polyline
struct TraceParams
{
	bool enabled = false;
	float step = 0.25f;      //!< (m) distance of the measuring stations (= shortest possible polyline edge)
	float tolerance = 0.05f; //!< (m) a vertex is added where the edge departs from the polyline by more; 0 = vertex at every station
	float band = 0.0f;       //!< (m) strip of each surface beside the edge used for the local fits; 0 = auto
};

using Vertex = std::array<double, 3>;

struct Edge
{
	bool ok = false;
	std::string error;
	double point[3] = {0, 0, 0}; //!< a point of the infinite line
	double dir[3] = {1, 0, 0};   //!< unit direction
	double angleDeg = 0;         //!< angle between the planes (0..90)
	std::vector<Segment> segments;           //!< straight pieces (always computed)
	std::vector<std::vector<Vertex>> lines;  //!< result polylines: = segments, or traced + simplified
	double maxDeviation = 0;                 //!< (m) traced: largest departure of the real edge from the straight line
	size_t stations = 0, stationsOk = 0;     //!< traced: measuring stations, of which with a valid local edge point
};

struct Plane;
struct GrowParams;
struct Segmentation;

//! working cloud + kd-tree, built once per interactive session
class Index
{
public:
	Index();
	~Index();
	Index(const Index&) = delete;
	Index& operator=(const Index&) = delete;

	//! xyz / normals: n x 3 packed; copied. `spacing` = voxel of the working cloud (informative)
	bool build(const float* xyz, const float* normals, size_t n, float spacing, int threads = 0);
	size_t size() const;
	float spacing() const;
	const float* xyz() const;
	const float* normals() const;
	//! normals from the points themselves (plane through the k nearest, PCA) where the cloud has none - not
	//! oriented (+-): enough for what needs only the direction (pipes, poles, prisms)
	void estimateNormals(int k = 16, int threads = 0);
	//! the same, but only for the points queries return (radius / nearest), when they are first returned: local,
	//! at the click and along what is traced
	void enableLazyNormals();
	bool lazyNormals() const;
	//! nearest working point to P
	uint32_t nearest(const float P[3]) const;
	//! working points within radius r of P (unsorted)
	void radius(const float P[3], float r, std::vector<uint32_t>& out) const;
	//! terrain flags per working point (from a ground classification); empty = none
	void setGround(std::vector<uint8_t> flags);
	bool hasGround() const;
	bool isGround(uint32_t i) const;

	struct Impl;

private:
	std::unique_ptr<Impl> d;
	friend Plane growPlane(const Index&, const float*, const GrowParams&);
	friend struct Segmentation;
	friend bool segment(const Index&, const GrowParams&, Segmentation&, const std::function<bool(double)>&);
	friend int32_t regionAt(const Index&, const Segmentation&, const float*);
};

//! grows a plane from the working point nearest to `seedXYZ`
Plane growPlane(const Index& idx, const float seedXYZ[3], const GrowParams& p);

//! all planar surfaces of the working cloud, computed once (clicks then only look them up)
struct Segmentation
{
	GrowParams params;              //!< the growth rules it was computed with
	std::vector<int32_t> label;     //!< region per working point, -1 = none
	std::vector<uint32_t> offsets;  //!< region r = members[offsets[r] .. offsets[r+1])
	std::vector<uint32_t> members;
	bool valid() const;
	size_t regionCount() const;
};

//! region growing over the whole working cloud (seeds: points whose neighbours share their normal)
bool segment(const Index& idx, const GrowParams& p, Segmentation& seg, const std::function<bool(double)>& progress = {});
//! region of the dominant surface at P (-1 = none)
int32_t regionAt(const Index& idx, const Segmentation& seg, const float P[3]);
//! plane of a region, optionally only its part within `maxRange` of the click (0 = whole region)
Plane planeFromRegion(const Index& idx, const Segmentation& seg, int32_t region, const float click[3], float maxRange);
//! true if the two planes meet along a common edge (both have points near their intersection)
bool planesAdjacent(const Index& idx, const Plane& A, const Plane& B, float band = 0.05f);

//! intersection line of two planes, clipped to where both planes have points near it;
//! with `trace` enabled the pieces are re-measured along the line and returned as polylines
Edge intersect(const Index& idx, const Plane& A, const Plane& B, const EdgeParams& p, const TraceParams& trace = TraceParams{});

//! closed outline from a base plane and side planes (+ optional top plane): corners are the
//! intersections of neighbouring sides with the base (and the top) -> e.g. a column as a prism
struct Shape
{
	bool ok = false;
	std::string error;
	int badA = -1, badB = -1;      //!< offending side indices (input order) for some errors
	std::vector<int> order;        //!< side indices (input order) around the outline
	std::vector<Vertex> bottom;    //!< closed loop on the base plane (first vertex not repeated)
	std::vector<Vertex> top;       //!< same on the top plane (empty without a top)
	std::vector<int> corners;      //!< position in `bottom` of every corner (on terrain the bottom has more vertices)
	std::vector<double> sideLengths;     //!< along the bottom loop
	std::vector<double> cornerAnglesDeg; //!< interior angles of the bottom loop
	double area = 0, perimeter = 0;      //!< of the bottom loop
};

Shape closedShape(const std::vector<const Plane*>& sides, const Plane& base, const Plane* top, bool autoOrder, double minAngleDeg = 10.0, const Index* idx = nullptr);

//! one plane from the points of two (coplanar pieces of one wall split by the segmentation)
Plane mergePlanes(const Index& idx, const Plane& a, const Plane& b);
//! segmentation regions coplanar with P (angle, offset of their centroid) within maxDist of P's points
std::vector<int32_t> coplanarRegions(const Index& idx, const Segmentation& seg, const Plane& P, double angleDeg = 2.0, double offset = 0.02,
                                     double maxDist = 2.0);

//! Douglas-Peucker simplification of an open polyline
std::vector<Vertex> simplifyPolyline(const std::vector<Vertex>& pts, double tol);

//! a vertex of a polyline with arcs: `bulge` describes the segment from this vertex to the next one
//! (DXF convention: tan(angle/4), > 0 = counter-clockwise in plan, 0 = straight); heights change
//! linearly along each segment
struct ArcVertex
{
	Vertex p{{0, 0, 0}};
	double bulge = 0;
};
//! replaces a dense polyline by straight segments and circular arcs (in plan) that stay within `tol`
//! of every input point; an arc is used only where a straight segment would need more vertices.
//! Arcs pass exactly through their end vertices (consecutive pieces join without gaps).
std::vector<ArcVertex> fitLinesArcs(const std::vector<Vertex>& pts, double tol, double minRadius = 0.3);
//! the polyline with arcs as straight pieces (chord error <= maxChordErr)
std::vector<Vertex> densifyArcs(const std::vector<ArcVertex>& v, bool closed, double maxChordErr = 0.005);

std::vector<ArcVertex> reversedArcs(const std::vector<ArcVertex>& v);

//! ---------------------------------------------------------------- terrain
//! The terrain is not a plane: where a wall meets it, the edge follows the terrain along the wall.
//! At measuring stations along the wall the terrain points in a strip in front of the wall are
//! fitted with a line across the strip and extrapolated to the wall (the foot of the wall).
struct TerrainParams
{
	float band = 0.80f;     //!< (m) strip of terrain in front of the wall used for the fits
	float minDist = 0.03f;  //!< (m) terrain points closer to the wall are skipped (foot of the wall, plinth)
	float window = 0.0f;    //!< (m) length of the strip along the wall per station; 0 = max(step, 0.3)
	float wallReach = 1.0f; //!< (m) the wall must come down to this height above the terrain at a station
	size_t minPoints = 6;
	float pickRadius = 3.0f; //!< (m) terrain points around the click shown as the preview
};

//! terrain "surface" picked at `click` (requires the index ground flags)
Plane terrainPick(const Index& idx, const float click[3], const TerrainParams& tr = TerrainParams{});

//! foot of a wall on the terrain: polyline(s) in the wall plane, on the side of the terrain click
Edge terrainEdge(const Index& idx, const Plane& wall, const Plane& terrain, const EdgeParams& p, const TraceParams& trace,
                 const TerrainParams& tr = TerrainParams{});

//! closed outline standing on the terrain: like closedShape, but the bottom follows the terrain
//! along every side (corners at the terrain height). The terrain side (outside / inside of the
//! outline) is taken from the terrain click.
Shape closedShapeOnTerrain(const Index& idx, const std::vector<const Plane*>& sides, const Plane& terrain, const Plane* top, bool autoOrder,
                           const TraceParams& trace, const TerrainParams& tr = TerrainParams{}, double minAngleDeg = 10.0);

//! base of a closed outline when no floor was picked, from its sides alone. With `onTerrain` a terrain pick beside
//! one of the sides (ok = false when there is no terrain in front of any of them); otherwise a level plane where the
//! points of the sides end: the lowest height two of them agree on (a side may be hidden at the bottom, and one alone
//! may run on down a stairwell).
Plane baseFromSides(const Index& idx, const std::vector<const Plane*>& sides, bool onTerrain);

//! top of a closed outline when no ceiling was picked: every vertical corner ends where the points of the walls end
//! beside it (under a gable that is the height of the eaves, under a sloping roof every corner has its own height).
//! The outline has to come with a top already (from any level plane): its vertices only slide along their corner lines.
//! Returns false, and clears the top, when no height is found or the walls end at the bottom outline already.
bool topFromSides(const Index& idx, const std::vector<const Plane*>& sides, Shape& S);

//! joining edges at corners: neighbouring ends are extended / trimmed to the intersection of
//! their end segments, then (optionally) chained into continuous polylines
struct JoinParams
{
	double maxExtend = 0.5;    //!< (m) an end may move at most this far along its own direction
	double maxSkew = 0.05;     //!< (m) the two end lines must pass this close to each other (3D)
	double minAngleDeg = 20.0; //!< ends closer to parallel are not a corner (e.g. a wall split by a door)
	bool chain = true;
};

struct JoinResult
{
	std::vector<std::vector<Vertex>> lines;
	std::vector<bool> closed;
	size_t corners = 0;
};

JoinResult joinEdges(const std::vector<std::vector<Vertex>>& lines, const JoinParams& p);

//! room outline from one click on its floor: walls facing the click, found by casting rays in plan
struct RoomParams
{
	double minWallLength = 1.0;  //!< (m) shorter vertical faces (columns, furniture) are ignored
	double minWallHeight = 1.5;  //!< (m) a wall must reach this high above the floor
	int rays = 720;
	int minRays = 3;             //!< a wall must be hit by at least this many rays
	double mergeAngleDeg = 3.0;  //!< coplanar wall pieces (split by a passage) are merged
	double mergeOffset = 0.05;   //!< (m)
	bool ceiling = true;         //!< also look for the ceiling above the click (-> prism)
};

struct Room
{
	bool ok = false;
	std::string error;
	Plane floor, ceiling;        //!< ceiling.ok = false when not found / not wanted
	std::vector<Plane> walls;    //!< wall planes in outline order (members = their points)
	std::vector<Plane> candidates; //!< every wall candidate of the storey (for adding walls by hand)
	size_t wallsFound = 0;
	double openRays = 0;         //!< share of directions from the click that hit no wall
	Shape shape;
};

Room roomFromClick(const Index& idx, const Segmentation& rigidSeg, const float click[3], const RoomParams& p);
//! the room outline from a given set of walls (e.g. after adding / removing walls by hand)
Room roomFromWalls(const Index& idx, const Plane& floor, const Plane& ceiling, const std::vector<Plane>& walls, const float click[3], const RoomParams& p);

//! openings (doors, windows) in a wall: holes in the wall's points through which the scanner saw
//! beyond the wall (occlusion shadows of furniture in front of the wall are rejected)
struct OpeningParams
{
	double cell = 0.04;      //!< (m) occupancy grid in the wall plane
	double minWidth = 0.4;   //!< (m)
	double minHeight = 0.4;  //!< (m)
	double depth = 0.05;     //!< (m) points farther than this behind / in front of the plane count
	double minBehind = 0.5;  //!< share of "behind" among behind + in-front points for an opening
	double maxFront = 1.2;   //!< (m) things in front of the wall farther than this cannot shadow it
};

struct Opening
{
	bool door = false;
	double u0 = 0, u1 = 0, v0 = 0, v1 = 0; //!< rectangle in the wall frame (m)
	std::array<Vertex, 4> corners;        //!< 3D, counter-clockwise seen from the room
	double width = 0, height = 0, sill = 0;
	double behindShare = 0;               //!< evidence: share of points seen behind the wall in the hole
	bool uncertain = false;               //!< nothing seen in the hole at all
};

struct Openings
{
	bool ok = false;
	std::string error;
	double origin[3] = {0, 0, 0}, u[3] = {1, 0, 0}, v[3] = {0, 0, 1}; //!< wall frame
	std::vector<Opening> list;
	// diagnostics: holes in the wall big enough, and why the rejected ones were rejected
	int holes = 0, rejSmall = 0, rejBorder = 0, rejShape = 0, rejShadow = 0;
};

Openings findOpenings(const Index& idx, const Plane& wall, const OpeningParams& p);

//! floor plan of the whole storey: every wall crossing a horizontal cut above the clicked floor
//! becomes a segment (split at doors), segments are joined at corners into polylines
struct FloorPlanParams
{
	double cutAbove = 1.0;  //!< (m) height of the cut above the floor
	double band = 0.25;     //!< (m) wall points within this of the cut height are used
	double gap = 0.30;      //!< (m) a gap longer than this splits a wall (door, passage)
	double minLength = 0.20; //!< (m)
	double joinDist = 0.50; //!< (m) ends extended / trimmed to meet at corners
};
struct FloorPlan
{
	bool ok = false;
	std::string error;
	double floorZ = 0, cutZ = 0;
	std::vector<std::vector<Vertex>> lines; //!< at the cut height
	std::vector<bool> closed;
	size_t segments = 0, corners = 0;
};
FloorPlan floorPlan(const Index& idx, const Segmentation& rigidSeg, const float click[3], const FloorPlanParams& p);

//! spot heights of the terrain (index ground flags) on a grid aligned to multiples of `spacing`:
//! median height of the terrain points within `radius` of every node
std::vector<Vertex> spotGrid(const Index& idx, double spacing, double radius = 0.3, size_t minPoints = 5);

//! deviation map of a surface from a reference plane
enum class Reference
{
	BestFit,     //!< least-squares plane (flatness)
	LevelOrPlumb //!< horizontal plane for floors / ceilings, vertical (best-fit azimuth) for walls
};

struct Deviation
{
	bool ok = false;
	std::string error;
	bool horizontal = false;     //!< surface type (|n_z| > 0.7)
	double n[3] = {0, 0, 1};     //!< reference plane normal (oriented like the surface normal)
	double c[3] = {0, 0, 0};     //!< reference plane point (centroid)
	double fitN[3] = {0, 0, 1};  //!< least-squares normal (for the tilt)
	double tiltMmPerM = 0;       //!< least-squares plane: slope from level (floors) / lean from plumb (walls)
	std::vector<float> d;        //!< signed distance per member (m), + along n (toward the room / up)
	double mean = 0, rms = 0, minv = 0, maxv = 0;
	double p5 = 0, p50 = 0, p95 = 0;
	uint32_t argMin = 0, argMax = 0; //!< member positions of the extremes
	double share[5] = {0, 0, 0, 0, 0}; //!< fraction with |d| <= 2, 5, 10, 20 mm, and above 20 mm
};

Deviation deviationFromPlane(const Index& idx, const std::vector<uint32_t>& members, const double nRef[3], Reference ref);

} // namespace edgecore
