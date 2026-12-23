#pragma once
// Wireframe of a building from marked walls ("Kostra budovy").
//
// Every marked wall becomes a flat frame (s along the wall, v up, d off its plane) with ALL points of its
// surface, also of the pieces a balcony or a window separates. The edges are then read from the frames:
// a corner from two walls (also where only one of them is seen, when it ends right there), the top and the
// bottom from one wall alone (no roof needed). Every line knows which part of it is backed by points; the
// rest is an estimate and is returned as such.
//
// Pure C++17 (no CloudCompare / Qt).

#include "EdgeCore.h"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace wallframe
{
using V3 = edgecore::Vertex;

struct Params
{
	double slab = 0.03;     //!< (m) points this close to the plane belong to the wall ...
	double regionSlab = 0.10; //!< (m) ... and those of its marked surfaces up to here (long walls are never quite flat)
	double cosN = 0.88;     //!< and have a normal within ~28 deg of the wall normal
	double cell = 0.05;     //!< (m) columns for the top / bottom edges
	double reach = 0.35;    //!< (m) strip beside a corner that tells whether the wall is there
	double maxGap = 0.30;   //!< (m) a longer part of a corner without any points splits it
	double maxExtrap = 1.0; //!< (m) a wall may end this far from its corner (drain pipe, shrub)
	double mergeAngleDeg = 1.5, mergeOffset = 0.025, mergeDist = 3.0; //!< pieces of the same wall
	double tolTop = 0.025;  //!< (m) scatter of a straight top edge
	double minEdge = 0.40;  //!< (m) shorter top / bottom pieces are left out
	bool merge = true;      //!< add the other coplanar pieces of the wall
};

//! a point of the working cloud in the frame of its wall
struct WallPoint
{
	float s, v, d;
	uint32_t id;
};

struct Wall
{
	bool ok = false;
	double c[3] = {0, 0, 0}, n[3] = {1, 0, 0}, u[3] = {0, 1, 0}, w[3] = {0, 0, 1}; //!< origin, normal, along (horizontal), up
	double s0 = 0, s1 = 0, v0 = 0, v1 = 0; //!< extent
	double rms = 0, area = 0;              //!< (m), (m2)
	std::vector<WallPoint> pts;            //!< sorted by s
	std::vector<int32_t> regions;          //!< the surfaces it consists of
	V3 at(double s, double v) const { return {c[0] + s * u[0] + v * w[0], c[1] + s * u[1] + v * w[1], c[2] + s * u[2] + v * w[2]}; }
	//! as a plane of the edge tool (preview, foot on the terrain)
	edgecore::Plane plane() const;
};

enum class Kind
{
	Corner,
	Top,
	Bottom, //!< where the points of the wall end
	Foot    //!< the wall on the terrain
};

struct Line
{
	Kind kind = Kind::Corner;
	std::vector<V3> p;
	double sure = 1;                       //!< share of the length backed by points (corner: of both walls)
	std::vector<std::array<V3, 2>> seen;   //!< the backed parts (straight lines)
	int a = -1, b = -1;                    //!< its walls (index in the list given to frame())
};

//! a part of the result: measured, or only estimated
struct Piece
{
	Kind kind = Kind::Corner;
	bool estimated = false;
	std::vector<V3> p;
	int a = -1, b = -1;
};

//! the vertical surfaces of a segmentation (computed once per cloud)
struct Surface
{
	double n[3], c[3], s0, s1, z0, z1, area;
	int32_t id;
};
struct Scene
{
	const edgecore::Index* idx = nullptr;
	const edgecore::Segmentation* seg = nullptr;
	std::vector<Surface> surf;
	std::vector<int> byRegion; //!< region -> position in surf, -1 = not a wall
	bool build(const edgecore::Index& idx, const edgecore::Segmentation& seg, const std::function<bool(double)>& progress = {});
	bool isWall(int32_t region) const { return region >= 0 && size_t(region) < byRegion.size() && byRegion[size_t(region)] >= 0; }
};

//! a wall from its marked surfaces (one is enough, the other coplanar pieces are found)
Wall makeWall(const Scene& S, const std::vector<int32_t>& regions, const Params& p);
//! corner(s) of two walls, appended to `out`; false = they do not meet
bool corner(const Wall& A, const Wall& B, const Params& p, std::vector<Line>& out);
//! top or bottom edges of a wall
std::vector<Line> outline(const Wall& W, const Params& p, bool top);
//! the walls around the building from one of them: one surface per wall, in order
std::vector<int32_t> chain(const Scene& S, int32_t region, const Params& p, bool* closed = nullptr);

enum class BottomMode
{
	Terrain, //!< foot of the wall on the terrain (needs the ground flags of the index)
	Points,  //!< where the points of the wall end
	None
};
struct Frame
{
	std::vector<Line> lines;
	std::vector<Piece> pieces; //!< the same, split into measured and estimated parts
	size_t corners = 0, tops = 0, feet = 0;
	double measured = 0, estimated = 0; //!< (m)
};
Frame frame(const Scene& S, const std::vector<Wall>& walls, const Params& p, BottomMode bottom);
//! a line split into measured and estimated parts
std::vector<Piece> split(const Line& L);

} // namespace wallframe
