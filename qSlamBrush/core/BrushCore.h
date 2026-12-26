#pragma once
// The highlighter: a rough stroke over the cloud in the 3D view -> what runs under it (a kerb, an edge of
// two surfaces, a wire, a pipe, a painted line) and its exact line, measured from the points.
//
// The stroke says WHERE to look, so nothing is followed blindly: in cross-sections all along the stroke
// every candidate is measured on its own, and the candidates are then linked from one end of the stroke to
// the other (dynamic programming). What does not hold together over most of the stroke is not a line. The
// result never leaves the stroke: it is not longer than what was highlighted.
//
// Wires and pipes are recognised with the engines of the other tools (TraceV2 / WireNet, TraceCore).
//
// Pure C++17 (no CloudCompare / Qt).

// Windows headers define near / far as empty macros (members called near in ProfileCore.h)
#ifdef near
#undef near
#endif
#ifdef far
#undef far
#endif

#include "LineCore.h"

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace brush
{
using edgecore::PointSource;
using edgecore::Vertex;

enum Kind
{
	K_NONE = 0,
	K_KERB,     //!< a low step: its foot and its top edge
	K_EDGE,     //!< where two surfaces meet (wall corner, foot of a wall, ridge, step)
	K_WIRE,     //!< a conductor in the air
	K_PIPE,     //!< a cylinder: its axis and diameter
	K_MARKING,  //!< a painted line on the road: its centre
	K_BOUNDARY, //!< two surfaces of different brightness (asphalt / paving), no step between them
	K_COUNT
};
//! Slovak name for the panel
const char* kindName(int k);

//! a stroke as it was drawn on the screen
struct Stroke
{
	std::vector<std::array<double, 2>> px; //!< the path (pixels)
	double radiusPx = 12;                  //!< half of the width of the brush
	//! a visible point of the cloud under the brush (read from the depth buffer)
	struct Hit
	{
		Vertex p{0, 0, 0};
		double x = 0, y = 0; //!< its pixel
	};
	std::vector<Hit> hits;
	std::vector<Hit> thin; //!< more of them, read between the pixels of the grid where it hit nothing (for wires only)
	//! where a point is on the screen; false = behind the camera
	std::function<bool(const Vertex&, double& x, double& y)> project;
	Vertex view{0, 0, -1}; //!< direction from the eye into the scene (at the stroke)
};

struct Params
{
	unsigned kinds = ~0u;       //!< bit mask (1 << Kind) of what may be recognised
	double tolerance = 0.01;    //!< (m) the drawn line may leave the measured one by this
	double minCoverage = 0.6;   //!< share of the stroke where the line has to be really seen
	double maxGap = 3.0;        //!< (m) hidden stretch bridged (a parked car); a longer one splits the line
	double minKerb = 0.020, maxKerb = 0.40; //!< (m) height of a kerb
	bool dashes = true;         //!< the dashes of a broken painted line as separate pieces
};

enum Role
{
	R_LINE = 0,
	R_FOOT, //!< kerb: the lower edge
	R_TOP   //!< kerb: the upper edge
};
struct Line
{
	int role = R_LINE;
	std::vector<std::vector<Vertex>> pieces; //!< drawn polylines (few vertices)
	std::vector<Vertex> stations;            //!< the measured points they were made of
};
//! one reading of the stroke
struct Found
{
	int kind = K_NONE;
	std::string what;        //!< what exactly, in Slovak ("päta steny", "zvislý roh")
	double score = 0;        //!< 0..1, the options are sorted by it
	double coverage = 0;     //!< share of the stroke where it was seen
	double length = 0;       //!< (m) of the first line, without the gaps
	double noise = 0;        //!< (m) scatter of the measured points around the drawn line
	double size = 0;         //!< kerb: height, pipe: diameter, marking: width (m)
	std::vector<Line> lines;
};
struct Result
{
	std::vector<Found> options; //!< the best one first; empty = nothing recognised
	std::string error;          //!< why nothing: "short", "no points", "nothing"
	double strokeLength = 0;    //!< (m)
	int stations = 0;
};
Result recognise(const PointSource& src, const Stroke& s, const Params& p = {});

//! a line that goes on from another one (the next stroke along the same kerb): joined into one when an end
//! of `b` lies on or right behind an end of `a` and both run the same way there; also around a corner, where
//! the two ends are extended to their intersection. false = they do not belong together
bool joinPieces(const std::vector<Vertex>& a, const std::vector<Vertex>& b, std::vector<Vertex>& out, double maxGap = 0.5, double side = 0.05);

//! few vertices for a row of measured points: straight stretches fitted through all their points and
//! intersected at the bends; no point farther than ~tol + noise from it. `noise` = scatter around the result
std::vector<Vertex> fitPolyline(const std::vector<Vertex>& pts, double tol, double* noise = nullptr);

} // namespace brush
