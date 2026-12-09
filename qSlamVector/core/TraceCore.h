#pragma once
// Pipes / cylinders on the edge-tool working cloud (line tracing: LineCore.h).
//
// Line tracing: the user clicks two points on the feature. The cross-section of the cloud
// around that segment (an occupancy image across the line, 1 cm cells) becomes the template;
// the tracer then steps along the line, cuts the cloud across it, finds the offset where the
// cross-section matches the template best (normalised cross-correlation) and moves the line
// there. When the match drops below the confidence threshold for longer than the allowed gap,
// the line stops.
//
// Pipes: a click on a pipe fits a cylinder (axis from the normals, circle fit across it) and
// follows it along the axis, re-fitting every step, so it follows bends as well.
//
// Pure C++17 (no CloudCompare / Qt).

#include "EdgeCore.h"
#include "LineCore.h"

#include <string>
#include <vector>

namespace edgecore
{

//! ---------------------------------------------------------------- pipes / cylinders
struct PipeParams
{
	float minRadius = 0.02f;   //!< (m)
	float maxRadius = 0.60f;   //!< (m)
	float tolerance = 0.0f;    //!< (m) points within this of the surface belong to it; 0 = auto (max(1 cm, 10 % R))
	float maxTurnDeg = 25.0f;  //!< per station (bends)
	float maxGap = 0.50f;      //!< (m) occluded stretches bridged
	float radiusChange = 0.20f; //!< relative change of the radius that ends the pipe (reducers, branches)
	float maxLength = 200.0f;  //!< (m) per direction
};

struct Pipe
{
	bool ok = false;
	std::string error;
	double radius = 0;          //!< median radius (m)
	double rms = 0;             //!< surface residual (m)
	std::vector<Vertex> axis;   //!< axis stations (end to end)
	std::vector<double> radii;  //!< radius per station
	std::string stopA, stopB;   //!< why each end stopped
	double length = 0;
	std::vector<uint32_t> members; //!< working points on the pipe surface (for the preview)
};

//! fits a cylinder at the clicked surface point and follows it both ways along the axis
Pipe tracePipe(const Index& idx, const float click[3], const PipeParams& p);

//! ---------------------------------------------------------------- prisms (square / rectangular columns)
struct PrismParams
{
	float maxSide = 2.0f;    //!< (m) largest side of the cross-section
	float maxHeight = 40.0f; //!< (m) up / down from the click
	float slab = 0.10f;      //!< (m) height of the measured slices
	float tolerance = 0.02f; //!< (m) points within this of the faces belong to them
	float maxGap = 0.40f;    //!< (m) occluded heights bridged
};
struct Prism
{
	bool ok = false;
	std::string error;
	double cx = 0, cy = 0;  //!< centre of the cross-section
	double angle = 0;       //!< direction of side a (rad, from +x)
	double a = 0, b = 0;    //!< sides (m)
	double z0 = 0, z1 = 0;  //!< bottom, top
	double rms = 0;         //!< distance of the face points from the rectangle (m)
	std::vector<Vertex> base; //!< 4 corners at z0 (counter-clockwise)
	std::vector<uint32_t> members;
};
//! vertical prism (square / rectangular column, pillar) at the clicked face: cross-section = the
//! minimum-area rectangle of the vertical faces around the click, followed up and down slice by slice
Prism tracePrism(const Index& idx, const float click[3], const PrismParams& p);


//! ---------------------------------------------------------------- poles: round (stepped / tapering) and lattice / square
struct PoleParams
{
	float maxWidth = 2.0f;   //!< (m) widest cross-section (a lattice mast's foot)
	float maxHeight = 40.0f; //!< (m) up / down from the click
	float slab = 0.10f;      //!< (m) height of a measured slice
	float maxGap = 0.6f;     //!< (m) heights without a good slice bridged
	float maxTiltDeg = 10.f; //!< the axis may lean up to this
	float minPiece = 0.5f;   //!< (m) shortest part of a different size (a step, a taper)
	int shape = 0;           //!< 0 automatic, 1 only round, 2 only a box (lattice / square)
};
//! a part of the pole with one shape: a cylinder / cone (round) or a prism / frustum of a pyramid (box)
struct PolePiece
{
	double z0 = 0, z1 = 0;          //!< heights of its ends
	Vertex c0{0, 0, 0}, c1{0, 0, 0}; //!< centres of its ends (on the axis)
	double r0 = 0, r1 = 0;          //!< round: radii at the ends (equal = a cylinder)
	double a0 = 0, b0 = 0, a1 = 0, b1 = 0; //!< box: sides at the ends (a along `angle`)
};
struct PoleFit
{
	bool ok = false;
	std::string error;
	bool round = true;          //!< round (circles) or a box (lattice mast, square column)
	bool lattice = false;       //!< box: open (points on its edges, inside empty)
	double angle = 0;           //!< box: direction of side a (rad, from +x)
	std::vector<PolePiece> pieces; //!< bottom to top
	Vertex base{0, 0, 0}, top{0, 0, 0}; //!< axis ends
	double tilt = 0;            //!< (m) top off the foot horizontally
	double rms = 0;             //!< of the slices to their shape (m)
	size_t slices = 0;
	std::vector<uint32_t> members; //!< working points of the pole (preview)
};
//! a standing pole at the click: slices every `slab` up and down, each fitted (circle or rectangle), the axis a
//! straight line through their centres, the size along the height split into pieces (steps, tapers)
PoleFit tracePole(const Index& idx, const float click[3], const PoleParams& p);

//! ---------------------------------------------------------------- beams: horizontal / sloping / any direction
struct BeamParams
{
	float maxWidth = 1.2f;   //!< (m) largest side of the cross-section (a lattice girder's)
	float maxLength = 40.0f; //!< (m) each way from the click
	float slab = 0.10f;      //!< (m) length of a measured slice along the axis
	float maxGap = 0.6f;     //!< (m) lengths without a good slice bridged
	float minPiece = 1.5f;   //!< (m) shortest part with a different taper
	float fixedA = 0, fixedB = 0; //!< (m) cross-section given (width, height); 0 = measured. A side seen from one face
	                              //!< only (a rafter scanned from below) keeps its visible face, the size is added away from it
};
struct BeamPiece
{
	double t0 = 0, t1 = 0;          //!< along the axis (m from the click)
	Vertex c0{0, 0, 0}, c1{0, 0, 0}; //!< centres of its ends
	double a0 = 0, b0 = 0, a1 = 0, b1 = 0; //!< sides at the ends: a along `side`, b along `up`
};
struct BeamFit
{
	bool ok = false;
	std::string error;
	bool lattice = false;              //!< open (a truss girder: points on its edges)
	Vertex axis{1, 0, 0}, side{0, 1, 0}, up{0, 0, 1}; //!< unit: along the beam; the cross-section's sides
	std::vector<BeamPiece> pieces;     //!< from one end to the other
	Vertex p0{0, 0, 0}, p1{0, 0, 0};  //!< axis ends
	double length = 0, slopeDeg = 0;   //!< slope of the axis from horizontal
	size_t slices = 0;
	std::vector<uint32_t> members;     //!< working points (preview)
};
//! a beam (timber, steel profile, truss girder) at the click: its direction from the structure around the click (or
//! click -> click2), slices across it both ways, each a rectangle; the four sides straight lines (what is fixed to it
//! or crosses it is left out), pieces only where the taper changes
BeamFit traceBeam(const Index& idx, const float click[3], const BeamParams& p, const float* click2 = nullptr);

//! ---------------------------------------------------------------- arms of poles (lamp arm, traction cantilever)
struct ArmParams
{
	double reach = 6.0;     //!< (m) farthest end of an arm from the pole axis
	double below = 3.0;     //!< (m) arms are searched from this under the pole top ...
	double above = 1.0;     //!< (m) ... up to this above it
	double minLength = 0.4; //!< (m) shorter things (brackets, signs on the pole) are not arms
	double wedgeDeg = 12.0; //!< half width of an arm's direction sector
};
struct PoleArm
{
	std::vector<Vertex> path; //!< from the pole to the tip (centre of the arm's points every 0.2 m)
	Vertex root{0, 0, 0};     //!< on the pole axis
	Vertex tip{0, 0, 0};      //!< far end
	Vertex tipLow{0, 0, 0};   //!< lowest point near the far end (registration arm / where a wire hangs)
	double length = 0;        //!< horizontal (m)
	double azimuthDeg = 0;    //!< direction in plan (deg from +x, counter-clockwise)
	size_t points = 0;
};
//! arms of a vertical pole (axis from `base` to `top`): points around the top grouped by their
//! direction in plan; an arm is a sector occupied continuously from the pole outward. Wires crossing
//! the arm far away do not stop it (they occupy all directions only briefly). Idea from rail LiDAR
//! segmentation (cantilever search from the top of a pole).
std::vector<PoleArm> poleArms(const PointSource& src, const Vertex& base, const Vertex& top, double poleRadius, const ArmParams& p = {});

} // namespace edgecore
