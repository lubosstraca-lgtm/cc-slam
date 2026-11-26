#pragma once
// Automatic tracing of line features (curb foot / top, wall foot, edges of steps, ditches...)
// and of pipes / cylinders, on the edge-tool working cloud.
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

#include <string>
#include <vector>

namespace edgecore
{

//! ---------------------------------------------------------------- line tracing
struct LineTraceParams
{
	float step = 0.10f;       //!< (m) distance between stations
	float halfWidth = 0.25f;  //!< (m) half size of the cross-section (template) around the line
	float cell = 0.01f;       //!< (m) cross-section raster
	float search = 0.08f;     //!< (m) max. shift of the line per station across it
	float minScore = 0.55f;   //!< confidence (match relative to the template's own match) below this = lost
	float maxGap = 0.60f;     //!< (m) lost stretches up to this are bridged straight
	float maxTurnDeg = 12.0f; //!< max. change of direction per station
	float maxLength = 500.0f; //!< (m) per direction
	float adapt = 0.05f;      //!< template update rate on confident stations (slow changes of the profile)
};

struct LineTemplate
{
	bool ok = false;
	std::string error;
	int n = 0;           //!< raster is n x n
	float cell = 0.01f;
	float half = 0.25f;
	std::vector<float> g; //!< zero-mean, unit-norm raster
	float selfScore = 1;  //!< match of the template with the cross-section at its own end (reference for confidence)
};

struct LineTraceResult
{
	std::vector<Vertex> pts;     //!< traced stations (without the start point)
	std::vector<float> score;    //!< confidence per station (0..1+)
	std::string stop;            //!< "lost", "no points", "max length", "closed", "turn"
	double length = 0;
};

//! the same template for tracing in the opposite direction (the cross-section is seen mirrored)
LineTemplate mirroredTemplate(const LineTemplate& t);

//! template from the clicked segment a -> b (both on the feature)
LineTemplate makeLineTemplate(const Index& idx, const Vertex& a, const Vertex& b, const LineTraceParams& p);

//! traces from `from` in direction `dir` (unit); `stopNear` = point where a closed loop ends (optional)
LineTraceResult traceLine(const Index& idx, LineTemplate& tpl, const Vertex& from, const Vertex& dir, const LineTraceParams& p,
                          const Vertex* stopNear = nullptr);

//! moves a clicked point onto the feature (best template match across `dir` around it); returns
//! the confidence (0 if nothing matched)
float snapToLine(const Index& idx, const LineTemplate& tpl, const Vertex& dir, const LineTraceParams& p, Vertex& point);

//! direction of the feature at `point` (on it): the template is matched one step ahead in
//! directions turned around the vertical up to +-maxTurnDeg from `approx`; returns a unit vector
//! (approx when nothing matched)
Vertex lineDirectionAt(const Index& idx, const LineTemplate& tpl, const Vertex& point, const Vertex& approx, const LineTraceParams& p,
                       double maxTurnDeg = 90.0, float* confidence = nullptr);

//! closest-point "corner" of two lines a + s*da and b + t*db; false when they are (nearly) parallel
bool lineCorner(const Vertex& a, const Vertex& da, const Vertex& b, const Vertex& db, Vertex& corner, double& s, double& t);

//! continuation of a traced line from its end E (travel direction endDir) through the user's click
//! Q beyond it: Q is moved onto the feature, the feature's direction there is found, the stretch
//! between E and Q is traced back from Q (as far as the feature is visible), a sharp change of
//! direction gets a corner (intersection of the two legs), and the line is traced on from Q.
//! `tpl` is the template for travelling away from E.
struct LineExtension
{
	bool ok = false;
	std::vector<Vertex> pts; //!< new points after E, in travel order
	float snapConfidence = 0;
	bool corner = false;
	LineTraceResult forward;
};
LineExtension extendLine(const Index& idx, LineTemplate& tpl, const Vertex& E, const Vertex& endDir, Vertex Q, const LineTraceParams& p);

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

} // namespace edgecore
