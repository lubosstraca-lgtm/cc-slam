#pragma once
// Line tracing V2 - every property of the cloud at every station.
//
// A station is a cross-section of the cloud across the line. Four cues are measured in it:
//   shape      2D occupancy of the section (kerb, wall foot, step, rail)
//   slope      inclination of the surface across the line (what the normals say, measured in the section)
//   intensity  intensity of the surface across the line (road marking, asphalt / paving)
//   colour     lightness and colour of the surface across the line
// Each cue is matched against the line's template (learnt between the two clicks) and gives a score
// curve over the shift across the line. The curves are combined with weights from how sharp the cue's
// peak is and how often the cue has agreed with the result so far: a cue that stops working (an
// intensity seam between two passes, a shadow in the colours) loses its weight instead of stopping or
// derailing the line.
//
// The step adapts: the given step is the longest one; the step is halved where the match gets worse
// or fails, so the end of a line (of a painted dash) is found within the shortest step even with a
// 1 m step. Over an obstacle the line is not drawn blindly: the template is searched ahead and the
// start of the next good stretch is refined the same way.
//
// The prediction carries position, heading and curvature; the search window follows its uncertainty.

// Windows headers (pulled in by Qt / CloudCompare before this file) define near / far as empty
// macros; ProfileCore.h has a member called near
#ifdef near
#undef near
#endif
#ifdef far
#undef far
#endif

#include "LineCore.h"
#include "ProfileCore.h"

#include <array>
#include <string>
#include <vector>

namespace v2
{
using edgecore::PointSource;
using edgecore::Vertex;

enum Cue
{
	CUE_SHAPE = 0,
	CUE_SLOPE,
	CUE_INTENSITY,
	CUE_COLOR,
	CUE_COUNT
};
const char* cueName(int c); //!< Slovak name for the panel

enum Mode
{
	MODE_AUTO = 0, //!< all cues, weighted by the cloud
	MODE_EDGE,     //!< surface edge: shape + slope (kerb, wall foot, step)
	MODE_MARKING,  //!< painted stripe: intensity + colour, the centre of the stripe
	MODE_BOUNDARY  //!< intensity / colour step on a flat surface
};

struct Params
{
	Mode mode = MODE_AUTO;
	double stepMax = 0.5;    //!< (m) longest step
	double stepMin = 0.02;   //!< (m) ends are found within this
	double halfWidth = 0.30; //!< (m) section across the line
	double up = 0.0;         //!< (m) section above the line, 0 = halfWidth
	double down = 0.0;       //!< (m) section below the line, 0 = halfWidth
	double slab = 0.0;       //!< (m) half thickness along the line, 0 = automatic (2.5 cm; profile 3 cm)
	double cell = 0.01;      //!< (m) bins across the line
	double search = 0.06;    //!< (m) shift searched at a station (more after a long step or a gap)
	double maxGap = 3.0;     //!< (m) obstacles / gaps bridged (the template is searched ahead)
	double maxLength = 3000; //!< (m) per direction
	double minConf = 0.55;   //!< combined match needed for a station
	double maxTurnDeg = 30;  //!< sharper turn between stations = corner / another feature: the line ends
	bool both = true;        //!< both ways from the clicks (else only beyond the second click)
	bool keepGaps = false;   //!< gaps split the line into pieces (dashed marking)
	bool smooth = true;       //!< stations smoothed across the line by their neighbours (noise of sparse clouds)
	int useCues = 0xF;       //!< bit mask of the cues that may be used (with the mode)
	double minSupport = 0.3; //!< share of what defined the line (cue weights at the clicks) that must agree at a station
	int maxStations = -1;    //!< stations added by one following (-1 = no limit, 0 = only the clicked stretch): stepping
	bool fixedAnchor = false; //!< the clicks are exactly on the line (picked in the cross-sections): no anchor search
	double vSlack = 0;        //!< (m) wires: the height may change this much more than the side shift (a support's
	                          //!< kink in height), not limited by the turn; 0 = lines
};

//! channels behind the cues: shape (2D), slope, intensity, lightness + 2 colour opponents
enum Channel
{
	CH_SHAPE = 0,
	CH_SLOPE,
	CH_INT,
	CH_L,
	CH_RG,
	CH_YB,
	CH_COUNT
};

struct Template
{
	bool ok = false;
	std::string error;
	int na = 0, nb = 0;  //!< bins across, bins up/down (shape)
	double cell = 0.01;  //!< across
	double cellB = 0.01; //!< up / down
	double half = 0.3, up = 0.3, down = 0.3, slab = 0.05;
	double slabMax = 0.05;   //!< sparse sections grow up to this half thickness
	double spacing = 0;      //!< point spacing measured at the clicks (m)
	double anchorA = 0, anchorB = 0; //!< where the line is relative to the clicks (across, up) in the learn frame
	std::array<float, CUE_COUNT> wref{}; //!< weights of the cues on the clicked stretch (what defines this line)
	Vertex dir0{1, 0, 0};                         //!< travel direction of the template (first -> second click)
	std::array<std::vector<float>, CH_COUNT> ch;   //!< across (shape: na x nb, row = across bin)
	std::array<std::vector<float>, CH_COUNT> mask; //!< 1 = measured
	std::vector<float> surf;                       //!< surface height across (for the vertical position)
	std::array<float, CUE_COUNT> snr{};            //!< structure against the noise between the learn stations
	std::array<bool, CUE_COUNT> usable{};
	Mode mode = MODE_AUTO;                          //!< the mode the learning settled on
	std::array<float, CUE_COUNT> distinct{};       //!< 1 - self-similarity when shifted across (0 = no lateral information)
	std::array<float, CUE_COUNT> rel{};            //!< running agreement with the result
	double width = 0;                              //!< stripe width (marking)
	Template mirrored() const;                     //!< seen from the other side (tracing back)
};

struct Station
{
	Vertex pos{0, 0, 0};
	Vertex dir{1, 0, 0};
	float conf = 0;
	std::array<float, CUE_COUNT> w{}; //!< weights used (sum 1)
	bool bridged = false;             //!< reached over a gap (not measured)
	int piece = 0;                    //!< pieces of a dashed line
	std::vector<double> extra;        //!< profile: offsets of the vertex groups (dx..., dy...)
	bool manual = false;              //!< placed by hand (not measured, never moved by smoothing)
	float sharp = 1;                  //!< how clearly the match stood out against other shifts (0..1)
	bool doubt = false;               //!< weak / ambiguous / clipped match or a jump the smoothing could not follow
	bool reviewed = false;            //!< an uncertain stretch the user has looked at and kept
	bool hand = false;                //!< a profile: put onto the points by hand in a section, what is followed was learnt there
	bool kink = false;                //!< a wire: its direction breaks here (a support), nothing is smoothed over it
};

struct Result
{
	bool ok = false;
	std::string error;
	std::vector<Station> st; //!< in travel order (from the back end to the front end)
	std::string stopBack, stopFront;
	double length = 0;
	int pieces = 1;
	std::array<float, CUE_COUNT> meanW{}; //!< share of every cue over the line
	size_t measured = 0, probes = 0;      //!< stations accepted, sections measured
};

//! learns the line between two clicks (both on the line)
//! smooths the stations across the line: a local parabola (by match quality) through the neighbours of
//! the same piece within about +-1 m; the position along the line, gaps and pieces stay
void smoothStations(std::vector<Station>& st);

Template learn(const PointSource& src, const Vertex& a, const Vertex& b, const Params& p);
//! traces the learnt line: the stretch a -> b, then on beyond b (and back beyond a when p.both)
Result trace(const PointSource& src, Template& tpl, const Vertex& a, const Vertex& b, const Params& p);

//! continuation: does a click beyond an end belong to the line? (the click is checked against the
//! template; the line is never continued from a click that does not match it)
struct ClickCheck
{
	bool ok = false;
	float conf = 0;
	Vertex snapped{0, 0, 0};
	std::string why;
};
//! `atFront`: the click is beyond the front end (travel direction of the template), else beyond the back one
ClickCheck checkClick(const PointSource& src, const Template& tpl, const Vertex& end, const Vertex& endDir, const Vertex& click, bool atFront, const Params& p);
//! traces on from a matching click (the stretch end -> click is bridged straight); stations in travel
//! order away from the end
Result extend(const PointSource& src, Template& tpl, const Vertex& end, const Vertex& snapped, bool atFront, const Params& p,
              const std::vector<Vertex>& history = {});

// ------------------------------------------------------------------------------------------------
// Editing a traced line (stations end to end, travel order = from the back end to the front end)

//! follows on from one end of the line (by p.maxStations at most: stepping); the new stations are
//! appended at that end. A line without a template (drawn by hand) learns one from its last two vertices.
//! false + why when nothing could be added.
bool advance(const PointSource& src, Template& tpl, std::vector<Station>& st, bool atFront, const Params& p, std::string& why);

//! correction by a click near a wrong part of the line: the line is found at the click and followed
//! again from there towards one end, replacing the old stations until the new ones meet the old line
//! again (the rest is kept). towardFront: which end the wrong part runs to.
bool correctAt(const PointSource& src, Template& tpl, std::vector<Station>& st, const Vertex& click, bool towardFront, const Params& p, std::string& why);

//! pieces numbered 0, 1, 2... in travel order (after edits)
void renumberPieces(std::vector<Station>& st);

//! uncertain stretches [first, last] (stations): doubtful matches and bridged gaps of a line (not hand-placed
//! vertices); doubtful stations closer than `join` (m) form one stretch
//! (one doubtful station alone counts only when it is really weak; the very first / last station never)
std::vector<std::pair<size_t, size_t>> doubtStretches(const std::vector<Station>& st, double minConf = 0.55, double join = 0.3);

//! a vertex moved by hand to P: the neighbours of the same piece within `radius` (m) follow with a linear
//! fall-off (dense stations stay a smooth line); a hand-placed neighbour is never moved and stops the fall-off.
//! The moved stations become hand-placed.
void moveVertex(std::vector<Station>& st, size_t k, const Vertex& P, double radius = 0.3);
//! removes a vertex (a piece that becomes one vertex keeps it)
void deleteVertex(std::vector<Station>& st, size_t k);
//! splits the line at vertex k: the piece ends there and the next one starts there (the vertex is doubled)
bool splitAt(std::vector<Station>& st, size_t k);
//! removes the whole piece containing vertex k
void deletePiece(std::vector<Station>& st, size_t k);

//! "around the corner": where the line stopped, the template is searched in other directions (a kerb
//! turning into a driveway, a wall corner). Options sorted by the match, at most 3.
struct CornerOption
{
	Vertex corner{0, 0, 0}; //!< the corner point (the old and the new direction intersected)
	Vertex start{0, 0, 0};  //!< the first measured point of the new direction
	Vertex ahead{0, 0, 0};  //!< a second measured point (the arrow of the preview)
	Vertex dir{1, 0, 0};    //!< the new direction (away from the end)
	double turnDeg = 0;     //!< + = left (counterclockwise in plan, seen in the direction away from the end)
	float conf = 0;
	std::vector<double> extra; //!< profile: the group offsets measured at `start`
};
std::vector<CornerOption> cornerOptions(const PointSource& src, const Template& tpl, const std::vector<Station>& st, bool atFront, const Params& p);
//! takes an option: the corner and the new start become stations at that end and the line follows on
//! (by p.maxStations at most)
bool takeCorner(const PointSource& src, Template& tpl, std::vector<Station>& st, bool atFront, const CornerOption& o, const Params& p, std::string& why);

// ------------------------------------------------------------------------------------------------
// A drawn profile (kerb, jersey barrier, guardrail...) followed as one object: the whole polyline is
// fitted at every station, with the same adaptive step, exact ends, gaps and history as a line.

struct ProfileResult
{
	bool ok = false;
	std::string error;
	bool mirrored = false;                     //!< the profile was found the other way round
	std::vector<Station> st;                   //!< the profile origin per station (travel order)
	std::vector<std::vector<Vertex>> section;  //!< per station: every profile vertex in 3D
	std::vector<size_t> followed;              //!< vertices marked to be followed
	std::string stopBack, stopFront;
	double length = 0;
	int pieces = 1;
	size_t probes = 0;
	double placeCoverage = 0;
	edgecore::VecProfile used;                 //!< the profile as followed (mirrored when found so)
};
//! the profile placed at the clicks a, b (section across a -> b) and followed; p.minConf is the
//! share of the profile that must be seen (coverage), tol how near the points must be to it
//! placeSearch: how far from b the profile is searched (0.03 = a and b are the profile origins already);
//! allowMirror: also the profile turned round
ProfileResult traceProfile(const PointSource& src, const edgecore::VecProfile& P, const Vertex& a, const Vertex& b, const Params& p, double tol = 0.015,
                           double placeSearch = 0.3, bool allowMirror = true);
//! a profile put onto the points of a section by hand: its origin, the direction of travel, its shape there
struct HandPlace
{
	Vertex pos{0, 0, 0};
	Vertex dir{1, 0, 0};
	edgecore::VecFit shape; //!< group offsets and rotation
};
//! the profile followed from where it was put by hand (one place or more, in travel order): those places stay as they
//! are, between and beyond them the object is found by what it looks like there. `lenBack` / `lenFront`: how far to go
//! beyond the first / last place at most (< 0: as p says)
ProfileResult traceProfileByHand(const PointSource& src, const edgecore::VecProfile& P, const std::vector<HandPlace>& places, const Params& p, double tol = 0.015,
                                 double lenBack = -1, double lenFront = -1);
//! a followed profile corrected by more places set by hand: followed again from all such places, as far as it was
bool refitProfileByHand(const PointSource& src, ProfileResult& R, const std::vector<HandPlace>& at, const Params& p, double tol, std::string& why);
//! continues a traced profile from one of its ends through a click beyond it: the click must lie
//! ahead of the end and the profile must fit there (otherwise `why` says what is wrong and `cur`
//! is returned unchanged with ok = false)
ProfileResult extendProfile(const PointSource& src, const ProfileResult& cur, const Vertex& click, bool atFront, const Params& p, double tol, std::string& why);

// the same editing as for a line (stations of R.st; every vertex rebuilt after it)
//! sections, length and pieces again after R.st was edited (moveVertex, deleteVertex, splitAt...)
void rebuildProfile(ProfileResult& R);
bool advanceProfile(const PointSource& src, ProfileResult& R, bool atFront, const Params& p, double tol, std::string& why);
bool correctProfileAt(const PointSource& src, ProfileResult& R, const Vertex& click, bool towardFront, const Params& p, double tol, std::string& why);
std::vector<CornerOption> profileCornerOptions(const PointSource& src, const ProfileResult& R, bool atFront, const Params& p, double tol);
bool takeProfileCorner(const PointSource& src, ProfileResult& R, bool atFront, const CornerOption& o, const Params& p, double tol, std::string& why);
//! manual mode: one station of the profile at the click (fitted there, nothing followed)
bool addProfileStation(const PointSource& src, ProfileResult& R, const Vertex& click, bool atFront, const Params& p, double tol, std::string& why);

//! a profile from points picked in a cross-section (a = across, b = up): the outline of the section
//! through the picks (in their order along it) and `margin` beyond the outer ones, simplified to `tol`;
//! the picks are the followed vertices, the origin is the first pick along the outline (returned in
//! section coordinates). false + why: "flat" (no shape to follow), a point off the section, not connected
bool profileFromSection(const std::vector<edgecore::SectionPt>& pts, const std::vector<std::array<double, 2>>& picks, edgecore::VecProfile& out,
                        std::array<double, 2>& origin, std::string& why, double margin = 0.15, double tol = 0.01);


// ======================================================================================= overhead wires
// A conductor (contact wire, messenger, power line, cross-span wire) followed station by station: in a
// cross-section perpendicular to it the conductor is a small compact cluster of points; the cluster
// nearest the prediction is taken (mean shift), the stepping, gaps, editing are those of a line.

struct WireParams
{
	double stepMax = 1.0;    //!< (m)
	double maxGap = 20.0;    //!< (m) unseen stretch crossed (trees, a support's clutter)
	double maxLength = 3000; //!< (m) per direction
	double minConf = 0.5;
	double maxTurnDeg = 25;  //!< sharper = an angle support: the wire ends there (R = around the corner)
	double radius = 0;       //!< (m) the conductor's points within this of its centre, 0 = from the click
	int maxStations = -1;
	bool both = true;
	bool smooth = true;
};

struct WireTpl
{
	bool ok = false;
	std::string error;
	Vertex at{0, 0, 0};   //!< the conductor at the click
	Vertex dir{1, 0, 0};  //!< its direction there
	double radius = 0.04; //!< (m)
	double slab = 0.15;   //!< (m) half thickness of the sections along the wire
	double expect = 12;   //!< points of the conductor expected in a section (running)
	double perMetre = 0;  //!< points of the conductor per metre at the click
	// another conductor joining / crossing (stop "fork"): stations in a row with it within 45 cm; muted
	// (after the click inside such a place, after a choice) until the wire is alone again for a while
	bool forkMuted = true;
	int otherRun = 0, aloneRun = 0;
	bool mid = false;     //!< "through the middle": the station between the two conductors while both are there
	bool forks = true;    //!< stop at forks at all
	//! followed with a longer memory (WireNet.h, followWire): passes crossings by itself, stops only where two
	//! ways on are about as good. The three fields above are then not used
	bool memory = false;
};

//! the conductor at a click: its centre and direction (error "not a wire" for a pole, an arm, a tree)
WireTpl learnWire(const PointSource& src, const Vertex& click, const WireParams& wp = {});
//! the line parameters the wire uses for following / editing
Params wireLineParams(const WireParams& wp);
//! followed both ways from the click (st in travel order)
Result traceWire(const PointSource& src, WireTpl& T, const WireParams& wp = {});
//! the same editing as for a line
bool advanceWire(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const WireParams& wp, std::string& why);
bool correctWireAt(const PointSource& src, WireTpl& T, std::vector<Station>& st, const Vertex& click, bool towardFront, const WireParams& wp, std::string& why);
std::vector<CornerOption> wireCornerOptions(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, bool atFront, const WireParams& wp);
bool takeWireCorner(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const CornerOption& o, const WireParams& wp, std::string& why);

//! supports and spans of a followed wire: a support where the wire's direction in plan breaks (contact
//! wire zigzag, an angle) or its height has a local maximum between two sags; per span a parabola z(s)
struct WireSpan
{
	size_t a = 0, b = 0;  //!< stations of its supports
	double length = 0;    //!< (m) in plan
	double sag = 0;       //!< (m) below the chord of the supports, the largest
	Vertex lowest{0, 0, 0};
	bool fitted = false;  //!< enough measured stations for the parabola
};
struct WireShape
{
	std::vector<size_t> supports;  //!< station indices (the ends included)
	std::vector<WireSpan> spans;
};
WireShape wireShape(const std::vector<Station>& st, double minSpan = 15.0);
//! spans for given supports (station indices, sorted, the ends included)
WireShape wireShapeWith(const std::vector<Station>& st, std::vector<size_t> supports);

//! the drawn line of a wire (one piece): per span its real shape without the noise of the stations - a straight
//! line in plan and a parabola in height where they explain the stations, else a curve bent only as much as they
//! ask for (half of `tol` over 3 m) - then simplified (mode 0: a vertex only where the line would leave it by
//! more than `tol`; mode 1: about every `spacing` metres). Supports, vertices placed by hand and the lowest
//! point of a hanging span always stay
std::vector<Vertex> wireDrawn(const std::vector<Station>& st, const WireShape& W, int mode, double tol, double spacing);

//! 3D simplification: a vertex stays where the line leaves the chord by more than tolH in plan or tolV in
//! height; `fixed` vertices always stay. Returns the indices kept.
std::vector<size_t> simplify3(const std::vector<Vertex>& L, double tolH, double tolV, const std::vector<char>& fixed = {});

//! the height above the ground under a point: the lowest point in a vertical column (radius r) below it
//! (up to maxDrop); false when there is nothing below
bool heightAboveGround(const PointSource& src, const Vertex& at, double& h, Vertex& ground, double r = 0.25, double maxDrop = 40.0);

//! another conductor above the wire (a messenger above a contact wire): searched 0.3..maxUp above it
//! at several stations; its point under / above the station `k` most consistently found
bool findWireAbove(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, Vertex& seed, double maxUp = 2.5);
//! all conductors running along above the wire (0.3..maxUp up, up to `side` beside it), the most
//! consistently found first: seeds to follow (the messenger is the one with droppers to the wire)
//! the part of `wire` alongside `ref` (in plan: within `side` of it, from `margin` before its start to `margin`
//! past its end) - a messenger cut to the stretch of its contact wire
std::vector<Station> clipAlong(const std::vector<Station>& wire, const std::vector<Station>& ref, double margin = 1.0, double side = 2.0);
std::vector<Vertex> wiresAbove(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, double maxUp = 2.5, double side = 1.5);
//! droppers between a contact wire and its messenger: streaks of points between the two (vertical or
//! slanted when the messenger is beside), each fitted by a line through its points
struct Dropper
{
	Vertex bottom{0, 0, 0}, top{0, 0, 0};
	double length = 0;
	double tiltDeg = 0; //!< from the vertical
};
std::vector<Dropper> findDroppers(const PointSource& src, const std::vector<Station>& low, const std::vector<Station>& high, double minGap = 2.0);

//! where the wire stopped at a fork (stop "fork": another conductor joins, crosses or splits off):
//! the conductors ahead, followed over ~12 m
struct WireBranch
{
	std::vector<Vertex> pts; //!< ahead of the end, ~every metre
	std::vector<double> along; //!< (m) of each point ahead of the end
	double turnDeg = 0;      //!< in plan against the wire, + = left
	double rise = 0;         //!< (m) height change over the branch
	double gradeDeg = 0;     //!< its slope
};
struct WireFork
{
	std::vector<WireBranch> branches; //!< nearest the wire's own direction first
	bool crossing = false;            //!< the other conductor was there behind the end too (it crosses)
	Vertex at{0, 0, 0};
	double angleDeg = 0;              //!< between the first two branches (in space)
};
WireFork wireFork(const PointSource& src, const WireTpl& T, const std::vector<Station>& st, bool atFront);
//! goes on along a branch (its points become stations; forks muted until the wire is alone again);
//! mid = between the two first branches while both are there
bool takeWireBranch(const PointSource& src, WireTpl& T, std::vector<Station>& st, bool atFront, const WireFork& F, int branch, bool mid,
                    const WireParams& wp, std::string& why);

//! a support structure (pole, mast, portal leg) near a point of a wire: vertical structures within
//! `reach` in plan rising from the ground to near the wire
struct Pole
{
	Vertex foot{0, 0, 0}, top{0, 0, 0};
	double height = 0;  //!< (m) foot to top
	double width = 0;   //!< (m) of its cross-section (median over the height)
	bool lattice = false; //!< a wide, open cross-section
	double fill = 0;    //!< share of the height with points
	double tilt = 0;    //!< (m) the axis at the top off the foot, horizontally (centres of the cross-sections)
	double tiltDir = 0; //!< (rad) its direction in plan
	//! what it is, from its cross-section: a round (concrete) pole - a circle; a lattice mast - a hollow square /
	//! rectangle; a double round pole - two circles side by side; other - something solid (a steel profile...)
	enum Kind
	{
		OTHER = 0,
		ROUND = 1,
		LATTICE = 2,
		DOUBLE_ROUND = 3
	};
	int kind = OTHER;
	double diameter = 0;          //!< round: of the circle at the slice (each of the two when double)
	Vertex foot2{0, 0, 0};        //!< double: the second pole's foot (foot = the first)
	double sizeA = 0, sizeB = 0;  //!< lattice: the sides of its rectangle
};
std::vector<Pole> polesNear(const PointSource& src, const Vertex& at, double reach = 8.0);
//! the same, skipping structures already known (their positions)
std::vector<Pole> polesNearSkip(const PointSource& src, const Vertex& at, double reach, const std::vector<Vertex>& skip);
//! Pole::Kind in words (Slovak)
const char* poleKindName(int kind);

//! the structures carrying a wire: poles and masts along it that hold it (a cantilever / bracket from the mast
//! to the wire, or a portal beam over it), each with the station where it holds it
struct WireMast
{
	Pole pole;
	size_t station = 0;  //!< nearest station of the wire
	double lateral = 0;  //!< (m) mast to wire in plan
	bool portal = false; //!< a leg of a portal over the wire
};
std::vector<WireMast> mastsAlong(const PointSource& src, const std::vector<Station>& st, double reach = 12.0);
//! supports of a wire from its masts: each mast's station, plus the kinks of wireShape farther than 4 m from any
WireShape wireShapeMasts(const std::vector<Station>& st, const std::vector<WireMast>& masts);

//! a portal over the wire at a support: a beam across above it (up to 6 m) carried by two legs
struct Portal
{
	Vertex footA{0, 0, 0}, topA{0, 0, 0}, footB{0, 0, 0}, topB{0, 0, 0};
	double span = 0;   //!< (m) between the legs
	double height = 0; //!< (m) the beam above the lower foot
	int kindA = 0, kindB = 0; //!< Pole::Kind of each leg
};
bool portalAt(const PointSource& src, const Vertex& support, const Vertex& wireDir, Portal& out);

} // namespace v2

