#pragma once
// Automatic tracing of line features (curb foot / top, wall foot, edges of steps, road markings,
// the edge of asphalt / paving / lawn...).
//
// The cross-section of the cloud across the line (a small image, 1 cm cells) is learned at the
// start (from two clicks in the cloud, or from points the user picked in a cross-section view).
// The tracer then steps along the line, cuts the cloud across it, finds the shift where the cut
// matches the learned one best (normalised cross-correlation, sub-cell) and moves the line there.
// The cut can be compared by its geometry (occupancy), by intensity and / or by colour, so flat
// features (markings, edges of paving) can be followed too. Several lines can be followed together
// (e.g. the foot and the top of a curb): they move with the common cross-section and each is
// refined locally.
//
// Points come from a PointSource: the edge-tool working cloud, or the full-resolution cloud
// through tiles built on demand (1 cm).
//
// Pure C++17 (no CloudCompare / Qt).

#include "EdgeCore.h"
#include "RunIndex.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <cmath>
#include <vector>

namespace edgecore
{

struct TracePt
{
	float x, y, z;
	float i = 0;                 //!< intensity (any scale)
	uint8_t r = 0, g = 0, b = 0; //!< colour
};

class PointSource
{
public:
	virtual ~PointSource() = default;
	//! points within r of c (unsorted)
	virtual void query(const Vertex& c, double r, std::vector<TracePt>& out) const = 0;
	//! points within r of (cx, cy) in plan with z0 <= z <= z1 (a vertical column; unsorted)
	virtual void queryColumn(double cx, double cy, double r, double z0, double z1, std::vector<TracePt>& out) const
	{
		std::vector<TracePt> q;
		out.clear();
		const double h = 0.5 * (z1 - z0);
		query({cx, cy, z0 + h}, std::hypot(r, h), q);
		for (const TracePt& p : q)
			if (p.z >= z0 && p.z <= z1 && (p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy) <= r * r)
				out.push_back(p);
	}
	virtual bool hasIntensity() const { return false; }
	virtual bool hasColor() const { return false; }
};

//! the edge-tool working cloud (geometry only)
class IndexSource : public PointSource
{
public:
	explicit IndexSource(const Index& idx)
	    : m_idx(idx)
	{
	}
	void query(const Vertex& c, double r, std::vector<TracePt>& out) const override;

private:
	const Index& m_idx;
};

//! the full-resolution cloud through square tiles built on demand (one point per `voxel`)
class TileSource : public PointSource
{
public:
	struct Access
	{
		const float* xyz = nullptr; //!< n x 3
		size_t n = 0;
		std::function<float(size_t)> intensity;          //!< empty = none
		std::function<void(size_t, uint8_t[3])> color;   //!< empty = none
		std::function<bool(size_t)> skip;                //!< points left out (hidden by a clip); empty = none
	};
	explicit TileSource(Access a, double voxel = 0.01, double tile = 6.0, size_t maxTiles = 40);
	void query(const Vertex& c, double r, std::vector<TracePt>& out) const override;
	void queryColumn(double cx, double cy, double r, double z0, double z1, std::vector<TracePt>& out) const override;
	bool hasIntensity() const override { return bool(m_a.intensity); }
	bool hasColor() const override { return bool(m_a.color); }
	size_t tilesBuilt() const { return m_built; }
	//! every point (index into the cloud) with x, y inside the box - through the run index, without
	//! reading the whole cloud when it is ordered in time (SLAM) or space
	void forEachIn(double x0, double y0, double x1, double y1, const std::function<void(size_t)>& f) const;
	//! the run index is usable (false: the cloud is scanned for every tile)
	bool runsUsable() const;

private:
	struct Tile
	{
		std::vector<TracePt> pts;      //!< sorted by grid cell
		std::vector<uint32_t> start;   //!< cell -> first point (gn*gn + 1)
		uint64_t lastUse = 0;
	};
	void build(int tx, int ty) const; //!< builds the tile and its missing neighbours in one pass
	static int64_t key(int tx, int ty) { return (int64_t(tx) << 32) ^ int64_t(uint32_t(ty)); }
	Access m_a;
	double m_voxel, m_tile;
	//! runs of consecutive points per tile (slamkit/core/RunIndex.h, built at the first use)
	slamkit::RunIndex m_runs;
	int m_gn;            //!< grid cells per tile side
	size_t m_maxTiles;
	mutable std::unordered_map<int64_t, Tile> m_tiles;
	mutable uint64_t m_clock = 0;
	mutable size_t m_built = 0;
};

enum LineChannel
{
	CH_GEOMETRY = 1,
	CH_INTENSITY = 2,
	CH_COLOR = 4
};

struct LineTraceParams
{
	float step = 0.10f;         //!< (m) distance between stations
	float halfWidth = 0.25f;    //!< (m) half size of the cross-section around the line (across)
	float up = 0.0f;            //!< (m) section height above the line; 0 = same as halfWidth
	float down = 0.0f;          //!< (m) section depth below the line; 0 = same as halfWidth
	float cell = 0.01f;         //!< (m) cross-section raster
	float search = 0.08f;       //!< (m) max. shift of the line per station across it
	float minScore = 0.55f;     //!< confidence (match relative to the template's own match) below this = lost
	float maxGap = 0.60f;       //!< (m) lost stretches up to this are bridged straight
	float maxTurnDeg = 30.0f;   //!< max. change of direction per station (curves down to ~0.2 m radius at 10 cm)
	float cornerTurnDeg = 12.0f; //!< a turn above this with a weakening match is a corner (not rounded off)
	float maxLength = 500.0f;   //!< (m) per direction
	float adapt = 0.05f;        //!< template update rate on confident stations
	int channels = CH_GEOMETRY; //!< what the cross-sections are compared by (LineChannel flags)
	float anchorSigma = 0.10f;  //!< (m) the cross-section counts most near the picked points; 0 = uniform
	int forceFeature = -1;      //!< what the clicks snap to: -1 any feature found, FEAT_NONE = none (the
	                            //!< section's shape as a whole), FEAT_CORNER / FEAT_EDGE / FEAT_STRIPE only that
	float dashGap = 0.0f;       //!< (m) a painted stripe (FEAT_STRIPE) may be interrupted for up to this:
	                            //!< dashed lines go on to the next dash (0 = stop at the end of the paint)
};

//! what exactly is followed at an anchor: the corner of two surfaces (foot / top of a wall, curb),
//! or a step of intensity / colour on a surface (paint, asphalt / lawn); found at the clicks and
//! re-measured at every station, so the line sits on the feature (not on the clicked point)
enum FeatureKind
{
	FEAT_NONE = 0,
	FEAT_CORNER = 1,
	FEAT_EDGE = 2,
	FEAT_STRIPE = 3 //!< a painted line / joint: a band of other intensity (colour); its centre is followed
};
struct FeatureModel
{
	int kind = FEAT_NONE;
	double arm1[2] = {0, 0}, arm2[2] = {0, 0}; //!< corner: directions of the two surfaces (across, up)
	int channel = 0;                           //!< edge: CH_INTENSITY or CH_COLOR
	double axis[3] = {0, 0, 0};                //!< edge in colour: RGB direction of the change
	double sign = 0;                           //!< edge: + = higher values toward +across
	double strength = 0;                       //!< corner: angle (deg); edge / stripe: contrast / noise
	double width = 0;                          //!< stripe: width (m)
	double polarity = 0;                       //!< stripe: +1 brighter than its surroundings, -1 darker
};

struct LineTemplate
{
	bool ok = false;
	std::string error;
	int n = 0;           //!< raster is n x n
	float cell = 0.01f;
	float half = 0.25f;
	float up = 0.0f, down = 0.0f; //!< vertical window of the section (0 = +-half)
	int channels = CH_GEOMETRY;
	std::vector<std::vector<float>> ch;     //!< per used channel, zero-mean unit-norm (weighted)
	std::vector<std::vector<float>> raw;    //!< per used channel, as measured (for the local refinement of anchors)
	std::vector<float> mask;                //!< weights of the cells (most near the anchors)
	std::vector<std::vector<std::vector<float>>> patches; //!< per anchor, per channel: +-4 cm patch around it (never adapted)
	std::vector<std::array<double, 2>> anchors; //!< followed points in the section (across, up), m; [0] usually (0,0)
	float selfScore = 1;
	std::vector<FeatureModel> features;         //!< per anchor
	Vertex seedA{{0, 0, 0}}, seedB{{0, 0, 0}};  //!< the two clicks moved onto the feature (template origin)
};

struct LineTraceResult
{
	std::vector<Vertex> pts;                  //!< traced stations of the template origin (without the start)
	std::vector<std::vector<Vertex>> lines;   //!< per anchor, same stations
	std::vector<float> score;                 //!< confidence per station (0..1+)
	std::string stop;                         //!< "lost", "no points", "max length", "closed", "turn"
	float stopScore = 0;                      //!< confidence at the station that stopped it
	float stopTurnDeg = 0;                    //!< turn there
	double length = 0;
	std::vector<float> width;                 //!< per station: width of a followed stripe (0 = not a stripe)
	std::vector<size_t> breaks;               //!< station indices where a new piece starts (after a dash gap)
};

//! the exact end of a painted stripe: from `last` (a station on it) along `dir`, up to `maxLook` m;
//! returns the point on the stripe's axis where the paint ends (or `last` if it is not found)
Vertex stripeEnd(const PointSource& src, const LineTemplate& tpl, const Vertex& last, const Vertex& dir, double maxLook = 0.3, bool* found = nullptr);
//! the stripe followed by anchor `an` of the template, measured at `pos` (section across `dir`):
//! its middle and width; false when the paint is not there
bool stripeAt(const PointSource& src, const LineTemplate& tpl, size_t an, const Vertex& pos, const Vertex& dir, Vertex& centre, double& width);
//! a saved profile (template of a guardrail, rail, kerb... from an earlier line) put onto the object
//! clicked now: best match in the section at `b` (across a -> b) within +-search in both axes; the
//! mirrored profile is tried too (the object clicked the other way round)
struct ProfilePlacement
{
	bool ok = false;
	LineTemplate tpl; //!< ready for traceLine (mirrored if needed, seeds on the object)
	Vertex origin{0, 0, 0};
	float confidence = 0; //!< match relative to the profile's own match
	bool mirrored = false;
};
ProfilePlacement placeProfile(const PointSource& src, const LineTemplate& preset, const Vertex& a, const Vertex& b, double search = 0.3);
//! a template as text (saved profiles) and back
std::string templateToText(const LineTemplate& t);
bool templateFromText(const std::string& s, LineTemplate& t);
//! the feature followed by the template's first anchor (for the UI): FEAT_NONE / CORNER / EDGE / STRIPE
inline int templateFeature(const LineTemplate& t);

//! template from the segment a -> b on the feature; anchors: points to follow in the section frame
//! of the direction a -> b (across = horizontal, up), relative to the line a-b (empty = the line itself)
LineTemplate makeLineTemplate(const PointSource& src, const Vertex& a, const Vertex& b, const LineTraceParams& p,
                              const std::vector<std::array<double, 2>>& anchors = {});
//! the same template for tracing in the opposite direction (the cross-section is seen mirrored)
//! which channels describe the line best between two clicks on it: each available channel is tested
//! for being the same along the line (a template at one click matches the section at the other) and
//! for a unique position across it (no ridge in the match map); the best one, and any others nearly as good
struct ChannelChoice
{
	int channels = CH_GEOMETRY;
	bool available[3] = {true, false, false}; //!< geometry, intensity, colour
	float consistency[3] = {0, 0, 0};
	float uniqueness[3] = {0, 0, 0};
	float quality[3] = {0, 0, 0};
	float feature[3] = {0, 0, 0}; //!< feature found at both clicks: corner (geometry), edge contrast / noise
	bool byFeature = false;       //!< decided by a feature found at both clicks
};
ChannelChoice chooseLineChannels(const PointSource& src, const Vertex& a, const Vertex& b, const LineTraceParams& p,
                                 const std::vector<std::array<double, 2>>& anchors = {});

LineTemplate mirroredTemplate(const LineTemplate& t);

//! traces from `from` in direction `dir` (unit). forceLength > 0: keeps going for this length even
//! when the match is weak (after a stop the user can push the line over a bad stretch)
LineTraceResult traceLine(const PointSource& src, LineTemplate& tpl, const Vertex& from, const Vertex& dir, const LineTraceParams& p,
                          const Vertex* stopNear = nullptr, double forceLength = 0);

//! moves a clicked point onto the feature; returns the confidence (0 if nothing matched)
float snapToLine(const PointSource& src, const LineTemplate& tpl, const Vertex& dir, const LineTraceParams& p, Vertex& point);

//! direction of the feature at `point` (on it): matched one step ahead in directions turned
//! around the vertical up to +-maxTurnDeg from `approx`
Vertex lineDirectionAt(const PointSource& src, const LineTemplate& tpl, const Vertex& point, const Vertex& approx, const LineTraceParams& p,
                       double maxTurnDeg = 90.0, float* confidence = nullptr);

//! closest-point "corner" of two lines a + s*da and b + t*db; false when they are (nearly) parallel
bool lineCorner(const Vertex& a, const Vertex& da, const Vertex& b, const Vertex& db, Vertex& corner, double& s, double& t);

//! continuation from the end E (travel direction endDir) through the click Q beyond it: Q snapped,
//! direction found, the gap traced back from Q, a corner where the direction changes sharply,
//! then traced on from Q. `tpl` is the template for travelling away from E.
struct LineExtension
{
	bool ok = false;
	std::vector<Vertex> pts;                //!< new origin points after E, in travel order
	std::vector<std::vector<Vertex>> lines; //!< per anchor
	float snapConfidence = 0;
	bool corner = false;
	LineTraceResult forward;
};
LineExtension extendLine(const PointSource& src, LineTemplate& tpl, const Vertex& E, const Vertex& endDir, Vertex Q, const LineTraceParams& p);

//! ---------------------------------------------------------------- cross-section view
struct SectionPt
{
	float a, b;  //!< across (horizontal), up (m) relative to the centre
	float i;
	uint8_t r, g, b2;
};
//! the corner of two surfaces nearest to (a, b) within `radius` in a cross-section (two lines fitted
//! to the points, their intersection); false if there is no clear corner
bool sectionCornerFit(const std::vector<SectionPt>& pts, double a, double b, double radius, std::array<double, 2>& out, FeatureModel* model = nullptr);
//! the frame of a cross-section for a line direction: h across (horizontal), v up
void sectionFrame(const Vertex& dir, Vertex& h, Vertex& v);
//! points of the cloud in a slab +-slabHalf around `centre`, across `dir`, within +-half
std::vector<SectionPt> sectionPoints(const PointSource& src, const Vertex& centre, const Vertex& dir, double half, double slabHalf);
//! the "knee" of the section profile near (a, b): the point farthest from the chord of the points
//! within `radius` (a corner of a curb, a wall foot...); falls back to the nearest point
std::array<double, 2> sectionCorner(const std::vector<SectionPt>& pts, double a, double b, double radius);

inline int templateFeature(const LineTemplate& t)
{
	return t.features.empty() ? FEAT_NONE : t.features[0].kind;
}

//! height of the step (kerb, stair, wall foot) at every vertex of a traced line: median height of
//! the surface on the higher side minus the lower side, 5 to `reach` metres across (NaN = not
//! measurable). Idea from LiDAR curb detection (height jump across the edge).
std::vector<double> stepHeights(const PointSource& src, const std::vector<Vertex>& line, double reach = 0.35);

} // namespace edgecore
