#pragma once
// Terrain breaklines (terénne hrany) of SLAM point clouds: top and foot of slopes (embankments, cuttings),
// ditch axes, ridges and valleys, as 3D polylines.
//
// 1. terrain model (DTM) raster from the terrain points (Classification = 2): lower mean of every cell,
//    small holes filled, larger ones masked
// 2. Gaussian smoothing at the breakline scale sigma (what is still an edge: ~0.25 m sharp edges of
//    embankments, ~1 m rounded natural terrain)
// 3. Hessian of the smoothed surface: the eigenvalue of the largest magnitude is the second derivative
//    ACROSS a breakline (negative = convex: top edge / ridge, positive = concave: foot / valley)
// 4. non-maximum suppression across the line (sub-cell position), hysteresis thresholds derived from the
//    minimum slope change, thinning, chains, gap joining
// 5. significance: cross profiles every `profileStep` on the unsmoothed DTM; a part of a line is kept
//    only where the slope changes by at least minAngle AND the terrain departs from the continuation of
//    the other side by at least minDh (small height changes - curbs, ruts - are not breaklines)
// 6. type from the profiles, simplification (Douglas-Peucker in 3D), height from the DTM
//
// Pure C++17 (no CloudCompare / Qt).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace breakcore
{

enum Type : int
{
	TOP = 0,    //!< horná hrana svahu (convex, one side flat or less steep)
	FOOT = 1,   //!< päta svahu (concave)
	DITCH = 2,  //!< os priekopy (concave, both sides rise, a lip within the profile reach)
	RIDGE = 3,  //!< hrebeň (convex, both sides fall)
	VALLEY = 4, //!< údolnica (concave, both sides rise, no lip)
	TYPE_COUNT = 5
};

//! DXF layer of a type (HRANA_SVAHU, PATA_SVAHU, PRIEKOPA_OS, HREBEN, UDOLNICA)
const char* layerName(int type);

struct Params
{
	double cell = 0.05;        //!< (m) DTM cell (enlarged automatically for very large areas, see maxCells)
	double sigma = 0.25;       //!< (m) breakline scale (Gaussian smoothing)
	double minDh = 0.30;       //!< (m) minimal height of the edge (departure from the other side's continuation)
	double minAngleDeg = 10.0; //!< minimal change of the slope across the edge
	double minLength = 2.0;    //!< (m) shorter lines are dropped
	double maxGap = 1.0;       //!< (m) gaps up to this are bridged when direction and type agree
	double simplify = 0.03;    //!< (m) Douglas-Peucker tolerance (3D)
	double holeFill = 0.5;     //!< (m) holes in the terrain up to this size are filled (larger stay masked)
	double profileStep = 0.5;  //!< (m) spacing of the significance profiles along a line
	bool types[TYPE_COUNT] = {true, true, true, true, true};
	int threads = 0;           //!< 0 = all cores
	size_t maxCells = 30000000; //!< the cell is enlarged when the area would need more cells
};

struct Line
{
	int type = TOP;
	std::vector<std::array<double, 3>> pts; //!< simplified 3D polyline (cloud coordinates)
	bool closed = false;
	double length = 0;   //!< (m) 3D
	double dh = 0;       //!< (m) median height of the edge (departure) along the line
	double angleDeg = 0; //!< median slope change across the line
};

//! smoothed curvature raster for a preview (cell centre (i,j) = (x0 + (i+0.5)*cell, y0 + (j+0.5)*cell))
struct Preview
{
	double x0 = 0, y0 = 0, cell = 1;
	int nx = 0, ny = 0;
	std::vector<float> z;      //!< DTM (NaN = no data)
	std::vector<float> curv;   //!< second derivative across (1/m), NaN where not evaluated
};

struct Result
{
	bool ok = false;
	bool cancelled = false;
	std::string error;
	std::string log;
	std::vector<Line> lines;
	double cellUsed = 0;
	size_t groundPoints = 0;
	Preview preview; //!< filled when asked for
};

//! progress(stage, fraction 0..1) -> false to cancel
using Progress = std::function<bool(const char*, double)>;
//! true when point i is terrain (Classification = 2)
using IsGround = std::function<bool(size_t)>;

//! xyz: n x 3 floats (all points of the cloud; only those with isGround(i) are used)
Result detect(const float* xyz, size_t n, const IsGround& isGround, const Params& p, bool wantPreview = false,
              const Progress& progress = {});

} // namespace breakcore
