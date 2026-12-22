#pragma once
// TreeSeg V2 – engine (pure C++17, no CloudCompare / Qt)
//
// Step 2 of the V2 design (project doc treeseg-v2-navrh.md):
//   1. terrain: the SLAM terrain engine (qSlamGround/core), or the cloud's own terrain class
//   2. stems from below: circles in horizontal slices 0.6–4.5 m above the terrain (above the shrubs
//      too), linked into
//      stem axes (tilt, taper, DBH at 1.3 m, base at the terrain, ± precision)
//   3. tops from above: canopy height model (CHM), local maxima with a window growing with the
//      height, crowns by a marker-controlled watershed
//   4. pairing: stem + own top = sure tree, stem without top = tree under a neighbour's crown,
//      top without stem = tree with a hidden stem (estimated position), several stems in one
//      crown = multi-stem tree (bases close) or separate trees
//   5. a reliability score and flags for every tree (measured / estimated, what to check)
// Per point: a coarse TreeID / TreeClass (crown separation comes in step 4 of the design).

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace treeseg2
{

// TreeClass values (same as TreeSeg V1, so the V1 editor and exports keep working)
enum Class : uint8_t
{
	CLS_UNCLASSIFIED = 0,
	CLS_GROUND = 1,
	CLS_UNDERSTORY = 2, // shrubs, stems thinner than the DBH threshold
	CLS_STEM = 3,
	CLS_CROWN = 4
};

// tree flags
enum Flag : uint32_t
{
	F_STEM_MEASURED = 1u << 0,  //!< stem found in the slices (position and DBH measured)
	F_OWN_TOP = 1u << 1,        //!< the crown has its own top in the CHM
	F_UNDER_CANOPY = 1u << 2,   //!< stem without its own top (under a neighbour's crown)
	F_HIDDEN_STEM = 1u << 3,    //!< top without a stem: position estimated, DBH unknown
	F_MULTI_STEM = 1u << 4,     //!< several stems from one base
	F_POLE_LIKE = 1u << 5,      //!< perfect cylinder without taper: a pole?
	F_STRUCTURE_LIKE = 1u << 6, //!< planar surfaces in the crown: wall, fence, roof?
	F_HEIGHT_INCOMPLETE = 1u << 7, //!< the crown touches the edge of the data
	F_DBH_IRREGULAR = 1u << 8,  //!< DBH circles disagree (ivy, buttress, doubled surface)
	F_STEM_PARTIAL = 1u << 9,   //!< stem measured only higher up (DBH and position extrapolated)
	F_SMALL = 1u << 10,         //!< DBH below Params::minDbh or lower than 3 m: young / small tree
	F_CHECK = 1u << 31          //!< should be checked in the editor
};

struct Params
{
	double minDbh = 0.10;        //!< (m) trees from this DBH (multi-stem: equivalent DBH), smaller -> shrubs
	double chmCell = 0.25;       //!< (m) canopy height model grid
	double minTreeHeight = 3.0;  //!< (m) a top lower than this is not a tree
	double hiddenMinHeight = 7.0; //!< (m) a top without a stem lower than this is a shrub / thicket, not a tree with a hidden stem
	double sliceFrom = 0.6, sliceTo = 4.5, sliceStep = 0.3, sliceThickness = 0.24; //!< (m) stem slices above the terrain
	double maxStemRadius = 0.9;  //!< (m)
	double multiStemBase = 0.35; //!< (m) stems whose bases are closer = one multi-stem tree
	double crownSaddle = 0.75;   //!< a top without a stem joins the neighbouring crown when the valley between them is above this fraction of the lower top
	double structureMax = 0.35;  //!< fraction of planar voxels in a crown above which it looks like a structure
	//! segmentation by growth from the stems (TreeGrow), measured stems only add the DBH
	bool grow = true;
	double minHeightStem = 1.4;  //!< (m) lowest tree with a clear stem
	double minHeightNoStem = 3.0; //!< (m) lowest tree without a scanned stem
	int threads = 0;
	//! optional: per point 1 = terrain (e.g. Classification 2 from the SLAM terrain plugin); else computed
	const uint8_t* ground = nullptr;
};

struct Stem
{
	double x = 0, y = 0, z = 0;  //!< base: axis at the terrain (cloud coordinates)
	double ax = 0, ay = 0;       //!< axis direction: dx/dz, dy/dz
	double dbh = 0;              //!< (m) at 1.3 m above the terrain
	double dbhSigma = 0;         //!< (m) ±
	double posSigma = 0;         //!< (m) ±
	double tiltDeg = 0;
	double hFrom = 0, hTo = 0;   //!< height range of the measured circles above the terrain
	int slices = 0;              //!< slices with a circle
	double coverage = 0;         //!< mean angular coverage of the circles (degrees)
	double rmsRel = 0;           //!< mean fit residual / radius
	bool poleLike = false;
	bool irregular = false;
	int tree = -1;               //!< index in Result::trees
	//! axis position at height h above the base
	double xAt(double h) const { return x + ax * h; }
	double yAt(double h) const { return y + ay * h; }
};

struct Tree
{
	int id = 0;                    //!< TreeID (1..)
	double x = 0, y = 0, z = 0;    //!< position: stem base at the terrain (estimated for a hidden stem)
	double posSigma = 0;           //!< (m) ±
	std::vector<int> stems;        //!< indices in Result::stems
	double dbh = 0;                //!< equivalent DBH sqrt(sum d_i^2) (0 = unknown)
	double dbhSigma = 0;
	double height = 0;             //!< (m) top above the terrain
	double topX = 0, topY = 0;
	double crownArea = 0;          //!< (m^2) area of the crown cells (coarse)
	double score = 0;              //!< reliability 0..1
	uint32_t flags = 0;
	size_t points = 0;
};

struct Result
{
	bool ok = false;
	bool cancelled = false;
	std::string error;
	std::string log;
	std::vector<Tree> trees;
	std::vector<Stem> stems;       //!< all stems (also thinner than the threshold: shrubs, tree = -1)
	std::vector<int32_t> treeId;   //!< per point
	std::vector<uint8_t> cls;      //!< per point
	std::vector<float> hag;        //!< per point: height above the terrain
	// rasters (debug / display): CHM and crown regions
	double x0 = 0, y0 = 0, cell = 0;
	int nx = 0, ny = 0;
	std::vector<float> chm;
	std::vector<int32_t> region;   //!< crown region of each cell (-1 none)
	std::vector<int32_t> regionTree; //!< tree index of each region (-1 none)
};

using Progress = std::function<bool(const char*, double)>;

//! xyz: n x 3 floats (local coordinates of the cloud)
Result detect(const float* xyz, size_t n, const Params& p, const Progress& progress = {});

//! flags as text (for the table / tooltips)
std::string flagText(uint32_t flags);

//! CSV of the trees (semicolon, decimal point); origin added to the coordinates
std::string treesToCsv(const Result& r, const double origin[3]);

} // namespace treeseg2
