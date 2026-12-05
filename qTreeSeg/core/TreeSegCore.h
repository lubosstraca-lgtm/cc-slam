// TreeSeg core - individual tree segmentation for dense (SLAM / TLS) forest point clouds.
// Standalone C++17, no dependencies except the bundled header-only nanoflann.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <array>
#include <functional>
#include <string>
#include <vector>

namespace treeseg
{

struct Params
{
	// --- general ---
	double voxelSize = 0.05;          // [m] working resolution for the graph (5-10 cm)
	int    numThreads = 0;            // 0 = auto
	//! per input point: 1 = left out of the segmentation (noise: reflections / ghosts of
	//! Classification 7 or 18). Such points never shape the terrain or the trees and get no tree.
	const uint8_t* skip = nullptr;

	// --- terrain ---
	double dtmCell = 0.5;             // [m] DTM grid cell
	double dtmWindow = 3.5;           // [m] window of the robust ground filter
	double dtmMaxStep = 0.5;          // [m] max height of a cell above local ground reference
	double groundTolerance = 0.15;    // [m] points below this height above DTM are ground

	// --- stem detection ---
	double stemSampling = 0.02;       // [m] subsampling used for stem detection
	double stemMinH = 0.3;            // [m] search band (height above ground)
	double stemMaxH = 5.0;
	double normalRadius = 0.07;       // [m] local PCA radius
	double minVerticality = 0.85;     // 1-|nz| of the local normal
	double minStemLength = 1.3;       // [m] minimal vertical extent of a detected stem
	double maxStemBaseH = 2.0;        // [m] the stem must start below this height
	double maxStemWidth = 0.8;        // [m] max horizontal extent of a stem fragment
	double stemMergeDist = 0.3;       // [m] XY distance for merging stem fragments
	double stemMergeGap = 1.2;        // [m] max vertical gap between merged fragments
	double stemDuplicateDist = 0.35;  // [m] stems with closer axes are one trunk

	// --- growing ---
	double graphRadius = 0.15;        // [m] max edge length (gap tolerance)
	int    graphK = 10;               // neighbours per node
	double gapPenalty = 2.0;          // edge cost = len^gapPenalty (2 = penalise jumps)
	double descentMin = 2.0;          // [m] low vegetation reached by descending this much from a
	                                  //     crown is the trunk of a tree with an undetected stem
	int    descentRounds = 2;         // 0 = disable the hidden-stem recovery

	// --- understory / filtering ---
	double understoryHeight = 2.5;    // [m] vegetation lower than this ...
	double understoryDist = 1.0;      // [m] ... and farther than this from a stem is understory
	double minTreeHeight = 3.0;       // [m] smaller "trees" are reclassified as understory
	bool   detectStemlessTrees = true;// tall clusters without detected stem become trees

	// --- walls (flat vertical surfaces: walls, concrete fences, cars) ---
	// A planar patch wider than a trunk can't be a trunk: it is neither a stem nor a part of a tree.
	bool   wallFilter = true;
	double wallMinWidth = 1.2;        // [m] min horizontal extent of the planar patch
	double wallMinHeight = 1.0;       // [m] min vertical extent
	double wallTolerance = 0.04;      // [m] RMS distance to the plane (SLAM noise, double walls)
	// man-made structures grown from a column, a post or a door frame (fences, pergolas, carports,
	// facades): their "crown" is largely planar at 0.35 m; a crown (leaves or bare branches) is not
	bool   structureFilter = true;
	double structureMaxPlanar = 0.12; // max share of planar crown places (real trees <= 0.08 on test data)
	// hedges: stem-less, footprint at least 3x longer than wide and at most 2.5 m wide -> understory
	// (stem-less objects narrower than 0.5 m in every direction - poles, pipes - are no trees either)
	bool   hedgeFilter = true;

	// --- DBH ---
	double dbhHeight = 1.3;           // [m]
	double dbhBand = 0.15;            // [m] half thickness of the DBH slice

	// --- aerial data (drone / airborne lidar seen from above) ---
	// Trees grow from their tops found in the canopy height model (stems seen from above are
	// too sparse to start from); stems that are detected anyway are joined to their crown.
	bool   aerial = false;
	double topMergeDip = 1.5;         // [m] two canopy maxima with a shallower dip between them are one crown
	double topMergeRel = 0.10;        // ... or a dip below this fraction of the lower top
};

enum PointClass : uint8_t
{
	CLS_UNCLASSIFIED = 0,
	CLS_GROUND = 1,
	CLS_UNDERSTORY = 2,
	CLS_STEM = 3,
	CLS_CROWN = 4
};

struct TreeInfo
{
	int    id = 0;
	double x = 0, y = 0, z = 0;       // stem base (global coordinates)
	double height = 0;                // [m] above ground
	double dbh = -1;                  // [m], <0 if not measurable
	double dbhRmse = -1;              // [m] residual of the circle fit
	double crownArea = 0;             // [m2] convex hull of the XY projection
	double crownBaseHeight = -1;      // [m]
	size_t pointCount = 0;
	bool   stemDetected = true;

	// geometry for drawings (same coordinate system as the input points)
	std::vector<std::array<double, 2>> crown; // convex hull of the crown projection (closed ring, CCW)
	double crownWidestH = 0;                  // [m] above ground, height of the widest part of the crown
	double dbhX = 0, dbhY = 0, dbhZ = 0;      // centre of the DBH circle (if dbh > 0)

	// estimated attributes
	int    type = 0;                  // 0 unknown, 1 conifer, 2 broadleaf (from the crown shape)
	double volume = -1;               // [m3] stem volume estimate (form factor), <0 if no DBH

	// quality control (see QcFlag)
	uint32_t qc = 0;
	int crownTops = 1;
	double lean = 0;                          // stem lean (horizontal / vertical)
};

enum QcFlag : uint32_t
{
	QC_NO_STEM = 1,       // no stem detected (stem-less cluster)
	QC_WIDE_CROWN = 2,    // crown too wide for the height (merged trees?)
	QC_MULTI_TOP = 4,     // several separated crown tops (merged trees?)
	QC_DBH_HEIGHT = 8,    // implausible slenderness height / DBH
	QC_EDGE = 16,         // touches the border of the cloud (incomplete tree)
	QC_FRAGMENT = 32,     // very small tree / fragment
	QC_LEAN = 64          // strongly leaning stem
};
// ASCII codes, e.g. "BEZ_KMENA,OKRAJ"
std::string qcCodes(uint32_t flags);
// priority for review (merge suspicion first)
int qcSeverity(uint32_t flags);
// flags that need a review (QC_EDGE alone is only informative)
inline bool qcNeedsReview(uint32_t flags) { return (flags & ~uint32_t(QC_EDGE)) != 0; }

// regular raster, cell (i,j) centre = (x0 + (i+0.5)*cell, y0 + (j+0.5)*cell)
struct Raster
{
	double x0 = 0, y0 = 0, cell = 1;
	int nx = 0, ny = 0;
	std::vector<float> z;             // value per cell (DTM: absolute height)
	std::vector<uint8_t> mask;        // DTM: 1 = inside the data footprint, 2 = ground observed
	                                  // understory: 1 = understory present
	bool valid() const { return nx > 0 && ny > 0; }
};

struct Result
{
	std::vector<int32_t> treeId;      // per input point, 0 = no tree
	std::vector<uint8_t> cls;         // per input point, PointClass
	std::vector<float>   hag;         // per input point, height above ground
	std::vector<uint8_t> wall;        // per input point, 1 = flat vertical surface (wall filter); empty if none
	std::vector<TreeInfo> trees;
	Raster dtm;                       // terrain model
	Raster understory;                // understory occupancy (0.5 m)
	// tiled processing only: tile boundaries routed through canopy gaps (x, y, z per vertex)
	std::vector<std::vector<std::array<double, 3>>> tileSeams;
	std::string log;
	bool cancelled = false;
};

// ------------------------------------------------------------------ tree analysis
// Geometry and statistics of already segmented trees (from TreeID / TreeClass), used for the
// tree table and the DXF drawing. Works on the output of segment() or on manually edited labels.

struct AnalysisParams
{
	double dtmCell = 0.5, dtmWindow = 3.5, dtmMaxStep = 0.5;
	double dbhHeight = 1.3;
	double stemSectionStep = 1.0; // [m] stem cross-sections interval
	double crownLayerStep = 2.0;  // [m] crown outline interval
	double skeletonVoxel = 0.15;  // [m]
	double skeletonBin = 0.5;     // [m] geodesic distance bins of the skeleton
	double minBranchLength = 2.0; // [m] shorter side branches are pruned
	int    skeletonMaxOrder = 2;  // 0 = main stem only, 1 = + branches, 2 = + their branches
	bool   skeletonSmooth = false; // false: plain polylines through the skeleton nodes
	bool   computeSkeleton = true;
	// shrub / dense understory areas
	double shrubMinHeight = 0.3;  // [m] understory points lower than this (grass, herbs) are ignored
	double shrubMergeDist = 1.0;  // [m] patches closer than this form one area
	double shrubMinArea = 2.0;    // [m2] smaller areas are ignored
	int    numThreads = 0;
};

// area of shrubs / dense understory: convex hull draped on the terrain
struct ShrubArea
{
	std::vector<std::array<double, 3>> hull; // closed ring (first point not repeated), input coordinates
	double area = 0;                         // hull area [m2]
	double coverArea = 0;                    // area actually covered by understory [m2]
	double maxHeight = 0;                    // [m] above ground
	double cx = 0, cy = 0, cz = 0;           // centroid on the terrain
};

struct StemSection
{
	double x = 0, y = 0, z = 0, r = 0; // centre (input coordinates), radius
};

struct CrownLayer
{
	double z = 0;                            // absolute height of the outline
	std::vector<std::array<double, 2>> ring; // convex hull of the layer
};

struct TreeGeometry
{
	TreeInfo info;
	std::vector<std::array<double, 3>> axis;                   // stem axis, ground -> top of the traced stem
	std::vector<StemSection> sections;                         // fitted stem cross-sections
	std::vector<CrownLayer> layers;                            // crown outlines per height interval
	std::vector<std::vector<std::array<double, 3>>> skeleton;  // branches / secondary stems (3D polylines)
};

struct Analysis
{
	std::vector<TreeGeometry> trees;
	Raster dtm;
	Raster understory;
	std::vector<ShrubArea> shrubs;
	std::string log;
	bool cancelled = false;
};

// progress(percent 0..100, message). Return false to cancel.
using ProgressFn = std::function<bool(int, const std::string&)>;

// xyz: n points, interleaved x,y,z (double, any coordinate system, Z up)
// Ground points from another source (e.g. classified airborne lidar), same coordinate system as
// xyz. The terrain model is built from them instead of the SLAM cloud.
struct ExternalGround
{
	const double* xyz = nullptr; // interleaved x,y,z
	size_t n = 0;
	bool alignHeight = true;     // estimate and remove the vertical offset to the SLAM cloud
};

// intensity: optional per-point return intensity (aerial data: trunks reflect more than twigs)
Result segment(const double* xyz, size_t n, const Params& p, ProgressFn progress = nullptr, const ExternalGround* ground = nullptr,
               const float* intensity = nullptr);
// float input (e.g. the local coordinates of a CloudCompare cloud) is used in place, without a copy
Result segment(const float* xyz, size_t n, const Params& p, ProgressFn progress = nullptr, const ExternalGround* ground = nullptr,
               const float* intensity = nullptr);

// Terrain only - the first steps of segment() (voxels, DTM, walls): ground[i] = 1 exactly where
// segment() would label the point as ground (CLS_GROUND), hag = height above the DTM. Used by the
// SLAM ground plugin ("Forest (TreeSeg)") so that both plugins share one terrain.
struct GroundOnly
{
	std::vector<uint8_t> ground;
	std::vector<float> hag;
	bool cancelled = false;
	std::string error, log;
};
GroundOnly groundOnly(const float* xyz, size_t n, const Params& p, ProgressFn progress = nullptr, const ExternalGround* ground = nullptr);

// Large clouds: tiles with overlap, each segmented separately; a tree belongs to the tile that
// contains its stem base. maxPointsPerTile <= 0 or a cloud below the limit: single run.
// overlap should exceed the largest crown radius.
Result segmentTiled(const float* xyz, size_t n, const Params& p, size_t maxPointsPerTile, double overlap, ProgressFn progress = nullptr,
                    const ExternalGround* ground = nullptr, const float* intensity = nullptr);

// treeId: per point (0 = none); cls: per point PointClass or nullptr (ground then estimated)
// ground: optional terrain from another source (classified airborne lidar), used for the terrain model
Analysis analyzeTrees(const double* xyz, size_t n, const int32_t* treeId, const uint8_t* cls, const AnalysisParams& p,
                      ProgressFn progress = nullptr, const ExternalGround* ground = nullptr);
Analysis analyzeTrees(const float* xyz, size_t n, const int32_t* treeId, const uint8_t* cls, const AnalysisParams& p,
                      ProgressFn progress = nullptr, const ExternalGround* ground = nullptr);

// ASPRS LAS class of a point: 1 unclassified, 2 ground, 3 low vegetation (understory < 0.5 m),
// 4 medium vegetation (understory), 5 high vegetation (trees)
inline uint8_t lasClass(uint8_t treeClass, int32_t treeId, float hag)
{
	if (treeId > 0)
		return 5;
	switch (treeClass)
	{
	case 1:
		return 2;
	case 2:
		return hag < 0.5f ? 3 : 4;
	case 3:
	case 4:
		return 5;
	default:
		return 1;
	}
}

// height above the terrain model for every point (cls may be nullptr)
std::vector<float> heightAboveGround(const double* xyz, size_t n, const uint8_t* cls, const AnalysisParams& p);
std::vector<float> heightAboveGround(const float* xyz, size_t n, const uint8_t* cls, const AnalysisParams& p);

// Splits the points flagged in isTree (one merged tree) into parts. Pass the tree points plus
// the ground points around it (for the terrain model). parts <= 0: automatic.
// Returns per point: -1 (not a tree point) or the part index 0..k-1.
std::vector<int32_t> splitTree(const double* xyz, size_t n, const uint8_t* isTree, int parts, const Params& p, std::string& log);

// Stem detection repeated on one (manually edited) tree. xyz: the tree points (isTree = 1) and the
// terrain around them (isTree = 0). Returns per point CLS_STEM / CLS_CROWN for the tree points
// (the trunk with the most stem points wins) and flags points of flat vertical surfaces (walls).
struct StemRedetection
{
	std::vector<uint8_t> cls;  // per input point (tree points only meaningful)
	std::vector<uint8_t> wall; // per input point, 1 = wall / fence (not a part of the tree)
	bool stemFound = false;
	std::string log;
};
StemRedetection redetectStem(const double* xyz, size_t n, const uint8_t* isTree, const Params& p);

// helper for output
std::string treesToCSV(const std::vector<TreeInfo>& trees, char sep = ';');

} // namespace treeseg
