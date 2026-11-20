// TreeSeg core - individual tree segmentation for dense (SLAM / TLS) forest point clouds.
// Standalone C++17, no dependencies except the bundled header-only nanoflann.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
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

	// --- DBH ---
	double dbhHeight = 1.3;           // [m]
	double dbhBand = 0.15;            // [m] half thickness of the DBH slice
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
};

struct Result
{
	std::vector<int32_t> treeId;      // per input point, 0 = no tree
	std::vector<uint8_t> cls;         // per input point, PointClass
	std::vector<float>   hag;         // per input point, height above ground
	std::vector<TreeInfo> trees;
	std::string log;
	bool cancelled = false;
};

// progress(percent 0..100, message). Return false to cancel.
using ProgressFn = std::function<bool(int, const std::string&)>;

// xyz: n points, interleaved x,y,z (double, any coordinate system, Z up)
Result segment(const double* xyz, size_t n, const Params& p, ProgressFn progress = nullptr);

// helper for output
std::string treesToCSV(const std::vector<TreeInfo>& trees, char sep = ';');

} // namespace treeseg
