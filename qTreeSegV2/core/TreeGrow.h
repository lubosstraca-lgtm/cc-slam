#pragma once
// TreeSeg V2 - segmentation engine "candidates -> stem -> growth -> check" (pure C++17)
//
//  1. candidates: every vegetation voxel finds its cheapest way to the ground along the wood
//     (Dijkstra, cost = length^2, so jumps are expensive). Where the ways of a tall object meet
//     near the ground there is a stem - no circle is needed, low forks do not matter.
//  2. growth: trees grow from the verified stems along the same graph, all at once; low
//     vegetation competes with its own seeds, so a hedge or a shrub is not swallowed.
//  3. trees without a scanned stem (dense conifers): what is left is divided by its tops.
//  4. check of every tree: structures and posts out, foreign tops split off, fragments joined.
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace treegrow
{
struct Params
{
	double voxel = 0.07;        //!< (m) working resolution
	double minHeight = 3.0;     //!< (m) an object without a stem lower than this is a shrub
	double minHeightStem = 1.4; //!< (m) ... with a clear stem (young fruit trees)
	double stemSpread = 0.30;   //!< (m) the ways of a stem pass within this radius near the ground
	double topProminence = 0.5; //!< (m) a conifer top rises at least this much above the saddle to its neighbour
	int threads = 0;
};
enum Kind : uint8_t { K_NONE = 0, K_STEM = 1, K_TOP = 2 };
struct Tree
{
	int id = 0;
	double x = 0, y = 0;        //!< base (stem) or top (no stem)
	double height = 0;
	Kind kind = K_NONE;
	bool uncertain = false;     //!< passes the check only just: show it for review
	std::string note;
	size_t voxels = 0;
};
struct Result
{
	bool ok = false;
	std::string error, log;
	std::vector<Tree> trees;
	std::vector<int32_t> treeId;    //!< per point, 0 = none
	std::vector<uint8_t> structure; //!< per point, 1 = flat surface (wall, roof, fence)
};
using Progress = std::function<bool(const char*, double)>;
//! hag: height above the terrain, ground: 1 = terrain (both per point)
Result segment(const float* xyz, size_t n, const float* hag, const uint8_t* ground, const Params& p, const Progress& progress = {});
} // namespace treegrow
