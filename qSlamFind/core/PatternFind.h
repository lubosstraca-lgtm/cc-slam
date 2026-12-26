#pragma once
// SLAM find: search by example (pure C++17, no CloudCompare). One object is marked in the cloud,
// the others like it are found without any trained model.
//
// Three kinds of examples:
//  - SHAPE: something that stands out of its surroundings (post, lamp, sign, bush, mast fitting).
//    Compared by which places are filled and which are EMPTY around it; it may stand at any height
//    and be turned around the vertical axis.
//  - FLAT: a pattern on a horizontal surface (manhole cover, road marking, slab). Compared as a
//    picture of the intensity and of the fine relief, turned by any angle.
//  - WALL: the same picture on a vertical surface (board, house number, window). The walls of the cloud are
//    laid out flat side by side (front surface only) and searched as FLAT, the pattern stays upright.
// The candidates come from an exhaustive but early-terminated comparison on a coarse grid, each is then
// aligned on the points themselves and scored.

#include "Progress.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace patfind
{
enum Kind
{
	KIND_AUTO = 0,
	KIND_SHAPE = 1,
	KIND_FLAT = 2,
	KIND_WALL = 3
};

//! the marked part of the cloud: a vertical cylinder or box; WALL: a circle or a rectangle on the wall
struct Region
{
	double x = 0, y = 0;
	double radius = 0.3;
	double z0 = 0, z1 = 0;  //!< bottom and top of the object
	double ground = 0;      //!< surface under it (z0 when it hangs in the air)
	bool onGround = true;
	int kind = KIND_SHAPE;
	// a box (radius = half of its diagonal): length in the direction dir. WALL: length = horizontally, width = its
	// height, dir = turning on the wall
	bool box = false;
	double length = 0, width = 0, dir = 0;
	double out[3] = {0, 0, 0}; //!< WALL: unit vector out of the wall; its middle is at x, y, ground (= z0 = z1)

	void setBox(double l, double w, double d);
	void setCircle(double r) { box = false, radius = r; }
	//! how far a place (relative to the middle) is outside of the mark, <= 0 inside
	double beyond(double dx, double dy) const;
};

struct Example
{
	std::string error;           //!< why it cannot be searched for (empty = ready)
	int kind = KIND_SHAPE;
	Region region;
	std::vector<uint32_t> points; //!< cloud points that belong to it (for the display)
	std::vector<uint32_t> left;   //!< SHAPE: points inside the mark that do not belong to it (rubbed out)
	double voxel = 0;            //!< detail of the comparison (m)
	bool usesIntensity = false, usesRelief = false; //!< FLAT: what the pattern consists of
};

struct Hit
{
	double x = 0, y = 0, z = 0;  //!< the place of the centre of the example, z = its bottom
	double yaw = 0;              //!< rad, turned against the example
	double lean[2] = {0, 0};     //!< SHAPE: leaning, shift in x and y per metre of height
	double height = 0;           //!< SHAPE: height really seen here (m)
	double score = 0;            //!< 0..1
	double seen = 0;             //!< share of the example found here
	double clean = 0;            //!< share of the points here that belong to such an object
	double out[3] = {0, 0, 0};   //!< WALL: out of the wall
};

enum Outline
{
	OUTLINE_AUTO = 0,
	OUTLINE_CIRCLE = 1,
	OUTLINE_RECTANGLE = 2
};

enum PlateShape
{
	PLATE_RECTANGLE = 0,
	PLATE_CIRCLE = 1,
	PLATE_TRIANGLE_UP = 2,
	PLATE_TRIANGLE_DOWN = 3
};

//! a vertical plate of an object (traffic sign, board), relative to the centre and the bottom of the example
struct Plate
{
	double x = 0, y = 0, z = 0;   //!< its middle
	double dir = 0;               //!< horizontal direction of its width
	double width = 0, height = 0;
	double turn = 0;              //!< rectangle turned in its own plane (a diamond: 45 degrees)
	int shape = PLATE_RECTANGLE;
};

//! what is drawn instead of the object, relative to the centre of the example
struct Figure
{
	double x = 0, y = 0;          //!< pole: its axis at the bottom; otherwise the middle of the object
	double lean[2] = {0, 0};      //!< leaning of the axis
	bool pole = false;            //!< SHAPE: stands on one narrow column (the outline is its section)
	bool round = true;
	double length = 0, width = 0; //!< round: both the diameter
	double dir = 0;               //!< direction of the length
	std::vector<Plate> plates;    //!< SHAPE: the largest first
	int channel = -1;             //!< FLAT: measured in the intensity (0), in the relief (1), not at all (-1)
};

//! the figure at a found object, in the coordinates of the cloud
struct Placed
{
	std::array<double, 3> foot{}, top{};         //!< FLAT: both the same
	std::vector<std::array<double, 3>> outline;  //!< closed
	std::vector<std::vector<std::array<double, 3>>> plates; //!< closed outlines of the vertical plates
	bool round = true;
	double radius = 0, dir = 0;
};

struct Params
{
	double minScore = 0.45;
	int threads = 0;
	size_t maxHits = 2000;
};

class Finder
{
public:
	//! xyz: n x 3 packed floats, valid as long as the object is used. intensity may be empty;
	//! skip (may be empty): points that are not to be used (hidden ones)
	Finder(const float* xyz, size_t n, std::function<float(size_t)> intensity = {}, std::function<bool(size_t)> skip = {});
	~Finder();

	//! index of the cloud (once; otherwise built at the first use)
	void prepare(int threads = 0, const slamkit::Progress& progress = {});

	//! there is a point of the cloud within r of the place
	bool pointNear(double x, double y, double z, double r) const;
	//! what the click most likely belongs to; view: direction from the eye to the click (which side of a wall is meant)
	Region suggest(const double click[3], const double* view = nullptr);
	//! the pattern on the wall at the click; radius 0 = there is no vertical surface
	Region suggestWall(const double click[3], const double* view = nullptr);
	//! the example from the marked part; region.kind may be changed by the user
	//! without: points of the cloud that do not belong to it (sorted)
	Example makeExample(const Region& region, const std::vector<uint32_t>& without = {});
	//! all points of the cloud for which `in` holds within a box (e.g. under a brush)
	std::vector<uint32_t> pointsIn(const double lo[3], const double hi[3], const std::function<bool(const float*)>& in) const;
	//! all similar objects, best first (also the example itself)
	std::vector<Hit> search(const Example& example, const Params& params, const slamkit::Progress& progress = {});
	//! what to draw for the example (outline: enum Outline)
	Figure figure(const Example& example, int outline = OUTLINE_AUTO);
	//! the figure at a hit; its middle is measured there again, not only taken over from the example
	Placed place(const Example& example, const Figure& figure, const Hit& hit);
	std::vector<Placed> place(const Example& example, const Figure& figure, const std::vector<Hit>& hits);
	//! height of the points right at a place (z when there are none)
	double heightAt(double x, double y, double z) const;
	//! the surface under a place
	double groundAt(const double p[3]) const;
	//! points of the cloud that belong to the hits, at most `most` of each (for the display; none for FLAT)
	std::vector<std::vector<uint32_t>> pointsOf(const Example& example, const std::vector<Hit>& hits, size_t most = 20000);

	struct Impl;

	void asSheet(int threads); //!< internal: the points are walls laid out flat

private:
	Placed placeOnWall(const Example& example, const Figure& figure, const Hit& hit);
	std::unique_ptr<Impl> d;
};

//! the score where the hits fall apart into "the same" and "something else": the middle of the widest
//! gap between neighbouring scores (sorted from the best, the first is the example itself). When there is
//! no clear gap, 0.85: only what is nearly the same.
double naturalCut(const std::vector<double>& scores, double lowest);

} // namespace patfind
