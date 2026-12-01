#pragma once
// SLAM check: finding ground control points (GCP) in a SLAM cloud (pure C++17, no CloudCompare).
//
// Targets: checkerboard (white-blue / white 2x2), bright mark (white circle, reflective foil),
// a point clicked by hand, or only the height of a surface (1D). The intensity of a SLAM cloud is a
// mixture of many passes of the scanner from different ranges: it is normalised per pass (split by
// the GPS time) before the search, otherwise a checkerboard is hardly visible. The centre is found
// by a rotated template (size and angle unknown) and refined by fitting a model of the target to
// the points themselves (sub-millimetre formal precision on 1 cm point spacing).

#include <cstddef>
#include <string>
#include <vector>

namespace gcp
{
enum Target
{
	TARGET_CHECKER = 0, //!< checkerboard 2x2 (white / blue, white / black...)
	TARGET_MARK = 1,    //!< bright mark: circle, square foil, paint
	TARGET_MANUAL = 2,  //!< the centre is clicked by hand
	TARGET_SURFACE = 3  //!< only the height of the surface (plane) under the point
};

struct Params
{
	double searchRadius = 0.40;  //!< the target is searched within this distance of the given coordinate (m)
	double cell = 0.012;         //!< raster of the template search (m)
	double checkerSquare = 0.0;  //!< checkerboard: side of one square (m); 0 = automatic (7.5 - 30 cm)
	double markSize = 0.06;      //!< bright mark: diameter / side (m)
	double surfaceRadius = 0.10; //!< plane for the height (1D) and for manual points (m)
	int minPoints = 60;          //!< fewer points on the target: not found
};

//! the points around one GCP, in a local frame (e.g. relative to the given coordinate)
struct Points
{
	const double* xyz = nullptr;      //!< n x 3
	const float* intensity = nullptr; //!< n (optional for TARGET_SURFACE / MANUAL)
	const double* time = nullptr;     //!< n GPS time (optional: intensity normalised per pass)
	size_t n = 0;
};

struct Detection
{
	bool ok = false;
	std::string message;
	double c[3] = {0, 0, 0};       //!< centre (same frame as the points)
	double sigma = 0;              //!< 1-sigma of the centre in the plane (m)
	double score = 0;              //!< checker: template correlation 0..1; mark: contrast (sigmas)
	double size = 0, angle = 0;    //!< checker: square side (m), angle (deg); mark: size (m)
	double normal[3] = {0, 0, 1};  //!< plane of the target
	double planeRms = 0;           //!< (m)
	int points = 0;                //!< points on the target plane used
	int passes = 0;                //!< scanner passes found (intensity normalisation)
	//! normalised intensity on the target plane (for display): img[j * imgN + i], cell imgCell,
	//! pixel (i, j) centre = origin + (i - imgN/2 + 0.5) * cell * e1 + (j - imgN/2 + 0.5) * cell * e2
	int imgN = 0;
	double imgCell = 0;
	double origin[3] = {0, 0, 0}, e1[3] = {1, 0, 0}, e2[3] = {0, 1, 0};
	std::vector<float> img;
	double imgCentre[2] = {0, 0}; //!< centre in image coordinates (pixels, fractional)
};

//! finds the target near (0, 0, 0)-ish point `seed` (the given GCP coordinate in the same frame)
Detection detect(const Points& pts, Target type, const double seed[3], const Params& p);

//! height (z) of the surface at x, y: robust plane of the points within `radius` (horizontal);
//! false if < 10 points
bool surfaceHeight(const Points& pts, double x, double y, double radius, double& z, double& rms, int& count);

//! split of the points into scanner passes by gaps of the GPS time: label per point, count of passes.
//! The gap is 300x the median time step; passes with < minPts points are merged with the next one.
std::vector<int> splitPasses(const double* time, size_t n, int& passes, int minPts = 40);
} // namespace gcp
