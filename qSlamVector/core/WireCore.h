// Overhead wires (power lines, contact wires) and sign boards in a point cloud.
// Wire: from one point on a conductor, the conductor is followed both ways: straight in plan,
// a parabola (catenary) in its vertical plane, through gaps up to a set length.
// Sign board: a flat plate of retroreflective foil (very high intensity): its plane, outline
// rectangle, size and height.
#pragma once

#include "LineCore.h"

#include <string>
#include <vector>

namespace edgecore
{

struct WireParams
{
	double radius = 0.08;   //!< (m) points of the conductor are within this of the model
	double step = 1.0;      //!< (m) growth step along the wire
	double maxGap = 12.0;   //!< (m) unseen stretch that is still crossed
	double maxLength = 600; //!< (m) per direction
	double sample = 0.5;    //!< (m) vertex spacing of the result
};

struct WireResult
{
	bool ok = false;
	std::string error;
	Vertex origin{0, 0, 0}; //!< model frame: s along `dirH` (horizontal), e across it (horizontal)
	Vertex dirH{1, 0, 0};
	double e[2] = {0, 0};    //!< plan: e(s) = e0 + e1 s
	double z[3] = {0, 0, 0}; //!< height: z(s) = z0 + z1 s + z2 s^2 (parabola = catenary of a usual sag)
	double sMin = 0, sMax = 0;
	size_t points = 0;       //!< points of the conductor
	double rms = 0;          //!< (m) of the points around the model
	std::vector<Vertex> curve; //!< the conductor, every `sample` m between the outermost points
	std::string stop[2];       //!< why each end stopped ("gap", "max length", "no points")
	Vertex lowest{0, 0, 0};    //!< lowest point of the curve (within the measured stretch)
	std::vector<size_t> sampleGap; //!< curve vertices in stretches without points (extrapolated / bridged)
	Vertex at(double s) const;
};

WireResult traceWire(const PointSource& src, const Vertex& seed, const WireParams& p = {});

//! height of the wire above the ground under it: for each curve vertex the lowest point in a
//! vertical column (radius `r`) under it; the smallest clearance and where
struct Clearance
{
	bool ok = false;
	double minClear = 0;
	Vertex wire{0, 0, 0}, ground{0, 0, 0};
};
Clearance wireClearance(const PointSource& src, const WireResult& w, double r = 0.3, double maxDrop = 60.0);

struct SignParams
{
	float minIntensity = 0; //!< 0 = automatic (the brightest part of the points around the click)
	double maxSize = 8.0;   //!< (m) a plate is at most this large
	double planeTol = 0.04; //!< (m)
};

struct SignBoard
{
	bool ok = false;
	std::string error;
	Vertex centre{0, 0, 0};
	Vertex normal{0, 0, 0};       //!< horizontal-ish, toward the road (the side the points came from is unknown: + x / y)
	Vertex corners[4];            //!< outline rectangle (bottom-left, bottom-right, top-right, top-left)
	double width = 0, height = 0; //!< (m)
	double bottom = 0, top = 0;   //!< heights of the lower / upper edge (z)
	size_t points = 0;
	float threshold = 0;
};

//! the sign plate around a clicked point
SignBoard signAt(const PointSource& src, const Vertex& click, const SignParams& p = {});
//! all plates in a cloud: points brighter than `minIntensity`, clustered (gap `link`), each flat
//! cluster larger than `minArea` is a plate
std::vector<SignBoard> findSigns(const float* xyz, size_t n, const float* intensity, float minIntensity, double minArea = 0.15, double link = 0.15,
                                 double maxSize = 8.0);

} // namespace edgecore
