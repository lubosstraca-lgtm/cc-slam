#pragma once
// Minimal DXF R12 (AC1009) writer for the edge tool results: polylines on named layers.
// R12 is read by everything (Bentley, AutoCAD, QGIS, CloudCompare). Pure C++17.

#include <array>
#include <string>
#include <vector>

namespace edgedxf
{

struct Polyline
{
	std::string layer;
	bool closed = false;
	std::vector<std::array<double, 3>> pts; //!< global coordinates
};

struct Layer
{
	std::string name;
	int color = 7; //!< AutoCAD colour index
};

struct Options
{
	bool flat = false;    //!< 2D plan: every vertex at Z = flatZ, vertical elements dropped
	double flatZ = 0.0;
	int decimals = 4;
};

//! the whole DXF file as text; layers used by the polylines but not listed get colour 7
std::string build(const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt);

//! build() written to a file (the plugin writes through QFile instead: Unicode paths on Windows)
bool write(const std::string& path, const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt, std::string& error);

} // namespace edgedxf
