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
	//! per vertex: arc of the segment to the next vertex (DXF bulge, 0 = straight); empty = all straight.
	//! Written as arcs in a 2D plan; a 3D polyline cannot hold arcs, so there they are densified.
	std::vector<double> bulge;
};

//! a point with an optional label (spot heights)
struct Point
{
	std::string layer;
	std::array<double, 3> p{{0, 0, 0}};
	std::string text;       //!< empty = no label
	double textHeight = 0.25; //!< (m)
};

//! a 3D face (triangle: the 4th corner = the 3rd) - solids (poles, pipes) as meshes of faces
struct Face
{
	std::string layer;
	std::array<std::array<double, 3>, 4> p{};
};

struct Layer
{
	std::string name;
	int color = 7; //!< AutoCAD colour index
	//! dashed line type; its polylines are written as LINE entities (a 3D polyline is always drawn solid)
	bool dashed = false;
};

struct Options
{
	bool flat = false;    //!< 2D plan: every vertex at Z = flatZ, vertical elements dropped
	double flatZ = 0.0;
	int decimals = 4;
	double snap = 0.0;    //!< > 0: polyline ends closer than this are joined into one point (clean topology)
};

//! joins polyline ends closer than `tol` (cluster average) and moves ends lying within `tol` of
//! another polyline onto it (T-junctions); returns the number of moved ends
size_t snapEnds(std::vector<Polyline>& lines, double tol);

//! the whole DXF file as text; layers used by the polylines but not listed get colour 7
std::string build(const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt, const std::vector<Point>& points = {},
                  const std::vector<Face>& faces = {});

//! build() written to a file (the plugin writes through QFile instead: Unicode paths on Windows)
bool write(const std::string& path, const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt, std::string& error,
           const std::vector<Point>& points = {});

} // namespace edgedxf
