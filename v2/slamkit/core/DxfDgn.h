#pragma once
// slamkit: DXF (R12 / the subset the SLAM plugins write) -> DGN V8 through a seed (DgnV8.h).
// Entities: LINE, POINT, POLYLINE (2D/3D, bulges as arcs), LWPOLYLINE, CIRCLE, ARC, TEXT, 3DFACE,
// INSERT of blocks (expanded). Every DXF layer goes to a DGN level chosen by the caller: an existing level
// of the seed or a new one (created with the DXF layer color).

#include "DgnV8.h"

#include <map>
#include <string>
#include <vector>

namespace slamkit
{
namespace dgn
{
struct DxfEntity
{
	enum Kind
	{
		Line,     // pts[0..1]
		Point,    // pts[0]
		Poly,     // pts, closed
		Circle,   // pts[0] = center, radius
		Text      // pts[0] = anchor, text, height, rotation (rad), just (DGN code)
	} kind = Line;
	std::string layer; // as in the DXF (case kept)
	int color = 256;   // ACI, 256 = by layer
	std::vector<P3> pts;
	bool closed = false;
	double radius = 0, height = 0, rotation = 0;
	int just = 2;
	std::string text; // UTF-8
};

struct DxfData
{
	std::vector<DxfEntity> entities;
	std::map<std::string, int> layerColor; // layer table: name -> ACI
	//! layers in use with their entity counts, in first-use order
	std::vector<std::pair<std::string, size_t>> layers() const;
};

bool readDxf(const std::string& path, DxfData& out, std::string* error);
bool parseDxf(const std::string& text, DxfData& out, std::string* error);

struct ConvertOptions
{
	//! DXF layer (upper case) -> DGN level name; a layer missing here keeps its own name
	std::map<std::string, std::string> levelOf;
	//! true: explicit DXF colors are kept (ACI index as the DGN color); false: everything by level
	bool colorsFromDxf = false;
};

struct ConvertReport
{
	size_t elements = 0;
	std::vector<std::string> newLevels;
	std::map<std::string, size_t> perLevel;
};

//! writes the entities into the seed writer (call SeedWriter::save afterwards)
void dxfToDgn(const DxfData& dxf, SeedWriter& w, const ConvertOptions& opt, ConvertReport& report);

//! upper-case ASCII (layer keys)
std::string upperAscii(std::string s);
} // namespace dgn
} // namespace slamkit
