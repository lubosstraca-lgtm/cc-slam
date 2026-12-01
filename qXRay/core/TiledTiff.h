#pragma once
// Tiled (Big)TIFF writer for very large RGB rasters, written tile by tile (pure C++17).
// Classic TIFF up to ~3.9 GB of tile data, BigTIFF above (or when forced). Georeference inside the
// file (GeoTIFF ModelPixelScale + ModelTiepoint, PixelIsArea) - no CRS key: the .tfw next to it
// and the CAD / GIS project define the coordinate system.

#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace xraytiff
{
//! compressor of one tile for TIFF compression 8 (Deflate): input bytes -> zlib stream; empty = failed
using Deflate = std::function<std::vector<uint8_t>(const uint8_t* data, size_t size)>;

class TiledTiffWriter
{
public:
	~TiledTiffWriter();
	//! width x height pixels, RGB 8 bit, tiles of `tile` x `tile` (multiple of 16).
	//! deflate: tile compressor (empty = uncompressed). bigTiff: force BigTIFF (otherwise automatic)
	bool open(const std::string& path, uint32_t width, uint32_t height, uint32_t tile = 512, const Deflate& deflate = {},
	          bool bigTiff = false);
	//! the same on a file opened by the caller (e.g. _wfopen for Unicode paths on Windows); takes ownership
	bool open(FILE* f, uint32_t width, uint32_t height, uint32_t tile = 512, const Deflate& deflate = {}, bool bigTiff = false);
	//! georeference: upper-left corner of the upper-left pixel and the pixel size (m)
	void setGeo(double x0, double y0, double pixel);
	//! one tile (column tx, row ty): tile x tile RGB pixels, rows top-down; parts outside the image are ignored
	bool writeTile(uint32_t tx, uint32_t ty, const uint8_t* rgb);
	//! writes the directory and closes the file (tiles never written stay empty)
	bool close();

	uint32_t tilesX() const { return m_tx; }
	uint32_t tilesY() const { return m_ty; }
	uint32_t tileSize() const { return m_tile; }
	bool isBig() const { return m_big; }
	const std::string& error() const { return m_error; }

private:
	bool fail(const std::string& e);
	FILE* m_f = nullptr;
	std::string m_error;
	uint32_t m_w = 0, m_h = 0, m_tile = 512, m_tx = 0, m_ty = 0;
	bool m_big = false;
	Deflate m_deflate;
	std::vector<uint64_t> m_offsets, m_counts;
	uint64_t m_pos = 0;
	double m_geo[3] = {0, 0, 0};
	bool m_hasGeo = false;
};
} // namespace xraytiff
