// X-ray export: tiled TIFF / BigTIFF writer (classic and big, partial last tiles, missing tiles)
#include "TiledTiff.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static int check(bool big, const char* path)
{
	xraytiff::TiledTiffWriter w;
	if (!w.open(path, 1000, 700, 256, {}, big))
	{
		std::printf("FAIL open %s\n", w.error().c_str());
		return 1;
	}
	w.setGeo(-404000.0, -1188000.0, 0.01);
	std::vector<uint8_t> t(256 * 256 * 3);
	for (uint32_t ty = 0; ty < w.tilesY(); ++ty)
		for (uint32_t tx = 0; tx < w.tilesX(); ++tx)
		{
			if (tx == 1 && ty == 1)
				continue; // a missing tile stays empty
			for (size_t i = 0; i < 256 * 256; ++i)
				t[3 * i] = uint8_t(tx * 40), t[3 * i + 1] = uint8_t(ty * 60), t[3 * i + 2] = uint8_t(i % 251);
			if (!w.writeTile(tx, ty, t.data()))
			{
				std::printf("FAIL tile %s\n", w.error().c_str());
				return 1;
			}
		}
	if (!w.close() || w.isBig() != big)
	{
		std::printf("FAIL close %s\n", w.error().c_str());
		return 1;
	}
	FILE* f = std::fopen(path, "rb");
	unsigned char h[4] = {0, 0, 0, 0};
	const size_t got = f ? std::fread(h, 1, 4, f) : 0;
	if (f)
		std::fclose(f);
	if (got != 4 || h[0] != 'I' || h[2] != (big ? 43 : 42))
	{
		std::printf("FAIL header\n");
		return 1;
	}
	return 0;
}

int main(int argc, char** argv)
{
	const std::string dir = argc > 1 ? argv[1] : "/tmp";
	if (check(false, (dir + "/xray_classic.tif").c_str()) || check(true, (dir + "/xray_big.tif").c_str()))
		return 1;
	std::printf("tiled TIFF / BigTIFF - OK\n");
	return 0;
}
