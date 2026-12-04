// dxf2dgn <seed.dgn> <in.dxf> <out.dgn> [LAYER=level ...] - the plugins' DXF -> DGN V8 conversion from the command line
#include "DxfDgn.h"
#include "zip.h"

#include <cstdio>
#include <string>

int main(int argc, char** argv)
{
	using namespace slamkit::dgn;
	if (argc < 4)
	{
		std::fprintf(stderr, "usage: dxf2dgn seed.dgn in.dxf out.dgn [LAYER=level ...]\n");
		return 2;
	}
	SeedWriter w;
	if (!w.open(argv[1], zDeflate, zInflate))
		return std::fprintf(stderr, "seed: %s\n", w.error().c_str()), 1;
	DxfData d;
	std::string err;
	if (!readDxf(argv[2], d, &err))
		return std::fprintf(stderr, "dxf: %s\n", err.c_str()), 1;
	ConvertOptions o;
	for (int k = 4; k < argc; ++k)
	{
		const std::string a = argv[k];
		const size_t eq = a.find('=');
		if (eq != std::string::npos)
			o.levelOf[upperAscii(a.substr(0, eq))] = a.substr(eq + 1);
	}
	ConvertReport rep;
	dxfToDgn(d, w, o, rep);
	if (!w.save(argv[3]))
		return std::fprintf(stderr, "save: %s\n", w.error().c_str()), 1;
	std::printf("%zu elements, %zu new levels\n", rep.elements, rep.newLevels.size());
	for (const auto& kv : rep.perLevel)
		std::printf("  %s: %zu\n", kv.first.c_str(), kv.second);
	return 0;
}
