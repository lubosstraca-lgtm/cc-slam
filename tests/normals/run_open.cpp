#include "EdgeCore.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>
template <class T> std::vector<T> readAll(const char* f)
{
	std::ifstream s(f, std::ios::binary | std::ios::ate);
	size_t sz = size_t(s.tellg());
	s.seekg(0);
	std::vector<T> v(sz / sizeof(T));
	s.read(reinterpret_cast<char*>(v.data()), sz);
	return v;
}
int main(int argc, char** argv)
{
	auto xyz = readAll<float>(argv[1]);
	auto nrm = readAll<float>(argv[2]);
	edgecore::Index idx;
	idx.build(xyz.data(), nrm.data(), xyz.size() / 3, float(atof(argv[3])));
	for (int k = 4; k + 2 < argc; k += 3)
	{
		float c[3] = {float(atof(argv[k])), float(atof(argv[k + 1])), float(atof(argv[k + 2]))};
		auto W = edgecore::growPlane(idx, c, edgecore::GrowParams{});
		auto O = edgecore::findOpenings(idx, W, edgecore::OpeningParams{});
		printf("wall at (%.2f %.2f %.2f): %zu pts, ok=%d %s, openings %zu (holes %d: small %d border %d shape %d shadow %d)\n", c[0], c[1], c[2], W.members.size(), O.ok, O.error.c_str(), O.list.size(), O.holes, O.rejSmall, O.rejBorder, O.rejShape, O.rejShadow);
		for (auto& o : O.list)
			printf("   %s w=%.3f h=%.3f sill=%.3f behind=%.2f%s  corner0 (%.3f %.3f %.3f) corner2 (%.3f %.3f %.3f)\n", o.door ? "door  " : "window", o.width, o.height, o.sill,
			       o.behindShare, o.uncertain ? " (?)" : "", o.corners[0][0], o.corners[0][1], o.corners[0][2], o.corners[2][0], o.corners[2][1], o.corners[2][2]);
	}
}
