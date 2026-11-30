#include "EdgeCore.h"
#include <chrono>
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
int main(int, char** argv)
{
	auto xyz = readAll<float>(argv[1]);
	auto nrm = readAll<float>(argv[2]);
	edgecore::Index idx;
	idx.build(xyz.data(), nrm.data(), xyz.size() / 3, float(atof(argv[3])));
	edgecore::Segmentation seg;
	edgecore::segment(idx, edgecore::GrowParams{}, seg);
	float c[3] = {float(atof(argv[4])), float(atof(argv[5])), float(atof(argv[6]))};
	auto t0 = std::chrono::steady_clock::now();
	auto R = edgecore::roomFromClick(idx, seg, c, edgecore::RoomParams{});
	auto t1 = std::chrono::steady_clock::now();
	printf("regions %zu, room ok=%d %s walls=%zu ceiling=%d (%.2f s)\n", seg.regionCount(), R.ok, R.error.c_str(), R.walls.size(), R.ceiling.ok,
	       std::chrono::duration<double>(t1 - t0).count());
	for (size_t i = 0; i < R.shape.bottom.size(); ++i)
		printf("  corner %.3f %.3f %.3f  angle %.1f  side %.3f\n", R.shape.bottom[i][0], R.shape.bottom[i][1], R.shape.bottom[i][2], R.shape.cornerAnglesDeg[i], R.shape.sideLengths[i]);
	for (auto& v : R.shape.top)
		printf("  top %.3f %.3f %.3f\n", v[0], v[1], v[2]);
}
