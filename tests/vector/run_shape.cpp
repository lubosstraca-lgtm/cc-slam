// run_shape xyz.f32 n.f32 spacing  then groups of 3 coords (seeds); planes classified by |nz|
#include "EdgeCore.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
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
	std::vector<edgecore::Plane> planes;
	for (int k = 4; k + 2 < argc; k += 3)
	{
		float s[3] = {float(atof(argv[k])), float(atof(argv[k + 1])), float(atof(argv[k + 2]))};
		planes.push_back(edgecore::growPlane(idx, s, edgecore::GrowParams{}));
		auto& P = planes.back();
		float mn[3] = {1e9f, 1e9f, 1e9f}, mx[3] = {-1e9f, -1e9f, -1e9f};
		for (uint32_t j : P.members)
			for (int d = 0; d < 3; ++d)
				mn[d] = std::min(mn[d], idx.xyz()[3 * j + d]), mx[d] = std::max(mx[d], idx.xyz()[3 * j + d]);
		std::cout << "bbox " << mn[0] << " " << mn[1] << " " << mn[2] << " .. " << mx[0] << " " << mx[1] << " " << mx[2] << "  ";
		std::cout << "plane ok=" << P.ok << " n=" << P.members.size() << " normal=(" << P.n[0] << "," << P.n[1] << "," << P.n[2] << ") rms_mm=" << P.rms * 1000 << "\n";
	}
	const edgecore::Plane *base = nullptr, *top = nullptr;
	std::vector<const edgecore::Plane*> sides;
	for (auto& P : planes)
		if (std::fabs(P.n[2]) > 0.866)
			(!base ? base : top) = &P;
		else
			sides.push_back(&P);
	if (top && top->c[2] < base->c[2])
		std::swap(base, top);
	auto S = edgecore::closedShape(sides, *base, top, std::getenv("CLICKORDER") == nullptr);
	std::cout << "shape ok=" << S.ok << " " << S.error << " area=" << S.area << " perim=" << S.perimeter << "\n";
	for (size_t i = 0; i < S.bottom.size(); ++i)
		std::cout << "  corner " << S.bottom[i][0] << " " << S.bottom[i][1] << " " << S.bottom[i][2] << "  angle " << S.cornerAnglesDeg[i] << "  side " << S.sideLengths[i] << "\n";
	for (auto& v : S.top)
		std::cout << "  top " << v[0] << " " << v[1] << " " << v[2] << "\n";
}
