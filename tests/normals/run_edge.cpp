// standalone test: run_edge xyz.f32 normals.f32 spacing  ax ay az  bx by bz
#include "EdgeCore.h"
#include <chrono>
#include <cstdio>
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
	float sp = float(atof(argv[3]));
	auto t0 = std::chrono::steady_clock::now();
	edgecore::Index idx;
	if (!idx.build(xyz.data(), nrm.data(), xyz.size() / 3, sp)) { std::cout << "build failed\n"; return 1; }
	auto t1 = std::chrono::steady_clock::now();
	std::cout << "index " << std::chrono::duration<double>(t1 - t0).count() << " s, n=" << idx.size() << "\n";
	edgecore::GrowParams gp;
	edgecore::EdgeParams ep;
	edgecore::TraceParams tp;
	if (const char* t = std::getenv("TRACE")) // "step,tolerance"
	{
		tp.enabled = true;
		gp.followShape = true;
		sscanf(t, "%f,%f", &tp.step, &tp.tolerance);
	}
	edgecore::Segmentation seg;
	const bool useSeg = std::getenv("SEG") != nullptr;
	if (useSeg)
	{
		auto q0 = std::chrono::steady_clock::now();
		edgecore::segment(idx, gp, seg);
		auto q1 = std::chrono::steady_clock::now();
		size_t lab = 0;
		for (int32_t l : seg.label)
			lab += l >= 0;
		std::cout << "segmentation " << std::chrono::duration<double>(q1 - q0).count() << " s, regions " << seg.regionCount() << ", labelled " << lab << "/"
		          << seg.label.size() << "\n";
	}
	for (int k = 4; k + 5 < argc; k += 6)
	{
		float a[3] = {float(atof(argv[k])), float(atof(argv[k + 1])), float(atof(argv[k + 2]))};
		float b[3] = {float(atof(argv[k + 3])), float(atof(argv[k + 4])), float(atof(argv[k + 5]))};
		auto s0 = std::chrono::steady_clock::now();
		auto A = useSeg ? edgecore::planeFromRegion(idx, seg, edgecore::regionAt(idx, seg, a), a, 0) : edgecore::growPlane(idx, a, gp);
		auto B = useSeg ? edgecore::planeFromRegion(idx, seg, edgecore::regionAt(idx, seg, b), b, 0) : edgecore::growPlane(idx, b, gp);
		auto E = edgecore::intersect(idx, A, B, ep, tp);
		auto s1 = std::chrono::steady_clock::now();
		std::cout << "pair " << (k - 4) / 6 << ": " << std::chrono::duration<double>(s1 - s0).count() << " s\n";
		for (auto* P : {&A, &B})
			std::cout << "  plane ok=" << P->ok << " " << P->error << " n=" << P->members.size() << " normal=(" << P->n[0] << "," << P->n[1] << "," << P->n[2]
			          << ") c=(" << P->c[0] << "," << P->c[1] << "," << P->c[2] << ") rms_mm=" << P->rms * 1000 << "\n";
		std::cout << "  edge ok=" << E.ok << " " << E.error << " angle=" << E.angleDeg << " dir=(" << E.dir[0] << "," << E.dir[1] << "," << E.dir[2] << ") pt=("
		          << E.point[0] << "," << E.point[1] << "," << E.point[2] << ")\n";
		for (auto& s : E.segments)
			std::cout << "   seg " << s.a[0] << " " << s.a[1] << " " << s.a[2] << " -> " << s.b[0] << " " << s.b[1] << " " << s.b[2] << " len=" << s.length() << "\n";
		if (tp.enabled)
		{
			std::cout << "  traced: stations " << E.stationsOk << "/" << E.stations << " maxDev_mm=" << E.maxDeviation * 1000 << "\n";
			for (auto& L : E.lines)
			{
				std::cout << "   line " << L.size() << " vertices:";
				for (auto& v : L)
					std::cout << " (" << v[0] << "," << v[1] << "," << v[2] << ")";
				std::cout << "\n";
			}
		}
		std::ofstream m("edge_members_" + std::to_string((k - 4) / 6) + ".u32", std::ios::binary);
		uint32_t na = uint32_t(A.members.size());
		m.write(reinterpret_cast<char*>(&na), 4);
		m.write(reinterpret_cast<char*>(A.members.data()), A.members.size() * 4);
		m.write(reinterpret_cast<char*>(B.members.data()), B.members.size() * 4);
	}
	return 0;
}
