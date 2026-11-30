// Runs the whole ghost workflow on a binary dump (not in CI, the data is not in the repo):
//   uint64 n, m; float xyz[n*3]; double time[n]; double trajTime[m]; double trajXYZ[m*3]
// usage: run_file dump.bin ax ay bx by [growRadius] [out.u32]
//   a, b = a rough line along the wall in plan view (the plane is snapped to the wall),
//   all suggested mirrors are filtered (clean-up when growRadius > 0)
#include "GhostCore.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>

namespace
{
double secondsSince(std::chrono::steady_clock::time_point t0)
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
} // namespace

int main(int argc, char** argv)
{
	if (argc < 6)
	{
		std::fprintf(stderr, "usage: run_file dump.bin ax ay bx by [growRadius] [out.u32]\n");
		return 2;
	}
	std::ifstream f(argv[1], std::ios::binary);
	uint64_t nm[2];
	f.read(reinterpret_cast<char*>(nm), sizeof(nm));
	const size_t n = nm[0], m = nm[1];
	std::vector<float> xyz(3 * n);
	std::vector<double> t(n), tt(m), txyz(3 * m);
	f.read(reinterpret_cast<char*>(xyz.data()), std::streamsize(xyz.size() * sizeof(float)));
	f.read(reinterpret_cast<char*>(t.data()), std::streamsize(t.size() * sizeof(double)));
	f.read(reinterpret_cast<char*>(tt.data()), std::streamsize(tt.size() * sizeof(double)));
	f.read(reinterpret_cast<char*>(txyz.data()), std::streamsize(txyz.size() * sizeof(double)));
	if (!f)
	{
		std::fprintf(stderr, "read failed\n");
		return 1;
	}
	ghost::Trajectory T;
	for (size_t i = 0; i < m; ++i)
	{
		T.t.push_back(tt[i]);
		T.x.push_back(txyz[3 * i]);
		T.y.push_back(txyz[3 * i + 1]);
		T.z.push_back(txyz[3 * i + 2]);
	}
	if (!T.prepare())
		return 1;
	ghost::Input in;
	in.xyz = xyz.data();
	in.n = n;
	in.time = [&t](size_t i) { return t[i]; };
	in.traj = &T;

	const double a[3] = {std::atof(argv[2]), std::atof(argv[3]), 0.0}, b[3] = {std::atof(argv[4]), std::atof(argv[5]), 0.0};
	const double grow = argc > 6 ? std::atof(argv[6]) : 0.0;

	auto t0 = std::chrono::steady_clock::now();
	ghost::Plane pl;
	ghost::SnapInfo si;
	if (!ghost::snapVerticalPlane(xyz.data(), n, a, b, 0.3, 8.0, pl, si))
		return 1;
	std::printf("snap: %s offset %.3f m angle %.2f deg, band %llu, face %llu (%.2f s)\n", si.snapped ? "yes" : "no", si.offset, si.angleDeg,
	            (unsigned long long)si.bandPoints, (unsigned long long)si.facePoints, secondsSince(t0));
	std::printf("plane o %.3f %.3f n %.4f %.4f %.4f\n", pl.o[0], pl.o[1], pl.n[0], pl.n[1], pl.n[2]);

	t0 = std::chrono::steady_clock::now();
	ghost::MapParams mp;
	const double half = 0.5 * std::hypot(b[0] - a[0], b[1] - a[1]);
	mp.uMin = -half - 1, mp.uMax = half + 1, mp.vMin = -1, mp.vMax = 4;
	ghost::CrossMap map;
	if (!ghost::computeMap(in, pl, mp, map))
		return 1;
	std::printf("map %dx%d crossings %llu / %llu (%.2f s)\n", map.nu, map.nv, (unsigned long long)map.crossings[0],
	            (unsigned long long)map.crossings[1], secondsSince(t0));

	std::vector<ghost::Suggestion> sug, rej;
	t0 = std::chrono::steady_clock::now();
	if (!ghost::suggestMirrors(in, pl, map, ghost::SuggestParams(), sug, &rej))
		return 1;
	std::printf("suggest (%.2f s)\n", secondsSince(t0));
	std::vector<ghost::Region> regions;
	for (const auto& s : rej)
	{
		double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
		for (const auto& q : s.region.poly)
			u0 = std::min(u0, q[0]), u1 = std::max(u1, q[0]), v0 = std::min(v0, q[1]), v1 = std::max(v1, q[1]);
		std::printf("rejected side %d: u %.2f..%.2f v %.2f..%.2f, crossings %llu, one-sided %.2f, support %.2f (%llu/%llu)\n", s.region.side,
		            u0, u1, v0, v1, (unsigned long long)s.crossings, s.oneSided, s.support, (unsigned long long)s.informative, (unsigned long long)s.samples);
	}
	for (const auto& s : sug)
	{
		double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9;
		for (const auto& q : s.region.poly)
			u0 = std::min(u0, q[0]), u1 = std::max(u1, q[0]), v0 = std::min(v0, q[1]), v1 = std::max(v1, q[1]);
		double c[3];
		pl.fromUV(0.5 * (u0 + u1), 0.5 * (v0 + v1), c);
		std::printf("MIRROR side %d: u %.2f..%.2f v %.2f..%.2f (%.2f x %.2f m), center %.3f %.3f %.3f, crossings %llu, one-sided %.2f, support %.2f\n",
		            s.region.side, u0, u1, v0, v1, u1 - u0, v1 - v0, c[0], c[1], c[2], (unsigned long long)s.crossings, s.oneSided, s.support);
		regions.push_back(s.region);
	}
	if (regions.empty())
	{
		std::printf("no suggestion\n");
		return 1;
	}
	ghost::FilterParams fp;
	fp.growRadius = grow;
	if (std::getenv("MARGIN"))
		fp.growMargin = std::atof(std::getenv("MARGIN"));
	ghost::FilterResult res;
	t0 = std::chrono::steady_clock::now();
	if (!ghost::filterRegions(in, pl, regions, fp, res))
		return 1;
	uint64_t grown = 0;
	for (uint64_t g : res.grownPerRegion)
		grown += g;
	std::printf("ghosts %zu (grown %llu) (%.2f s)\n", res.ghosts.size(), (unsigned long long)grown, secondsSince(t0));
	if (argc > 7)
	{
		std::ofstream o(argv[7], std::ios::binary);
		o.write(reinterpret_cast<const char*>(res.ghosts.data()), std::streamsize(res.ghosts.size() * sizeof(uint32_t)));
	}
	return 0;
}
