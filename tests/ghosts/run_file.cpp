// Runs the whole ghost workflow on a binary dump (not in CI, the data is not in the repo):
//   uint64 n, m; float xyz[n*3]; double time[n]; double trajTime[m]; double trajXYZ[m*3]
// usage: run_file dump.bin ax ay az bx by bz su sv sz [buffer]
//   a, b = two clicks on the wall (vertical plane), s = a click inside the mirror (3D point)
#include "GhostCore.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>

int main(int argc, char** argv)
{
	if (argc < 11)
	{
		std::fprintf(stderr, "usage: run_file dump.bin ax ay az bx by bz sx sy sz [buffer]\n");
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

	double a[3], b[3], s[3];
	for (int d = 0; d < 3; ++d)
	{
		a[d] = std::atof(argv[2 + d]);
		b[d] = std::atof(argv[5 + d]);
		s[d] = std::atof(argv[8 + d]);
	}
	const double buffer = argc > 11 ? std::atof(argv[11]) : 0.05;
	ghost::Plane pl;
	if (!ghost::Plane::vertical(a, b, pl))
		return 1;

	auto t0 = std::chrono::steady_clock::now();
	ghost::MapParams mp;
	mp.uMin = -4, mp.uMax = 4, mp.vMin = -4, mp.vMax = 4;
	ghost::CrossMap map;
	if (!ghost::computeMap(in, pl, mp, map))
		return 1;
	auto t1 = std::chrono::steady_clock::now();
	std::printf("map %dx%d posed %llu noPose %llu crossings +n %llu -n %llu (%.2f s)\n", map.nu, map.nv, (unsigned long long)map.posed,
	            (unsigned long long)map.noPose, (unsigned long long)map.crossings[0], (unsigned long long)map.crossings[1],
	            std::chrono::duration<double>(t1 - t0).count());

	double su, sv;
	pl.toUV(s, su, sv);
	int bestSide = -1;
	ghost::Polygon poly;
	for (int side = 0; side < 2; ++side)
	{
		ghost::Polygon p = ghost::autoRegion(map, side, su, sv, 0.2, std::getenv("RECT") != nullptr);
		const auto sums = ghost::polygonSums(map, p);
		std::printf("auto region side %d: %zu vertices, crossings inside +n %llu -n %llu\n", side, p.size(), (unsigned long long)sums[0],
		            (unsigned long long)sums[1]);
		if (!p.empty() && (bestSide < 0 || sums[size_t(side)] > ghost::polygonSums(map, poly)[size_t(bestSide)]))
			bestSide = side, poly = p;
	}
	if (poly.empty())
	{
		std::printf("no region\n");
		return 1;
	}
	double umin = 1e9, umax = -1e9, vmin = 1e9, vmax = -1e9;
	for (const auto& q : poly)
		umin = std::min(umin, q[0]), umax = std::max(umax, q[0]), vmin = std::min(vmin, q[1]), vmax = std::max(vmax, q[1]);
	std::printf("region side %d: u %.3f..%.3f (%.2f m)  v %.3f..%.3f (%.2f m)\n", bestSide, umin, umax, umax - umin, vmin, vmax, vmax - vmin);
	for (const auto& q : poly)
	{
		double X[3];
		pl.fromUV(q[0], q[1], X);
		std::printf("  vertex %.3f %.3f %.3f\n", X[0], X[1], X[2]);
	}

	ghost::FilterParams fp;
	fp.buffer = buffer;
	fp.side = ghost::dominantSide(map, poly);
	ghost::FilterResult res;
	t0 = std::chrono::steady_clock::now();
	if (!ghost::filterGhosts(in, pl, poly, fp, res))
		return 1;
	t1 = std::chrono::steady_clock::now();
	std::printf("ghosts %zu (side %d), depth median %.2f max %.2f (%.2f s)\n", res.ghosts.size(), fp.side, res.depthMedian, res.depthMax,
	            std::chrono::duration<double>(t1 - t0).count());
	if (argc > 12)
	{
		std::ofstream o(argv[12], std::ios::binary);
		o.write(reinterpret_cast<const char*>(res.ghosts.data()), std::streamsize(res.ghosts.size() * sizeof(uint32_t)));
	}
	return 0;
}
