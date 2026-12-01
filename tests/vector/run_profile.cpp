// drawn (vector) profiles: a kerb lowered at a driveway traced with a variable height, text and
// DXF round trips
#include "ProfileCore.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>

using edgecore::Vertex;

int main()
{
	int fails = 0;
	std::mt19937 rng(5);
	std::normal_distribution<float> noise(0.f, 0.003f);
	// ---- cloud: road (y < 0), kerb face at y = 0, sidewalk at the kerb height; lowered 8 - 12 m
	auto curbH = [](double x) { return x < 8 ? 0.14 : (x < 9 ? 0.14 - 0.11 * (x - 8) : (x < 11 ? 0.03 : (x < 12 ? 0.03 + 0.11 * (x - 11) : 0.14))); };
	std::vector<float> X;
	const double h = 0.012;
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x) + noise(rng), float(y) + noise(rng), float(z) + noise(rng)}); };
	for (double x = -0.5; x <= 18; x += h)
	{
		const double H = curbH(x);
		for (double w = 0.005; w <= 1.5; w += h)
			add(x, -w, 0);
		for (double z = 0; z <= H; z += h)
			add(x, 0, z);
		for (double w = 0.0; w <= 1.2; w += h)
			add(x, w, H);
	}
	edgecore::TileSource::Access acc;
	acc.xyz = X.data();
	acc.n = X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);

	// ---- profile: road, face, top; the top (vertices 2, 3) moves up / down within -13 / +5 cm
	edgecore::VecProfile P;
	P.name = "obrubnik";
	P.v = {{-0.30, 0.0, false, 0}, {0.0, 0.0, true, 0}, {0.0, 0.14, true, 1}, {0.30, 0.14, false, 1}};
	edgecore::VecGroup g;
	g.dyMin = -0.13, g.dyMax = 0.05;
	g.name = "vyska";
	P.groups = {g};
	{
		edgecore::VecProfile Q;
		const bool ok = edgecore::vecProfileFromText(edgecore::vecProfileToText(P), Q);
		printf("text round trip: %d, vertices %zu, groups %zu, follow %d%d\n", int(ok), Q.v.size(), Q.groups.size(), int(Q.v[1].follow), int(Q.v[2].follow));
		if (!ok || Q.v.size() != 4 || Q.groups.size() != 1 || std::fabs(Q.groups[0].dyMin + 0.13) > 1e-9 || Q.v[2].group != 1)
			++fails;
	}
	{
		// DXF in millimetres, the origin moved to the lowest-left vertex
		const char* path = "/tmp/slam_profile_test.dxf";
		std::ofstream f(path);
		f << "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n4\n70\n0\n10\n1000\n20\n500\n10\n1300\n20\n500\n10\n1300\n20\n640\n10\n1600\n20\n640\n0\nENDSEC\n0\nEOF\n";
		f.close();
		edgecore::VecProfile D;
		std::string err;
		const bool ok = edgecore::vecProfileFromDxf(path, D, err);
		printf("DXF import: %d (%s), vertices %zu, last (%.3f %.3f)\n", int(ok), err.c_str(), D.v.size(), D.v.empty() ? 0 : D.v.back().x, D.v.empty() ? 0 : D.v.back().y);
		if (!ok || D.v.size() != 4 || std::fabs(D.v.back().x - 0.6) > 1e-6 || std::fabs(D.v.back().y - 0.14) > 1e-6)
			++fails;
	}
	// ---- trace from rough clicks (5 cm off), both ways
	edgecore::VecTraceParams tp;
	const Vertex a = {3.0, 0.05, 0.03}, b = {3.6, 0.04, 0.02};
	const edgecore::VecTraceResult R = edgecore::traceVecProfile(src, P, a, b, true, tp);
	double worstFoot = 0, worstTop = 0, x0 = 1e9, x1 = -1e9;
	if (R.ok)
		for (size_t k = 0; k < R.origin.size(); ++k)
		{
			const Vertex& f = R.lines[0][k];
			const Vertex& t = R.lines[1][k];
			worstFoot = std::max(worstFoot, std::hypot(f[1], f[2]));
			worstTop = std::max(worstTop, std::hypot(t[1], t[2] - curbH(t[0])));
			x0 = std::min(x0, f[0]), x1 = std::max(x1, f[0]);
		}
	printf("kerb profile: ok %d (%s), mirrored %d, placed coverage %.2f, x %.2f - %.2f, length %.2f, stations %zu, worst foot %.4f, worst top %.4f, ends %s / %s\n",
	       int(R.ok), R.error.c_str(), int(R.mirrored), R.placeCoverage, x0, x1, R.length, R.origin.size(), worstFoot, worstTop, R.stopA.c_str(), R.stopB.c_str());
	if (!R.ok || x0 > 0.3 || x1 < 17.3 || worstFoot > 0.012 || worstTop > 0.02)
		++fails;
	// ---- the same kerb clicked the other way round (the profile is found mirrored)
	{
		const edgecore::VecTraceResult M = edgecore::traceVecProfile(src, P, Vertex{12.6, 0.0, 0.1}, Vertex{12.0, 0.0, 0.1}, false, tp);
		double worst = 0;
		for (size_t k = 0; M.ok && k < M.origin.size(); ++k)
			worst = std::max(worst, std::hypot(M.lines[1][k][1], M.lines[1][k][2] - curbH(M.lines[1][k][0])));
		printf("kerb reversed: ok %d, mirrored %d, length %.2f, worst top %.4f\n", int(M.ok), int(M.mirrored), M.length, worst);
		if (!M.ok || M.mirrored == R.mirrored || M.length < 11 || worst > 0.02)
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails ? 1 : 0;
}
