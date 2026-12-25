// V2: a drawn profile followed as one object - a kerb (road, face, top; the top lowered at a
// driveway by a vertex group), ending at 17.3 m, hidden over 5 - 6.5 m (a parked trailer), step 1 m.
// Checked: both ends, the whole profile at every station, the lowered top, the hidden stretch.
#include "TraceV2.h"

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

using edgecore::Vertex;

int main(int argc, char** argv)
{
	int fails = 0;
	std::mt19937 rng(argc > 1 ? unsigned(atoi(argv[1])) : 5u);
	std::normal_distribution<float> noise(0.f, 0.003f);
	auto curbH = [](double x) { return x < 8 ? 0.14 : (x < 9 ? 0.14 - 0.11 * (x - 8) : (x < 11 ? 0.03 : (x < 12 ? 0.03 + 0.11 * (x - 11) : 0.14))); };
	const double xEnd = 17.3;
	std::vector<float> X;
	const double h = 0.012;
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x) + noise(rng), float(y) + noise(rng), float(z) + noise(rng)}); };
	for (double x = -0.5; x <= 20; x += h)
	{
		const bool hidden = x > 5.0 && x < 6.5;
		for (double w = 0.005; w <= 1.5; w += h)
			if (!(hidden && w < 0.8))
				add(x, -w, 0);
		if (x > xEnd)
		{
			for (double w = 0.0; w <= 1.2; w += h) // beyond the kerb: the road goes on, flat
				add(x, w, 0);
			continue;
		}
		const double H = curbH(x);
		if (!hidden)
			for (double z = 0; z <= H; z += h)
				add(x, 0, z);
		for (double w = 0.0; w <= 1.2; w += h)
			if (!(hidden && w < 0.6))
				add(x, w, H);
	}
	edgecore::TileSource::Access acc;
	acc.xyz = X.data();
	acc.n = X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);

	edgecore::VecProfile P;
	P.name = "obrubnik";
	P.v = {{-0.30, 0.0, false, 0}, {0.0, 0.0, true, 0}, {0.0, 0.14, true, 1}, {0.30, 0.14, false, 1}};
	edgecore::VecGroup g;
	g.dyMin = -0.13, g.dyMax = 0.05;
	P.groups = {g};

	const Vertex a = {3.0, 0.05, 0.03}, b = {3.6, 0.04, 0.02};
	v2::Params p;
	p.stepMax = 1.0;
	p.minConf = 0.4;
	p.maxGap = 3.0;
	const v2::ProfileResult R = v2::traceProfile(src, P, a, b, p);
	double x0 = 1e9, x1 = -1e9, worstFoot = 0, worstTop = 0, worstOuter = 0;
	bool all = R.ok;
	for (size_t k = 0; k < R.st.size(); ++k)
	{
		const auto& S = R.section[k];
		all = all && S.size() == P.v.size();
		if (S.size() != 4)
			continue;
		x0 = std::min(x0, S[1][0]), x1 = std::max(x1, S[1][0]);
		if (R.st[k].bridged)
			continue;
		worstFoot = std::max(worstFoot, std::hypot(S[1][1], S[1][2]));
		worstTop = std::max(worstTop, std::hypot(S[2][1], S[2][2] - curbH(S[2][0])));
		// the outer vertices: road 30 cm out, sidewalk 30 cm in, at their heights
		worstOuter = std::max({worstOuter, std::hypot(S[0][1] + 0.30, S[0][2]), std::hypot(S[3][1] - 0.30, S[3][2] - curbH(S[3][0]))});
	}
	// the lowered stretch (driveway 8 - 12 m, only 3 cm high) must be fitted, not bridged
	int bridgedLow = 0;
	for (size_t k = 0; k < R.st.size(); ++k)
		if (R.st[k].bridged && R.st[k].pos[0] > 8.2 && R.st[k].pos[0] < 11.8)
			++bridgedLow;
	printf("lowered kerb (driveway): bridged stations %d\n", bridgedLow);
	if (bridgedLow)
		++fails;
	printf("V2 kerb profile, step 1 m: ok %d (%s), mirrored %d, x %.3f - %.3f (data -0.50 - %.2f), stations %zu, sections %zu,\n"
	       "   whole profile at every station %d, worst foot %.4f, top %.4f, outer vertices %.4f, ends %s / %s\n",
	       int(R.ok), R.error.c_str(), int(R.mirrored), x0, x1, xEnd, R.st.size(), R.probes, int(all), worstFoot, worstTop, worstOuter, R.stopBack.c_str(), R.stopFront.c_str());
	if (!(R.ok && all && x0 < -0.45 && std::fabs(x1 - xEnd) < 0.03 && worstFoot < 0.015 && worstTop < 0.02 && worstOuter < 0.03))
	{
		printf("   !! profile V2\n");
		++fails;
	}
	// continuation by a click: no jumps, so it stops at the hidden stretch; a click beyond it continues,
	// a click 1.5 m off the kerb is refused
	{
		v2::Params q = p;
		q.maxGap = 0.3;
		const v2::ProfileResult A = v2::traceProfile(src, P, a, b, q);
		double e0 = -1e9;
		for (const auto& s : A.st)
			e0 = std::max(e0, s.pos[0]);
		std::string why1, why2;
		const v2::ProfileResult Bad = v2::extendProfile(src, A, Vertex{7.5, 1.5, 0.14}, true, q, 0.015, why1);
		const v2::ProfileResult C = v2::extendProfile(src, A, Vertex{7.0, 0.02, 0.01}, true, q, 0.015, why2);
		double e1 = -1e9, gapFrom = 1e9;
		bool allC = C.ok;
		for (size_t k = 0; k < C.st.size(); ++k)
		{
			e1 = std::max(e1, C.st[k].pos[0]), allC = allC && C.section[k].size() == P.v.size();
			if (C.st[k].pos[0] > e0 + 0.1)
				gapFrom = std::min(gapFrom, C.st[k].pos[0]);
		}
		printf("continuation: stopped at %.2f; click beside: ok %d (%s); click at 7.0 beyond the hidden part (5 - 6.5): ok %d, new part %.3f - %.3f, pieces %d\n", e0,
		       int(Bad.ok), why1.c_str(), int(C.ok), gapFrom, e1, C.pieces);
		if (!(e0 < 5.2 && !Bad.ok && C.ok && allC && std::fabs(e1 - xEnd) < 0.03 && gapFrom < 6.6))
		{
			printf("   !! profile continuation\n");
			++fails;
		}
	}
	// V1 for comparison, the same step
	{
		edgecore::VecTraceParams tp;
		tp.step = 1.0;
		const edgecore::VecTraceResult V = edgecore::traceVecProfile(src, P, a, b, true, tp);
		double v0 = 1e9, v1 = -1e9;
		for (const Vertex& o : V.lines.empty() ? std::vector<Vertex>{} : V.lines[0])
			v0 = std::min(v0, o[0]), v1 = std::max(v1, o[0]);
		printf("   V1 for comparison (step 1 m): ok %d, x %.3f - %.3f, lines %zu (only the followed vertices), ends %s / %s\n", int(V.ok), v0, v1, V.lines.size(),
		       V.stopA.c_str(), V.stopB.c_str());
	}
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
