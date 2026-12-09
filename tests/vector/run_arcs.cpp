// straight + arc + straight (a curb at a corner) -> fitLinesArcs: 3 pieces, arcs within tolerance
#include "EdgeCore.h"
#include "EdgeDxf.h"

#include <cmath>
#include <cstdio>
#include <random>

using edgecore::Vertex;

int main()
{
	int fails = 0;
	std::mt19937 rng(7);
	std::normal_distribution<double> noise(0, 0.002);
	const double R = 4.0, PI = 3.14159265358979;
	// truth: along +x 5 m, left turn (ccw) 90 deg radius 4 around (5, 4), then +y 3 m; rising 2 %
	auto truth = [&](double s, double& x, double& y) {
		const double La = R * PI / 2;
		if (s <= 5)
			x = s, y = 0;
		else if (s <= 5 + La)
		{
			const double a = (s - 5) / R;
			x = 5 + R * std::sin(a), y = R - R * std::cos(a);
		}
		else
			x = 5 + R, y = R + (s - 5 - La);
	};
	const double total = 5 + R * PI / 2 + 3;
	std::vector<Vertex> P;
	for (double s = 0; s <= total + 1e-9; s += 0.1)
	{
		double x, y;
		truth(s, x, y);
		P.push_back({x + noise(rng), y + noise(rng), 0.02 * s + noise(rng)});
	}
	const auto A = edgecore::fitLinesArcs(P, 0.01);
	const auto D = edgecore::densifyArcs(A, false, 0.002);
	// deviation of the densified result from the truth (distance to nearest truth sample)
	double worst = 0;
	for (const Vertex& v : D)
	{
		double best = 1e9;
		for (double s = 0; s <= total; s += 0.002)
		{
			double x, y;
			truth(s, x, y);
			best = std::min(best, std::hypot(v[0] - x, v[1] - y));
		}
		worst = std::max(worst, best);
	}
	int arcs = 0;
	double bulge = 0;
	for (const auto& a : A)
		if (std::fabs(a.bulge) > 1e-6)
			++arcs, bulge = a.bulge;
	printf("arcs: %zu input points -> %zu vertices (%d arcs, bulge %.4f, expected ~%.4f), densified worst %.4f m\n", P.size(), A.size(), arcs, bulge,
	       std::tan(PI / 8), worst);
	if (A.size() > 6 || arcs < 1 || bulge <= 0 || worst > 0.012)
		++fails;
	// reversed: same shape
	const auto Dr = edgecore::densifyArcs(edgecore::reversedArcs(A), false, 0.002);
	double rw = 0;
	for (const Vertex& v : Dr)
	{
		double best = 1e9;
		for (const Vertex& w : D)
			best = std::min(best, std::hypot(v[0] - w[0], v[1] - w[1]));
		rw = std::max(rw, best);
	}
	printf("reversed: worst %.4f m from the forward shape\n", rw);
	if (rw > 0.003)
		++fails;
	// a straight line stays straight
	std::vector<Vertex> S;
	for (double s = 0; s <= 10; s += 0.1)
		S.push_back({s, 0.3 * s + noise(rng), 0});
	const auto As = edgecore::fitLinesArcs(S, 0.01);
	printf("straight: %zu vertices\n", As.size());
	if (As.size() != 2)
		++fails;
	// DXF: arcs as bulges in 2D, densified in 3D
	{
		edgedxf::Polyline L;
		L.layer = "LINIE";
		for (const auto& a : A)
			L.pts.push_back(a.p), L.bulge.push_back(a.bulge);
		edgedxf::Options o2;
		o2.flat = true;
		const std::string flat = edgedxf::build({L}, {}, o2);
		const std::string d3 = edgedxf::build({L}, {}, edgedxf::Options{});
		size_t v2 = 0, v3 = 0, b2 = 0;
		for (size_t pos = 0; (pos = flat.find("VERTEX", pos)) != std::string::npos; ++pos)
			++v2;
		for (size_t pos = 0; (pos = d3.find("VERTEX", pos)) != std::string::npos; ++pos)
			++v3;
		for (size_t pos = 0; (pos = flat.find("\n42\n", pos)) != std::string::npos; ++pos)
			++b2;
		printf("dxf: 2D %zu vertices with %zu bulges, 3D %zu vertices (densified)\n", v2, b2, v3);
		if (v2 != A.size() || b2 != size_t(arcs) || v3 <= A.size())
			++fails;
	}
	// 3D faces (solids): written in 3D, left out of a 2D plan
	{
		edgedxf::Face F;
		F.layer = "STLPY";
		F.p = {{{0, 0, 0}, {1, 0, 0}, {1, 0, 2}, {1, 0, 2}}};
		const std::string d3 = edgedxf::build({}, {}, edgedxf::Options{}, {}, {F, F});
		edgedxf::Options o2;
		o2.flat = true;
		const std::string flat = edgedxf::build({}, {}, o2, {}, {F});
		size_t n3 = 0;
		for (size_t pos = 0; (pos = d3.find("3DFACE", pos)) != std::string::npos; ++pos)
			++n3;
		printf("dxf: %zu 3DFACE in 3D, %s in 2D, layer STLPY %s\n", n3, flat.find("3DFACE") == std::string::npos ? "none" : "some",
		       d3.find("\nSTLPY\n") != std::string::npos ? "listed" : "missing");
		if (n3 != 2 || flat.find("3DFACE") != std::string::npos || d3.find("\nSTLPY\n") == std::string::npos)
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails;
}
