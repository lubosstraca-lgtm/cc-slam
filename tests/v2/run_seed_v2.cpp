// V2: "line not found" at the clicks (reported on real data) - clicks off the line (on the kerb top, beside the
// paint, on the road) and sparse clouds (2.5 and 4 cm spacing, as 4 m and more from the trajectory)
#include "TraceV2.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
using edgecore::Vertex;
struct Cloud
{
	std::vector<float> xyz, in;
	std::vector<uint8_t> rgb;
	void add(double x, double y, double z, double i, int c)
	{
		xyz.insert(xyz.end(), {float(x), float(y), float(z)});
		in.push_back(float(i));
		rgb.insert(rgb.end(), {uint8_t(c), uint8_t(c), uint8_t(c)});
	}
	edgecore::TileSource source() const
	{
		edgecore::TileSource::Access a;
		a.xyz = xyz.data();
		a.n = xyz.size() / 3;
		a.intensity = [this](size_t i) { return in[i]; };
		a.color = [this](size_t i, uint8_t c[3]) { c[0] = rgb[3 * i], c[1] = rgb[3 * i + 1], c[2] = rgb[3 * i + 2]; };
		return edgecore::TileSource(a, 0.01, 6.0);
	}
};
static int run(double h, double nzs, double limit)
{
	int fails = 0;
	std::mt19937 rng(7);
	std::normal_distribution<double> nz(0, nzs), ni(0, 6);
	std::uniform_real_distribution<double> U(-0.5, 0.5);
	Cloud K, M;
	for (double x = 0; x <= 12; x += h)
	{
		for (double y = -1.5; y <= 0; y += h)
			K.add(x + U(rng) * h, y + U(rng) * h, nz(rng), 30 + ni(rng), 60);
		for (double z = 0; z <= 0.14; z += h)
			K.add(x + U(rng) * h, nz(rng), z, 60 + ni(rng), 150);
		for (double y = 0; y <= 1.5; y += h)
			K.add(x + U(rng) * h, y + U(rng) * h, 0.14 + nz(rng), 60 + ni(rng), 150);
		for (double y = -1.5; y <= 1.5; y += h)
		{
			const bool paint = std::fabs(y) <= 0.06;
			M.add(x + U(rng) * h, y + U(rng) * h, nz(rng), (paint ? 120 : 35) + ni(rng), paint ? 230 : 70);
		}
	}
	const auto ks = K.source(), ms = M.source();
	struct Case { const char* name; const edgecore::TileSource* s; v2::Mode m; Vertex a, b; };
	const Case cases[] = {
	    {"kerb, clicks on the foot", &ks, v2::MODE_AUTO, {3, 0.01, 0.0}, {4, 0.0, 0.0}},
	    {"kerb, clicks on the top 4 cm in", &ks, v2::MODE_AUTO, {3, 0.04, 0.14}, {4, 0.05, 0.14}},
	    {"kerb, clicks on the top 10 cm in", &ks, v2::MODE_AUTO, {3, 0.10, 0.14}, {4, 0.09, 0.14}},
	    {"kerb, clicks on the road 5 cm out", &ks, v2::MODE_EDGE, {3, -0.05, 0.0}, {4, -0.05, 0.0}},
	    {"marking, clicks on it", &ms, v2::MODE_MARKING, {3, 0.01, 0}, {4, -0.01, 0}},
	    {"marking, clicks 5 cm beside", &ms, v2::MODE_MARKING, {3, 0.08, 0}, {4, 0.09, 0}},
	    {"marking, auto, short clicks 25 cm", &ms, v2::MODE_AUTO, {3, 0.0, 0}, {3.25, 0.01, 0}},
	};
	for (const Case& c : cases)
	{
		v2::Params p;
		p.mode = c.m;
		v2::Template T = v2::learn(*c.s, c.a, c.b, p);
		v2::Result R;
		if (T.ok)
			R = v2::trace(*c.s, T, c.a, c.b, p);
		double x0 = 1e9, x1 = -1e9, lat = 0;
		for (const auto& s : R.st)
			x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]), lat = std::max(lat, std::hypot(s.pos[1], s.pos[2]));
		const bool ok = R.ok && x0 < 0.05 && x1 > 11.95 && lat < limit;
		printf("%-36s spacing %.3f: learn %-3s trace %-3s %-28s %.2f - %.2f worst %.3f%s\n", c.name, h, T.ok ? "ok" : "NO", R.ok ? "ok" : "NO", R.error.c_str(), x0, x1, lat,
		       ok ? "" : "   !!");
		fails += ok ? 0 : 1;
	}
	return fails;
}

int main()
{
	const int f = run(0.012, 0.003, 0.015) + run(0.025, 0.008, 0.045) + run(0.04, 0.012, 0.055);
	printf(f ? "FAILED (%d)\n" : "OK\n", f);
	return f ? 1 : 0;
}
