// Synthetic checks: an overhead conductor (catenary, visible in two stretches with a gap, a second
// conductor 0.5 m beside it) and a sign board (bright plate on posts).
#include "WireCore.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using edgecore::Vertex;

int main()
{
	int fails = 0;
	std::mt19937 rng(3);
	std::normal_distribution<float> nz(0.f, 0.01f);
	// ------------------------------------------------------------------ wire
	{
		std::vector<float> X, I;
		const double a = 900.0; // catenary parameter
		auto wz = [&](double s) { return 20.0 + a * (std::cosh((s - 10.0) / a) - 1.0); };
		const double dx = std::cos(0.3), dy = std::sin(0.3);
		for (double s = -40; s <= 45; s += 0.02)
		{
			if (s > 5 && s < 13) // not seen
				continue;
			for (double off : {0.0, 0.5})
			{
				const double x = s * dx - off * dy, y = s * dy + off * dx;
				X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(wz(s) + nz(rng))});
				I.push_back(10);
			}
		}
		// ground
		for (double x = -45; x <= 45; x += 0.25)
			for (double y = -20; y <= 20; y += 0.25)
				X.insert(X.end(), {float(x), float(y), 0.f}), I.push_back(10);
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		const Vertex seed = {-20 * dx, -20 * dy, wz(-20)};
		const edgecore::WireResult W = edgecore::traceWire(src, seed);
		double worst = 0, s0 = 1e9, s1 = -1e9;
		for (const Vertex& v : W.curve)
		{
			const double s = v[0] * dx + v[1] * dy, e = -v[0] * dy + v[1] * dx;
			worst = std::max(worst, std::hypot(e, v[2] - wz(s)));
			s0 = std::min(s0, s), s1 = std::max(s1, s);
		}
		const edgecore::Clearance C = edgecore::wireClearance(src, W);
		printf("wire: ok %d span %.1f..%.1f, points %zu, rms %.3f, worst %.3f, lowest z %.2f (true %.2f), clearance %.2f\n", W.ok, s0, s1, W.points, W.rms, worst,
		       W.lowest[2], 20.0, C.minClear);
		if (!W.ok || s0 > -39 || s1 < 44 || worst > 0.03 || std::fabs(W.lowest[2] - 20.0) > 0.03 || std::fabs(C.minClear - 20.0) > 0.05)
			++fails;
	}
	// ------------------------------------------------------------------ sign board
	{
		std::vector<float> X, I;
		// plate 2.0 x 1.2 m, bottom edge at 2.5 m, facing +y rotated by 20 deg; dark lettering inside
		const double c = std::cos(0.35), s = std::sin(0.35);
		for (double u = -1.0; u <= 1.0; u += 0.02)
			for (double v = 2.5; v <= 3.7; v += 0.02)
			{
				X.insert(X.end(), {float(5 + u * c), float(3 + u * s), float(v)});
				const bool letter = std::fabs(u) < 0.6 && std::fabs(v - 3.1) < 0.15 && std::fmod(u + 2, 0.2) < 0.08;
				I.push_back(letter ? 30.f : 250.f);
			}
		for (double z = 0; z < 2.5; z += 0.02) // posts
			for (double u : {-0.6, 0.6})
				X.insert(X.end(), {float(5 + u * c + 0.05), float(3 + u * s - 0.05), float(z)}), I.push_back(40);
		for (double x = 0; x <= 10; x += 0.05)
			for (double y = 0; y <= 6; y += 0.05)
				X.insert(X.end(), {float(x), float(y), 0.f}), I.push_back(20);
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		acc.intensity = [&I](size_t i) { return I[i]; };
		const edgecore::TileSource src(acc, 0.01, 6.0);
		const edgecore::SignBoard B = edgecore::signAt(src, {5 + 0.1 * c, 3 + 0.1 * s, 3.1});
		const std::vector<edgecore::SignBoard> all = edgecore::findSigns(X.data(), I.size(), I.data(), 150.f);
		printf("sign: ok %d %.2f x %.2f m, bottom %.2f top %.2f (true 2.00 x 1.20, 2.50 / 3.70); find all: %zu\n", B.ok, B.width, B.height, B.bottom, B.top, all.size());
		if (!B.ok || std::fabs(B.width - 2.0) > 0.05 || std::fabs(B.height - 1.2) > 0.05 || std::fabs(B.bottom - 2.5) > 0.03 || all.size() != 1)
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails ? 1 : 0;
}
