// arms of poles: a street lamp (curved 2 m arm at the top) and a traction pole (3 m cantilever with a
// stay, contact wire and messenger wire running across the end)
#include "TraceCore.h"
#include "WireCore.h"

#include <cmath>
#include <cstdio>
#include <random>

using edgecore::Vertex;

int main()
{
	std::mt19937 rng(9);
	std::normal_distribution<float> N(0.f, 0.003f);
	std::vector<float> X;
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)}); };
	const double kPi = 3.14159265358979;
	auto pole = [&](double cx, double cy, double r, double h) {
		for (double z = 0; z <= h; z += 0.015)
			for (double a = 0; a < 2 * kPi; a += 0.015 / r)
				add(cx + r * std::cos(a), cy + r * std::sin(a), z);
	};
	// tube from P to Q (radius r)
	auto tube = [&](const Vertex& P, const Vertex& Q, double r) {
		const double L = std::sqrt((Q[0] - P[0]) * (Q[0] - P[0]) + (Q[1] - P[1]) * (Q[1] - P[1]) + (Q[2] - P[2]) * (Q[2] - P[2]));
		const Vertex t = {(Q[0] - P[0]) / L, (Q[1] - P[1]) / L, (Q[2] - P[2]) / L};
		Vertex u = std::fabs(t[2]) < 0.9 ? Vertex{-t[1], t[0], 0} : Vertex{1, 0, 0};
		const double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
		u = {u[0] / ul, u[1] / ul, u[2] / ul};
		const Vertex w = {t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]};
		for (double s = 0; s <= L; s += 0.015)
			for (double a = 0; a < 2 * kPi; a += 0.5)
				add(P[0] + t[0] * s + r * (std::cos(a) * u[0] + std::sin(a) * w[0]), P[1] + t[1] * s + r * (std::cos(a) * u[1] + std::sin(a) * w[1]),
				    P[2] + t[2] * s + r * (std::cos(a) * u[2] + std::sin(a) * w[2]));
	};
	// lamp: pole r 0.1, 8 m; arm 2 m at azimuth 30 deg, rising 0.3 m, lamp head at the end
	pole(0, 0, 0.1, 8.0);
	const double a30 = 30 * kPi / 180;
	Vertex prev = {0.1 * std::cos(a30), 0.1 * std::sin(a30), 7.7};
	for (int k = 1; k <= 10; ++k)
	{
		const double d = 0.1 + 1.9 * k / 10.0;
		const Vertex q = {d * std::cos(a30), d * std::sin(a30), 7.7 + 0.3 * std::sin(0.5 * kPi * k / 10.0)};
		tube(prev, q, 0.04);
		prev = q;
	}
	for (double x = -0.25; x <= 0.25; x += 0.02)
		for (double y = -0.1; y <= 0.1; y += 0.02)
			add(2.0 * std::cos(a30) + x * std::cos(a30) - y * std::sin(a30), 2.0 * std::sin(a30) + x * std::sin(a30) + y * std::cos(a30), 7.95);
	// traction pole at (20, 0): r 0.15, 8.5 m; cantilever to +y, 3 m, 7.2 -> 6.5 m; stay from 8.0 m
	pole(20, 0, 0.15, 8.5);
	tube({20, 0.15, 7.2}, {20, 3.1, 6.5}, 0.03);
	tube({20, 0.15, 8.0}, {20, 2.8, 6.6}, 0.02);
	tube({20, 2.9, 6.5}, {20, 3.2, 5.62}, 0.015); // registration arm down to the contact wire
	// contact wire (z 5.6) and messenger (z 6.9 -> sag) along x, through the cantilever end
	for (double x = -5; x <= 45; x += 0.02)
	{
		add(x, 3.2, 5.6);
		add(x, 3.0, 6.9 - 0.4 * std::sin(kPi * std::fmod(x + 5, 50) / 50));
	}
	edgecore::TileSource::Access acc;
	acc.xyz = X.data();
	acc.n = X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);
	int fails = 0;
	{
		const auto A = edgecore::poleArms(src, {0, 0, 0}, {0, 0, 8.0}, 0.1);
		printf("lamp: %zu arm(s)", A.size());
		for (const auto& a : A)
			printf(" | length %.2f m, azimuth %.1f deg, tip z %.2f, %zu points", a.length, a.azimuthDeg, a.tip[2], a.points);
		printf("\n");
		if (A.size() != 1 || std::fabs(A[0].length - 2.0) > 0.25 || std::fabs(A[0].azimuthDeg - 30) > 4)
			++fails;
	}
	{
		const auto A = edgecore::poleArms(src, {20, 0, 0}, {20, 0, 8.5}, 0.15);
		printf("traction pole: %zu arm(s)", A.size());
		for (const auto& a : A)
			printf(" | length %.2f m, azimuth %.1f deg, tip z %.2f, lowest at end z %.2f, %zu points", a.length, a.azimuthDeg, a.tip[2], a.tipLow[2], a.points);
		printf("\n");
		if (A.empty() || std::fabs(A[0].length - 3.1) > 0.35 || std::fabs(A[0].azimuthDeg - 90) > 4 || std::fabs(A[0].tipLow[2] - 5.6) > 0.15)
			++fails;
		// the contact wire is found from the lowest point at the end of the cantilever
		if (!A.empty())
		{
			edgecore::WireParams wp;
			const edgecore::WireResult W = edgecore::traceWire(src, A[0].tipLow, wp);
			printf("contact wire from the cantilever: ok %d, length %.1f m, lowest z %.3f\n", int(W.ok), W.sMax - W.sMin, W.ok ? W.lowest[2] : 0.0);
			if (!W.ok || W.sMax - W.sMin < 40)
				++fails;
		}
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails;
}
