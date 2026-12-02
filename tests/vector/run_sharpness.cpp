// does adding edge sharpness (surface variation) as a channel help on a noisy lowered kerb?
#include "LineCore.h"
#include "SymEigen3.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <unordered_map>
using edgecore::Vertex;
int main(int argc, char** argv)
{
	const float sigma = argc > 1 ? float(atof(argv[1])) : 0.006f; // default: 6 mm noise
	std::mt19937 rng(3);
	std::normal_distribution<float> nz(0.f, sigma);
	auto curbH = [](double x) { return x < 8 ? 0.14 : (x < 9 ? 0.14 - 0.11 * (x - 8) : (x < 11 ? 0.03 : (x < 12 ? 0.03 + 0.11 * (x - 11) : 0.14))); };
	std::vector<float> X;
	const double h = 0.012;
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x) + nz(rng), float(y) + nz(rng), float(z) + nz(rng)}); };
	for (double x = -0.5; x <= 18; x += h)
	{
		const double H = curbH(x);
		for (double w = 0.005; w <= 2.0; w += h) add(x, -w, 0);
		for (double z = 0; z <= H; z += h) add(x, 0, z);
		for (double w = 0.0; w <= 1.5; w += h) add(x, w, H);
	}
	const size_t n = X.size() / 3;
	// curvature (surface variation) with r = 4 cm, voxel hash
	const double r = 0.04;
	std::unordered_map<long long, std::vector<uint32_t>> grid;
	auto key = [&](int a, int b, int c) { return (long long)(a + 100000) * 400000000LL + (long long)(b + 100000) * 20000 + (c + 10000); };
	for (size_t i = 0; i < n; ++i)
		grid[key(int(std::floor(X[3 * i] / r)), int(std::floor(X[3 * i + 1] / r)), int(std::floor(X[3 * i + 2] / r)))].push_back(uint32_t(i));
	std::vector<float> curv(n, 0.f);
	for (size_t i = 0; i < n; ++i)
	{
		const int a = int(std::floor(X[3 * i] / r)), b = int(std::floor(X[3 * i + 1] / r)), c = int(std::floor(X[3 * i + 2] / r));
		double m[3] = {0, 0, 0}, C[3][3] = {{0}};
		std::vector<uint32_t> nb;
		for (int da = -1; da <= 1; ++da) for (int db = -1; db <= 1; ++db) for (int dc = -1; dc <= 1; ++dc)
		{
			auto it = grid.find(key(a + da, b + db, c + dc));
			if (it == grid.end()) continue;
			for (uint32_t j : it->second)
			{
				const double dx = X[3 * j] - X[3 * i], dy = X[3 * j + 1] - X[3 * i + 1], dz = X[3 * j + 2] - X[3 * i + 2];
				if (dx * dx + dy * dy + dz * dz <= r * r) nb.push_back(j);
			}
		}
		if (nb.size() < 6) continue;
		for (uint32_t j : nb) for (int k = 0; k < 3; ++k) m[k] += X[3 * j + k];
		for (double& v : m) v /= double(nb.size());
		for (uint32_t j : nb) for (int p = 0; p < 3; ++p) for (int q = 0; q < 3; ++q) C[p][q] += (X[3 * j + p] - m[p]) * (X[3 * j + q] - m[q]);
		double w[3], V[3][3];
		slamnrm::eigenSym3(C, w, V);
		const double s = w[0] + w[1] + w[2];
		curv[i] = s > 0 ? float(w[0] / s) : 0.f;
	}
	int fails = 0;
	for (int mode = 0; mode < 2; ++mode)
	{
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = n;
		if (mode) acc.intensity = [&curv](size_t i) { return curv[i] * 1000.f; };
		const edgecore::TileSource src(acc, 0.01, 6.0);
		edgecore::LineTraceParams p;
		p.channels = mode ? (edgecore::CH_GEOMETRY | edgecore::CH_INTENSITY) : edgecore::CH_GEOMETRY;
		p.forceFeature = edgecore::FEAT_CORNER;
		const Vertex a = {1.0, 0, 0}, b = {1.6, 0, 0};
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p, {});
		const edgecore::LineTraceResult F = edgecore::traceLine(src, T, b, Vertex{1, 0, 0}, p);
		double worst = 0, sum = 0;
		for (const Vertex& q : F.pts) { const double d = std::hypot(q[1], q[2]); worst = std::max(worst, d); sum += d; }
		printf("noise %.0f mm, %s: template %d, traced %.2f m (%s), mean %.4f worst %.4f\n", sigma * 1000, mode ? "geometry + sharpness" : "geometry only", int(T.ok), F.length,
		       F.stop.c_str(), sum / std::max<size_t>(1, F.pts.size()), worst);
		if (mode == 1 && (F.length < 15.0 || worst > 0.025))
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails;
}
