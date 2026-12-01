// TreeSeg: groundOnly() gives the same terrain as segment(); noise (Params::skip) never joins a tree
#include "TreeSegCore.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

int main()
{
	std::mt19937 rng(3);
	std::uniform_real_distribution<float> U(0.f, 1.f);
	std::normal_distribution<float> N(0.f, 0.01f);
	std::vector<float> xyz;
	auto terrain = [](float x, float y) { return 0.05f * x + 0.3f * std::sin(0.2f * y); };
	for (int i = 0; i < 400000; ++i) // ground 40 x 40 m
	{
		const float x = 40 * U(rng), y = 40 * U(rng);
		xyz.insert(xyz.end(), {x, y, terrain(x, y) + N(rng)});
	}
	for (int t = 0; t < 12; ++t) // trees: stem + crown
	{
		const float cx = 5 + 30 * U(rng), cy = 5 + 30 * U(rng), r = 0.12f + 0.1f * U(rng), h = 12 + 6 * U(rng);
		for (int i = 0; i < 20000; ++i)
		{
			const float a = 6.2832f * U(rng), z = h * 0.6f * U(rng);
			xyz.insert(xyz.end(), {cx + r * std::cos(a) + N(rng), cy + r * std::sin(a) + N(rng), terrain(cx, cy) + z});
		}
		for (int i = 0; i < 20000; ++i)
		{
			const float a = 6.2832f * U(rng), q = 2.5f * std::sqrt(U(rng)), z = h * (0.6f + 0.4f * U(rng));
			xyz.insert(xyz.end(), {cx + q * std::cos(a), cy + q * std::sin(a), terrain(cx, cy) + z});
		}
	}
	const size_t n = xyz.size() / 3;
	// noise: a "reflection" column below / above the terrain
	std::vector<uint8_t> skip(n, 0);
	for (int i = 0; i < 3000; ++i)
	{
		const float x = 20 + 0.3f * U(rng), y = 20 + 0.3f * U(rng);
		xyz.insert(xyz.end(), {x, y, terrain(x, y) + 4 * U(rng) - 1});
		skip.push_back(1);
	}
	const size_t m = xyz.size() / 3;
	treeseg::Params p;
	p.skip = skip.data();
	const treeseg::Result r = treeseg::segment(xyz.data(), m, p);
	const treeseg::GroundOnly g = treeseg::groundOnly(xyz.data(), m, p);
	if (!g.error.empty() || r.cls.size() != m || g.ground.size() != m)
	{
		std::printf("FAIL: %s\n%s\n", g.error.c_str(), r.log.c_str());
		return 1;
	}
	size_t diff = 0, ground = 0, noiseInTree = 0, trees = 0;
	for (size_t i = 0; i < m; ++i)
	{
		const bool a = r.cls[i] == treeseg::CLS_GROUND, b = g.ground[i] != 0;
		diff += a != b;
		ground += b;
		if (skip[i] && (r.treeId[i] > 0 || r.cls[i] == treeseg::CLS_GROUND || b))
			++noiseInTree;
		if (std::fabs(r.hag[i] - g.hag[i]) > 1e-4f)
			++diff;
	}
	for (const auto& t : r.trees)
		trees += t.id > 0;
	std::printf("points %zu, ground %zu, trees %zu, differences %zu, noise in trees/ground %zu\n", m, ground, trees, diff, noiseInTree);
	if (diff || noiseInTree || trees < 8)
	{
		std::printf("FAIL\n");
		return 1;
	}
	std::printf("OK\n");
	return 0;
}
