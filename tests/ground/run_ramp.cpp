// second chance of the terrain filter: a garage ramp (20 %, 2.4 m deep, 3.5 m wide) in flat ground,
// a parked car (must stay non-terrain) and a 40 cm plinth
#include "GroundCore.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <random>

static double rampZ(double x, double y)
{
	if (y < 2 || y > 5.5 || x < 5)
		return 0.0;
	return -std::min(2.4, 0.2 * (x - 5));
}

int main()
{
	std::mt19937 rng(3);
	std::normal_distribution<float> N(0.f, 0.004f);
	std::vector<float> xyz, nrm;
	std::vector<int> kind; // 0 ground, 1 ramp, 2 car, 3 plinth
	auto add = [&](double x, double y, double z, double nx, double ny, double nz, int k) {
		xyz.insert(xyz.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)});
		const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
		nrm.insert(nrm.end(), {float(nx / l), float(ny / l), float(nz / l)});
		kind.push_back(k);
	};
	const double h = 0.04;
	for (double x = -10; x <= 25; x += h)
		for (double y = -10; y <= 16; y += h)
		{
			const double z = rampZ(x, y);
			const bool ramp = y >= 2 && y <= 5.5 && x >= 5;
			add(x, y, z, ramp && x < 17 ? 0.2 : 0, 0, 1, ramp ? 1 : 0);
		}
	for (double x = -6; x <= -1.5; x += h) // car roof
		for (double y = 8; y <= 9.8; y += h)
			add(x, y, 1.5, 0, 0, 1, 2);
	for (double x = 0; x <= 3; x += h) // plinth top
		for (double y = 10; y <= 13; y += h)
			add(x, y, 0.4, 0, 0, 1, 3);
	const size_t n = xyz.size() / 3;
	int fails = 0;
	for (int sc = 0; sc < 2; ++sc)
	{
		groundcore::Params p;
		p.secondChance = sc == 1;
		const groundcore::Result G = groundcore::classify(xyz.data(), n, [&](size_t i) { return nrm[3 * i + 2]; }, p, nullptr, {});
		if (!G.ok)
		{
			printf("classify failed: %s\n", G.error.c_str());
			return 1;
		}
		size_t rampAll = 0, rampG = 0, carG = 0, plinthG = 0, besideAll = 0, besideG = 0;
		for (size_t i = 0; i < n; ++i)
		{
			const bool g = G.ground[i] != 0;
			if (kind[i] == 0 && xyz[3 * i] > 5 && std::fabs(xyz[3 * i + 1] - 3.75) < 4.5)
				++besideAll, besideG += g;
			rampAll += kind[i] == 1, rampG += kind[i] == 1 && g, carG += kind[i] == 2 && g, plinthG += kind[i] == 3 && g;
		}
		if (getenv("GDBG"))
			printf("%s", G.log.c_str());
		if (getenv("GDBG") && sc == 1)
		{
			std::map<std::pair<int, int>, int> miss;
			for (size_t i = 0; i < n; ++i)
				if (kind[i] == 1 && !G.ground[i])
					++miss[{int(std::floor(xyz[3 * i])), int(std::floor(xyz[3 * i + 1]))}];
			for (auto& m : miss)
				printf("miss %d %d : %d (dtm %.2f truth %.2f, hag %.2f)\n", m.first.first, m.first.second, m.second, G.dtm.height(m.first.first + 0.5, m.first.second + 0.5),
				       rampZ(m.first.first + 0.5, m.first.second + 0.5), 0.0);
		}
		printf("second chance %d: ramp recall %.3f, ground beside the ramp %.3f, car points as terrain %zu, plinth points as terrain %zu\n", sc,
		       double(rampG) / double(rampAll), double(besideG) / double(besideAll), carG, plinthG);
		if (sc == 1 && (double(rampG) / double(rampAll) < 0.94 || double(besideG) / double(besideAll) < 0.93 || carG || plinthG))
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails;
}
