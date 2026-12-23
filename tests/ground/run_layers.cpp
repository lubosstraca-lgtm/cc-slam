// Terrain from layers (TerrainLayers) on synthetic scenes with known terrain: the scenes of the current
// method and those it fails on, the side a surface was seen from, external terrain, left out points, cancel.
#include "TerrainLayers.h"
#include "scenes.h"
#include "scenes_layers.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace scenes;

static int g_fails = 0;

static void check(bool ok, const char* what)
{
	if (ok)
		return;
	printf("  FAIL: %s\n", what);
	++g_fails;
}

struct Score
{
	double recall = 0, falseObj = 0; // fraction of the terrain found, of the objects marked as terrain
	size_t noise = 0;
	double p99 = 0;                  // (m) error of the model at the terrain points
};

static Score score(const Scene& s, const groundcore::Result& R, double objMin)
{
	Score r;
	size_t ground = 0, hit = 0, obj = 0, wrong = 0;
	std::vector<double> err;
	for (size_t i = 0; i < s.size(); ++i)
	{
		const double x = s.xyz[3 * i], y = s.xyz[3 * i + 1], z = s.xyz[3 * i + 2], up = z - s.terrain(x, y);
		const bool g = R.ground[i] != 0;
		if (s.cat[i] == C_GROUND)
		{
			++ground;
			hit += g;
			if (i % 7 == 0 && std::fabs(up) < 0.1) // the bridge deck is a second terrain above the first one
				err.push_back(std::fabs(z - R.hag[i] - s.terrain(x, y)));
		}
		else if (s.cat[i] == C_OBJECT && up > objMin)
		{
			++obj;
			wrong += g;
		}
		else if (s.cat[i] == C_NOISE || s.cat[i] == C_GHOST)
			r.noise += g;
	}
	r.recall = double(hit) / double(std::max<size_t>(1, ground));
	r.falseObj = double(wrong) / double(std::max<size_t>(1, obj));
	std::sort(err.begin(), err.end());
	if (!err.empty())
		r.p99 = err[size_t(0.99 * double(err.size() - 1))];
	return r;
}

struct Case
{
	Scene s;
	double tolUp, softStep, slope;
	double recall, falseObj, falseNoNormals, p99; // limits; without normals the foot of a wall can't be told from the ground
	size_t noise;
};

int main(int argc, char** argv)
{
	const bool verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;

	// tolUp, softStep, slope as GroundDialog::layerParams makes them from the presets of the plugin
	const double ext[3] = {0.08, 0.20, 60}, inside[3] = {0.06, 0.167, 40}, woods[3] = {0.15, 0.333, 60};
	std::vector<Case> cases;
	auto add = [&cases](Scene s, const double p[3], double recall, double falseObj, double falseNoNormals, double p99, size_t noise) {
		cases.push_back({std::move(s), p[0], p[1], p[2], recall, falseObj, falseNoNormals, p99, noise});
	};
	add(building(), ext, 0.99, 0.002, 0.002, 0.02, 0);
	add(terraces(), ext, 0.99, 0.002, 0.02, 0.02, 0);
	add(embankment(), ext, 0.98, 0.002, 0.002, 0.06, 0);
	add(interior(false), inside, 0.99, 0.002, 0.002, 0.02, 0);
	add(interior(true), inside, 0.99, 0.002, 0.002, 0.02, 0);
	add(forest(), woods, 0.99, 0.02, 0.03, 0.04, 5);
	add(garden(), ext, 0.99, 0.002, 0.02, 0.03, 150); // of 9000 reflections: those beside the street, at its height
	add(cut(1.2), ext, 0.99, 0.002, 0.003, 0.03, 0);
	add(cut(1.0), ext, 0.99, 0.003, 0.004, 0.04, 0);
	add(stairs(), ext, 0.97, 0.002, 0.13, 0.13, 0); // without normals: the wall beside the ramp
	add(yard(), ext, 0.99, 0.002, 0.003, 0.03, 0);
	add(bridge(), ext, 0.99, 0.002, 0.02, 0.02, 0);
	add(mounds(), ext, 0.99, 0.002, 0.002, 0.03, 0);
	add(smallShrubs(), ext, 0.99, 0.08, 0.11, 0.03, 0); // before 26 and 34 %

	for (const Case& c : cases)
	{
		const Scene& s = c.s;
		std::vector<uint8_t> excl(s.size());
		for (size_t i = 0; i < s.size(); ++i)
			excl[i] = s.cat[i] == C_GHOST;
		for (int withN = 1; withN >= 0; --withN)
		{
			terrainlayers::Params p;
			p.tolUp = c.tolUp;
			p.softStep = c.softStep;
			p.maxSlopeDeg = c.slope;
			p.trajectory = &s.traj;
			p.exclude = excl.data();
			if (withN)
				p.normalZ = [&s](size_t i) { return s.nrm[3 * i + 2]; };
			const auto t0 = std::chrono::steady_clock::now();
			const groundcore::Result R = terrainlayers::classify(s.xyz.data(), s.size(), p);
			const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			if (!R.ok)
			{
				printf("%s: %s\n", s.name.c_str(), R.error.c_str());
				++g_fails;
				continue;
			}
			if (verbose)
				printf("%s", R.log.c_str());
			const Score r = score(s, R, std::max(0.1, p.tolUp + 0.05));
			printf("%-22s %-10s found %6.2f %%  false %5.2f %%  noise %4zu  model p99 %.3f m  %.2f s\n", s.name.c_str(), withN ? "normals" : "no normals",
			       100 * r.recall, 100 * r.falseObj, r.noise, r.p99, secs);
			check(r.recall >= c.recall && r.falseObj <= (withN ? c.falseObj : c.falseNoNormals) && r.noise <= c.noise && r.p99 <= c.p99, "limits of the scene");
			size_t n2 = 0;
			for (uint8_t g : R.ground)
				n2 += g != 0;
			check(n2 == R.groundCount && R.dtm.valid(), "point count and model");
		}
	}

	// ---- a large low roof with nothing measured under it: only the side it was seen from tells that it is no terrain
	{
		Scene s;
		s.terrain = [](double, double) { return 0.0; };
		Builder b(s, 7, 0.004f);
		for (double x = 0; x <= 24; x += 0.04)
			for (double y = 0; y <= 12; y += 0.04)
				if (x < 12)
					b.ground(x, y);
				else
					b.add(x, y, 2.2, 0, 0, -1, C_OBJECT);
		walk(s, 1, 6, 11, 6, s.terrain);
		std::vector<double> tt;
		for (size_t i = 0; i < s.traj.size(); ++i)
			tt.push_back(1000.0 + 0.1 * double(i));
		const double t1 = tt.back() - 1000.0;
		size_t wrong[2] = {0, 0}, found[2] = {0, 0}, floorPts = 0, ceiling = 0;
		for (int view = 0; view < 2; ++view)
		{
			terrainlayers::Params p;
			p.trajectory = &s.traj;
			if (view)
			{
				p.trajectoryTime = &tt;
				p.time = [t1](size_t i) { return 1000.0 + double(i % 997) / 997.0 * t1; };
			}
			const groundcore::Result R = terrainlayers::classify(s.xyz.data(), s.size(), p);
			check(R.ok, "seen from below: run");
			if (!R.ok)
				continue;
			floorPts = ceiling = 0;
			for (size_t i = 0; i < s.size(); ++i)
			{
				(s.cat[i] == C_GROUND ? floorPts : ceiling) += 1;
				(s.cat[i] == C_GROUND ? found : wrong)[view] += R.ground[i] != 0;
			}
		}
		printf("surface seen from below: marked as terrain %.1f %% without the GPS time, %.1f %% with it (floor %.1f %%)\n",
		       100.0 * double(wrong[0]) / double(ceiling), 100.0 * double(wrong[1]) / double(ceiling), 100.0 * double(found[1]) / double(floorPts));
		check(wrong[1] * 100 < ceiling && found[1] * 100 > 98 * floorPts, "surface seen from below");
	}

	// ---- external terrain (airborne lidar, 1 pt/m2, 0.25 m higher) fills a place the SLAM cloud did not see
	for (int replace = 0; replace <= 1; ++replace)
	{
		const Scene s0 = building();
		std::vector<float> xyz, extern_;
		for (size_t i = 0; i < s0.size(); ++i)
		{
			const float* q = &s0.xyz[3 * i];
			if (!(q[0] > 12 && q[0] < 19 && q[1] > 8 && q[1] < 15)) // hidden from the SLAM scanner
				xyz.insert(xyz.end(), q, q + 3);
		}
		std::mt19937 rng(5);
		std::normal_distribution<float> N(0.f, 0.03f);
		for (double x = -20; x <= 30; x += 1.0)
			for (double y = -20; y <= 26; y += 1.0)
				if (!(x > -0.5 && x < 10.5 && y > -0.5 && y < 6.5))
					extern_.insert(extern_.end(), {float(x), float(y), float(s0.terrain(x, y) + 0.25) + N(rng)});
		groundcore::External E;
		E.xyz = extern_.data();
		E.n = extern_.size() / 3;
		E.replace = replace != 0;
		terrainlayers::Params p;
		p.trajectory = &s0.traj;
		const groundcore::Result R = terrainlayers::classify(xyz.data(), xyz.size() / 3, p, &E);
		double hidden = 0;
		for (double x = 13; x < 18; x += 0.37)
			for (double y = 9; y < 14; y += 0.41)
				hidden = std::max(hidden, std::fabs(double(R.dtm.height(x, y)) - s0.terrain(x, y)));
		printf("external terrain (%s): offset %.3f m, worst error in the hidden place %.3f m\n", replace ? "replace" : "gaps", R.externalOffset, hidden);
		check(R.externalUsed && std::fabs(R.externalOffset + 0.25) < 0.03 && hidden < 0.10, "external terrain");
	}

	// ---- cancel, too few points
	{
		const Scene s = garden();
		terrainlayers::Params p;
		int calls = 0;
		const groundcore::Result R = terrainlayers::classify(s.xyz.data(), s.size(), p, nullptr, [&calls](const char*, double) { return ++calls < 3; });
		check(!R.ok && R.cancelled, "cancel");
		const groundcore::Result E = terrainlayers::classify(s.xyz.data(), 0, p);
		check(!E.ok, "empty cloud");
		std::vector<uint8_t> all(s.size(), 1);
		p.exclude = all.data();
		const groundcore::Result X = terrainlayers::classify(s.xyz.data(), s.size(), p);
		check(!X.ok && !X.error.empty(), "all points left out");
	}
	printf(g_fails ? "FAILED: %d\n" : "all ok\n", g_fails);
	return g_fails ? 1 : 0;
}
