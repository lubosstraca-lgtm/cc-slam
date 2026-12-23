// Synthetic check of the terrain classification + wall/terrain edges:
// a 10 x 6 m building on undulating sloped terrain, with a car and noise.
#include "EdgeCore.h"
#include "GroundCore.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

static double terrainZ(double x, double y)
{
	return 0.06 * x + 0.25 * std::sin(y / 2.5) + 0.1 * std::cos(x / 1.7);
}

int main()
{
	std::mt19937 rng(7);
	std::normal_distribution<float> N(0.f, 0.004f);
	std::vector<float> xyz, nrm;
	auto add = [&](double x, double y, double z, double nx, double ny, double nz) {
		xyz.insert(xyz.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)});
		const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
		nrm.insert(nrm.end(), {float(nx / l), float(ny / l), float(nz / l)});
	};
	const double bx0 = 0, bx1 = 10, by0 = 0, by1 = 6, roof = 8.0;
	const double h = 0.03;
	// terrain around the building (not under it)
	for (double x = -10; x <= 20; x += h)
		for (double y = -10; y <= 16; y += h)
		{
			if (x > bx0 - 0.01 && x < bx1 + 0.01 && y > by0 - 0.01 && y < by1 + 0.01)
				continue;
			const double z = terrainZ(x, y);
			const double dzx = (terrainZ(x + 0.01, y) - terrainZ(x - 0.01, y)) / 0.02, dzy = (terrainZ(x, y + 0.01) - terrainZ(x, y - 0.01)) / 0.02;
			add(x, y, z, -dzx, -dzy, 1);
		}
	// walls (outer faces) from below the terrain line up to the roof
	auto wall = [&](double xa, double ya, double xb, double yb, double nx, double ny) {
		const double L = std::hypot(xb - xa, yb - ya);
		for (double s = 0; s <= L; s += h)
		{
			const double x = xa + (xb - xa) * s / L, y = ya + (yb - ya) * s / L;
			// door in the south wall: no wall below 2.1 m between x = 4 and 5
			for (double z = terrainZ(x, y); z <= roof; z += h)
			{
				if (ny < 0 && x > 4 && x < 5 && z < terrainZ(x, y) + 2.1)
					continue;
				add(x, y, z, nx, ny, 0);
			}
		}
	};
	wall(bx0, by0, bx1, by0, 0, -1); // south
	wall(bx1, by0, bx1, by1, 1, 0);  // east
	wall(bx1, by1, bx0, by1, 0, 1);  // north
	wall(bx0, by1, bx0, by0, -1, 0); // west
	// a car standing on the terrain (box 4.5 x 1.8 x 1.5) at x 13..17.5, y 2..3.8
	for (double x = 13; x <= 17.5; x += h)
		for (double y = 2; y <= 3.8; y += h)
			add(x, y, terrainZ(x, y) + 1.5, 0, 0, 1);
	for (double x = 13; x <= 17.5; x += h)
		for (double z = 0.3; z <= 1.5; z += h)
		{
			add(x, 2, terrainZ(x, 2) + z, 0, -1, 0);
			add(x, 3.8, terrainZ(x, 3.8) + z, 0, 1, 0);
		}
	// noise points below the terrain
	std::uniform_real_distribution<double> U(-10, 20);
	for (int i = 0; i < 300; ++i)
	{
		const double x = U(rng), y = U(rng) * 0.8;
		add(x, y, terrainZ(x, y) - 0.6, 0.3, 0.2, 1);
	}
	const size_t n = xyz.size() / 3;
	printf("points %zu\n", n);

	// ---- classification
	groundcore::Params gp;
	const groundcore::Result G = groundcore::classify(xyz.data(), n, [&](size_t i) { return nrm[3 * i + 2]; }, gp);
	if (!G.ok)
	{
		printf("classify failed: %s\n", G.error.c_str());
		return 1;
	}
	printf("%s", G.log.c_str());
	size_t tp = 0, fp = 0, fn = 0, carG = 0, wallG = 0, noiseG = 0;
	for (size_t i = 0; i < n; ++i)
	{
		const double x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
		const bool truth = std::fabs(z - terrainZ(x, y)) < 0.03 && std::fabs(nrm[3 * i + 2]) > 0.9;
		const bool g = G.ground[i] != 0;
		tp += truth && g, fp += !truth && g, fn += truth && !g;
		if (g && x >= 13 && x <= 17.5 && y >= 2 && y <= 3.8 && z > terrainZ(x, y) + 0.2)
			++carG;
		if (g && std::fabs(nrm[3 * i + 2]) < 0.1)
			++wallG;
		if (g && z < terrainZ(x, y) - 0.3)
		{
			++noiseG;
			if (getenv("DBG"))
				printf("noise ground at %.2f %.2f z %.3f dtm %.3f truth %.3f\n", x, y, z, G.dtm.height(x, y), terrainZ(x, y));
		}
	}
	{
		// where are the misses / DTM errors (debug)
		std::vector<int> miss(30 * 26, 0);
		double dtmErr = 0;
		for (size_t i = 0; i < n; ++i)
		{
			const double x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
			const bool truth = std::fabs(z - terrainZ(x, y)) < 0.03 && std::fabs(nrm[3 * i + 2]) > 0.9;
			if (truth && !G.ground[i])
				miss[size_t(std::min(25, std::max(0, int(y + 10)))) * 30 + size_t(std::min(29, std::max(0, int(x + 10))))]++;
			if (truth && std::fabs(double(G.dtm.height(x, y)) - terrainZ(x, y)) > dtmErr)
			{
				dtmErr = std::fabs(double(G.dtm.height(x, y)) - terrainZ(x, y));
				if (getenv("DBG") && dtmErr > 0.05)
					printf("dtm err %.3f at %.2f %.2f\n", dtmErr, x, y);
			}
		}
		for (int j = 25; j >= 0 && getenv("DBG"); --j)
		{
			for (int i = 0; i < 30; ++i)
				printf("%4d", miss[size_t(j) * 30 + size_t(i)] / 10);
			printf("\n");
		}
		printf("max DTM error at terrain points %.3f\n", dtmErr);
		if (getenv("DBG"))
			for (double x = -3; x <= 1; x += 0.25)
				printf("x %.2f y -0.5: dtm %.3f truth %.3f | y 3: dtm %.3f truth %.3f mask %d\n", x, G.dtm.height(x, -0.5), terrainZ(x, -0.5), G.dtm.height(x, 3), terrainZ(x, 3),
				       G.dtm.mask[size_t((3 - G.dtm.y0) / G.dtm.cell) * size_t(G.dtm.nx) + size_t((x - G.dtm.x0) / G.dtm.cell)]);
	}
	printf("terrain: recall %.4f, false %zu (car %zu, wall %zu, noise %zu)\n", double(tp) / double(tp + fn), fp, carG, wallG, noiseG);
	int fails = 0;
	if (double(tp) / double(tp + fn) < 0.98 || carG || wallG || noiseG)
		++fails;

	// ---- edges
	edgecore::Index idx;
	idx.build(xyz.data(), nrm.data(), n, 0.03f);
	idx.setGround(G.ground);
	edgecore::GrowParams grow;
	const float clickWall[3] = {7.0f, 0.0f, 3.0f}, clickTerrain[3] = {7.0f, -1.0f, float(terrainZ(7, -1))};
	const edgecore::Plane W = edgecore::growPlane(idx, clickWall, grow);
	const edgecore::Plane T = edgecore::terrainPick(idx, clickTerrain);
	printf("wall ok %d (%zu pts), terrain ok %d (%zu pts)\n", W.ok, W.members.size(), T.ok, T.members.size());
	edgecore::EdgeParams ep;
	edgecore::TraceParams trc;
	trc.enabled = true;
	trc.step = 0.25f;
	trc.tolerance = 0.01f;
	const edgecore::Edge E = edgecore::terrainEdge(idx, W, T, ep, trc);
	if (!E.ok)
	{
		printf("terrain edge failed: %s\n", E.error.c_str());
		return 1;
	}
	double worst = 0;
	size_t nv = 0;
	for (const auto& L : E.lines)
		for (const auto& v : L)
		{
			worst = std::max(worst, std::fabs(v[2] - terrainZ(v[0], v[1])) + std::fabs(v[1] - 0.0));
			++nv;
		}
	printf("wall/terrain edge: %zu pieces, %zu vertices, worst |dz|+|dy| %.4f m, angle %.1f, stations %zu/%zu\n", E.lines.size(), nv, worst,
	       E.angleDeg, E.stationsOk, E.stations);
	for (const auto& L : E.lines)
		printf("  piece x %.3f .. %.3f\n", L.front()[0], L.back()[0]);
	if (E.lines.size() != 2 || worst > 0.02 || std::fabs(E.angleDeg - 90.0) > 10.0)
		++fails; // split by the door, foot within 2 cm

	// ---- building outline on the terrain
	const float cE[3] = {10.f, 3.f, 3.f}, cN[3] = {5.f, 6.f, 3.f}, cWst[3] = {0.f, 3.f, 3.f};
	const edgecore::Plane We = edgecore::growPlane(idx, cE, grow), Wn = edgecore::growPlane(idx, cN, grow), Ww = edgecore::growPlane(idx, cWst, grow);
	if (getenv("DBG"))
	{
		edgecore::Plane base;
		base.ok = true;
		base.n[2] = 1;
		base.c[2] = T.c[2];
		const edgecore::Shape S0 = edgecore::closedShape({&W, &We, &Wn, &Ww}, base, nullptr, true, 10.0, &idx);
		printf("plain shape ok %d %s order", S0.ok, S0.error.c_str());
		for (int o : S0.order)
			printf(" %d", o);
		for (const auto& v : S0.bottom)
			printf(" (%.2f %.2f)", v[0], v[1]);
		printf("\n");
	}
	const edgecore::Shape S = edgecore::closedShapeOnTerrain(idx, {&W, &We, &Wn, &Ww}, T, nullptr, true, trc);
	if (!S.ok)
	{
		printf("shape failed: %s\n", S.error.c_str());
		return 1;
	}
	double worstS = 0;
	for (const auto& v : S.bottom)
		worstS = std::max(worstS, std::fabs(v[2] - terrainZ(v[0], v[1])));
	printf("outline on terrain: %zu vertices, corners", S.bottom.size());
	for (int c : S.corners)
		printf(" (%.3f %.3f %.3f)", S.bottom[size_t(c)][0], S.bottom[size_t(c)][1], S.bottom[size_t(c)][2]);
	for (const auto& v : S.bottom)
		if (std::fabs(v[2] - terrainZ(v[0], v[1])) > 0.02)
			printf("\n  off: (%.3f %.3f %.3f) terrain %.3f", v[0], v[1], v[2], terrainZ(v[0], v[1]));
	printf("\n  worst |dz| %.4f m, area %.3f, perimeter %.3f\n", worstS, S.area, S.perimeter);
	if (S.corners.size() != 4 || worstS > 0.03 || std::fabs(S.area - 60.0) > 0.1)
		++fails;
	// the same without a terrain click: found in front of the walls
	{
		const std::vector<const edgecore::Plane*> sides = {&W, &We, &Wn, &Ww};
		const edgecore::Plane own = edgecore::baseFromSides(idx, sides, true);
		const edgecore::Shape S1 = own.ok ? edgecore::closedShapeOnTerrain(idx, sides, own, nullptr, true, trc) : edgecore::Shape{};
		double worst1 = 0;
		for (const auto& v : S1.bottom)
			worst1 = std::max(worst1, std::fabs(v[2] - terrainZ(v[0], v[1])));
		printf("outline without a terrain click: ok %d, %zu vertices, worst |dz| %.4f m, area %.3f\n", S1.ok, S1.bottom.size(), worst1, S1.area);
		if (!S1.ok || S1.corners.size() != 4 || worst1 > 0.03 || std::fabs(S1.area - 60.0) > 0.1)
			++fails;
		// and without a ceiling: the corners go from the terrain up to the end of the walls
		edgecore::Plane above;
		above.ok = true;
		above.n[2] = -1, above.c[2] = 20;
		edgecore::Shape S2 = edgecore::closedShapeOnTerrain(idx, sides, own, &above, true, trc);
		const bool top = edgecore::topFromSides(idx, sides, S2) && S2.top.size() == 4;
		double worst2 = 0;
		for (size_t i = 0; top && i < 4; ++i)
		{
			const auto &a = S2.bottom[size_t(S2.corners[i])], &b = S2.top[i];
			worst2 = std::max({worst2, std::fabs(b[2] - roof), std::hypot(a[0] - b[0], a[1] - b[1])});
		}
		printf("outline without a ceiling: top %d, off by %.4f m\n", top, worst2);
		if (!top || worst2 > 0.03)
			++fails;
	}
	// ---- terrain on two levels: a terrace behind a 1.2 m retaining wall, a planter box, a car
	{
		std::vector<float> X2, N2;
		auto add2 = [&](double x, double y, double z, double nx, double ny, double nz) {
			X2.insert(X2.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)});
			const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
			N2.insert(N2.end(), {float(nx / l), float(ny / l), float(nz / l)});
		};
		auto ground = [](double x, double y) { return x < 10 ? 0.02 * y : 1.2 + 0.01 * y; }; // terrace for x >= 10
		for (double x = 0; x <= 25; x += 0.04)
			for (double y = 0; y <= 12; y += 0.04)
			{
				const bool planter = x > 4 && x < 5.5 && y > 4 && y < 5.5;
				const bool car = x > 6 && x < 8 && y > 1 && y < 5.5;
				if (planter)
					add2(x, y, ground(x, y) + 0.6, 0, 0, 1);
				else if (car)
					add2(x, y, ground(x, y) + 1.5, 0, 0, 1);
				else
					add2(x, y, ground(x, y), 0, 0, 1);
			}
		for (double y = 0; y <= 12; y += 0.03) // retaining wall face
			for (double z = ground(9.99, y); z <= ground(10.0, y); z += 0.03)
				add2(10, y, z, -1, 0, 0);
		std::vector<std::array<double, 3>> traj;
		for (double y = 0.5; y <= 11.5; y += 0.2)
			traj.push_back({2.0, y, ground(2, y) + 1.3});
		groundcore::Params p2;
		p2.trajectory = &traj;
		const size_t n2 = X2.size() / 3;
		const groundcore::Result G2 = groundcore::classify(X2.data(), n2, [&](size_t i) { return N2[3 * i + 2]; }, p2);
		size_t terr = 0, terrG = 0, upper = 0, upperG = 0, plG = 0, carG = 0;
		for (size_t i = 0; i < n2; ++i)
		{
			const double x = X2[3 * i], y = X2[3 * i + 1], z = X2[3 * i + 2];
			const bool onGround = std::fabs(z - ground(x, y)) < 0.03 && std::fabs(N2[3 * i + 2]) > 0.9;
			terr += onGround, terrG += onGround && G2.ground[i];
			if (onGround && x > 10.3)
				++upper, upperG += G2.ground[i];
			if (G2.ground[i] && x > 4 && x < 5.5 && y > 4 && y < 5.5 && z > ground(x, y) + 0.3)
				++plG;
			if (G2.ground[i] && x > 6 && x < 8 && y > 1 && y < 5.5 && z > ground(x, y) + 0.3)
				++carG;
		}
		printf("levels: %s", G2.log.c_str());
		printf("  terrain recall %.4f, upper terrace %.4f, planter as terrain %zu, car as terrain %zu\n", double(terrG) / double(terr), double(upperG) / double(upper), plG,
		       carG);
		if (double(upperG) / double(upper) < 0.98 || double(terrG) / double(terr) < 0.98 || plG || carG)
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails ? 1 : 0;
}
