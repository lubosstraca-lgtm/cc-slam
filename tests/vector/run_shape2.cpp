// L-shaped building and a facade jog: outline order by adjacency (not by angle around the centre)
#include "EdgeCore.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

int main()
{
	std::mt19937 rng(3);
	std::normal_distribution<float> N(0.f, 0.003f);
	std::vector<float> xyz, nrm;
	auto add = [&](double x, double y, double z, double nx, double ny, double nz) {
		xyz.insert(xyz.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)});
		nrm.insert(nrm.end(), {float(nx), float(ny), float(nz)});
	};
	const double h = 0.03, H = 3.0;
	// outline (counter-clockwise): L-shape with a 0.3 m jog in the south facade (no face scanned at the jog)
	struct P2
	{
		double x, y;
	};
	const std::vector<P2> poly = {{0, 0}, {6, 0}, {6, 0.3}, {10, 0.3}, {10, 4}, {5, 4}, {5, 9}, {0, 9}};
	const size_t np = poly.size();
	for (size_t i = 0; i < np; ++i)
	{
		const P2 a = poly[i], b = poly[(i + 1) % np];
		const double L = std::hypot(b.x - a.x, b.y - a.y);
		if (L < 0.5)
			continue; // the jog face is not scanned
		const double ux = (b.x - a.x) / L, uy = (b.y - a.y) / L, nx = uy, ny = -ux; // outward normal for CCW
		for (double s = 0.05; s < L - 0.05; s += h)
			for (double z = 0; z <= H; z += h)
				add(a.x + ux * s, a.y + uy * s, z, nx, ny, 0);
	}
	for (double x = -2; x <= 12; x += 0.05) // ground
		for (double y = -2; y <= 11; y += 0.05)
			add(x, y, -0.01, 0, 0, 1);
	edgecore::Index idx;
	idx.build(xyz.data(), nrm.data(), xyz.size() / 3, 0.03f);
	edgecore::GrowParams gp;
	std::vector<edgecore::Plane> walls;
	for (size_t i = 0; i < np; ++i)
	{
		const P2 a = poly[i], b = poly[(i + 1) % np];
		if (std::hypot(b.x - a.x, b.y - a.y) < 0.5)
			continue;
		const float c[3] = {float(0.5 * (a.x + b.x)), float(0.5 * (a.y + b.y)), 1.5f};
		walls.push_back(edgecore::growPlane(idx, c, gp));
	}
	const float g[3] = {-1, -1, 0};
	const edgecore::Plane base = edgecore::growPlane(idx, g, gp);
	// shuffled click order
	std::vector<const edgecore::Plane*> sides;
	for (int i : {3, 0, 5, 1, 6, 2, 4})
		sides.push_back(&walls[size_t(i)]);
	const edgecore::Shape S = edgecore::closedShape(sides, base, nullptr, true, 10.0, &idx);
	if (!S.ok)
	{
		printf("shape failed: %s\n", S.error.c_str());
		return 1;
	}
	printf("outline: %zu vertices, area %.3f (true %.3f), perimeter %.3f\n", S.bottom.size(), S.area, 6 * 0.3 + 10 * 3.7 + 5 * 5 - 0.0, S.perimeter);
	double worst = 0;
	for (const auto& v : S.bottom)
	{
		double best = 1e9;
		for (const P2& p : poly)
			best = std::min(best, std::hypot(v[0] - p.x, v[1] - p.y));
		worst = std::max(worst, best);
		printf("  (%.3f %.3f)\n", v[0], v[1]);
	}
	const double trueArea = 6 * 4 + 4 * 3.7 + 5 * 5; // [0..6]x[0..4] + [6..10]x[0.3..4] + [0..5]x[4..9]
	printf("worst vertex error %.4f m, area error %.4f\n", worst, S.area - trueArea);
	// the same outline without a floor: level, where the points of the walls end
	bool noFloor = false;
	{
		// one wall is hidden up to 1.2 m: it does not decide the height
		std::vector<edgecore::Plane> w2 = walls;
		std::vector<uint32_t> kept;
		for (uint32_t j : w2[2].members)
			if (idx.xyz()[3 * size_t(j) + 2] > 1.2f)
				kept.push_back(j);
		w2[2].members = kept;
		std::vector<const edgecore::Plane*> s2;
		for (int i : {3, 0, 5, 1, 6, 2, 4})
			s2.push_back(&w2[size_t(i)]);
		const edgecore::Plane own = edgecore::baseFromSides(idx, s2, false);
		const edgecore::Shape S2 = edgecore::closedShape(s2, own, nullptr, true, 10.0, &idx);
		double diff = 0;
		for (size_t i = 0; i < S2.bottom.size() && i < S.bottom.size(); ++i)
			diff = std::max(diff, std::hypot(S2.bottom[i][0] - S.bottom[i][0], S2.bottom[i][1] - S.bottom[i][1]));
		printf("without a floor: ok %d, height %.3f, %zu vertices, corners moved %.4f m\n", S2.ok, own.c[2], S2.bottom.size(), diff);
		noFloor = S2.ok && S2.bottom.size() == S.bottom.size() && std::fabs(own.c[2]) < 0.05 && diff < 0.005;
		noFloor = noFloor && !edgecore::baseFromSides(idx, s2, true).ok; // no terrain classification here
	}
	// no ceiling: the top is where the points of the walls end beside the corners
	bool noCeiling = false;
	{
		// one wall is hidden above 1.8 m beside one of its corners
		std::vector<edgecore::Plane> w2 = walls;
		std::vector<uint32_t> kept;
		for (uint32_t j : w2[2].members)
			if (idx.xyz()[3 * size_t(j) + 2] < 1.8f || idx.xyz()[3 * size_t(j) + 1] < 2.0f)
				kept.push_back(j);
		w2[2].members = kept;
		std::vector<const edgecore::Plane*> s2;
		for (int i : {3, 0, 5, 1, 6, 2, 4})
			s2.push_back(&w2[size_t(i)]);
		edgecore::Plane above;
		above.ok = true;
		above.n[2] = -1, above.c[2] = 10;
		edgecore::Shape S2 = edgecore::closedShape(s2, base, &above, true, 10.0, &idx);
		noCeiling = edgecore::topFromSides(idx, s2, S2) && S2.top.size() == S.bottom.size();
		double dz = 0, dxy = 0;
		for (size_t i = 0; noCeiling && i < S2.top.size(); ++i)
		{
			dz = std::max(dz, std::fabs(S2.top[i][2] - H));
			dxy = std::max(dxy, std::hypot(S2.top[i][0] - S2.bottom[i][0], S2.top[i][1] - S2.bottom[i][1]));
		}
		printf("without a ceiling: %zu top vertices, height off by %.4f m, corners lean %.4f m\n", S2.top.size(), dz, dxy);
		noCeiling = noCeiling && dz < 0.03 && dxy < 0.01;
	}
	// 8 x 6 m houses: gable roof (eaves 3 m, ridge 6 m) and lean-to roof (3 m in front, 4.5 m at the back)
	std::vector<float> xyzL = std::move(xyz), nrmL = std::move(nrm); // the L-shape stays for its index
	for (int lean = 0; lean < 2; ++lean)
	{
		xyz.clear(), nrm.clear();
		auto roof = [lean](double y) { return lean ? 3.0 + 0.25 * y : 3.0 + 3.0 - std::fabs(y - 3.0); };
		for (double z = 0; z <= 6; z += h)
		{
			for (double x = 0.05; x < 8; x += h)
				for (double y : {0.0, 6.0})
					if (z <= roof(y))
						add(x, y, z, 0, y > 0 ? 1 : -1, 0);
			for (double y = 0.05; y < 6; y += h)
				for (double x : {0.0, 8.0})
					if (z <= roof(y))
						add(x, y, z, x > 0 ? 1 : -1, 0, 0);
		}
		edgecore::Index hi;
		hi.build(xyz.data(), nrm.data(), xyz.size() / 3, 0.03f);
		std::vector<edgecore::Plane> w;
		for (const std::array<float, 3> c : {std::array<float, 3>{4, 0, 1.5f}, {8, 3, 1.5f}, {4, 6, 1.5f}, {0, 3, 1.5f}})
			w.push_back(edgecore::growPlane(hi, c.data(), gp));
		const std::vector<const edgecore::Plane*> s = {&w[0], &w[1], &w[2], &w[3]};
		edgecore::Plane above;
		above.ok = true;
		above.n[2] = -1, above.c[2] = 10;
		edgecore::Shape S2 = edgecore::closedShape(s, edgecore::baseFromSides(hi, s, false), &above, true, 10.0, &hi);
		const bool got = edgecore::topFromSides(hi, s, S2) && S2.top.size() == 4;
		double dz = 0;
		for (const auto& v : S2.top)
			dz = std::max(dz, std::fabs(v[2] - roof(v[1])));
		printf("%s roof: top found %d, corner heights off by %.4f m\n", lean ? "lean-to" : "gable", got, dz);
		noCeiling = noCeiling && got && dz < 0.05;
	}
	// floor plan of the "storey": cut 1 m above the clicked ground
	edgecore::Segmentation seg;
	edgecore::segment(idx, gp, seg);
	const edgecore::FloorPlan FP = edgecore::floorPlan(idx, seg, g, edgecore::FloorPlanParams{});
	size_t nv = 0;
	for (const auto& L : FP.lines)
		nv += L.size();
	printf("floor plan: ok %d %s, %zu segments, %zu polylines, %zu vertices, %zu corners joined\n", FP.ok, FP.error.c_str(), FP.segments, FP.lines.size(), nv,
	       FP.corners);
	const bool ok = noFloor && noCeiling && S.bottom.size() == 8 && worst < 0.02 && std::fabs(S.area - trueArea) < 0.1 && FP.ok && FP.lines.size() <= 2 && FP.corners >= 5;
	printf(ok ? "OK\n" : "FAILED\n");
	return ok ? 0 : 1;
}
