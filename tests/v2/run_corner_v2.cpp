// V2 stage C: uncertain stretches (a clean kerb has none, a missing / low stretch is found), editing
// (move with fall-off, delete, split, delete a piece) and "around the corner" (a kerb turning 90 deg).
#include "TraceV2.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using edgecore::Vertex;

static int fails = 0;
static void check(bool ok, const char* what)
{
	if (!ok)
	{
		printf("   !! %s\n", what);
		++fails;
	}
}

struct Scene
{
	std::vector<float> X;
	std::mt19937 rng{7};
	std::normal_distribution<double> nz{0, 0.003};
	void add(double x, double y, double z) { X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(z + nz(rng))}); }
};

static void printStretches(const std::vector<v2::Station>& st, const std::vector<std::pair<size_t, size_t>>& d)
{
	for (auto [a, b] : d)
		printf("     uncertain %zu..%zu  x %.2f..%.2f y %.2f..%.2f\n", a, b, st[a].pos[0], st[b].pos[0], st[a].pos[1], st[b].pos[1]);
}

int main()
{
	const double h = 0.012;
	// 1) straight kerb x 0..30 (foot y = 0): 14 cm high, a 1 m stretch without the kerb face and the
	//    sidewalk (x 14..15: an occlusion), 4 cm high at x 22..24 (lowered)
	{
		Scene S;
		for (double x = 0; x <= 30; x += h)
		{
			const bool hole = x > 14 && x < 15;
			const double H = (x > 22 && x < 24) ? 0.04 : 0.14;
			for (double y = -1.0; y <= 0; y += h)
				S.add(x, y, 0);
			if (hole)
				continue;
			for (double z = 0; z <= H; z += h)
				S.add(x, 0, z);
			for (double y = 0; y <= 1.0; y += h)
				S.add(x, y, H);
		}
		edgecore::TileSource::Access acc;
		acc.xyz = S.X.data();
		acc.n = S.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		const Vertex a = {5, 0.01, 0}, b = {6, 0, 0};
		v2::Template T = v2::learn(src, a, b, p);
		v2::Result R = v2::trace(src, T, a, b, p);
		v2::smoothStations(R.st);
		const auto d = v2::doubtStretches(R.st);
		printf("1 kerb: %zu stations x %.2f..%.2f, %zu uncertain stretches\n", R.st.size(), R.st.front().pos[0], R.st.back().pos[0], d.size());
		printStretches(R.st, d);
		bool hole = false, clean = true;
		for (auto [i, j] : d)
		{
			const double x0 = R.st[i].pos[0], x1 = R.st[j].pos[0];
			if (x0 < 15.3 && x1 > 13.7)
				hole = true;
			else if (!(x0 < 24.5 && x1 > 21.5))
				clean = false; // only the hole and the lowered stretch may be uncertain
		}
		check(hole, "the occlusion is an uncertain stretch");
		check(clean, "no uncertain stretch on the clean kerb");
		check(R.st.back().pos[0] > 29.5, "traced to the end");

		// editing
		auto st = R.st;
		size_t k = 0;
		for (size_t j = 0; j < st.size(); ++j)
			if (std::fabs(st[j].pos[0] - 8.0) < std::fabs(st[k].pos[0] - 8.0))
				k = j;
		const Vertex P = {st[k].pos[0], st[k].pos[1] + 0.10, st[k].pos[2]};
		v2::moveVertex(st, k, P, 1.2); // stations every 0.5 m here
		double maxNb = 0;
		int moved = 0;
		for (size_t j = 0; j < st.size(); ++j)
			if (j != k && st[j].manual)
			{
				++moved;
				const double dy = st[j].pos[1] - R.st[j].pos[1];
				const double dx = std::fabs(st[j].pos[0] - st[k].pos[0]);
				check(dy > -1e-9 && dy < 0.10 + 1e-9 && dy <= 0.10 * (1 - dx / 1.2) + 0.01, "fall-off of the neighbours");
				maxNb = std::max(maxNb, dx);
			}
		printf("   move: vertex %zu +10 cm, %d neighbours follow (to %.2f m)\n", k, moved, maxNb);
		check(st[k].manual && std::fabs(st[k].pos[1] - P[1]) < 1e-9, "the vertex is where it was put");
		check(moved >= 2 && maxNb < 1.2, "neighbours within the radius follow");
		const size_t n0 = st.size();
		check(v2::splitAt(st, k), "split");
		int pieces = 0;
		for (const auto& s : st)
			pieces = std::max(pieces, s.piece + 1);
		check(st.size() == n0 + 1 && pieces >= 2 && st[k].pos == st[k + 1].pos && st[k].piece + 1 == st[k + 1].piece, "split doubles the vertex into two pieces");
		v2::deletePiece(st, 0);
		check(st.front().pos == P, "the first piece deleted");
		const size_t n1 = st.size();
		v2::deleteVertex(st, 3);
		check(st.size() == n1 - 1, "a vertex deleted");
		check(!v2::splitAt(st, 0), "no split at an end");
	}

	// 2) a sidewalk corner: kerb foot along y = 0 (x 0..10), then along x = 10 (y 0..10); road outside
	{
		Scene S;
		for (double x = 0; x <= 14; x += h)
			for (double y = -1.5; y <= 11; y += h)
				S.add(x, y, (x < 10 && y > 0) ? 0.14 : 0.0);
		for (double x = 0; x <= 10; x += h)
			for (double z = 0; z <= 0.14; z += h)
				S.add(x, 0, z);
		for (double y = 0; y <= 11; y += h)
			for (double z = 0; z <= 0.14; z += h)
				S.add(10, y, z);
		edgecore::TileSource::Access acc;
		acc.xyz = S.X.data();
		acc.n = S.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		p.both = false;
		const Vertex a = {5, 0.01, 0}, b = {6, 0, 0};
		v2::Template T = v2::learn(src, a, b, p);
		v2::Result R = v2::trace(src, T, a, b, p);
		printf("2 corner: traced to %.3f %.3f (%s)\n", R.st.back().pos[0], R.st.back().pos[1], R.stopFront.c_str());
		check(R.st.back().pos[0] > 9.5 && R.st.back().pos[0] < 10.1 && std::fabs(R.st.back().pos[1]) < 0.05, "stops at the corner");
		auto opts = v2::cornerOptions(src, T, R.st, true, p);
		for (const auto& o : opts)
			printf("   option turn %.1f conf %.2f corner %.3f %.3f start %.3f %.3f\n", o.turnDeg, o.conf, o.corner[0], o.corner[1], o.start[0], o.start[1]);
		check(!opts.empty() && std::fabs(opts[0].turnDeg - 90) < 8, "the best option turns left 90 deg");
		if (!opts.empty())
		{
			check(std::hypot(opts[0].corner[0] - 10, opts[0].corner[1]) < 0.04, "corner within 4 cm");
			auto st = R.st;
			std::string why;
			check(v2::takeCorner(src, T, st, true, opts[0], p, why), "take the corner");
			double worst = 0;
			bool afterCorner = false;
			for (const auto& s : st)
				if (s.pos[1] > 0.3)
				{
					afterCorner = true;
					worst = std::max(worst, std::hypot(s.pos[0] - 10, s.pos[2]));
				}
			printf("   after the corner to y %.2f (%s), worst %.3f\n", st.back().pos[1], why.c_str(), worst);
			check(afterCorner && st.back().pos[1] > 10.5, "followed after the corner to the end");
			check(worst < 0.02, "on the foot after the corner");
		}
		// the back end (the line traced the other way: from y 8 to y 7 towards the corner)
		const Vertex a2 = {10.0, 8, 0}, b2 = {10.0, 7, 0};
		v2::Template T2 = v2::learn(src, a2, b2, p);
		v2::Result R2 = v2::trace(src, T2, a2, b2, p);
		auto opts2 = v2::cornerOptions(src, T2, R2.st, true, p);
		printf("   reverse: end %.3f %.3f, %zu options%s\n", R2.st.back().pos[0], R2.st.back().pos[1], opts2.size(),
		       opts2.empty() ? "" : (" first turn " + std::to_string(int(std::lround(opts2[0].turnDeg)))).c_str());
		check(!opts2.empty() && std::fabs(opts2[0].turnDeg + 90) < 8, "reverse: the corner turns right 90 deg");
		// the same from the back end of a line traced away from the corner
		const Vertex a3 = {10.0, 7, 0}, b3 = {10.0, 8, 0};
		v2::Template T3 = v2::learn(src, a3, b3, p);
		v2::Params pb = p;
		pb.both = true;
		v2::Result R3 = v2::trace(src, T3, a3, b3, pb);
		auto opts3 = v2::cornerOptions(src, T3, R3.st, false, pb);
		check(!opts3.empty(), "back end: options");
		if (!opts3.empty())
		{
			auto st = R3.st;
			std::string why;
			v2::takeCorner(src, T3, st, false, opts3[0], pb, why);
			printf("   back end: line now starts at %.2f %.2f\n", st.front().pos[0], st.front().pos[1]);
			check(st.front().pos[0] < 1.0 && std::fabs(st.front().pos[1]) < 0.03, "back end: followed round the corner to x 0");
		}
	}
	printf(fails ? "FAILED %d\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
