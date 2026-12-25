// V2 editing: stepping (only the clicked stretch, then a few stations at a time, both ends), a line drawn
// by hand that continues automatically, and a correction by a click near a wrong part of the line.
#include "TraceV2.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>
#include <cstdlib>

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

int main()
{
	// a kerb along x from 0 to 30 (foot at y = 0, z = 0; 14 cm high, sidewalk at y > 0)
	std::mt19937 rng(3);
	std::normal_distribution<double> nz(0, 0.003);
	std::vector<float> X;
	const double h = 0.012;
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(z + nz(rng))}); };
	for (double x = 0; x <= 30; x += h)
	{
		for (double y = -1.0; y <= 0; y += h)
			add(x, y, 0);
		for (double z = 0; z <= 0.14; z += h)
			add(x, 0, z);
		for (double y = 0; y <= 1.0; y += h)
			add(x, y, 0.14);
	}
	edgecore::TileSource::Access acc;
	acc.xyz = X.data();
	acc.n = X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);
	auto worst = [](const std::vector<v2::Station>& st) {
		double w = 0;
		for (const auto& s : st)
			w = std::max(w, std::hypot(s.pos[1], s.pos[2]));
		return w;
	};
	auto span = [](const std::vector<v2::Station>& st, double& x0, double& x1) {
		x0 = 1e9, x1 = -1e9;
		for (const auto& s : st)
			x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]);
	};
	const Vertex a = {10, 0.01, 0}, b = {11, 0.0, 0};
	// 1 stepping: only the clicked stretch, then 3 stations at a time at the front, then at the back
	{
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		p.maxStations = 0;
		v2::Template T = v2::learn(src, a, b, p);
		v2::Result R = v2::trace(src, T, a, b, p);
		double x0, x1;
		span(R.st, x0, x1);
		const size_t n0 = R.st.size();
		printf("1 stepping: clicked stretch only: %zu stations %.2f - %.2f\n", n0, x0, x1);
		check(R.ok && x0 > 9.9 && x1 < 11.1, "only the clicked stretch");
		p.maxStations = 3;
		std::string why;
		int steps = 0;
		while (v2::advance(src, T, R.st, true, p, why) && steps < 200)
			++steps;
		span(R.st, x0, x1);
		printf("   front: %d steps of 3, now %.2f - %.2f (end 30), stop %s\n", steps, x0, x1, why.c_str());
		check(x1 > 29.95 && steps > 3, "stepping to the front end");
		int back = 0;
		while (back < 3 && v2::advance(src, T, R.st, false, p, why))
			++back;
		span(R.st, x0, x1);
		int maxPiece = 0;
		for (const auto& q : R.st)
			maxPiece = std::max(maxPiece, q.piece);
		printf("   back: 3 steps, now from %.2f, worst foot %.4f, pieces %d\n", x0, worst(R.st), maxPiece + 1);
		check(x0 < 9.5 && worst(R.st) < 0.01 && maxPiece == 0, "stepping at the back end");
		// undo the last vertex at the front (arrow down): just pop it
		R.st.pop_back();
		check(!R.st.empty(), "undo a vertex");
	}
	// 2 drawn by hand (two vertices on the foot), then automatic from that end
	{
		std::vector<v2::Station> st(2);
		st[0].pos = {5.0, 0.0, 0.0}, st[1].pos = {5.6, 0.0, 0.0};
		st[0].manual = st[1].manual = true;
		st[0].dir = st[1].dir = {1, 0, 0};
		v2::Template T; // none yet: learned from the last vertices
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		std::string why;
		const bool ok = v2::advance(src, T, st, true, p, why);
		double x0, x1;
		span(st, x0, x1);
		printf("2 by hand, then auto: ok %d (%s), %.2f - %.2f, worst foot %.4f, manual kept %d\n", int(ok), why.c_str(), x0, x1, worst(st), int(st[0].manual && st[1].manual));
		check(ok && x1 > 29.95 && worst(st) < 0.01 && st[1].pos[0] == 5.6, "continue a hand-drawn line");
	}
	// 3 correction: a wrong stretch (18 - 22 m moved 0.3 m onto the sidewalk) fixed by one click at 18.2
	{
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		v2::Template T = v2::learn(src, a, b, p);
		v2::Result R = v2::trace(src, T, a, b, p);
		std::vector<v2::Station> st = R.st;
		for (auto& s : st)
			if (s.pos[0] > 18 && s.pos[0] < 22)
				s.pos[1] += 0.3, s.pos[2] += 0.14;
		const double before = worst(st);
		const size_t n0 = st.size();
		std::string why;
		const bool ok = v2::correctAt(src, T, st, Vertex{18.2, 0.02, 0.0}, true, p, why);
		double x0, x1;
		span(st, x0, x1);
		printf("3 correction: wrong part %.3f -> ok %d (%s), worst foot %.4f, %.2f - %.2f, stations %zu -> %zu\n", before, int(ok), why.c_str(), worst(st), x0, x1, n0, st.size());
		if (getenv("ST"))
			for (const auto& q : st)
				if (std::hypot(q.pos[1], q.pos[2]) > 0.01)
					printf("     bad %.3f %.3f %.3f conf %.2f bridged %d\n", q.pos[0], q.pos[1], q.pos[2], q.conf, int(q.bridged));
		check(ok && worst(st) < 0.01 && x0 < 0.05 && x1 > 29.95, "correction by a click");
		// a click beside the kerb (on the sidewalk, 40 cm away) is refused
		std::vector<v2::Station> st2 = R.st;
		const bool bad = v2::correctAt(src, T, st2, Vertex{15.0, 0.4, 0.14}, true, p, why);
		printf("   click on the sidewalk: ok %d (%s)\n", int(bad), why.c_str());
		check(!bad, "a correction off the line is refused");
		// towards the back end
		std::vector<v2::Station> st3 = R.st;
		for (auto& s : st3)
			if (s.pos[0] > 3 && s.pos[0] < 6)
				s.pos[1] += 0.3, s.pos[2] += 0.14;
		const bool okB = v2::correctAt(src, T, st3, Vertex{5.8, 0.0, 0.0}, false, p, why);
		span(st3, x0, x1);
		printf("   towards the back: ok %d (%s), worst foot %.4f, %.2f - %.2f\n", int(okB), why.c_str(), worst(st3), x0, x1);
		check(okB && worst(st3) < 0.01 && x0 < 0.05, "correction towards the back end");
	}
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
