// V2 overhead wires: a catenary (contact wire zigzagging +-0.25 m between supports every 30 m, messenger
// 1.2 m above it with its sag, droppers every 6 m, poles 3.5 m beside the supports, a tree hiding 8 m of
// it, a second track's contact wire 4.5 m away) and a power line (spans of 80 m, sag 2.2 m, an angle of
// 12 deg at a tower). The wire is followed from one click through the supports; messenger, droppers,
// supports, poles and the height above the ground are found.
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

struct Cloud
{
	std::vector<float> X;
	std::mt19937 rng{3};
	std::normal_distribution<double> nz{0, 0.004};
	void add(double x, double y, double z) { X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(z + nz(rng))}); }
	// a round conductor (radius r) sampled along a polyline function
	template <class F> void wire(F at, double s0, double s1, double r, double step = 0.01)
	{
		std::uniform_real_distribution<double> ang(0, 2 * M_PI);
		for (double s = s0; s <= s1; s += step)
		{
			const Vertex p = at(s);
			const double a = ang(rng);
			add(p[0], p[1] + r * std::cos(a), p[2] + r * std::sin(a));
		}
	}
};

int main()
{
	const double PI = 3.14159265358979;
	// ------------------------------------------------------------ catenary along x, supports every 30 m
	{
		Cloud C;
		const double span = 30, z0 = 5.6;
		auto stagger = [&](double x) { // +-0.25 alternating at the supports, straight between
			const double k = std::floor(x / span), t = x / span - k;
			const double a = (int(k) % 2 ? 0.25 : -0.25), b = -a;
			return a + (b - a) * t;
		};
		auto contact = [&](double x) { return Vertex{x, stagger(x), z0}; };
		auto messenger = [&](double x) {
			const double t = x / span - std::floor(x / span);
			return Vertex{x, 0.0, z0 + 1.2 - 4 * 0.35 * t * (1 - t)};
		};
		auto hidden = [](double x) { return x > 71 && x < 79; }; // a tree in front of it
		for (double x = 0; x <= 150; x += 0.01)
			if (!hidden(x))
			{
				C.wire([&](double) { return contact(x); }, 0, 0, 0.007);
				C.wire([&](double) { return messenger(x); }, 0, 0, 0.006);
				// the second track
				C.add(x, 4.5 + stagger(x), z0 + C.nz(C.rng));
			}
		// droppers every 6 m (from the contact wire up to the messenger)
		for (double x = 3; x < 150; x += 6)
			if (!hidden(x))
				for (double z = contact(x)[2]; z <= messenger(x)[2]; z += 0.01)
					C.add(x, stagger(x) * (1 - (z - z0) / 1.2), z);
		// poles beside the supports (0.3 m square, 0..8 m), arms to the wire
		for (double x = 0; x <= 150; x += span)
		{
			for (double z = 0; z <= 8; z += 0.02)
				for (double a = -0.15; a <= 0.15; a += 0.03)
				{
					C.add(x + a, -3.5 - 0.15, z), C.add(x + a, -3.5 + 0.15, z);
					C.add(x - 0.15, -3.5 + a, z), C.add(x + 0.15, -3.5 + a, z);
				}
			for (double y = -3.5; y <= stagger(x); y += 0.01)
				C.add(x, y, z0 + 0.6);
		}
		// the tree crown: a cloud of points around the hidden stretch
		std::uniform_real_distribution<double> u(0, 1);
		for (int i = 0; i < 60000; ++i)
			C.add(70 + 10 * u(C.rng), -1.5 + 3 * u(C.rng), 3 + 4.5 * u(C.rng));
		// the ground
		for (double x = -2; x <= 152; x += 0.05)
			for (double y = -5; y <= 7; y += 0.05)
				C.add(x, y, 0.0);
		edgecore::TileSource::Access acc;
		acc.xyz = C.X.data();
		acc.n = C.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::WireParams wp;
		const Vertex click = {44.0, stagger(44.0) + 0.005, z0 + 0.004};
		v2::WireTpl T = v2::learnWire(src, click, wp);
		printf("catenary: learn %s r %.3f slab %.2f expect %.1f\n", T.ok ? "ok" : T.error.c_str(), T.radius, T.slab, T.expect);
		check(T.ok, "learned at the click");
		v2::Result R = v2::traceWire(src, T, wp);
		double worst = 0, xMin = 1e9, xMax = -1e9;
		for (const auto& s : R.st)
		{
			xMin = std::min(xMin, s.pos[0]), xMax = std::max(xMax, s.pos[0]);
			if (!hidden(s.pos[0]))
				worst = std::max(worst, std::hypot(s.pos[1] - stagger(s.pos[0]), s.pos[2] - z0));
		}
		printf("   traced %.1f m (x %.2f..%.2f) %zu st, worst %.3f, %s / %s\n", R.length, xMin, xMax, R.st.size(), worst, R.stopBack.c_str(), R.stopFront.c_str());
		check(xMin < 0.5 && xMax > 149.5, "followed through all the supports and the tree");
		check(worst < 0.02, "on the contact wire within 2 cm");
		const auto d = v2::doubtStretches(R.st, wp.minConf);
		bool treeUnc = false;
		for (auto [i, j] : d)
			treeUnc = treeUnc || (R.st[i].pos[0] < 79.5 && R.st[j].pos[0] > 70.5);
		check(treeUnc, "the stretch behind the tree is uncertain");
		const v2::WireShape W = v2::wireShape(R.st);
		printf("   supports:");
		int near = 0;
		for (size_t k : W.supports)
		{
			printf(" %.1f", R.st[k].pos[0]);
			const double r = std::fmod(R.st[k].pos[0] + 1e-9, span);
			near += std::min(r, span - r) < 2.0;
		}
		printf("\n");
		check(near >= int(W.supports.size()) - 1 && W.supports.size() >= 6, "supports at the zigzag points (every 30 m)");
		Vertex up;
		const bool hasUp = v2::findWireAbove(src, T, R.st, up);
		printf("   above: %s %.2f %.2f %.2f\n", hasUp ? "found" : "-", up[0], up[1], up[2]);
		check(hasUp && std::fabs(up[2] - messenger(up[0])[2]) < 0.05, "the messenger above");
		if (hasUp)
		{
			v2::WireTpl T2 = v2::learnWire(src, up, wp);
			v2::Result M = v2::traceWire(src, T2, wp);
			double w2 = 0;
			for (const auto& s : M.st)
				if (!hidden(s.pos[0]))
					w2 = std::max(w2, std::hypot(s.pos[1], s.pos[2] - messenger(s.pos[0])[2]));
			printf("   messenger %.1f m, worst %.3f\n", M.length, w2);
			check(M.length > 140 && w2 < 0.03, "the messenger followed (sag)");
			const auto dr = v2::findDroppers(src, R.st, M.st);
			printf("   droppers %zu:", dr.size());
			int ok = 0;
			for (const auto& q : dr)
			{
				printf(" %.1f", q[0]);
				ok += std::fabs(std::fmod(q[0] - 3 + 600, 6.0) - 0) < 0.3 || std::fabs(std::fmod(q[0] - 3 + 600, 6.0) - 6) < 0.3;
			}
			printf("\n");
			check(dr.size() >= 20 && ok >= int(dr.size()) - 1, "droppers every 6 m");
		}
		auto P = v2::polesNear(src, R.st[W.supports[2]].pos, 8.0);
		if (!P.empty())
			printf("   pole at %.2f %.2f h %.2f w %.2f\n", P[0].foot[0], P[0].foot[1], P[0].height, P[0].width);
		check(!P.empty() && std::fabs(P[0].foot[1] + 3.5) < 0.2 && std::fabs(P[0].height - 8) < 0.5, "the pole of a support");
		double h = 0;
		Vertex g;
		check(v2::heightAboveGround(src, R.st[W.supports[2]].pos, h, g) && std::fabs(h - z0) < 0.05, "height above the ground");
		printf("   height %.2f\n", h);
		// a click on the pole is not a wire
		v2::WireTpl Tp = v2::learnWire(src, {30.0, -3.35, 4.0}, wp);
		check(!Tp.ok, "a pole is not a wire");
		// stepping
		{
			v2::WireParams q = wp;
			q.maxStations = 0;
			v2::WireTpl T3 = v2::learnWire(src, click, q);
			v2::Result S = v2::traceWire(src, T3, q);
			const size_t n0 = S.st.size();
			q.maxStations = 3;
			std::string why;
			const bool ok = v2::advanceWire(src, T3, S.st, true, q, why);
			check(ok && S.st.size() == n0 + 3, "stepping a wire");
		}
	}
	// ------------------------------------------------------------ power line: spans of 80 m, sag 2.2 m, an angle
	{
		Cloud C;
		const double L = 80, sag = 2.2, top = 12.0;
		const double ang = 12.0 * PI / 180;
		// towers at s = 0, 80 (angle), 160, 240 along a polyline in plan
		auto plan = [&](double s) {
			if (s <= 80)
				return std::array<double, 2>{s, 0.0};
			return std::array<double, 2>{80 + (s - 80) * std::cos(ang), (s - 80) * std::sin(ang)};
		};
		auto zAt = [&](double s) {
			const double t = s / L - std::floor(s / L);
			return top - 4 * sag * t * (1 - t);
		};
		for (double s = 0; s <= 240; s += 0.03) // sparser: far from the scanner
		{
			const auto p = plan(s);
			C.add(p[0], p[1], zAt(s));
		}
		for (double s = 0; s <= 240; s += L)
		{
			const auto p = plan(s);
			for (double z = 0; z <= top + 1; z += 0.05)
				for (double a = -0.6; a <= 0.6; a += 0.1)
					C.add(p[0] + a, p[1] - 1.5, z), C.add(p[0] + a, p[1] + 1.5, z);
		}
		for (double x = -2; x <= 245; x += 0.15)
			for (double y = -4; y <= 40; y += 0.15)
				C.add(x, y, 0);
		edgecore::TileSource::Access acc;
		acc.xyz = C.X.data();
		acc.n = C.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::WireParams wp;
		const auto pc = plan(40);
		v2::WireTpl T = v2::learnWire(src, {pc[0], pc[1], zAt(40)}, wp);
		check(T.ok, "power line: learned");
		v2::Result R = v2::traceWire(src, T, wp);
		printf("power line: %.1f m, %zu st, %s / %s\n", R.length, R.st.size(), R.stopBack.c_str(), R.stopFront.c_str());
		bool past = false;
		for (const auto& s : R.st)
			past = past || s.pos[1] > 10;
		std::vector<v2::CornerOption> opts;
		if (!past)
		{
			opts = v2::wireCornerOptions(src, T, R.st, true, wp);
			if (!opts.empty())
			{
				std::string why;
				v2::takeWireCorner(src, T, R.st, true, opts[0], wp, why);
				for (const auto& s : R.st)
					past = past || s.pos[1] > 10;
				printf("   round the angle tower: %.1f deg\n", opts[0].turnDeg);
			}
		}
		double worst = 0;
		for (const auto& s : R.st)
		{
			if (std::hypot(s.pos[0] - 80, s.pos[1]) < 1.0 || &s == &R.st.front() || &s == &R.st.back())
				continue; // the top of the angle tower (clamps, jumpers in reality), the ends (slab overhang)
			// nearest true point
			double bd = 1e9;
			for (double q = 0; q <= 240; q += 0.05)
			{
				const auto p = plan(q);
				bd = std::min(bd, std::hypot(std::hypot(s.pos[0] - p[0], s.pos[1] - p[1]), s.pos[2] - zAt(q)));
			}
			if (bd > 0.05 && std::getenv("WIRE_DEBUG"))
				printf("     off %.3f at %.2f %.2f %.2f%s%s\n", bd, s.pos[0], s.pos[1], s.pos[2], s.manual ? " manual" : "", s.bridged ? " gap" : "");
			worst = std::max(worst, bd);
		}
		printf("   worst %.3f (without the tower top)\n", worst);
		check(past, "past the angle tower (followed or round the corner)");
		check(worst < 0.05, "on the power line within 5 cm");
		const v2::WireShape W = v2::wireShape(R.st);
		printf("   spans:");
		for (const auto& S : W.spans)
			printf(" %.1f m sag %.2f", S.length, S.sag);
		printf("\n");
		bool full = false;
		for (const auto& S : W.spans)
			full = full || (std::fabs(S.length - 80) < 3 && std::fabs(S.sag - sag) < 0.15);
		check(full, "a full span: 80 m, sag 2.2 m");
	}
	printf(fails ? "FAILED %d\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
