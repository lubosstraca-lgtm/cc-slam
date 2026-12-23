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

static double segDist(const Vertex& p, const Vertex& a, const Vertex& b)
{
	double d[3], r[3], L2 = 0, t = 0;
	for (int i = 0; i < 3; ++i)
		d[i] = b[i] - a[i], r[i] = p[i] - a[i], L2 += d[i] * d[i], t += d[i] * r[i];
	t = L2 > 1e-12 ? std::clamp(t / L2, 0.0, 1.0) : 0.0;
	return std::hypot(r[0] - t * d[0], r[1] - t * d[1], r[2] - t * d[2]);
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

//! a sparse power line: noisy stations, some clearly off; few vertices, the true wire kept
static void noisyWire()
{
	printf("the drawn line of a noisy wire\n");
	unsigned seed = 7;
	auto rnd = [&seed]() {
		seed = seed * 1103515245u + 12345u;
		return double((seed >> 16) & 0x7fff) / 32767.0;
	};
	auto gauss = [&rnd]() {
		double g = 0;
		for (int i = 0; i < 12; ++i)
			g += rnd();
		return g - 6.0;
	};
	// two spans of 60 m, 1.2 m of sag, a bend of 6 deg at the support between them
	const double bend = 6.0 * 3.14159265358979 / 180;
	auto truth = [&](double x) -> Vertex {
		const double u = x < 60 ? x : x - 60, z = 12 - 1.2 * (1 - std::pow((u - 30) / 30, 2));
		return x < 60 ? Vertex{x, 0, z} : Vertex{60 + u * std::cos(bend), u * std::sin(bend), z};
	};
	std::vector<v2::Station> st;
	for (double x = 0; x <= 120.001; x += 0.5)
	{
		if (x > 85 && x < 91)
			continue; // a gap
		v2::Station s;
		s.pos = truth(x);
		const bool off = st.size() % 23 == 11;
		for (int c = 1; c < 3; ++c)
			s.pos[size_t(c)] += 0.006 * gauss() + (off ? 0.06 : 0.0);
		st.push_back(s);
	}
	for (double tol : {0.01, 0.03})
	{
		const auto D = v2::wireDrawn(st, v2::wireShape(st), 0, tol, 5.0);
		double worst = 0, nearest = 1e9;
		for (double x = 0; x <= 120; x += 0.1)
		{
			double bd = 1e9;
			for (size_t k = 0; k + 1 < D.size(); ++k)
				bd = std::min(bd, segDist(truth(x), D[k], D[k + 1]));
			worst = std::max(worst, bd);
		}
		for (size_t k = 1; k < D.size(); ++k)
			nearest = std::min(nearest, std::hypot(D[k][0] - D[k - 1][0], D[k][1] - D[k - 1][1]));
		printf("   tolerance %.3f: %zu stations -> %zu vertices, off the true wire %.3f, the shortest piece %.2f m\n", tol, st.size(), D.size(), worst, nearest);
		check(D.size() <= (tol < 0.02 ? 30u : 20u) && nearest > 1.0, "a noisy wire: few vertices");
		check(worst < tol + 0.006, "a noisy wire: its true shape within the tolerance");
	}
}

int main()
{
	noisyWire();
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
			int ok = 0, tiltOk = 0;
			for (const auto& D : dr)
			{
				const Vertex& q = D.bottom;
				printf(" %.1f/%.0f", q[0], D.tiltDeg);
				ok += std::fabs(std::fmod(q[0] - 3 + 600, 6.0) - 0) < 0.3 || std::fabs(std::fmod(q[0] - 3 + 600, 6.0) - 6) < 0.3;
				// the true tilt: from the zigzag up to the messenger on the axis
				const double tt = std::atan2(std::fabs(stagger(q[0])), messenger(q[0])[2] - z0) * 180 / PI;
				tiltOk += std::fabs(D.tiltDeg - tt) < 3.0 && std::fabs(D.top[1]) < 0.06;
			}
			printf("\n");
			check(dr.size() >= 20 && ok >= int(dr.size()) - 1, "droppers every 6 m");
			check(tiltOk >= int(dr.size()) - 2, "droppers slanted as they are (tilt within 3 deg, top on the messenger)");
			const auto cand = v2::wiresAbove(src, T, R.st);
			check(!cand.empty() && std::fabs(cand[0][2] - messenger(cand[0][0])[2]) < 0.05, "wiresAbove: the messenger first");
		}
		// the drawn line: far fewer vertices, the stations within 1 cm (12 mm with their noise)
		{
			const auto D = v2::wireDrawn(R.st, W, 0, 0.01, 5.0);
			double off = 0;
			for (const auto& s : R.st)
			{
				if (hidden(s.pos[0]))
					continue;
				double bd = 1e9;
				for (size_t k = 0; k + 1 < D.size(); ++k)
					bd = std::min(bd, segDist(s.pos, D[k], D[k + 1]));
				off = std::max(off, bd);
			}
			printf("   drawn: %zu stations -> %zu vertices, off %.3f\n", R.st.size(), D.size(), off);
			check(D.size() * 4 < R.st.size() && off < 0.015, "the drawn wire: few vertices, its real shape");
			const auto D1 = v2::wireDrawn(R.st, W, 1, 0.01, 5.0);
			printf("   every 5 m: %zu vertices\n", D1.size());
			check(D1.size() >= 28 && D1.size() <= 45, "the drawn wire: about every 5 m");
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
	// ------------------------------------------------------------ simplify3: plan / height tolerances, fixed vertices
	{
		std::vector<Vertex> L;
		std::vector<char> fx;
		for (int i = 0; i <= 100; ++i)
		{
			const double x = 0.1 * i;
			// 1.5 cm bump in plan at x = 3, a 1.5 cm bump in height at x = 7, a vertex placed by hand at x = 5
			L.push_back({x, std::fabs(x - 3) < 0.05 ? 0.015 : 0.0, std::fabs(x - 7) < 0.05 ? 0.015 : 0.0});
			fx.push_back(i == 50);
		}
		auto K = v2::simplify3(L, 0.02, 0.01, fx);
		bool has5 = false, has7 = false, has3 = false;
		for (size_t i : K)
			has5 = has5 || i == 50, has7 = has7 || i == 70, has3 = has3 || i == 30;
		printf("simplify3: %zu vertices\n", K.size());
		check(has5 && has7 && !has3 && K.size() <= 7, "simplify3: height bump kept (1 cm), plan bump not (2 cm), fixed vertex kept");
	}
	// ------------------------------------------------------------ messenger aside, a split, a crossing, a portal, a tilted pole
	for (int crossing = 0; crossing <= 1; ++crossing)
	{
		Cloud C;
		const double z0 = 5.6, tan6 = std::tan(6.0 * PI / 180), tan5 = std::tan(5.0 * PI / 180);
		auto messenger = [&](double x) {
			const double t = x / 40 - std::floor(x / 40);
			return Vertex{x, 0.9, z0 + 1.2 - 4 * 0.3 * t * (1 - t)};
		};
		for (double x = 0; x <= 120; x += 0.01)
		{
			C.wire([&](double) { return Vertex{x, 0.0, z0}; }, 0, 0, 0.007);
			C.wire([&](double) { return messenger(x); }, 0, 0, 0.006);
			if (!crossing && x >= 60) // the split: a wire leaving to the left, rising a little
				C.wire([&](double) { return Vertex{x, (x - 60) * tan6, z0 + 0.02 * (x - 60)}; }, 0, 0, 0.007);
			if (crossing && x >= 20 && x <= 100) // the crossing: through the wire at x = 60
				C.wire([&](double) { return Vertex{x, (60 - x) * tan5, z0 + 0.01}; }, 0, 0, 0.007);
		}
		// droppers every 6 m: from the wire up to the messenger 0.9 m aside
		for (double x = 3; x < 120; x += 6)
		{
			const Vertex m = messenger(x);
			for (double t = 0; t <= 1; t += 0.005)
				C.add(x, t * m[1], z0 + t * (m[2] - z0));
		}
		// a portal at x = 40: a beam at 7.6 m from y -5 to +5, legs 0.3 m square
		for (double y = -5; y <= 5; y += 0.02)
			for (double a = -0.15; a <= 0.15; a += 0.05)
				C.add(40 + a, y, 7.6), C.add(40 + a, y, 7.3), C.add(40 - 0.15, y, 7.3 + a + 0.15), C.add(40 + 0.15, y, 7.3 + a + 0.15);
		for (double yl : {-5.0, 5.0})
			for (double z = 0; z <= 7.6; z += 0.02)
				for (double a = -0.15; a <= 0.15; a += 0.03)
					C.add(40 + a, yl - 0.15, z), C.add(40 + a, yl + 0.15, z), C.add(40 - 0.15, yl + a, z), C.add(40 + 0.15, yl + a, z);
		// a pole at x = 100 leaning 0.2 m towards +x over its 8 m
		for (double z = 0; z <= 8; z += 0.02)
		{
			const double ox = 0.2 * z / 8;
			for (double a = -0.15; a <= 0.15; a += 0.03)
				C.add(100 + ox + a, -3.65, z), C.add(100 + ox + a, -3.35, z), C.add(100 + ox - 0.15, -3.5 + a, z), C.add(100 + ox + 0.15, -3.5 + a, z);
		}
		for (double x = -2; x <= 122; x += 0.1)
			for (double y = -7; y <= 9; y += 0.1)
				C.add(x, y, 0.0);
		edgecore::TileSource::Access acc;
		acc.xyz = C.X.data();
		acc.n = C.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::WireParams wp;
		v2::WireTpl T = v2::learnWire(src, {20.0, 0.004, z0}, wp);
		check(T.ok, "aside: learned");
		v2::Result R = v2::traceWire(src, T, wp);
		double xMax = -1e9;
		for (const auto& s : R.st)
			xMax = std::max(xMax, s.pos[0]);
		printf("%s: traced to x %.2f, %s / %s\n", crossing ? "crossing" : "split", xMax, R.stopBack.c_str(), R.stopFront.c_str());
		check(R.stopFront == "fork" && xMax > (crossing ? 52 : 58) && xMax < (crossing ? 60 : 66), "stops where another wire joins");
		const v2::WireFork F = v2::wireFork(src, T, R.st, true);
		printf("   fork: %zu branches, %s, angle %.1f:", F.branches.size(), F.crossing ? "crossing" : "split", F.angleDeg);
		for (const auto& b : F.branches)
			printf(" %.1f/%.2f", b.turnDeg, b.rise);
		printf("\n");
		check(F.branches.size() == 2 && F.crossing == bool(crossing), "two branches, crossing or split told apart");
		check(F.branches.size() == 2 && std::fabs(F.angleDeg - (crossing ? 5 : 6)) < 2.0, "the angle between them");
		if (F.branches.size() == 2)
		{
			v2::WireTpl T1 = T;
			v2::Result R1 = R;
			std::string why;
			v2::takeWireBranch(src, T1, R1.st, true, F, crossing ? 0 : 1, false, wp, why);
			const Vertex e = R1.st.back().pos;
			printf("   branch %d: to %.2f %.2f %.2f (%s)\n", crossing ? 0 : 1, e[0], e[1], e[2], why.c_str());
			if (crossing)
				check(e[0] > 119 && std::fabs(e[1]) < 0.03, "straight on through the crossing");
			else
				check(e[0] > 119 && std::fabs(e[1] - 60 * tan6) < 0.1 && std::fabs(e[2] - z0 - 1.2) < 0.1, "along the split-off wire");
			v2::WireTpl T2 = T;
			v2::Result R2 = R;
			v2::takeWireBranch(src, T2, R2.st, true, F, 0, true, wp, why);
			bool between = false;
			for (const auto& st : R2.st)
				between = between || (st.pos[0] > xMax + 0.5 && st.pos[0] < xMax + 4 && std::fabs(st.pos[1]) > 0.1 && std::fabs(st.pos[1]) < 0.3);
			printf("   through the middle: to x %.2f (%s)\n", R2.st.back().pos[0], why.c_str());
			if (std::getenv("WIRE_DEBUG"))
				for (const auto& st : R2.st)
					if (st.pos[0] > xMax - 1 && st.pos[0] < xMax + 14)
						printf("     %.2f %.3f %.3f%s\n", st.pos[0], st.pos[1], st.pos[2], st.manual ? " m" : "");
			check(R2.st.back().pos[0] > 70 && between, "through the middle of the two, then on");
		}
		if (!crossing)
		{
			const auto cand = v2::wiresAbove(src, T, R.st);
			printf("   above:");
			for (const auto& c : cand)
				printf(" (%.2f %.2f %.2f)", c[0], c[1], c[2]);
			printf("\n");
			check(!cand.empty() && std::fabs(cand[0][1] - 0.9) < 0.05 && std::fabs(cand[0][2] - messenger(cand[0][0])[2]) < 0.05, "the messenger 0.9 m aside");
			if (!cand.empty())
			{
				v2::WireTpl T2 = v2::learnWire(src, cand[0], wp);
				v2::Result M = v2::traceWire(src, T2, wp);
				const auto dr = v2::findDroppers(src, R.st, M.st);
				// clipped to the stretch of the contact wire (here: x 30..50 of it)
				{
					std::vector<v2::Station> part;
					for (const auto& s2 : R.st)
						if (s2.pos[0] >= 30 && s2.pos[0] <= 50)
							part.push_back(s2);
					const auto C = v2::clipAlong(M.st, part, 1.0, 2.0);
					double lo = 1e9, hi = -1e9;
					for (const auto& s2 : C)
						lo = std::min(lo, s2.pos[0]), hi = std::max(hi, s2.pos[0]);
					printf("   messenger %.1f..%.1f clipped to %.1f..%.1f\n", M.st.front().pos[0], M.st.back().pos[0], lo, hi);
					check(!C.empty() && lo > 28.5 && lo < 30.5 && hi > 49.5 && hi < 51.5, "messenger clipped to the contact wire's stretch");
				}
				int ok = 0;
				for (const auto& D : dr)
					ok += std::fabs(D.tiltDeg - std::atan2(0.9, messenger(D.bottom[0])[2] - z0) * 180 / PI) < 3.0;
				printf("   droppers %zu, tilt ok %d\n", dr.size(), ok);
				check(dr.size() >= 8 && ok >= int(dr.size()) - 1, "slanted droppers to the messenger aside");
			}
			v2::Portal Pt;
			const bool hasP = v2::portalAt(src, {40.0, 0.0, z0}, {1, 0, 0}, Pt);
			printf("   portal: %s span %.2f height %.2f\n", hasP ? "found" : "-", Pt.span, Pt.height);
			check(hasP && std::fabs(Pt.span - 10) < 0.5 && std::fabs(Pt.height - 7.6) < 0.3, "the portal: two legs and a beam");
			check(!v2::portalAt(src, {100.0, 0.0, z0}, {1, 0, 0}, Pt), "no portal at a pole");
			const auto P = v2::polesNear(src, {100.0, 0.0, z0}, 8.0);
			if (!P.empty())
				printf("   pole tilt %.3f dir %.0f\n", P[0].tilt, P[0].tiltDir * 180 / PI);
			check(!P.empty() && std::fabs(P[0].tilt - 0.2) < 0.06 && std::fabs(P[0].tiltDir) < 0.3, "the pole's tilt");
		}
	}
	// ------------------------------------------------------------ masts: round, lattice, double, portals of each; supports from them
	{
		Cloud C;
		const double z0 = 5.6;
		auto round = [&](double cx, double cy, double r, double z1) {
			// seen from the wire's side (+y) only: half a circle
			for (double z = 0; z <= z1; z += 0.03)
				for (double a = 0; a <= PI; a += 0.04)
					C.add(cx + r * std::cos(a), cy + r * std::sin(a), z);
		};
		auto lattice = [&](double cx, double cy, double w, double z1) {
			const double h = 0.5 * w;
			for (double z = 0; z <= z1; z += 0.02)
			{
				// four corner angles (5 cm flanges)
				for (int sx : {-1, 1})
					for (int sy : {-1, 1})
						for (double f = 0; f <= 0.05; f += 0.01)
							C.add(cx + sx * (h - f), cy + sy * h, z), C.add(cx + sx * h, cy + sy * (h - f), z);
				// bracing on the faces: a zigzag every 0.6 m
				const double t = std::fmod(z, 0.6) / 0.6;
				const double u = (t < 0.5 ? 2 * t : 2 - 2 * t) * w - h;
				C.add(cx + u, cy - h, z), C.add(cx + u, cy + h, z), C.add(cx - h, cy + u, z), C.add(cx + h, cy + u, z);
			}
		};
		auto cantilever = [&](double x, double y0, double y1) {
			for (double t = 0; t <= 1; t += 0.005)
			{
				const double y = y0 + t * (y1 - y0);
				for (double a = 0; a < 2 * PI; a += 0.8)
					C.add(x + 0.03 * std::cos(a), y, z0 + 0.6 + 0.03 * std::sin(a)), C.add(x + 0.03 * std::cos(a), y, z0 + 1.6 - t + 0.03 * std::sin(a));
			}
		};
		auto beam = [&](double x, double y0, double y1, double z) {
			for (double y = y0; y <= y1; y += 0.02)
				for (double a = -0.15; a <= 0.15; a += 0.05)
					C.add(x + a, y, z), C.add(x + a, y, z + 0.3), C.add(x - 0.15, y, z + 0.15 + a), C.add(x + 0.15, y, z + 0.15 + a);
		};
		for (double x = 0; x <= 240; x += 0.01)
			C.wire([&](double) { return Vertex{x, 0.0, z0}; }, 0, 0, 0.007);
		round(20, -3, 0.15, 8), cantilever(20, -2.85, 0);
		lattice(60, -3.5, 0.5, 8.5), cantilever(60, -3.25, 0);
		round(99.65, -3, 0.13, 8), round(100.35, -3, 0.13, 8), cantilever(100, -2.87, 0);
		round(40, 4, 0.15, 8), cantilever(40, 4, 7.5); // the next track's mast: holds the other wire, not this one
		round(140, -5, 0.18, 8.5), lattice(140, 5, 0.6, 8.5), beam(140, -5, 5, 8.2);
		round(180, -5, 0.18, 8.5), round(180, 5, 0.18, 8.5), beam(180, -5, 5, 8.2);
		lattice(220, -5, 0.6, 8.5), lattice(220, 5, 0.6, 8.5), beam(220, -5, 5, 8.2);
		for (double x = -2; x <= 242; x += 0.1)
			for (double y = -7; y <= 9; y += 0.1)
				C.add(x, y, 0.0);
		edgecore::TileSource::Access acc;
		acc.xyz = C.X.data();
		acc.n = C.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		v2::WireParams wp;
		v2::WireTpl T = v2::learnWire(src, {10.0, 0.004, z0}, wp);
		v2::Result R = v2::traceWire(src, T, wp);
		check(R.ok && R.length > 230, "masts: wire traced");
		const auto M = v2::mastsAlong(src, R.st, 12.0);
		printf("masts:");
		for (const auto& m : M)
			printf(" [%.1f %.1f %s%s d %.2f %.2fx%.2f]", m.pole.foot[0], m.pole.foot[1], v2::poleKindName(m.pole.kind), m.portal ? " portal" : "", m.pole.diameter, m.pole.sizeA,
			       m.pole.sizeB);
		printf("\n");
		auto kindAt = [&](double x, double y) {
			for (const auto& m : M)
				if (std::hypot(m.pole.foot[0] - x, m.pole.foot[1] - y) < 0.6 || (m.pole.kind == v2::Pole::DOUBLE_ROUND && std::fabs(m.pole.foot[0] - x) < 1 && std::fabs(m.pole.foot[1] - y) < 0.6))
					return m.pole.kind;
			return -1;
		};
		check(kindAt(20, -3) == v2::Pole::ROUND, "round concrete pole (seen from one side)");
		check(kindAt(60, -3.5) == v2::Pole::LATTICE, "square lattice mast");
		check(kindAt(99.65, -3) == v2::Pole::DOUBLE_ROUND, "double round pole");
		check(kindAt(40, 4) == -1, "the next track's mast is not this wire's");
		check(kindAt(140, -5) == v2::Pole::ROUND && kindAt(140, 5) == v2::Pole::LATTICE, "portal: round + lattice leg");
		check(kindAt(180, -5) == v2::Pole::ROUND && kindAt(180, 5) == v2::Pole::ROUND, "portal: two round legs");
		check(kindAt(220, -5) == v2::Pole::LATTICE && kindAt(220, 5) == v2::Pole::LATTICE, "portal: two lattice legs");
		for (const auto& m : M)
			if (m.pole.kind == v2::Pole::ROUND && std::hypot(m.pole.foot[0] - 20, m.pole.foot[1] + 3) < 0.6)
				check(std::fabs(m.pole.diameter - 0.30) < 0.03 && std::hypot(m.pole.foot[0] - 20, m.pole.foot[1] + 3) < 0.03, "round: diameter and the centre (not the seen side)");
		v2::Portal Pt;
		check(v2::portalAt(src, {140, 0, z0}, {1, 0, 0}, Pt) && Pt.kindA == v2::Pole::ROUND && Pt.kindB == v2::Pole::LATTICE, "portalAt: the legs' kinds");
		const v2::WireShape W = v2::wireShapeMasts(R.st, M);
		printf("   supports:");
		for (size_t k : W.supports)
			printf(" %.1f", R.st[k].pos[0]);
		printf("\n");
		int hit = 0;
		for (double x : {20.0, 60.0, 100.0, 140.0, 180.0, 220.0})
			for (size_t k : W.supports)
				hit += std::fabs(R.st[k].pos[0] - x) < 1.0;
		check(hit == 6 && W.supports.size() == 8, "supports at the masts (and the ends), none at the next track's mast");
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
