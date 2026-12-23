// V2 all the wires at once and the click with the longer memory (WireNet): two tracks with a contact wire,
// a messenger and droppers, a stitch wire at a support, a wire crossing the first contact wire 4 cm above it,
// a beam of a portal (its edges are straight as well), a power line high above that leaves the scanned
// ground, with few points at its end. Every wire once, with its kind; nothing on the beam and in the tree.
#include "WireNet.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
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
	std::mt19937 rng{7};
	std::normal_distribution<double> nz{0, 0.004};
	void add(double x, double y, double z) { X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(z + nz(rng))}); }
};

using Curve = std::function<Vertex(double)>;

//! share of the curve (x0..x1) with a station line of the wire within 5 cm, and the largest distance of its stations
static double covered(const std::vector<v2::Station>& st, const Curve& at, double x0, double x1, double& off)
{
	auto dist = [&](const Vertex& p) {
		double best = 1e9;
		for (size_t i = 0; i + 1 < st.size(); ++i)
		{
			const Vertex &a = st[i].pos, &b = st[i + 1].pos;
			double L2 = 0, t = 0;
			for (size_t k = 0; k < 3; ++k)
				L2 += (b[k] - a[k]) * (b[k] - a[k]), t += (b[k] - a[k]) * (p[k] - a[k]);
			t = std::clamp(t / std::max(L2, 1e-12), 0.0, 1.0);
			double d2 = 0;
			for (size_t k = 0; k < 3; ++k)
				d2 += std::pow(p[k] - a[k] - t * (b[k] - a[k]), 2);
			best = std::min(best, std::sqrt(d2));
		}
		return best;
	};
	int n = 0, in = 0;
	for (double x = x0; x <= x1; x += 0.25)
		++n, in += dist(at(x)) < 0.05;
	off = 0;
	for (const auto& s : st)
	{
		double best = 1e9;
		for (double x = x0 - 1; x <= x1 + 1; x += 0.05)
		{
			const Vertex q = at(x);
			best = std::min(best, std::hypot(q[0] - s.pos[0], q[1] - s.pos[1], q[2] - s.pos[2]));
		}
		off = std::max(off, best);
	}
	return double(in) / std::max(1, n);
}

int main()
{
	Cloud C;
	const double span = 30, z0 = 5.6;
	auto stagger = [&](double x) {
		const double k = std::floor(x / span), t = x / span - k, a = int(k) % 2 ? 0.25 : -0.25;
		return a - 2 * a * t;
	};
	auto up = [&](double x) {
		const double t = x / span - std::floor(x / span);
		return z0 + 1.2 - 4 * 0.35 * t * (1 - t);
	};
	const Curve contact1 = [&](double x) { return Vertex{x, stagger(x), z0}; };
	const Curve messenger1 = [&](double x) { return Vertex{x, 0.0, up(x)}; };
	const Curve contact2 = [&](double x) { return Vertex{x, 4.5 + stagger(x), z0}; };
	const Curve messenger2 = [&](double x) { return Vertex{x, 4.5, up(x)}; };
	// 6 m to both sides of the support at 60 m, hanging on the messenger with its ends
	const Curve stitch = [&](double x) {
		const double t = std::fabs(x - 60) / 6;
		return Vertex{x, 0.0, up(54) - 0.35 * (1 - t)};
	};
	const Curve crossing = [&](double x) { return Vertex{x, 0.35 * (x - 100), z0 + 0.04}; };
	const Curve power = [&](double x) {
		const double t = (x + 60) / 160;
		return Vertex{x, 14 + 0.1 * x, 16 - 4 * 3.0 * t * (1 - t)};
	};
	for (double x = 0; x <= 150; x += 0.012)
		for (const Curve* w : {&contact1, &messenger1, &contact2, &messenger2})
		{
			const Vertex p = (*w)(x);
			C.add(p[0], p[1], p[2]);
		}
	for (double x = 54; x <= 66; x += 0.012)
		C.add(stitch(x)[0], stitch(x)[1], stitch(x)[2]);
	for (double x = 85; x <= 115; x += 0.012)
		C.add(crossing(x)[0], crossing(x)[1], crossing(x)[2]);
	for (double x = -50; x <= 90; x += x < -35 ? 0.2 : 0.03)
		C.add(power(x)[0], power(x)[1], power(x)[2]);
	for (double x = 3; x < 150; x += 6)
		for (double z = z0; z <= up(x); z += 0.01)
		{
			const double f = 1 - (z - z0) / (up(x) - z0);
			C.add(x, stagger(x) * f, z), C.add(x, 4.5 + stagger(x) * f, z);
		}
	// a portal beam 0.4 x 0.4 m across both tracks, 12 m long
	for (double y = -4; y <= 8; y += 0.02)
		for (double a = -0.2; a <= 0.2; a += 0.02)
			C.add(30 + a, y, 8.2), C.add(30 + a, y, 8.6), C.add(29.8, y, 8.4 + a), C.add(30.2, y, 8.4 + a);
	// a tree and the ground (it ends at x = -10: the power line goes on)
	std::uniform_real_distribution<double> u(0, 1);
	for (int i = 0; i < 80000; ++i)
		C.add(110 + 8 * u(C.rng), -9 + 5 * u(C.rng), 1 + 7 * u(C.rng));
	for (double x = -10; x <= 152; x += 0.06)
		for (double y = -10; y <= 26; y += 0.06)
			C.add(x, y, 0.0);

	edgecore::TileSource::Access acc;
	acc.xyz = C.X.data();
	acc.n = C.X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);

	v2::WireNet N = v2::findWires(acc.xyz, acc.n, {});
	v2::classifyWires(src, N.wires);
	const char* names[] = {"contact", "messenger", "stitch", "conductor"};
	printf("%zu points above the ground, %zu wires\n", N.points, N.wires.size());
	for (const auto& w : N.wires)
		printf("   %-9s %.1f m, %zu droppers, partner %d\n", names[size_t(w.kind)], w.length, w.droppers.size(), w.partner);
	struct Want
	{
		const char* name;
		const Curve* at;
		double x0, x1;
		v2::NetKind kind;
	};
	const Want want[] = {{"contact wire 1", &contact1, 0, 150, v2::NetKind::CONTACT},      {"messenger 1", &messenger1, 0, 150, v2::NetKind::MESSENGER},
	                     {"contact wire 2", &contact2, 0, 150, v2::NetKind::CONTACT},      {"messenger 2", &messenger2, 0, 150, v2::NetKind::MESSENGER},
	                     {"stitch wire", &stitch, 55, 65, v2::NetKind::STITCH},            {"crossing wire", &crossing, 85, 115, v2::NetKind::CONDUCTOR},
	                     {"power line", &power, -49, 90, v2::NetKind::CONDUCTOR}};
	std::vector<char> used(N.wires.size(), 0);
	for (const Want& w : want)
	{
		double best = 0, off = 0;
		size_t which = 0;
		for (size_t i = 0; i < N.wires.size(); ++i)
		{
			double o = 0;
			const double c = covered(N.wires[i].st, *w.at, w.x0, w.x1, o);
			if (c > best)
				best = c, off = o, which = i;
		}
		printf("   %-14s covered %.0f %%, off by at most %.3f m\n", w.name, 100 * best, off);
		check(best > 0.95, "the whole wire in one piece");
		// where the stitch wire is tied to the messenger they are one: a station or two may lie on the other
		check(best > 0 && off < 0.08, "nowhere on another wire");
		check(best > 0 && N.wires[which].kind == w.kind, "its kind");
		if (best > 0)
			used[which] = 1;
	}
	check(size_t(std::count(used.begin(), used.end(), 1)) == N.wires.size() && N.wires.size() == 7, "nothing else (the beam, the tree)");
	for (const auto& w : N.wires)
		if (w.kind == v2::NetKind::CONTACT)
			check(w.droppers.size() >= 20 && w.partner >= 0 && N.wires[size_t(w.partner)].kind == v2::NetKind::MESSENGER, "its droppers and messenger");

	// one click with the longer memory: through the crossing without a question, the same line both ways
	{
		v2::WireTpl T = v2::learnWire(src, {80.0, stagger(80.0), z0});
		check(T.ok, "learned at the click");
		T.memory = true;
		v2::Result R = v2::traceWire(src, T);
		double off = 0;
		const double c = covered(R.st, contact1, 0, 150, off);
		printf("click: %.1f m, covered %.0f %%, off %.3f, %s / %s\n", R.length, 100 * c, off, R.stopBack.c_str(), R.stopFront.c_str());
		check(c > 0.98 && off < 0.05, "one click: the whole contact wire");
		check(R.stopBack == "end" && R.stopFront == "end", "no question at the crossing");
		// step by step: the same stations count, both ends
		v2::WireParams wp;
		wp.maxStations = 0;
		v2::Result S = v2::traceWire(src, T, wp);
		check(S.st.size() == 1, "stepping starts with the clicked place");
		wp.maxStations = 3;
		std::string why;
		check(v2::advanceWire(src, T, S.st, true, wp, why) && S.st.size() == 4 && why == "steps", "three stations on");
		check(v2::advanceWire(src, T, S.st, false, wp, why) && S.st.size() == 7 && S.st.front().pos[0] < S.st.back().pos[0], "three stations back");
		// a spoilt stretch: the click brings it back to the wire and the good rest stays
		std::vector<v2::Station> bad = R.st;
		size_t k = 0;
		for (size_t i = 0; i < bad.size(); ++i)
			if (bad[i].pos[0] > 40 && bad[i].pos[0] < 43)
				bad[i].pos[1] += 0.3, k = i;
		check(k > 0, "stations to spoil");
		check(v2::correctWireAt(src, T, bad, contact1(40.0), true, {}, why), "corrected from the click");
		covered(bad, contact1, 0, 150, off);
		printf("corrected: %zu stations of %zu, off %.3f, %s\n", bad.size(), R.st.size(), off, why.c_str());
		check(off < 0.05 && why == "rejoined" && bad.size() + 3 > R.st.size(), "corrected, joined to the old rest");
	}
	printf(fails ? "FAILED: %d\n" : "all ok\n", fails);
	return fails ? 1 : 0;
}
