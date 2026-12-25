// V2: a profile from points picked in a cross-section (kerb foot + top edge) followed as one object, and
// the line editing for a profile: uncertain stretches, around the corner, stepping, correction, a station
// by hand; flat picks refused.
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

int main()
{
	// a sidewalk corner: kerb face at y = 0 (x -1..10), then at x = 10 (y 0..12); road outside; 14 cm high;
	// the kerb and the sidewalk missing at x 4.5..5.3 (an occlusion)
	std::vector<float> X;
	std::mt19937 rng(11);
	std::normal_distribution<double> nz(0, 0.003);
	auto add = [&](double x, double y, double z) { X.insert(X.end(), {float(x + nz(rng)), float(y + nz(rng)), float(z + nz(rng))}); };
	const double h = 0.012;
	auto hole = [](double x, double y) { return x > 4.5 && x < 5.3 && y > -0.05; };
	for (double x = -1; x <= 15; x += h)
		for (double y = -2; y <= 12; y += h)
		{
			const bool side = x < 10 && y > 0;
			if (side && hole(x, y))
				continue;
			add(x, y, side ? 0.14 : 0.0);
		}
	for (double x = -1; x <= 10; x += h)
		if (!hole(x, 0))
			for (double z = 0; z <= 0.14; z += h)
				add(x, 0, z);
	for (double y = 0; y <= 12; y += h)
		for (double z = 0; z <= 0.14; z += h)
			add(10, y, z);
	edgecore::TileSource::Access acc;
	acc.xyz = X.data();
	acc.n = X.size() / 3;
	const edgecore::TileSource src(acc, 0.01, 6.0);

	const Vertex a = {2, 0.1, 0.1}; // a rough click (the second one 1 m further)
	const Vertex dir = {1, 0, 0};
	Vertex H, U;
	edgecore::sectionFrame(dir, H, U);
	auto toSec = [&](const Vertex& c, const Vertex& P) {
		const Vertex d = {P[0] - c[0], P[1] - c[1], P[2] - c[2]};
		return std::array<double, 2>{d[0] * H[0] + d[1] * H[1] + d[2] * H[2], d[0] * U[0] + d[1] * U[1] + d[2] * U[2]};
	};
	auto fromSec = [&](const Vertex& c, const std::array<double, 2>& q) {
		return Vertex{c[0] + H[0] * q[0] + U[0] * q[1], c[1] + H[1] * q[0] + U[1] * q[1], c[2] + H[2] * q[0] + U[2] * q[1]};
	};
	const auto pts = edgecore::sectionPoints(src, a, dir, 0.6, 0.03);
	// picks: the foot and the top edge (as the user clicks them, ~5 mm off)
	const std::vector<std::array<double, 2>> picks = {toSec(a, {2, 0.004, 0.14}), toSec(a, {2, -0.004, 0.003})};
	edgecore::VecProfile P;
	std::array<double, 2> o{};
	std::string why;
	const bool okP = v2::profileFromSection(pts, picks, P, o, why);
	printf("profile from 2 picks: %s, %zu vertices:", okP ? "ok" : why.c_str(), P.v.size());
	for (const auto& v : P.v)
		printf(" (%.3f %.3f%s)", v.x, v.y, v.follow ? " *" : "");
	printf("\n");
	check(okP && P.followed().size() == 2 && P.v.size() >= 3 && P.v.size() <= 7, "the profile: 2 followed vertices, a few others");
	// flat picks are refused
	{
		edgecore::VecProfile F;
		std::array<double, 2> o2{};
		std::string w;
		const bool f = v2::profileFromSection(pts, {toSec(a, {2, -0.45, 0}), toSec(a, {2, -0.3, 0})}, F, o2, w);
		printf("flat picks: %s\n", f ? "accepted" : w.c_str());
		check(!f && w == "flat", "flat picks refused");
	}
	if (!okP)
		return 1;
	v2::Params p;
	p.minConf = 0.45;
	const Vertex oa = fromSec(a, o), ob = {oa[0] + 1, oa[1], oa[2]};
	v2::ProfileResult R = v2::traceProfile(src, P, oa, ob, p, 0.015, 0.03, false);
	printf("traced: %s, %zu stations, %.2f m, %s / %s, mirrored %d\n", R.ok ? "ok" : R.error.c_str(), R.st.size(), R.length, R.stopBack.c_str(), R.stopFront.c_str(), R.mirrored);
	check(R.ok && !R.mirrored, "traced as picked");
	if (!R.ok)
		return 1;
	const auto F = R.followed;
	auto lineOf = [&](size_t vi) {
		std::vector<Vertex> L;
		for (const auto& sec : R.section)
			L.push_back(sec[vi]);
		return L;
	};
	// which followed vertex is the foot (lower)
	size_t foot = F[0], top = F[1];
	if (P.v[foot].y > P.v[top].y)
		std::swap(foot, top);
	double wf = 0, wt = 0, x0 = 1e9, x1 = -1e9;
	auto byHole = [](double x) { return x > 4.3 && x < 5.5; };
	for (const auto& q : lineOf(foot))
		if (!byHole(q[0]))
			wf = std::max(wf, std::hypot(q[1], q[2])), x0 = std::min(x0, q[0]), x1 = std::max(x1, q[0]);
	for (const auto& q : lineOf(top))
		if (!byHole(q[0]))
			wt = std::max(wt, std::hypot(q[1], q[2] - 0.14));
	printf("   foot worst %.3f, top worst %.3f, x %.2f..%.2f\n", wf, wt, x0, x1);
	check(wf < 0.012 && wt < 0.012, "foot and top within 12 mm");
	check(x0 < -0.7 && x1 > 9.7, "from the start of the cloud to the corner");
	const auto d = v2::doubtStretches(R.st, p.minConf);
	for (auto [i, j] : d)
		printf("   uncertain x %.2f..%.2f\n", R.st[i].pos[0], R.st[j].pos[0]);
	bool holeFound = false, other = false;
	for (auto [i, j] : d)
		(R.st[i].pos[0] < 5.6 && R.st[j].pos[0] > 4.2 ? holeFound : other) = true;
	check(holeFound && !other, "the occlusion (only) is uncertain");

	// around the corner
	auto opts = v2::profileCornerOptions(src, R, true, p, 0.015);
	for (const auto& c : opts)
		printf("   corner option %.1f deg conf %.2f at %.3f %.3f\n", c.turnDeg, c.conf, c.corner[0], c.corner[1]);
	check(!opts.empty() && std::fabs(opts[0].turnDeg - 90) < 8, "corner: left 90 deg");
	if (!opts.empty())
	{
		v2::ProfileResult C = R;
		check(v2::takeProfileCorner(src, C, true, opts[0], p, 0.015, why), "take the corner");
		double w = 0, yMax = 0;
		for (size_t k = 0; k < C.section.size(); ++k)
		{
			const Vertex& q = C.section[k][foot];
			if (q[1] > 0.4)
				w = std::max(w, std::hypot(q[0] - 10, q[2])), yMax = std::max(yMax, q[1]);
		}
		printf("   after the corner: foot worst %.3f to y %.2f (%s)\n", w, yMax, why.c_str());
		check(w < 0.015 && yMax > 11.5, "the foot followed round the corner");
	}
	// stepping
	{
		v2::Params q = p;
		q.maxStations = 0;
		v2::ProfileResult S = v2::traceProfile(src, P, oa, ob, q, 0.015, 0.03, false);
		const size_t n0 = S.st.size();
		q.maxStations = 3;
		bool okF = v2::advanceProfile(src, S, true, q, 0.015, why);
		const size_t n1 = S.st.size();
		bool okB = v2::advanceProfile(src, S, false, q, 0.015, why);
		const size_t n2 = S.st.size();
		printf("   stepping: %zu -> %zu -> %zu stations, pieces %d, sections %zu\n", n0, n1, n2, S.pieces, S.section.size());
		check(okF && okB && n1 == n0 + 3 && n2 == n1 + 3 && S.pieces == 1 && S.section.size() == S.st.size(), "stepping 3 + 3 at both ends");
		// a station by hand beyond the front end
		const Vertex E = S.st.front().pos;
		const Vertex click = {E[0] - 0.6, 0.02, 0.07};
		const bool okM = v2::addProfileStation(src, S, click, false, p, 0.015, why);
		printf("   by hand: %s at %.3f %.3f\n", okM ? "ok" : why.c_str(), S.st.front().pos[0], S.st.front().pos[1]);
		check(okM && std::fabs(S.st.front().pos[0] - (E[0] - 0.6)) < 0.05 && S.st.front().manual && S.section.size() == S.st.size(), "a station by hand");
	}
	// correction: stations 6..8 m pushed 10 cm onto the sidewalk, a click on the right place at 6.5 m
	{
		v2::ProfileResult W = R;
		for (auto& s : W.st)
			if (s.pos[0] > 6 && s.pos[0] < 8)
				s.pos[1] += 0.10;
		v2::rebuildProfile(W);
		const Vertex click = {6.5, 0.005, 0.07};
		const bool ok = v2::correctProfileAt(src, W, click, true, p, 0.015, why);
		double w = 0;
		for (size_t k = 0; k < W.section.size(); ++k)
			if (!byHole(W.section[k][foot][0]))
				w = std::max(w, std::fabs(W.section[k][foot][1]));
		printf("   correction: %s (%s), foot worst across %.3f\n", ok ? "ok" : "failed", why.c_str(), w);
		check(ok && w < 0.015, "corrected");
	}
	printf(fails ? "FAILED %d\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
