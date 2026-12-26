// V2: a profile put onto the points by hand in a section and followed from there (a rail of which a scan has only
// one side, thinner than it is), a shift the user gave it kept along the line, corrections by one more place; and
// the lowered end pieces of a concrete barrier.
#include "ProfilePresets.h"
#include "TraceV2.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>

using edgecore::Vertex;
using P2 = std::array<double, 2>;

namespace
{
constexpr double kPi = 3.14159265358979323846;
int fails = 0;
void check(bool ok, const char* what)
{
	printf("%s %s\n", ok ? "   ok" : "!! no", what);
	fails += !ok;
}

struct Path // plan: a bend; grade along
{
	double R = 150, grade = 0.015;
	double head(double s) const { return s / R; }
	Vertex point(double s, double a, double b) const // a = to the right
	{
		const double th = head(s);
		return {R * std::sin(th) + a * std::sin(th), R * (1 - std::cos(th)) - a * std::cos(th), grade * s + b};
	}
	std::array<double, 3> inv(const Vertex& p) const
	{
		const double dy = R - p[1], s = R * std::atan2(p[0], dy);
		return {s, std::hypot(p[0], dy) - R, p[2] - grade * s};
	}
	Vertex dir(double s) const { return {std::cos(head(s)), std::sin(head(s)), 0}; }
};

struct Scan
{
	std::vector<float> X;
	std::mt19937 rng{7};
	const Path& path;
	double sigma;
	Scan(const Path& p, double s)
	    : path(p), sigma(s)
	{
	}
	double u() { return std::uniform_real_distribution<double>(0, 1)(rng); }
	void put(double s, double a, double b, double extra = 0)
	{
		std::normal_distribution<double> n(0, 1);
		const Vertex q = path.point(s, a + (sigma + extra) * n(rng), b + (sigma + extra) * n(rng));
		X.insert(X.end(), {float(q[0]), float(q[1]), float(q[2])});
	}
	//! a segment of the section along s0..s1; `keep`: share of the points
	void seg(P2 p, P2 q, double s0, double s1, double h, double keep = 1, double extra = 0)
	{
		const double L = std::hypot(q[0] - p[0], q[1] - p[1]);
		for (double t = 0.5 * h; t < L; t += h)
			for (double s = s0; s < s1; s += h)
				if (keep >= 1 || u() < keep)
					put(s + h * (u() - 0.5), p[0] + (q[0] - p[0]) * t / L, p[1] + (q[1] - p[1]) * t / L, extra);
	}
};

edgecore::VecFit shapeOf(const edgecore::VecProfile& P)
{
	edgecore::VecFit f;
	f.gx.assign(P.groups.size(), 0.0), f.gy.assign(P.groups.size(), 0.0);
	return f;
}
struct Err
{
	double med = 0, p95 = 0, s0 = 1e9, s1 = -1e9;
};
//! the profile's origin against (a, b) of the section
Err errorOf(const v2::ProfileResult& R, const Path& path, double a, double b)
{
	Err E;
	std::vector<double> e;
	for (const auto& s : R.st)
	{
		const auto q = path.inv(s.pos);
		e.push_back(std::hypot(q[1] - a, q[2] - b));
		E.s0 = std::min(E.s0, q[0]), E.s1 = std::max(E.s1, q[0]);
	}
	std::sort(e.begin(), e.end());
	if (!e.empty())
		E.med = e[e.size() / 2], E.p95 = e[size_t(0.95 * double(e.size() - 1))];
	return E;
}
void show(const char* name, const v2::ProfileResult& R, const Err& e)
{
	printf("%-34s ok %d %s, %zu stations %.2f - %.2f m, error %.1f / %.1f mm (med / 95 %%)%s, %s | %s\n", name, R.ok, R.error.c_str(), R.st.size(), e.s0, e.s1, 1000 * e.med, 1000 * e.p95,
	       R.used.ref ? ", by its look" : "", R.stopBack.c_str(), R.stopFront.c_str());
}
} // namespace

int main()
{
	const Path path;
	v2::Params p;
	p.minConf = 0.45;
	// ---- a rail as mobile scans have it: the web and the foot from one side, a thin blob of the head
	{
		Scan S(path, 0.003);
		const double h = 0.010;
		const auto rail = [&](double s0, double s1) {
			S.seg({-0.004, -0.02}, {-0.008, -0.052}, s0, s1, h, 0.5, 0.004);
			S.seg({-0.012, -0.006}, {0.012, -0.004}, s0, s1, h, 0.4, 0.003);
			S.seg({-0.008, -0.052}, {-0.008, -0.142}, s0, s1, h, 0.8);
			S.seg({-0.008, -0.142}, {-0.070, -0.160}, s0, s1, h, 0.8);
		};
		rail(1, 24), rail(25.5, 40); // an obstacle between
		for (double a = -1.0; a < 1.0; a += 0.012)
			for (double s = 0; s < 41; s += 0.012)
				if (a < -0.07 || a > 0.09)
					S.put(s, a, -0.175 + 0.012 * std::sin(23 * s + 31 * a) * std::cos(17 * a), 0.003);
		edgecore::TileSource::Access acc;
		acc.xyz = S.X.data(), acc.n = S.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		const auto P = edgecore::findPreset("rail-60E1")->P;
		auto place = [&](double s, double da, double db, double turn) {
			v2::HandPlace H;
			H.pos = path.point(s, da, db);
			const double th = path.head(s) + turn;
			H.dir = {std::cos(th), std::sin(th), 0};
			H.shape = shapeOf(P);
			return H;
		};
		v2::ProfileResult R = v2::traceProfileByHand(src, P, {place(12, 0, 0, 0.06)}, p); // (the direction 3.4 degrees off)
		Err e = errorOf(R, path, 0, 0);
		show("rail, one place", R, e);
		check(R.ok && R.used.ref && e.med < 0.004 && e.p95 < 0.009 && e.s0 < 1.2 && e.s0 > 0.8 && e.s1 > 39.8 && e.s1 < 40.2, "followed both ways over the gap");
		const v2::ProfileResult R2 = v2::traceProfileByHand(src, P, {place(4, 0, 0, 0), place(5.2, 0, 0, 0), place(33, 0, 0, 0)}, p);
		e = errorOf(R2, path, 0, 0);
		show("rail, three places", R2, e);
		size_t hand = 0;
		for (const auto& s : R2.st)
			hand += s.hand;
		check(R2.ok && hand == 3 && e.med < 0.004 && e.p95 < 0.009 && e.s0 < 1.2 && e.s1 > 39.8, "the places are kept, joined and followed on");
		bool order = true;
		for (size_t k = 1; k < R2.st.size(); ++k)
			order = order && path.inv(R2.st[k].pos)[0] > path.inv(R2.st[k - 1].pos)[0];
		check(order, "stations in order");
		// pulled onto the points from 2 cm aside
		{
			const auto pts = edgecore::sectionPoints(src, path.point(12, 0, 0), path.dir(12), 0.5, 0.05);
			edgecore::VecFit f = shapeOf(P);
			f.da = 0.015, f.db = -0.012;
			const bool on = edgecore::snapToPoints(pts, P, f);
			printf("to the points: %+.1f %+.1f mm\n", 1000 * f.da, 1000 * f.db);
			check(on && std::hypot(f.da, f.db) < 0.004, "pulled onto the points");
		}
		// where the user wants it: 6 mm aside and 4 mm up, all along
		R = v2::traceProfileByHand(src, P, {place(12, 0.006, 0.004, 0)}, p);
		e = errorOf(R, path, 0.006, 0.004);
		show("rail, put 7 mm aside", R, e);
		check(R.ok && e.med < 0.004 && e.p95 < 0.009, "the shift is kept");
		// corrected later: 5 mm off, then put right at another station
		std::string why;
		R = v2::traceProfileByHand(src, P, {place(12, 0.03, 0.01, 0)}, p);
		R.st[size_t(R.st.size() / 3)].hand = false;
		for (auto& s : R.st)
			s.hand = false; // (as if found automatically, wrong)
		const bool ok = v2::refitProfileByHand(src, R, {place(18, 0, 0, 0)}, p, 0.015, why);
		e = errorOf(R, path, 0, 0);
		show("rail, corrected by a place", R, e);
		check(ok && e.med < 0.004 && e.p95 < 0.009 && e.s0 < 1.2 && e.s1 > 39.8, "the whole line follows the correction");
		// stepping on from a hand-placed one, and a click beyond the end
		v2::Params q = p;
		q.maxStations = 0;
		R = v2::traceProfileByHand(src, P, {place(12, 0, 0, 0), place(12.8, 0, 0, 0)}, q);
		const size_t n0 = R.st.size();
		q.maxStations = 3;
		const bool adv = v2::advanceProfile(src, R, false, q, 0.015, why);
		check(R.ok && adv && R.st.size() == n0 + 3 && errorOf(R, path, 0, 0).p95 < 0.009, "three steps back");
		p.maxGap = 0.5;
		R = v2::traceProfileByHand(src, P, {place(12, 0, 0, 0)}, p);
		const v2::ProfileResult X = v2::extendProfile(src, R, path.point(27, 0.01, 0), true, p, 0.015, why);
		e = errorOf(X, path, 0, 0);
		show("rail, a click beyond the obstacle", X, e);
		check(errorOf(R, path, 0, 0).s1 < 24.2 && X.ok && e.s1 > 39.8 && e.p95 < 0.009, "stops at the obstacle, goes on from the click");
		p.maxGap = 3;
	}
	// ---- a concrete barrier with lowered ends, seen from one side
	for (const bool oneSided : {false, true})
	{
		const auto P = edgecore::findPreset(oneSided ? "nj-100-1" : "nj-080")->P;
		const double H = oneSided ? 1.0 : 0.8, W = oneSided ? 0.51 : 0.64;
		const double s0 = 2, r0 = 6, r1 = 20, s1 = 23.5, low = 0.25; // up over 4 m, down over 3.5 m
		auto height = [&](double s) { return s < r0 ? low + (H - low) * (s - s0) / (r0 - s0) : s > r1 ? H - (H - low) * (s - r1) / (s1 - r1) : H; };
		auto front = [&](double y) { const double x1 = 0.255 / std::tan(55 * kPi / 180); return y < 0.075 ? 0.0 : y < 0.33 ? (y - 0.075) / 0.255 * x1 : x1 + (y - 0.33) / std::tan(84 * kPi / 180); };
		Scan S(path, 0.005);
		const double h = 0.012;
		for (double s = s0; s < s1; s += h)
		{
			const double t = height(s);
			for (double y = h / 2; y < t; y += h)
				S.put(s + h * (S.u() - 0.5), front(y), y);
			for (double x = front(t); x < (oneSided ? W : W - front(t)); x += h)
				S.put(s + h * (S.u() - 0.5), x, t);
		}
		S.seg({-2, 0}, {0, 0}, 0, 26, 0.015);
		for (const double end : {s0, s1}) // the ground beyond the ends
			for (double x = 0; x < W + 0.8; x += 0.015)
				for (double s = end == s0 ? 0 : s1; s < (end == s0 ? s0 : 26); s += 0.015)
					S.put(s, x, 0);
		S.seg({W + 0.4, 0}, {W + 1.2, 0}, s0, s1, 0.015);
		edgecore::TileSource::Access acc;
		acc.xyz = S.X.data(), acc.n = S.X.size() / 3;
		const edgecore::TileSource src(acc, 0.01, 6.0);
		auto test = [&](const char* name, const v2::ProfileResult& R) {
			std::vector<double> foot, top;
			double e0 = 1e9, e1 = -1e9, lowest = 9;
			for (const auto& c : R.section)
				for (size_t k = 0; k < R.used.v.size(); ++k)
				{
					const auto q = path.inv(c[k]);
					const std::string& nm = R.used.v[k].name;
					e0 = std::min(e0, q[0]), e1 = std::max(e1, q[0]);
					if (nm == "päta")
						foot.push_back(std::hypot(q[1], q[2]));
					if (nm == "horná hrana")
					{
						const double t = height(std::clamp(q[0], s0, s1));
						top.push_back(std::hypot(q[1] - front(t), q[2] - t));
						lowest = std::min(lowest, q[2]);
					}
				}
			// the top edge also between the stations
			double gap = 0;
			for (size_t k = 0; k + 1 < R.section.size(); ++k)
				for (size_t v = 0; v < R.used.v.size(); ++v)
					if (R.used.v[v].name == "horná hrana")
						for (double t = 0.1; t < 0.95; t += 0.1)
						{
							const auto a = path.inv(R.section[k][v]), b = path.inv(R.section[k + 1][v]);
							gap = std::max(gap, std::fabs(a[2] + t * (b[2] - a[2]) - height(std::clamp(a[0] + t * (b[0] - a[0]), s0, s1))));
						}
			std::sort(foot.begin(), foot.end()), std::sort(top.begin(), top.end());
			auto at = [](const std::vector<double>& v, double f) { return v.empty() ? 9.0 : v[size_t(f * double(v.size() - 1))]; };
			printf("%-34s ok %d %s, %zu st %.2f - %.2f m, foot %.1f / %.1f mm, top %.1f / %.1f mm, worst height between %.1f mm, down to %.2f m\n", name, R.ok, R.error.c_str(), R.st.size(), e0, e1, 1000 * at(foot, 0.5), 1000 * at(foot, 0.95), 1000 * at(top, 0.5),
			       1000 * at(top, 0.95), 1000 * gap, lowest);
			check(R.ok && e0 > s0 - 0.15 && e0 < s0 + 0.25 && e1 < s1 + 0.15 && e1 > s1 - 0.25 && at(foot, 0.5) < 0.012 && at(foot, 0.95) < 0.025 && at(top, 0.5) < 0.012 && at(top, 0.95) < 0.03 && gap < 0.03 && lowest < low + 0.06,
			      "down both ends");
		};
		test("barrier, clicks on the full height", v2::traceProfile(src, P, path.point(12, 0.02, 0.1), path.point(13.5, front(0.6), 0.6), p));
		test("barrier, clicks on an end piece", v2::traceProfile(src, P, path.point(3.2, front(0.2), 0.2), path.point(4.4, front(0.3), 0.3), p));
		v2::HandPlace Hp;
		Hp.pos = path.point(12, 0, 0), Hp.dir = path.dir(12), Hp.shape = shapeOf(P);
		const v2::ProfileResult R = v2::traceProfileByHand(src, P, {Hp}, p);
		test("barrier, put by hand", R);
		check(!R.used.ref, "the drawn shape is followed, it fits");
	}
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
