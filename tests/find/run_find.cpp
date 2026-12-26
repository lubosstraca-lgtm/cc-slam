// Test of the search by example (qSlamFind/core): a sloping yard with signs, bare poles, manhole covers and
// road markings; one of each is "clicked", the others like it have to be found at the right place and nothing else.
#include "PatternFind.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;
int failed = 0;
void check(bool ok, const char* what)
{
	std::printf("%s %s\n", ok ? "  ok  " : "FAILED", what);
	failed += !ok;
}

struct Place
{
	double x, y, yaw;
};
double ground(double x, double y)
{
	return 0.03 * x - 0.02 * y;
}

struct Scene
{
	std::vector<float> xyz, in;
	std::mt19937 g{7};
	double u() { return std::uniform_real_distribution<double>(0, 1)(g); }
	double e(double s) { return std::normal_distribution<double>(0, s)(g); }
	void add(double x, double y, double z, double i)
	{
		xyz.push_back(float(x + e(0.002))), xyz.push_back(float(y + e(0.002))), xyz.push_back(float(z + e(0.002)));
		in.push_back(float(i + e(4)));
	}
};

const std::vector<Place> signs{{3, 3, 0}, {9, 4, 0.7}, {15, 3, 2.1}, {21, 5, 3.0}, {26, 3, 4.4}, {6, 17, 5.2}};
const std::vector<Place> poles{{12, 16, 0}, {18, 17, 0}, {24, 16, 0}};
const std::vector<Place> covers{{5, 8, 0}, {11, 9, 1.0}, {17, 8, 2.2}, {23, 10, 4.0}, {28, 8, 5.5}};
const std::vector<Place> blots{{8, 10, 0}, {14, 10, 0}, {20, 9, 0}};
const std::vector<Place> dashes{{4, 13, 0.1}, {11, 13.2, 0.1}, {18, 13.4, 0.1}, {25, 13.6, 0.1}};

double paint(double x, double y)
{
	for (const Place& p : covers)
	{
		const double dx = x - p.x, dy = y - p.y, r = std::hypot(dx, dy);
		if (r < 0.30)
		{
			// a frame, a lid with bars: the angle can be told
			const double a = std::cos(p.yaw) * dx + std::sin(p.yaw) * dy, b = -std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
			return r > 0.25 ? 20 : a > 0 && std::fabs(b) < 0.05 ? 110 : 45;
		}
	}
	for (const Place& p : blots)
		if (std::hypot(x - p.x, y - p.y) < 0.14)
			return 30;
	for (const Place& p : dashes)
	{
		const double dx = x - p.x, dy = y - p.y;
		if (std::fabs(std::cos(p.yaw) * dx + std::sin(p.yaw) * dy) < 1.5 && std::fabs(-std::sin(p.yaw) * dx + std::cos(p.yaw) * dy) < 0.075)
			return 200;
	}
	return 80;
}

void sign(Scene& s, const Place& p, bool plate, bool half)
{
	const double z0 = ground(p.x, p.y);
	for (int k = 0; k < 9000; ++k)
	{
		const double a = half ? kPi * s.u() : 2 * kPi * s.u(); // a pole often seen from one side only
		s.add(p.x + 0.04 * std::cos(a), p.y + 0.04 * std::sin(a), z0 + 2.6 * s.u(), 60);
	}
	for (int k = 0; plate && k < 9000; ++k)
	{
		const double a = 0.6 * (s.u() - 0.5), b = 0.05;
		s.add(p.x + std::cos(p.yaw) * a - std::sin(p.yaw) * b, p.y + std::sin(p.yaw) * a + std::cos(p.yaw) * b, z0 + 2 + 0.6 * s.u(), 150);
	}
}

//! the hits above the natural cut are the wanted places, each once
bool same(const std::vector<patfind::Hit>& H, double cut, const std::vector<std::array<double, 3>>& at, const std::vector<Place>& want, double tol)
{
	size_t n = 0, good = 0;
	double worst = 0;
	for (size_t k = 0; k < H.size(); ++k)
	{
		if (H[k].score < cut)
			continue;
		++n;
		double d = 1e9;
		for (const Place& p : want)
			d = std::min(d, std::hypot(at[k][0] - p.x, at[k][1] - p.y));
		worst = std::max(worst, d);
		good += d < tol && std::fabs(at[k][2] - ground(at[k][0], at[k][1])) < 0.02;
	}
	std::printf("       %zu above %.2f, %zu right, worst %.3f m, wanted %zu, listed %zu\n", n, cut, good, worst, want.size(), H.size());
	return n == want.size() && good == n;
}
} // namespace

int main()
{
	Scene s;
	for (int k = 0; k < 30 * 20 * 2500; ++k)
	{
		const double x = 30 * s.u(), y = 20 * s.u();
		s.add(x, y, ground(x, y), paint(x, y));
	}
	for (size_t k = 0; k < signs.size(); ++k)
		sign(s, signs[k], true, k % 2 == 1);
	for (const Place& p : poles)
		sign(s, p, false, false);
	const size_t n = s.in.size();
	patfind::Finder F(s.xyz.data(), n, [&](size_t i) { return s.in[i]; });
	auto run = [&](patfind::Finder& f, double x, double y, double h, patfind::Example& E, patfind::Figure& fig, double& cut, std::vector<std::array<double, 3>>& at) {
		const double click[3] = {x, y, ground(x, y) + h};
		const patfind::Region R = f.suggest(click);
		E = f.makeExample(R);
		fig = f.figure(E);
		std::printf("       kind %d radius %.2f height %.2f, figure %.3f x %.3f round %d pole %d %s\n", R.kind, R.radius, R.z1 - R.z0, fig.length, fig.width, fig.round, fig.pole, E.error.c_str());
		const std::vector<patfind::Hit> H = f.search(E, patfind::Params());
		std::vector<double> sc;
		at.clear();
		for (const patfind::Hit& q : H)
			sc.push_back(q.score), at.push_back(f.place(E, fig, q).foot);
		cut = patfind::naturalCut(sc, 0.45);
		for (size_t k = 0; k < sc.size() && k < 12; ++k)
			std::printf("       %.2f at %.3f %.3f\n", sc[k], at[k][0], at[k][1]);
		return H;
	};
	patfind::Example E;
	patfind::Figure fig;
	double cut;
	std::vector<std::array<double, 3>> at;

	std::printf("signs\n");
	std::vector<patfind::Hit> H = run(F, 3, 3.04, 1.2, E, fig, cut, at);
	check(E.kind == patfind::KIND_SHAPE && fig.pole && fig.round && std::fabs(fig.length - 0.08) < 0.015, "a sign is a pole of 8 cm");
	check(same(H, cut, at, signs, 0.02), "all signs, also half seen and turned, no bare pole");
	{
		const std::vector<std::vector<uint32_t>> pts = F.pointsOf(E, {H.front()});
		check(pts[0].size() > 15000 && pts[0].size() < 19500, "points of a sign");
		const patfind::Placed P = F.place(E, fig, H.front());
		check(fig.plates.size() == 1 && std::fabs(fig.plates[0].width - 0.6) < 0.03 && std::fabs(fig.plates[0].height - 0.6) < 0.03 && fig.plates[0].shape == patfind::PLATE_RECTANGLE,
		      "its plate is 0.6 x 0.6 m");
		bool plates = !fig.plates.empty();
		for (size_t k = 0; plates && k < H.size() && H[k].score >= cut; ++k)
		{
			const patfind::Placed Q = F.place(E, fig, H[k]);
			double worst = 0;
			for (const Place& p : signs)
				if (std::hypot(Q.foot[0] - p.x, Q.foot[1] - p.y) < 0.1)
					for (const auto& v : Q.plates[0])
					{
						// in the plane of the real plate, at one of its corners
						const double dx = v[0] - p.x, dy = v[1] - p.y, a = std::cos(p.yaw) * dx + std::sin(p.yaw) * dy, b = -std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
						worst = std::max({worst, std::fabs(std::fabs(a) - 0.3), std::fabs(b - 0.05), std::fabs(std::fabs(v[2] - ground(p.x, p.y) - 2.3) - 0.3)});
					}
			std::printf("       plate off by %.3f\n", worst);
			plates &= worst < 0.04;
		}
		check(plates, "the plates of all signs at their corners");
		check(std::fabs(P.top[2] - P.foot[2] - 2.6) < 0.05 && P.outline.size() > 20, "its height");
	}

	std::printf("covers\n");
	H = run(F, 5.1, 8.05, 0, E, fig, cut, at);
	check(E.kind == patfind::KIND_FLAT && fig.round && std::fabs(fig.length - 0.6) < 0.04, "a cover is a circle of 60 cm");
	check(same(H, cut, at, covers, 0.03), "all covers, turned, no blot");
	{
		bool turned = !H.empty();
		for (size_t k = 0; k < H.size() && H[k].score >= cut; ++k)
			for (const Place& p : covers)
				if (std::hypot(at[k][0] - p.x, at[k][1] - p.y) < 0.1)
				{
					const double off = std::remainder(H[k].yaw - p.yaw, 2 * kPi);
					std::printf("       turned by %.2f, off by %.3f\n", p.yaw, off);
					turned &= std::fabs(off) < 0.15;
				}
		check(turned, "their angles");
	}

	std::printf("markings\n");
	H = run(F, 4.8, 13.08, 0, E, fig, cut, at);
	check(!fig.round && std::fabs(fig.length - 3) < 0.06 && std::fabs(fig.width - 0.15) < 0.04, "a dash of 3 x 0.15 m");
	check(same(H, cut, at, dashes, 0.05), "all dashes");
	if (!H.empty())
	{
		const patfind::Placed P = F.place(E, fig, H.front());
		bool on = P.outline.size() == 4;
		for (const auto& p : P.outline)
			on &= std::fabs(p[2] - ground(p[0], p[1])) < 0.01;
		check(on, "the outline lies on the slope");
	}

	std::printf("a part of the cloud is hidden\n");
	{
		patfind::Finder half(s.xyz.data(), n, [&](size_t i) { return s.in[i]; }, [&](size_t i) { return s.xyz[3 * i] > 14; });
		H = run(half, 5.1, 8.05, 0, E, fig, cut, at);
		check(same(H, cut, at, {covers[0], covers[1]}, 0.03), "only what is visible");
	}
	{
		const double click[3] = {13, 7, ground(13, 7)};
		check(F.makeExample(F.suggest(click)).error == "plain", "plain asphalt is refused");
	}
	std::printf("a mark set by hand\n");
	{
		// something long is grown into the pole: rubbed out, it is not a part of the example
		Scene t = s;
		for (int k = 0; k < 20000; ++k)
			t.add(3 + 1.5 * t.u(), 3 + 0.02 * t.u(), ground(3, 3) + 0.7 + 0.3 * t.u(), 60);
		patfind::Finder G(t.xyz.data(), t.in.size(), [&](size_t i) { return t.in[i]; });
		const double click[3] = {3, 3.04, ground(3, 3) + 1.2};
		patfind::Region R = G.suggest(click);
		R.kind = patfind::KIND_SHAPE, R.x = 3, R.y = 3, R.onGround = true, R.z0 = R.ground, R.z1 = R.ground + 2.7;
		R.setBox(0.8, 0.4, 0);
		const double lo[3] = {3.06, 2.8, R.ground + 0.6}, hi[3] = {5, 3.2, R.ground + 1.1};
		std::vector<uint32_t> rail = G.pointsIn(lo, hi, [](const float*) { return true; });
		std::sort(rail.begin(), rail.end());
		double score[2];
		for (int k = 0; k < 2; ++k)
		{
			E = G.makeExample(R, k ? rail : std::vector<uint32_t>());
			fig = G.figure(E);
			H = G.search(E, patfind::Params());
			std::vector<double> sc;
			at.clear();
			for (const patfind::Hit& q : H)
				sc.push_back(q.score), at.push_back(G.place(E, fig, q).foot);
			score[k] = sc.size() > 5 ? sc[5] : 0;
			cut = patfind::naturalCut(sc, 0.45);
		}
		std::printf("       the sixth sign %.2f, without the rail %.2f\n", score[0], score[1]);
		check(score[1] > score[0] + 0.03, "points rubbed out do not count");
		check(same(H, cut, at, signs, 0.02), "all signs");
	}
	{
		// a rectangle around one dash
		patfind::Region R;
		R.kind = patfind::KIND_FLAT, R.x = 4, R.y = 13, R.ground = R.z0 = R.z1 = ground(4, 13);
		R.setBox(3, 0.15, 0.1);
		E = F.makeExample(R), fig = F.figure(E);
		H = F.search(E, patfind::Params());
		std::vector<double> sc;
		at.clear();
		for (const patfind::Hit& q : H)
			sc.push_back(q.score), at.push_back(F.place(E, fig, q).foot);
		check(!fig.round && fig.length == 3 && fig.width == 0.15, "drawn as it was set");
		check(same(H, patfind::naturalCut(sc, 0.45), at, dashes, 0.05), "all dashes from a rectangle");
	}

	std::printf("on walls\n");
	{
		// a house of 12 x 8 m with windows (no points from the glass), small boards sticking out by 2 cm and
		// house numbers flush with the wall
		Scene w;
		for (int k = 0; k < 400000; ++k)
		{
			const double x = 16 * w.u() - 2, y = 12 * w.u() - 2;
			w.add(x, y, 0, 80);
		}
		struct On
		{
			int wall;
			double u, v;
		};
		const std::vector<On> windows{{0, 2, 2}, {0, 5, 2}, {0, 8, 2}, {1, 3, 2}, {2, 6, 2}}, boards{{0, 3.5, 1.5}, {1, 5, 1.6}, {2, 2, 1.4}, {3, 4, 1.5}}, numbers{{0, 10.5, 2.2}, {2, 9, 2}};
		// corner, direction to the right seen from outside, out
		const double C[4][6] = {{0, 0, 1, 0, 0, -1}, {12, 0, 0, 1, 1, 0}, {12, 8, -1, 0, 0, 1}, {0, 8, 0, -1, -1, 0}};
		const double len[4] = {12, 8, 12, 8};
		auto at3 = [&](int i, double u, double v, double z) { return std::array<double, 3>{C[i][0] + u * C[i][2] + z * C[i][4], C[i][1] + u * C[i][3] + z * C[i][5], v}; };
		for (int i = 0; i < 4; ++i)
			for (int k = 0; k < len[i] * 4 * 9000; ++k)
			{
				const double u = len[i] * w.u(), v = 4 * w.u();
				double z = 0, in = 120;
				bool glass = false;
				for (const On& o : windows)
					if (o.wall == i && std::fabs(u - o.u) < 0.6 && std::fabs(v - o.v) < 0.75)
						z = -0.07, glass = std::fabs(u - o.u) < 0.52 && std::fabs(v - o.v) < 0.67;
				for (const On& o : boards)
					if (o.wall == i && std::fabs(u - o.u) < 0.25 && std::fabs(v - o.v) < 0.15)
						z = 0.02, in = 170;
				for (const On& o : numbers)
					if (o.wall == i && std::fabs(u - o.u) < 0.15 && std::fabs(v - o.v) < 0.1)
						in = 30;
				if (glass)
					continue;
				const auto p = at3(i, u, v, z);
				w.add(p[0], p[1], p[2], in);
				// the inner face of the wall
				const auto q = at3(i, u, v, -0.25);
				if (z == 0)
					w.add(q[0], q[1], q[2], 100);
			}
		patfind::Finder G(w.xyz.data(), w.in.size(), [&](size_t i) { return w.in[i]; });
		auto all = [&](const std::vector<On>& want, double du, double dv, double L, double W, const char* what) {
			const auto c = at3(want[0].wall, want[0].u + du, want[0].v + dv, 0);
			const double click[3] = {c[0], c[1], c[2]}, view[3] = {0.3, 0.95, 0};
			const patfind::Region R = G.suggest(click, view);
			E = G.makeExample(R), fig = G.figure(E);
			std::printf("       %s: kind %d box %d %.3f x %.3f, figure %.3f x %.3f %s\n", what, R.kind, R.box, R.length, R.width, fig.length, fig.width, E.error.c_str());
			check(R.kind == patfind::KIND_WALL && std::fabs(fig.length - L) < 0.04 && std::fabs(fig.width - W) < 0.04, "its size");
			H = G.search(E, patfind::Params());
			std::vector<double> sc;
			for (const patfind::Hit& q : H)
				sc.push_back(q.score);
			cut = patfind::naturalCut(sc, 0.45);
			size_t n = 0, good = 0;
			double worst = 0;
			for (const patfind::Hit& q : H)
			{
				if (q.score < cut)
					continue;
				++n;
				const patfind::Placed P = G.place(E, fig, q);
				double least = 1e9;
				for (const On& o : want)
				{
					double d = 0;
					for (size_t k = 0; k < 4; ++k)
					{
						double near0 = 1e9;
						for (int m = 0; m < 4; ++m)
						{
							const auto p = at3(o.wall, o.u + (m & 1 ? 0.5 : -0.5) * L, o.v + (m & 2 ? 0.5 : -0.5) * W, 0);
							near0 = std::min(near0, std::sqrt(std::pow(p[0] - P.outline[k][0], 2) + std::pow(p[1] - P.outline[k][1], 2) + std::pow(p[2] - P.outline[k][2], 2)));
						}
						d = std::max(d, near0);
					}
					least = std::min(least, d);
				}
				worst = std::max(worst, least), good += least < 0.05;
			}
			for (size_t k = 0; k < H.size() && k < 7; ++k)
				std::printf("       %.2f at %.2f %.2f %.2f\n", H[k].score, H[k].x, H[k].y, H[k].z);
			std::printf("       %zu above %.2f, %zu right, worst corner %.3f m, wanted %zu\n", n, cut, good, worst, want.size());
			check(n == want.size() && good == n, what);
		};
		all(windows, 0.57, 0.1, 1.2, 1.5, "all windows from a click on the frame");
		all(boards, 0.1, 0.05, 0.5, 0.3, "all boards");
		all(numbers, 0.05, 0.02, 0.3, 0.2, "all house numbers");
	}
	std::printf(failed ? "%d FAILED\n" : "all right\n", failed);
	return failed != 0;
}
