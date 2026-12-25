// Test of the search by example (qSlamFind/core): a sloping yard with signs, bare poles, manhole covers and
// road markings; one of each is "clicked", the others like it have to be found at the right place and nothing else.
#include "PatternFind.h"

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
	std::printf(failed ? "%d FAILED\n" : "all right\n", failed);
	return failed != 0;
}
