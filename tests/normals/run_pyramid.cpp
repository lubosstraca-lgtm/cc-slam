// normals from the voxel pyramid: accuracy next to edges and on poles, sign, noise classes, tile borders, GPS-time units
#include "SlamNormalsCore.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>

using namespace slamnrm;
static int fails = 0;
static void check(bool ok, const std::string& what)
{
	printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
	fails += !ok;
}

struct Cloud
{
	std::vector<float> xyz, n; // n = true normal toward the scanner
	std::vector<double> t;
	size_t size() const { return xyz.size() / 3; }
};
static std::mt19937 rng(7);
static double gauss(double s) { return std::normal_distribution<double>(0, s)(rng); }
static double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }

static void put(Cloud& c, std::array<double, 3> p, std::array<double, 3> n, double noise)
{
	const double e = gauss(noise);
	for (size_t d = 0; d < 3; ++d)
		c.xyz.push_back(float(p[d] + e * n[d])), c.n.push_back(float(n[d]));
}
//! rectangle o + a*u + b*v, `rho` points per m2
static void rect(Cloud& c, std::array<double, 3> o, std::array<double, 3> u, std::array<double, 3> v, std::array<double, 3> n, double noise, double rho = 40000)
{
	const double lu = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]), lv = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
	for (int i = 0; i < int(rho * lu * lv); ++i)
	{
		const double a = uni(0, 1), b = uni(0, 1);
		put(c, {o[0] + a * u[0] + b * v[0], o[1] + a * u[1] + b * v[1], o[2] + a * u[2] + b * v[2]}, n, noise);
	}
}
//! the half of a vertical pole that faces -x
static void pole(Cloud& c, double x, double y, double r, double h, double noise)
{
	for (int i = 0; i < int(40000 * 3.14159 * r * h); ++i)
	{
		const double a = uni(1.67, 4.61), z = uni(0, h);
		put(c, {x + r * std::cos(a), y + r * std::sin(a), z}, {std::cos(a), std::sin(a), 0}, noise);
	}
}

static Trajectory path(double units)
{
	Trajectory T;
	for (int i = 0; i <= 300; ++i)
		T.t.push_back(i * 0.1 * units), T.x.push_back(-2.0), T.y.push_back(i * 0.01), T.z.push_back(1.5);
	return T;
}
static void times(Cloud& c, double units)
{
	c.t.resize(c.size());
	for (double& t : c.t)
		t = uni(0.01, 29.9) * units;
}
static Input input(const Cloud& c, const Trajectory* T)
{
	Input in;
	in.xyz = c.xyz.data(), in.n = c.size(), in.trajectory = T;
	if (!c.t.empty())
		in.time = [&c](size_t i) { return c.t[i]; };
	return in;
}
struct Score
{
	double off = 0, sign = 0, rel = 0;
	size_t n = 0;
};
//! share of points off by more than 15 degrees / with the wrong sign, over the points `use`
static Score score(const Cloud& c, const Output& o, const std::function<bool(const float*)>& use = {})
{
	Score s;
	for (size_t i = 0; i < c.size(); ++i)
	{
		if (use && !use(&c.xyz[3 * i]))
			continue;
		const double d = double(c.n[3 * i]) * o.normals[3 * i] + double(c.n[3 * i + 1]) * o.normals[3 * i + 1] + double(c.n[3 * i + 2]) * o.normals[3 * i + 2];
		s.off += std::fabs(d) < std::cos(15 * 0.0174533), s.sign += d < 0, s.rel += o.reliability[i] >= 0.5f, ++s.n;
	}
	const double n = std::max<double>(1, double(s.n));
	s.off /= n, s.sign /= n, s.rel /= n;
	return s;
}
static std::string pct(const char* what, double v)
{
	char b[200];
	std::snprintf(b, sizeof b, "%s (%.1f %%)", what, 100 * v);
	return b;
}

int main()
{
	const Trajectory T = path(1.0);
	Params p;

	// ---- floor and wall with SLAM noise
	Cloud room;
	rect(room, {-3, 0, 0}, {3, 0, 0}, {0, 3, 0}, {0, 0, 1}, 0.0045);
	rect(room, {0, 0, 0}, {0, 3, 0}, {0, 0, 2.5}, {-1, 0, 0}, 0.0045);
	times(room, 1.0);
	{
		Output o;
		Report r;
		check(compute(input(room, &T), p, o, r) && r.ok, "room: computed");
		const auto edge = [](const float* q) { return std::max(-q[0], q[2]) < 0.04f; };
		const Score a = score(room, o, [&](const float* q) { return !edge(q); }), b = score(room, o, edge);
		check(a.off < 0.005, pct("room: planes off by > 15 deg", a.off));
		check(a.sign < 0.001, pct("room: wrong sign", a.sign));
		check(b.off < 0.30, pct("room: within 4 cm of the edge off by > 15 deg", b.off));
		check(a.rel > 0.97, pct("room: planes reliable", a.rel));
		check(r.nCylinder == 0, "room: no cylinder in an edge");
		// the same whatever the number of threads
		Params q = p;
		q.threads = 1;
		Output o1;
		Report r1;
		compute(input(room, &T), q, o1, r1);
		q.threads = 5;
		Output o5;
		compute(input(room, &T), q, o5, r1);
		check(o1.normals == o5.normals && o1.reliability == o5.reliability, "room: 1 and 5 threads give the same");
		// every quality
		for (Quality k : {Quality::Fine, Quality::Fast})
		{
			Params f = p;
			setQuality(f, k);
			Output of;
			Report rf;
			compute(input(room, &T), f, of, rf);
			const Score s = score(room, of, [&](const float* v) { return std::max(-v[0], v[2]) > 0.10f; });
			check(rf.ok && s.off < 0.005 && s.sign < 0.001, pct(k == Quality::Fine ? "room: fine, planes off" : "room: fast, planes off", s.off));
		}
	}

	// ---- corner of a facade seen from close by: 2 or 3 mm of noise, the edge rounded to a radius of 2 cm. The walls
	// keep their own normals right up to the rounding
	for (double noise : {0.002, 0.003})
		for (Quality k : {Quality::Normal, Quality::Fine})
		{
			const double R = 0.02;
			Cloud c;
			rect(c, {0, R, 0}, {0, 1.5, 0}, {0, 0, 2}, {-1, 0, 0}, noise);
			rect(c, {R, 0, 0}, {1.5, 0, 0}, {0, 0, 2}, {0, -1, 0}, noise);
			for (int i = 0; i < int(40000 * 1.5708 * R * 2); ++i)
			{
				const double a = uni(3.14159, 4.71239), z = uni(0, 2);
				put(c, {R + R * std::cos(a), R + R * std::sin(a), z}, {std::cos(a), std::sin(a), 0}, noise);
			}
			Params f = p;
			setQuality(f, k);
			Output o;
			Report r;
			compute(input(c, nullptr), f, o, r);
			const auto along = [R](const float* q) { return double(std::max(q[0], q[1])) - R; };
			const Score a = score(c, o, [&](const float* q) { return along(q) > 0 && along(q) < 0.02; });
			const Score b = score(c, o, [&](const float* q) { return along(q) > 0.06; });
			char t[100];
			std::snprintf(t, sizeof t, "facade, noise %.0f mm%s: 2 cm next to the corner off by > 15 deg", noise * 1000, k == Quality::Fine ? ", fine" : "");
			check(a.off < 0.05, pct(t, a.off));
			check(b.off < 0.002, pct("  walls off", b.off));
		}

	// ---- the same room with a point every 5 and 10 cm: thinned clouds, far from the scanner
	for (double step : {0.05, 0.10})
	{
		Cloud c;
		rect(c, {-3, 0, 0}, {3, 0, 0}, {0, 3, 0}, {0, 0, 1}, 0.0045, 1 / step / step);
		rect(c, {0, 0, 0}, {0, 3, 0}, {0, 0, 2.5}, {-1, 0, 0}, 0.0045, 1 / step / step);
		times(c, 1.0);
		Output o;
		Report r;
		compute(input(c, &T), p, o, r);
		const Score s = score(c, o, [&](const float* q) { return std::max(-q[0], q[2]) > 4 * step; });
		char b[60];
		std::snprintf(b, sizeof b, "a point every %.0f cm: planes off", step * 100);
		check(s.off < 0.03 && s.sign < 0.005, pct(b, s.off));
	}

	// ---- poles of several radii
	for (double r : {0.03, 0.06, 0.10, 0.15})
	{
		Cloud c;
		pole(c, 1.0, 1.0, r, 2.0, 0.004);
		times(c, 1.0);
		Output o;
		Report rep;
		compute(input(c, &T), p, o, rep);
		const Score s = score(c, o);
		char b[60];
		std::snprintf(b, sizeof b, "pole r = %.0f cm: off by > 15 deg", r * 100);
		check(s.off < 0.05 && s.sign < 0.01, pct(b, s.off));
		check(rep.nCylinder > c.size() * 8 / 10, "  recognised as a cylinder");
	}

	// ---- grooves of 6 x 5 cm in a wall are not poles
	{
		Cloud c;
		for (int i = 0; i < 12; ++i)
		{
			const double y = i * 0.15;
			rect(c, {0.05, y, 0}, {0, 0.06, 0}, {0, 0, 1.5}, {-1, 0, 0}, 0.0045);
			rect(c, {0, y + 0.06, 0}, {0, 0.09, 0}, {0, 0, 1.5}, {-1, 0, 0}, 0.0045);
			rect(c, {0, y, 0}, {0.05, 0, 0}, {0, 0, 1.5}, {0, 1, 0}, 0.0045);
			rect(c, {0, y + 0.06, 0}, {0.05, 0, 0}, {0, 0, 1.5}, {0, -1, 0}, 0.0045);
		}
		times(c, 1.0);
		Params f = p;
		setQuality(f, Quality::Fine);
		Output o;
		Report r;
		compute(input(c, &T), f, o, r);
		check(r.nCylinder < c.size() / 100, pct("grooves: points taken for a pole", double(r.nCylinder) / double(c.size())));
		const Score s = score(c, o, [](const float* q) { return q[0] < 0.01f && std::fmod(q[1], 0.15f) > 0.08f && std::fmod(q[1], 0.15f) < 0.13f; });
		check(s.off < 0.10, pct("grooves: faces off by > 15 deg", s.off));
	}

	// ---- foliage is unreliable
	{
		Cloud c;
		for (int i = 0; i < 60000; ++i)
			put(c, {uni(1, 2), uni(0, 1), uni(0, 1)}, {0, 0, 1}, 0);
		times(c, 1.0);
		Output o;
		Report r;
		compute(input(c, &T), p, o, r);
		const Score s = score(c, o);
		check(s.rel < 0.10, pct("foliage: points called reliable", s.rel));
	}

	// ---- noise classes: a layer of reflections 3 cm behind the wall
	{
		Cloud c = room;
		const size_t n0 = c.size();
		for (int i = 0; i < 150000; ++i)
			put(c, {uni(0.012, 0.05), uni(0, 3), uni(0, 2.5)}, {-1, 0, 0}, 0);
		times(c, 1.0);
		Input in = input(c, &T);
		const auto wall = [](const float* q) { return std::fabs(q[0]) < 0.011f && q[2] > 0.1f; };
		Output with, without, clean;
		Report r;
		compute(in, p, with, r);
		in.skip = [n0](size_t i) { return i >= n0; };
		compute(in, p, without, r);
		check(r.nSkipped == c.size() - n0, "noise: counted");
		compute(input(room, &T), p, clean, r);
		const auto mean = [&](const Output& o) {
			double s = 0;
			size_t k = 0;
			for (size_t i = 0; i < n0; ++i)
				if (wall(&c.xyz[3 * i]))
					s += std::acos(std::min(1.0, std::fabs(double(o.normals[3 * i])))) * 57.29578, ++k;
			return s / double(k);
		};
		printf("     mean error of the wall: with the noise %.2f, left out %.2f, clean cloud %.2f deg\n", mean(with), mean(without), mean(clean));
		check(std::fabs(mean(without) - mean(clean)) < 0.05, "noise: left out = as if it was not there");
		bool unit = true;
		for (size_t i = n0; i < c.size(); ++i)
			unit = unit && std::fabs(std::hypot(without.normals[3 * i], std::hypot(without.normals[3 * i + 1], without.normals[3 * i + 2])) - 1) < 1e-3;
		check(unit, "noise: the points still get a normal");
		in.skip = [](size_t) { return true; };
		check(compute(in, p, without, r) && r.ok, "noise: a cloud of noise only");
	}

	// ---- two tiles of one wall and floor, cut at y = 1.5, the other one in a frame shifted by 100 m
	{
		Cloud a, b;
		std::vector<size_t> ida;
		for (size_t i = 0; i < room.size(); ++i)
		{
			const bool first = room.xyz[3 * i + 1] < 1.5f;
			Cloud& c = first ? a : b;
			if (first)
				ida.push_back(i);
			for (size_t d = 0; d < 3; ++d)
				c.xyz.push_back(room.xyz[3 * i + d] - (first || d ? 0.f : 100.f)), c.n.push_back(room.n[3 * i + d]);
			c.t.push_back(room.t[i]);
		}
		const double shift[3] = {100, 0, 0}, none[3] = {0, 0, 0};
		double overlap = 1;
		const std::vector<float> strip = borderPoints(a.xyz.data(), a.size(), b.xyz.data(), b.size(), shift, 0.25f, {}, &overlap);
		check(!strip.empty() && strip.size() / 3 < b.size() / 2, pct("tiles: strip of the neighbour", double(strip.size() / 3) / double(b.size())));
		check(overlap < 0.2, pct("tiles: overlap", overlap));
		check(borderPoints(a.xyz.data(), a.size(), a.xyz.data(), a.size(), none, 0.25f, {}, &overlap).empty(), "tiles: a copy of the cloud is not a neighbour");
		Output whole, alone, joined;
		Report r;
		compute(input(room, &T), p, whole, r);
		compute(input(a, &T), p, alone, r);
		Input in = input(a, &T);
		in.context = strip.data(), in.nContext = strip.size() / 3;
		compute(in, p, joined, r);
		check(joined.normals.size() == a.xyz.size(), "tiles: output only for the own points");
		double da = 0, dj = 0;
		size_t k = 0;
		for (size_t i = 0; i < a.size(); ++i)
		{
			if (a.xyz[3 * i + 1] < 1.44f)
				continue;
			const auto angle = [&](const Output& o) {
				double d = 0;
				for (size_t q = 0; q < 3; ++q)
					d += double(o.normals[3 * i + q]) * whole.normals[3 * ida[i] + q];
				return std::acos(std::min(1.0, std::fabs(d))) * 57.29578;
			};
			da += angle(alone), dj += angle(joined), ++k;
		}
		printf("     difference from the uncut cloud along the border: alone %.2f, with the strip %.2f deg\n", da / double(k), dj / double(k));
		check(dj < 0.5 * da, "tiles: the strip helps");
	}

	// ---- without a trajectory: the same signs whatever the unit of the GPS time
	{
		Cloud c;
		// a corridor scanned while walking along y; every moment sees the walls around the scanner
		const auto side = [&](std::array<double, 3> o, std::array<double, 3> v, std::array<double, 3> n) {
			for (int i = 0; i < 400000; ++i)
			{
				const double t = uni(0, 60), a = uni(0, 1), y = t * 0.3 + uni(-2, 2);
				put(c, {o[0] + a * v[0], y, o[2] + a * v[2]}, n, 0.004);
				c.t.push_back(t);
			}
		};
		side({-1, 0, 0}, {2, 0, 0}, {0, 0, 1});
		side({-1, 0, 2.5}, {2, 0, 0}, {0, 0, -1});
		side({-1, 0, 0}, {0, 0, 2.5}, {1, 0, 0});
		side({1, 0, 0}, {0, 0, 2.5}, {-1, 0, 0});
		for (double u : {1.0, 1e3, 1e6, 1e9})
			for (Method m : {Method::Pyramid, Method::Neighbours})
			{
				if (m == Method::Neighbours && u != 1e6)
					continue;
				Cloud d = c;
				for (double& t : d.t)
					t = t * u + 5 * u;
				Params q = p;
				q.method = m, q.workSpacing = 0.03f;
				Output o;
				Report r;
				compute(input(d, nullptr), q, o, r);
				o.reliability.resize(d.size());
				const Score s = score(d, o);
				char b[100];
				std::snprintf(b, sizeof b, "no trajectory, %.0e units per second (%s): wrong sign", r.timeUnits, m == Method::Pyramid ? "pyramid" : "neighbours");
				check(r.orientation == "time" && r.timeUnits == u && s.sign < 0.02, pct(b, s.sign));
			}
		c.t.clear();
		Output o;
		Report r;
		compute(input(c, nullptr), p, o, r);
		const Score s = score(c, o);
		check(r.orientation == "geometry" && s.sign < 0.05, pct("no trajectory, no time: wrong sign", s.sign));
	}

	// ---- odd input
	{
		Cloud c;
		put(c, {1, 1, 1}, {0, 0, 1}, 0);
		Output o;
		Report r;
		check(compute(input(c, nullptr), p, o, r) && o.normals.size() == 3, "one point");
		Cloud d = room;
		d.xyz[30] = NAN, d.xyz[61] = INFINITY;
		check(compute(input(d, &T), p, o, r) && score(d, o, [](const float* q) { return q[2] > 0.2f; }).off < 0.005, "points without coordinates do no harm");
		check(!compute(input(room, &T), p, o, r, [](const char*, double) { return false; }) && r.code == ErrorCode::Cancelled, "cancelled");
	}
	printf(fails ? "PYRAMID NORMALS: %d FAILED\n" : "PYRAMID NORMALS: all passed\n", fails);
	return fails ? 1 : 0;
}
