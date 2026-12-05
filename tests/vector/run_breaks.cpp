// Synthetic check of the terrain breaklines (terénne hrany):
//  1) road preset: road, a 12 cm curb (must NOT be found), V ditch 0.5 m deep, field, 2 m embankment 1:1.5
//     on a 2 % longitudinal grade -> top edges of the ditch, ditch axis, foot and top of the embankment
//  2) natural preset: ridge and valley with 15 % slopes, a 15 cm bump (must NOT be found)
#include "BreakCore.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <vector>

namespace
{
int failures = 0;
void check(bool ok, const char* what)
{
	std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
	if (!ok)
		++failures;
}

using ZFn = std::function<double(double, double)>;

std::vector<float> makeCloud(double x0, double x1, double y0, double y1, double h, double noise, const ZFn& f)
{
	std::mt19937 rng(11);
	std::normal_distribution<double> N(0.0, noise);
	std::uniform_real_distribution<double> J(-0.4 * h, 0.4 * h);
	std::vector<float> xyz;
	for (double x = x0; x <= x1; x += h)
		for (double y = y0; y <= y1; y += h)
		{
			const double px = x + J(rng), py = y + J(rng);
			xyz.insert(xyz.end(), {float(px), float(py), float(f(px, py) + N(rng))});
		}
	return xyz;
}

//! length of lines of `type` running along y = y0 (within tol) between xa and xb, and the worst position /
//! height error, checked every 0.25 m along the lines
double coverage(const breakcore::Result& R, int type, double y0, double tol, double xa, double xb, const ZFn& f, double& zErr, double& yErr)
{
	double cov = 0;
	zErr = 0, yErr = 0;
	for (const auto& L : R.lines)
	{
		if (L.type != type)
			continue;
		for (size_t k = 1; k < L.pts.size(); ++k)
		{
			const auto& a = L.pts[k - 1];
			const auto& b = L.pts[k];
			if (std::abs(a[1] - y0) > tol || std::abs(b[1] - y0) > tol)
				continue;
			const double lo = std::max(xa, std::min(a[0], b[0])), hi = std::min(xb, std::max(a[0], b[0]));
			if (hi > lo)
				cov += hi - lo;
			const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
			for (double s = 0; s <= len; s += 0.25)
			{
				const double t = len > 0 ? s / len : 0;
				const double x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]), z = a[2] + t * (b[2] - a[2]);
				if (x <= xa || x >= xb)
					continue;
				zErr = std::max(zErr, std::abs(z - f(x, y)));
				yErr = std::max(yErr, std::abs(y - y0));
			}
		}
	}
	return cov;
}

//! a line passes within tol of y = y0 (checked every 0.1 m along the lines, 2 < x < 58)
bool anyNear(const breakcore::Result& R, double y0, double tol)
{
	for (const auto& L : R.lines)
	{
		const size_t m = L.pts.size();
		for (size_t k = 1; k <= m; ++k)
		{
			if (k == m && !L.closed)
				break;
			const auto& a = L.pts[k - 1];
			const auto& b = L.pts[k % m];
			const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
			for (double s = 0; s <= len + 1e-9; s += 0.1)
			{
				const double t = len > 0 ? s / len : 0;
				const double x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]);
				if (std::abs(y - y0) < tol && x > 2 && x < 58)
					return true;
			}
		}
	}
	return false;
}

const char* typeName(int t)
{
	static const char* n[] = {"top", "foot", "ditch", "ridge", "valley"};
	return n[t];
}

void expectLine(const breakcore::Result& R, int type, double y0, const ZFn& f, double xa, double xb, double zTol)
{
	double zErr, yErr;
	const double cov = coverage(R, type, y0, 0.25, xa, xb, f, zErr, yErr);
	char msg[200];
	std::snprintf(msg, sizeof msg, "%s at y = %.2f: %.1f of %.1f m, |dy| <= %.3f m, |dz| <= %.3f m", typeName(type), y0, cov, xb - xa, yErr, zErr);
	check(cov >= 0.85 * (xb - xa) && yErr < 0.08 && zErr < zTol, msg);
}
} // namespace

int main()
{
	// ------------------------------------------------------------------ 1) road, ditch, embankment
	{
		auto prof = [](double y) {
			if (y < 4)
				return 0.0;                                    // road
			if (y < 8.5)
				return 0.12;                                   // sidewalk behind a 12 cm curb
			if (y < 10.5)
				return 0.12 - 0.5 * (1 - std::abs(y - 9.5)); // V ditch, 0.5 m deep
			if (y < 14)
				return 0.12;                                   // field
			if (y < 17)
				return 0.12 + 2.0 * (y - 14) / 3.0;            // embankment 1:1.5
			return 2.12;                                       // top
		};
		ZFn f = [&](double x, double y) { return 0.02 * x + prof(y); };
		std::vector<float> xyz = makeCloud(0, 60, -2, 26, 0.025, 0.008, f);
		breakcore::Params p; // road preset = defaults
		const size_t n = xyz.size() / 3;
		breakcore::Result R = breakcore::detect(xyz.data(), n, [](size_t) { return true; }, p, false);
		std::printf("%s", R.log.c_str());
		check(R.ok, "road scene detected");
		for (const auto& L : R.lines)
			std::printf("  %-6s len %6.2f  dh %.2f  angle %5.1f  y %.2f..%.2f\n", typeName(L.type), L.length, L.dh, L.angleDeg, L.pts.front()[1],
			            L.pts.back()[1]);
		expectLine(R, breakcore::TOP, 8.5, f, 4, 56, 0.04);
		expectLine(R, breakcore::DITCH, 9.5, f, 4, 56, 0.06);
		expectLine(R, breakcore::TOP, 10.5, f, 4, 56, 0.04);
		expectLine(R, breakcore::FOOT, 14.0, f, 4, 56, 0.04);
		expectLine(R, breakcore::TOP, 17.0, f, 4, 56, 0.04);
		check(!anyNear(R, 4.0, 0.4), "12 cm curb is not a breakline");
				// minimal height: the 0.5 m ditch drops out with min dh 0.6 m, the 2 m embankment stays
		breakcore::Params q = p;
		q.minDh = 0.6;
		breakcore::Result R2 = breakcore::detect(xyz.data(), n, [](size_t) { return true; }, q, false);
		check(R2.ok && !anyNear(R2, 8.5, 0.3) && !anyNear(R2, 10.5, 0.3) && anyNear(R2, 17.0, 0.1) && anyNear(R2, 14.0, 0.1),
		      "min dh 0.6 m drops the 0.5 m ditch edges, keeps the embankment");
		// only the selected types
		breakcore::Params t = p;
		for (bool& b : t.types)
			b = false;
		t.types[breakcore::DITCH] = true;
		breakcore::Result R3 = breakcore::detect(xyz.data(), n, [](size_t) { return true; }, t, false);
		bool onlyDitch = R3.ok && !R3.lines.empty();
		for (const auto& L : R3.lines)
			onlyDitch &= L.type == breakcore::DITCH;
		check(onlyDitch, "type filter keeps only ditch axes");
		// terrain predicate: points flagged as non terrain are ignored (a 1 m high wall of "car" points)
		std::vector<float> withCar = xyz;
		std::vector<char> ground(n, 1);
		for (double x = 20; x <= 24.5; x += 0.03)
			for (double y = 1; y <= 2.8; y += 0.03)
			{
				withCar.insert(withCar.end(), {float(x), float(y), float(f(x, y) + 1.4)});
				ground.push_back(0);
			}
		// a 0.8 m wide strip without terrain across everything (shadow of a post): the lines continue over it
		{
			std::vector<float> holed;
			for (size_t i = 0; i < n; ++i)
				if (xyz[3 * i] < 30 || xyz[3 * i] > 30.8)
					holed.insert(holed.end(), {xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]});
			breakcore::Result RH = breakcore::detect(holed.data(), holed.size() / 3, [](size_t) { return true; }, p, false);
			int across = 0;
			for (const auto& L : RH.lines)
			{
				double lo = 1e9, hi = -1e9;
				for (const auto& q : L.pts)
					lo = std::min(lo, q[0]), hi = std::max(hi, q[0]);
				across += (lo < 29 && hi > 32);
			}
			char msg[120];
			std::snprintf(msg, sizeof msg, "0.8 m gap in the terrain is bridged (%d of 5 lines go across, %zu lines)", across, RH.lines.size());
			check(RH.ok && across == 5 && RH.lines.size() == 5, msg);
		}
		breakcore::Result R4 = breakcore::detect(withCar.data(), withCar.size() / 3, [&ground](size_t i) { return ground[i] != 0; }, p, false);
		check(R4.ok && !anyNear(R4, 1.9, 1.0), "non-terrain points (a car) make no breaklines");
	}
	// ------------------------------------------------------------------ 2) natural terrain: ridge and valley
	{
		ZFn f = [](double x, double y) {
			double z = (y < 20) ? 1.5 - 0.15 * std::abs(y - 10) : 0.15 * (y - 20);
			z += 0.05 * std::sin(x / 3.0);
			z += 0.15 * std::max(0.0, 1 - std::abs(y - 26) / 0.5); // 15 cm bump
			return z;
		};
		std::vector<float> xyz = makeCloud(0, 60, 0, 32, 0.08, 0.01, f);
		breakcore::Params p;
		p.cell = 0.2;
		p.sigma = 1.0;
		p.minDh = 0.5;
		breakcore::Result R = breakcore::detect(xyz.data(), xyz.size() / 3, [](size_t) { return true; }, p, true);
		std::printf("%s", R.log.c_str());
		check(R.ok, "natural scene detected");
		for (const auto& L : R.lines)
			std::printf("  %-6s len %6.2f  dh %.2f  angle %5.1f  y %.2f..%.2f\n", typeName(L.type), L.length, L.dh, L.angleDeg, L.pts.front()[1],
			            L.pts.back()[1]);
		// the DTM is the cell mean: a sharp crest is rounded by ~cell * slope
		expectLine(R, breakcore::RIDGE, 10.0, f, 6, 54, 0.08);
		expectLine(R, breakcore::VALLEY, 20.0, f, 6, 54, 0.08);
		check(!anyNear(R, 26.0, 0.8), "15 cm bump is not a breakline");
		check(R.preview.nx > 0 && R.preview.curv.size() == size_t(R.preview.nx) * size_t(R.preview.ny), "preview raster");
	}
	// ------------------------------------------------------------------ 3) round plateau (curved lines), grass
	{
		// plateau 1.5 m high, top edge radius 15 m, slope 1:2 down to the foot at 18 m; 2 cm noise plus
		// grass: a third of the points up to 6 cm higher (left by the terrain classification)
		const double cx = 30, cy = 25;
		ZFn f = [=](double x, double y) {
			const double r = std::hypot(x - cx, y - cy);
			return 0.01 * x + (r < 15 ? 1.5 : r < 18 ? 1.5 - 0.5 * (r - 15) : 0.0);
		};
		std::vector<float> xyz = makeCloud(5, 55, 0, 50, 0.03, 0.02, f);
		std::mt19937 rng(5);
		std::uniform_real_distribution<double> U(0, 1);
		for (size_t i = 0; i < xyz.size() / 3; ++i)
			if (U(rng) < 0.33)
				xyz[3 * i + 2] += float(0.06 * U(rng));
		breakcore::Params p;
		breakcore::Result R = breakcore::detect(xyz.data(), xyz.size() / 3, [](size_t) { return true; }, p, false);
		std::printf("%s", R.log.c_str());
		for (const auto& L : R.lines)
			std::printf("  %-6s len %6.2f  dh %.2f  angle %5.1f  closed %d  vertices %zu\n", typeName(L.type), L.length, L.dh, L.angleDeg,
			            int(L.closed), L.pts.size());
		auto ring = [&](int type, double r0, double& len, double& rErr, double& zErr, bool& closed) {
			len = rErr = zErr = 0;
			closed = false;
			for (const auto& L : R.lines)
			{
				if (L.type != type)
					continue;
				const double r = std::hypot(L.pts[0][0] - cx, L.pts[0][1] - cy);
				if (std::abs(r - r0) > 0.5)
					continue;
				len += L.length;
				closed |= L.closed;
				const size_t m = L.pts.size();
				for (size_t k = 1; k <= m; ++k)
				{
					if (k == m && !L.closed)
						break;
					const auto& a = L.pts[k - 1];
					const auto& b = L.pts[k % m];
					for (double t = 0; t <= 1.0; t += 0.1)
					{
						const double x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]), z = a[2] + t * (b[2] - a[2]);
						rErr = std::max(rErr, std::abs(std::hypot(x - cx, y - cy) - r0));
						zErr = std::max(zErr, std::abs(z - f(x, y)));
					}
				}
			}
		};
		double len, rErr, zErr;
		bool closed;
		char msg[200];
		ring(breakcore::TOP, 15.0, len, rErr, zErr, closed);
		std::snprintf(msg, sizeof msg, "plateau top edge: %.1f of %.1f m, closed %d, |dr| <= %.3f m, |dz| <= %.3f m", len, 2 * M_PI * 15, int(closed), rErr, zErr);
		check(len > 0.95 * 2 * M_PI * 15 && closed && rErr < 0.06 && zErr < 0.06, msg);
		ring(breakcore::FOOT, 18.0, len, rErr, zErr, closed);
		std::snprintf(msg, sizeof msg, "plateau foot: %.1f of %.1f m, closed %d, |dr| <= %.3f m, |dz| <= %.3f m", len, 2 * M_PI * 18, int(closed), rErr, zErr);
		check(len > 0.95 * 2 * M_PI * 18 && closed && rErr < 0.06 && zErr < 0.06, msg);
		check(R.lines.size() == 2, "nothing else (grass does not make breaklines)");
	}
	// ------------------------------------------------------------------ 4) vertical step (terrace wall)
	{
		// upper level 0.6 m, a 10 cm wide strip without terrain (the wall face is not terrain), lower level;
		// the smoothed curvature finds the step ~sigma off: the lines must sit where each level ends
		ZFn f = [](double x, double y) { return 0.01 * x + (y < 10.0 ? 0.6 : 0.0); };
		std::vector<float> all = makeCloud(0, 60, 0, 20, 0.025, 0.005, f), xyz;
		for (size_t i = 0; i < all.size() / 3; ++i)
			if (all[3 * i + 1] < 9.98 || all[3 * i + 1] > 10.12)
				xyz.insert(xyz.end(), {all[3 * i], all[3 * i + 1], all[3 * i + 2]});
		breakcore::Result R = breakcore::detect(xyz.data(), xyz.size() / 3, [](size_t) { return true; }, breakcore::Params{}, false);
		std::printf("%s", R.log.c_str());
		ZFn up = [](double x, double) { return 0.01 * x + 0.6; };
		ZFn lo = [](double x, double) { return 0.01 * x; };
		expectLine(R, breakcore::TOP, 9.98, up, 4, 56, 0.03);
		expectLine(R, breakcore::FOOT, 10.12, lo, 4, 56, 0.03);
		check(R.lines.size() == 2, "step: two lines");
	}
	// ------------------------------------------------------------------ 5) narrow corridor (1.3 m between walls)
	{
		ZFn f = [](double x, double y) { return 0.01 * x + 0.04 * std::sin(y * 4); };
		std::vector<float> xyz = makeCloud(0, 40, 0, 1.3, 0.02, 0.005, f);
		breakcore::Result R = breakcore::detect(xyz.data(), xyz.size() / 3, [](size_t) { return true; }, breakcore::Params{}, false);
		check(R.ok && R.lines.empty(), "no breaklines in a narrow corridor");
	}
	// ------------------------------------------------------------------ no terrain
	{
		std::vector<float> xyz = {0, 0, 0, 1, 1, 1};
		breakcore::Result R = breakcore::detect(xyz.data(), 2, [](size_t) { return true; }, breakcore::Params{}, false);
		check(!R.ok && R.error == "no terrain", "too little terrain is reported");
	}
	if (failures)
	{
		std::printf("breaks: %d check(s) FAILED\n", failures);
		return 1;
	}
	std::printf("breaks: all checks passed\n");
	return 0;
}
