// Synthetic test of the ghost core (runs in CI, no data needed).
// Two rooms: A (y 0..4) and B (y -3..0), box x 0..5, z 0..3, separated by a thin wall y = 0 with
//  - a door at x 3.0..3.9, z 0..2.1 (rays pass through, real points behind)
//  - a mirror at x 1.0..2.0, z 1.0..2.2 facing room A (a ray from A is reflected; the scanner
//    records the point at the total path length along the ORIGINAL direction = a ghost in room B)
// The scanner walks through A, through the door into B and back. The core must find the mirror,
// reject the door, snap a rough line onto the wall and flag exactly the ghosts.
#include "GhostCore.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace
{

int failures = 0;

void check(bool ok, const char* what)
{
	std::printf("%s %s\n", ok ? "OK  " : "FAIL", what);
	if (!ok)
		++failures;
}

const double kLo[3] = {0, -3, 0}, kHi[3] = {5, 4, 3};
const double kDoor[4] = {3.0, 3.9, 0.0, 2.1};   // x0 x1 z0 z1
const double kMirror[4] = {1.0, 2.0, 1.0, 2.2}; // x0 x1 z0 z1

//! distance along d from p (inside) to the outer box
double hitBox(const double p[3], const double d[3])
{
	double best = 1e300;
	for (int k = 0; k < 3; ++k)
	{
		if (std::abs(d[k]) < 1e-12)
			continue;
		const double t = ((d[k] > 0 ? kHi[k] : kLo[k]) - p[k]) / d[k];
		if (t > 0 && t < best)
			best = t;
	}
	return best;
}

//! traced length along the original direction, ghost flag
double trace(const double S[3], const double d[3], bool& ghost)
{
	ghost = false;
	const double tb = hitBox(S, d);
	if (std::abs(d[1]) < 1e-12)
		return tb;
	const double tw = -S[1] / d[1];
	if (tw <= 0 || tw >= tb)
		return tb;
	const double H[3] = {S[0] + d[0] * tw, S[1] + d[1] * tw, S[2] + d[2] * tw};
	if (H[0] > kDoor[0] && H[0] < kDoor[1] && H[2] > kDoor[2] && H[2] < kDoor[3])
		return tb; // through the door
	if (S[1] > 0 && H[0] > kMirror[0] && H[0] < kMirror[1] && H[2] > kMirror[2] && H[2] < kMirror[3])
	{
		const double d2[3] = {d[0], -d[1], d[2]};
		ghost = true;
		return tw + hitBox(H, d2);
	}
	return tw; // the wall
}

} // namespace

int main()
{
	// trajectory: waypoints at 10 Hz (A loop, door, B loop, door, A)
	const double wp[][2] = {{0.8, 2.0}, {2.0, 3.0}, {4.2, 2.0}, {3.45, 1.0}, {3.45, -1.0}, {1.0, -1.5}, {2.0, -2.5}, {4.2, -1.5},
	                        {3.45, -1.0}, {3.45, 1.0}, {1.5, 1.2}};
	const int nwp = int(sizeof(wp) / sizeof(wp[0]));
	ghost::Trajectory T;
	double time = 1000.0;
	for (int k = 0; k + 1 < nwp; ++k)
	{
		const double len = std::hypot(wp[k + 1][0] - wp[k][0], wp[k + 1][1] - wp[k][1]);
		const int steps = std::max(2, int(len / 0.05)); // 0.5 m/s
		for (int s = 0; s < steps; ++s)
		{
			const double a = double(s) / steps;
			T.t.push_back(time);
			T.x.push_back(wp[k][0] + a * (wp[k + 1][0] - wp[k][0]));
			T.y.push_back(wp[k][1] + a * (wp[k + 1][1] - wp[k][1]));
			T.z.push_back(1.5);
			time += 0.1;
		}
	}
	const double tEnd = T.t.back();
	check(T.prepare(), "trajectory prepare");
	{
		size_t hint = 0;
		double P[3];
		check(T.poseAt(1000.05, hint, P), "pose interpolation");
		check(!T.poseAt(999.0, hint, P) && !T.poseAt(tEnd + 10, hint, P), "no pose outside the trajectory");
	}

	std::mt19937 rng(7);
	std::uniform_real_distribution<double> U(0.0, 1.0);
	std::vector<float> xyz;
	std::vector<double> times;
	std::vector<char> isGhost;
	const int N = 600000;
	for (int i = 0; i < N; ++i)
	{
		const double t = 1000.0 + U(rng) * (tEnd - 1000.0);
		size_t hint = 0;
		double S[3];
		T.poseAt(t, hint, S);
		const double z = 2 * U(rng) - 1, a = 6.283185307 * U(rng), r = std::sqrt(1 - z * z);
		const double d[3] = {r * std::cos(a), r * std::sin(a), z};
		bool g;
		const double L = trace(S, d, g);
		xyz.push_back(float(S[0] + d[0] * L));
		xyz.push_back(float(S[1] + d[1] * L));
		xyz.push_back(float(S[2] + d[2] * L));
		times.push_back(t);
		isGhost.push_back(g ? 1 : 0);
	}
	// points of another scan (time outside the trajectory) behind the mirror: must be left alone
	for (int i = 0; i < 1000; ++i)
	{
		xyz.push_back(1.5f);
		xyz.push_back(-1.0f);
		xyz.push_back(1.5f);
		times.push_back(10.0);
		isGhost.push_back(0);
	}
	size_t nGhost = 0;
	for (char g : isGhost)
		nGhost += size_t(g);
	std::printf("points %zu, true ghosts %zu\n", isGhost.size(), nGhost);

	ghost::Input in;
	in.xyz = xyz.data();
	in.n = times.size();
	in.time = [&times](size_t i) { return times[i]; };
	in.traj = &T;

	// a rough line along the wall in plan view: 4.6 deg off and up to 20 cm away
	const double A[3] = {0.3, -0.15, 0.0}, B[3] = {4.5, 0.2, 0.0};
	ghost::Plane pl;
	ghost::SnapInfo si;
	check(ghost::snapVerticalPlane(xyz.data(), xyz.size() / 3, A, B, 0.3, 8.0, pl, si) && si.snapped, "snap the drawn line to the wall");
	{
		const double ang = std::atan2(std::abs(pl.n[0]), std::abs(pl.n[1])) * 180.0 / 3.14159265358979;
		std::printf("snapped plane: o.y %.4f, tilt %.3f deg (offset %.3f m, angle %.2f deg)\n", pl.o[1] + pl.n[1] * 0, ang, si.offset, si.angleDeg);
		double test[3] = {pl.o[0], 0.0, 1.0};
		check(std::abs(pl.dist(test)) < 0.01 && ang < 0.3, "snapped plane within 1 cm and 0.3 deg of the wall");
	}
	check(std::abs(pl.v[2] - 1) < 1e-9, "snapped plane is vertical (v = Z)");

	ghost::MapParams mp;
	mp.uMin = -3.5, mp.uMax = 3.5, mp.vMin = -2, mp.vMax = 2;
	// v is relative to the plane origin height (z of the drawn line = 0)
	mp.vMin = -0.5, mp.vMax = 3.5;
	ghost::CrossMap map;
	check(ghost::computeMap(in, pl, mp, map), "crossing map");
	check(map.noPose == 1000, "points without pose counted");
	std::printf("crossings %llu / %llu\n", (unsigned long long)map.crossings[0], (unsigned long long)map.crossings[1]);

	// automatic suggestion: exactly the mirror (the door is supported by the scans of room B)
	std::vector<ghost::Suggestion> sug, rej;
	check(ghost::suggestMirrors(in, pl, map, ghost::SuggestParams(), sug, &rej), "suggest mirrors");
	for (const auto& s : rej)
		std::printf("  rejected: side %d, crossings %llu, support %.2f (%llu/%llu)\n", s.region.side, (unsigned long long)s.crossings, s.support,
		            (unsigned long long)s.informative, (unsigned long long)s.samples);
	for (const auto& s : sug)
		std::printf("  mirror:   side %d, crossings %llu, support %.2f (%llu/%llu)\n", s.region.side, (unsigned long long)s.crossings, s.support,
		            (unsigned long long)s.informative, (unsigned long long)s.samples);
	check(sug.size() == 1, "one mirror suggested");
	bool doorRejected = false;
	for (const auto& s : rej)
	{
		double u0 = 1e9, u1 = -1e9;
		for (const auto& q : s.region.poly)
			u0 = std::min(u0, q[0]), u1 = std::max(u1, q[0]);
		double X0[3], X1[3];
		pl.fromUV(u0, 1.0, X0);
		pl.fromUV(u1, 1.0, X1);
		if (std::min(X0[0], X1[0]) > 2.8 && std::max(X0[0], X1[0]) < 4.1 && s.support > 0.6)
			doorRejected = true;
	}
	check(doorRejected, "door found and rejected (supported)");
	if (sug.size() == 1)
	{
		const ghost::Polygon& poly = sug[0].region.poly;
		double X0[3], X2[3];
		pl.fromUV(poly[0][0], poly[0][1], X0);
		pl.fromUV(poly[2][0], poly[2][1], X2);
		const double xa = std::min(X0[0], X2[0]), xb = std::max(X0[0], X2[0]);
		const double za = std::min(X0[2], X2[2]), zb = std::max(X0[2], X2[2]);
		std::printf("mirror suggestion x %.3f..%.3f z %.3f..%.3f\n", xa, xb, za, zb);
		check(std::abs(xa - kMirror[0]) < 0.06 && std::abs(xb - kMirror[1]) < 0.06 && std::abs(za - kMirror[2]) < 0.06 &&
		          std::abs(zb - kMirror[3]) < 0.06,
		      "suggestion matches the mirror within 6 cm");

		ghost::FilterParams fp;
		fp.buffer = 0.03;
		ghost::FilterResult res;
		check(ghost::filterRegions(in, pl, {sug[0].region}, fp, res), "filter");
		size_t tp = 0, fpos = 0;
		for (uint32_t i : res.ghosts)
			(isGhost[i] ? tp : fpos)++;
		std::printf("flagged %zu: true ghosts %zu / %zu, real points %zu\n", res.ghosts.size(), tp, nGhost, fpos);
		check(tp >= nGhost * 99 / 100, "at least 99 % of the ghosts flagged");
		check(fpos == 0, "no real point flagged");

		// clean-up on: still no real point (the door is 1 m away)
		fp.growRadius = 0.05;
		check(ghost::filterRegions(in, pl, {sug[0].region}, fp, res), "filter with clean-up");
		tp = 0, fpos = 0;
		for (uint32_t i : res.ghosts)
			(isGhost[i] ? tp : fpos)++;
		std::printf("with clean-up: flagged %zu (grown %llu), real points %zu\n", res.ghosts.size(),
		            (unsigned long long)res.grownPerRegion[0], fpos);
		check(fpos == 0, "clean-up flags no real point");

		// two regions at once: the mirror and the door; the door from room A takes real points
		ghost::Region door;
		door.side = sug[0].region.side;
		double du0, dv0, du1, dv1;
		const double D0[3] = {kDoor[0], 0, kDoor[2] + 0.05}, D1[3] = {kDoor[1], 0, kDoor[3] - 0.05};
		pl.toUV(D0, du0, dv0);
		pl.toUV(D1, du1, dv1);
		door.poly = {{std::min(du0, du1), std::min(dv0, dv1)}, {std::max(du0, du1), std::min(dv0, dv1)},
		             {std::max(du0, du1), std::max(dv0, dv1)}, {std::min(du0, du1), std::max(dv0, dv1)}};
		fp.growRadius = 0;
		check(ghost::filterRegions(in, pl, {sug[0].region, door}, fp, res) && res.perRegion.size() == 2, "two regions in one pass");
		size_t m0 = 0, m1 = 0;
		for (size_t k = 0; k < res.ghosts.size(); ++k)
			(res.region[k] == 0 ? m0 : m1)++;
		std::printf("two regions: mirror %zu, door %zu\n", m0, m1);
		check(m0 == res.perRegion[0] && m1 == res.perRegion[1] && m0 >= nGhost * 99 / 100 && m1 > 0, "region ids per point");

		// the opposite side only: nothing behind the mirror (room B sees a wall there)
		fp.side = 1 - sug[0].region.side;
		check(ghost::filterGhosts(in, pl, sug[0].region.poly, fp, res) && res.ghosts.empty(), "opposite side flags nothing");
	}

	// mirror plane from 3 clicked ghosts (deep ones); and from real points behind the door (no mirror)
	{
		std::vector<uint32_t> seeds;
		// obvious ghosts, like a user would click: behind room B's far wall (the image of room A's wall)
		for (size_t i = 0; i < isGhost.size() && seeds.size() < 3; i += 97)
			if (isGhost[i] && xyz[3 * i + 1] < -3.2f && xyz[3 * i + 2] > 0.5f && xyz[3 * i + 2] < 2.5f)
				seeds.push_back(uint32_t(i));
		ghost::PlaneEstimate e;
		check(seeds.size() == 3 && ghost::estimateMirrorPlane(in, seeds, ghost::EstimateParams(), e) && e.ok, "estimate the mirror plane from 3 ghosts");
		if (e.ok)
		{
			const double tilt = std::acos(std::min(1.0, std::abs(e.plane.n[1]))) * 180.0 / 3.14159265358979;
			std::printf("estimated plane: y %.3f, tilt %.2f deg, score %.2f (second %.2f), crossings u %.2f..%.2f v %.2f..%.2f\n", e.plane.o[1], tilt,
			            e.score, e.second, e.u0, e.u1, e.v0, e.v1);
			check(std::abs(e.plane.o[1]) < 0.03 && tilt < 3.0 && !e.horizontal, "estimated plane = the mirror wall (3 cm, 3 deg)");
			double c[3];
			e.plane.fromUV(0.5 * (e.u0 + e.u1), 0.5 * (e.v0 + e.v1), c);
			check(c[0] > kMirror[0] - 0.1 && c[0] < kMirror[1] + 0.1 && c[2] > kMirror[2] - 0.1 && c[2] < kMirror[3] + 0.1,
			      "the rays cross the estimated plane inside the mirror");
		}
	}

	// planes and polygons
	{
		const double o[3] = {1, 2, 3}, n[3] = {0.6, 0.8, 0};
		ghost::Plane p;
		check(ghost::Plane::fromPointNormal(o, n, p) && std::abs(p.v[2] - 1) < 1e-12 && std::abs(p.u[2]) < 1e-12, "plane from point and normal");
		double c[3];
		p.fromUV(0.3, 0.4, c);
		double u, v;
		p.toUV(c, u, v);
		check(std::abs(u - 0.3) < 1e-12 && std::abs(v - 0.4) < 1e-12 && std::abs(p.dist(c)) < 1e-12, "plane frame round trip");
	}
	const ghost::Polygon sq = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
	check(ghost::insideOrNear(sq, 0.5, 0.5, 0) && !ghost::insideOrNear(sq, 1.04, 0.5, 0) && ghost::insideOrNear(sq, 1.04, 0.5, 0.05),
	      "point in polygon with buffer");

	std::printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
	return failures ? 1 : 0;
}
