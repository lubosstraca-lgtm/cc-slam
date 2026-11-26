// Synthetic test of the ghost core (runs in CI, no data needed).
// Room x 0..5, y 0..4, z 0..3; a mirror on the wall y = 0 at x 1..2, z 1..2.2.
// The scanner walks through the room; every ray is traced: a ray that hits the mirror is
// reflected and the scanner records the point at the total path length along the ORIGINAL
// direction (a ghost behind the wall). The core must find the mirror and flag exactly the ghosts.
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

//! distance along d from p to the inside walls of the room box (ray starts inside)
double hitBox(const double p[3], const double d[3], const double lo[3], const double hi[3], int& axis)
{
	double best = 1e300;
	axis = -1;
	for (int k = 0; k < 3; ++k)
	{
		if (std::abs(d[k]) < 1e-12)
			continue;
		const double t = ((d[k] > 0 ? hi[k] : lo[k]) - p[k]) / d[k];
		if (t > 0 && t < best)
			best = t, axis = k;
	}
	return best;
}

} // namespace

int main()
{
	const double lo[3] = {0, 0, 0}, hi[3] = {5, 4, 3};
	const double mx0 = 1.0, mx1 = 2.0, mz0 = 1.0, mz1 = 2.2; // mirror on y = 0

	ghost::Trajectory T;
	const int poses = 600; // 60 s at 10 Hz
	for (int i = 0; i < poses; ++i)
	{
		const double s = double(i) / (poses - 1);
		T.t.push_back(1000.0 + 0.1 * i);
		T.x.push_back(0.8 + 3.4 * s);
		T.y.push_back(1.5 + 1.2 * std::sin(6.28 * s));
		T.z.push_back(1.5);
	}
	check(T.prepare(), "trajectory prepare");
	{
		size_t hint = 0;
		double P[3];
		check(T.poseAt(1000.05, hint, P) && std::abs(P[0] - 0.8 - 3.4 * 0.5 / (poses - 1)) < 1e-9, "pose interpolation");
		check(!T.poseAt(999.0, hint, P) && !T.poseAt(1100.0, hint, P), "no pose outside the trajectory");
	}

	std::mt19937 rng(7);
	std::uniform_real_distribution<double> U(0.0, 1.0);
	std::vector<float> xyz;
	std::vector<double> time;
	std::vector<char> isGhost;
	const int N = 400000;
	for (int i = 0; i < N; ++i)
	{
		const double t = 1000.0 + U(rng) * 0.1 * (poses - 1);
		size_t hint = 0;
		double S[3];
		T.poseAt(t, hint, S);
		// random direction
		const double z = 2 * U(rng) - 1, a = 6.283185307 * U(rng), r = std::sqrt(1 - z * z);
		double d[3] = {r * std::cos(a), r * std::sin(a), z};
		int axis;
		double L = hitBox(S, d, lo, hi, axis);
		double H[3] = {S[0] + d[0] * L, S[1] + d[1] * L, S[2] + d[2] * L};
		bool ghostPt = false;
		if (axis == 1 && d[1] < 0 && H[0] > mx0 && H[0] < mx1 && H[2] > mz0 && H[2] < mz1)
		{
			// mirror: reflect and continue
			double d2[3] = {d[0], -d[1], d[2]};
			int axis2;
			const double L2 = hitBox(H, d2, lo, hi, axis2);
			L += L2;
			ghostPt = true;
		}
		const double P[3] = {S[0] + d[0] * L, S[1] + d[1] * L, S[2] + d[2] * L};
		xyz.push_back(float(P[0]));
		xyz.push_back(float(P[1]));
		xyz.push_back(float(P[2]));
		time.push_back(t);
		isGhost.push_back(ghostPt ? 1 : 0);
	}
	// a few points measured outside the trajectory time (another scan): must be left alone
	for (int i = 0; i < 1000; ++i)
	{
		xyz.push_back(float(1.5));
		xyz.push_back(float(-1.0)); // behind the mirror
		xyz.push_back(float(1.5));
		time.push_back(10.0);
		isGhost.push_back(0);
	}
	size_t nGhost = 0;
	for (char g : isGhost)
		nGhost += size_t(g);
	std::printf("points %zu, true ghosts %zu\n", isGhost.size(), nGhost);

	ghost::Input in;
	in.xyz = xyz.data();
	in.n = time.size();
	in.time = [&time](size_t i) { return time[i]; };
	in.traj = &T;

	// two clicks on the wall y = 0 (left and right of the mirror)
	const double A[3] = {0.5, 0.0, 0.5}, B[3] = {3.0, 0.0, 0.7};
	ghost::Plane pl;
	check(ghost::Plane::vertical(A, B, pl), "vertical plane from two clicks");
	check(std::abs(pl.n[1]) > 0.999 && std::abs(pl.v[2] - 1) < 1e-12, "plane normal / axes");

	ghost::MapParams mp;
	mp.uMin = -3, mp.uMax = 3, mp.vMin = -2, mp.vMax = 3;
	ghost::CrossMap map;
	check(ghost::computeMap(in, pl, mp, map), "crossing map");
	check(map.noPose == 1000, "points without pose counted");
	std::printf("crossings +n %llu -n %llu\n", (unsigned long long)map.crossings[0], (unsigned long long)map.crossings[1]);

	// click into the middle of the mirror
	const double C[3] = {1.5, 0.0, 1.6};
	double cu, cv;
	pl.toUV(C, cu, cv);
	ghost::Polygon poly = ghost::autoRegion(map, -1, cu, cv, 0.2, true);
	check(poly.size() == 4, "auto region found");
	if (poly.size() == 4)
	{
		double X0[3], X2[3];
		pl.fromUV(poly[0][0], poly[0][1], X0);
		pl.fromUV(poly[2][0], poly[2][1], X2);
		const double xa = std::min(X0[0], X2[0]), xb = std::max(X0[0], X2[0]);
		const double za = std::min(X0[2], X2[2]), zb = std::max(X0[2], X2[2]);
		std::printf("auto region x %.3f..%.3f z %.3f..%.3f\n", xa, xb, za, zb);
		check(std::abs(xa - mx0) < 0.05 && std::abs(xb - mx1) < 0.05 && std::abs(za - mz0) < 0.05 && std::abs(zb - mz1) < 0.05,
		      "auto region matches the mirror within 5 cm");
	}
	const int side = ghost::dominantSide(map, poly);
	// the scanner is on the +y side; n = u x Z with u = +x  ->  n = -y, so the scanner is on the -n side
	check(side == 1, "dominant side = scanner side");

	ghost::FilterParams fp;
	fp.side = side;
	fp.buffer = 0.03;
	ghost::FilterResult res;
	check(ghost::filterGhosts(in, pl, poly, fp, res), "filter");
	size_t tp = 0, fpos = 0;
	for (uint32_t i : res.ghosts)
		(isGhost[i] ? tp : fpos)++;
	std::printf("flagged %zu: true ghosts %zu / %zu, real points %zu, depth median %.2f max %.2f\n", res.ghosts.size(), tp, nGhost, fpos,
	            res.depthMedian, res.depthMax);
	check(tp >= nGhost * 99 / 100, "at least 99 % of the ghosts flagged");
	check(fpos == 0, "no real point flagged");

	// the opposite side only: nothing (no scanner behind the wall)
	fp.side = 1 - side;
	check(ghost::filterGhosts(in, pl, poly, fp, res) && res.ghosts.empty(), "opposite side flags nothing");

	// polygon helpers
	const ghost::Polygon sq = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
	check(ghost::insideOrNear(sq, 0.5, 0.5, 0) && !ghost::insideOrNear(sq, 1.04, 0.5, 0) && ghost::insideOrNear(sq, 1.04, 0.5, 0.05),
	      "point in polygon with buffer");

	std::printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
	return failures ? 1 : 0;
}
