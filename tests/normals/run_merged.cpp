// three scans merged into one cloud and their three trajectories into one (in CloudCompare: one after another):
// their GPS times overlap (scans of different days in GPS week seconds) - the normals must still be computed and
// face the scanner of their own scan
#include "SlamNormalsCore.h"
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <random>
#include <vector>
static int fails = 0;
static void check(bool ok, const char* what)
{
	printf("%s %s\n", ok ? "  ok" : "  !!", what);
	fails += !ok;
}
static int runCase(const char* name, double spacing, bool sortTraj, bool shufflePoints)
{
	printf("%s\n", name);
	std::vector<float> xyz;
	std::vector<double> tm;
	slamnrm::Trajectory T;
	std::mt19937 rng(5);
	std::uniform_real_distribution<double> u(0, 1);
	for (int scan = 0; scan < 3; ++scan)
	{
		// each scan's clock starts at 0 (the scanner's clock restarts when switched on)
		const double ox = spacing * scan, side = scan == 1 ? -1.0 : 1.0; // the middle scan walks the other way
		for (int i = 0; i <= 600; ++i)
		{
			const double t = 0.1 * i;
			T.t.push_back(t), T.x.push_back(ox + side * 0.5 * t), T.y.push_back(0.3 * scan), T.z.push_back(1.8);
		}
		for (int i = 0; i < 60000; ++i)
		{
			const double t = 60 * double(i) / 60000.0; // the points in time order within their scan
			const double sx = ox + side * 0.5 * t;
			if (i % 3)
				xyz.insert(xyz.end(), {float(sx - 4 + 8 * u(rng)), float(-4 + 8 * u(rng)), float(0.002 * (u(rng) - 0.5))});
			else
				xyz.insert(xyz.end(), {float(sx - 4 + 8 * u(rng)), float(4.0 + 0.002 * (u(rng) - 0.5)), float(3 * u(rng))});
			tm.push_back(t);
		}
	}
	if (sortTraj)
	{
		std::vector<size_t> o(T.t.size());
		for (size_t i = 0; i < o.size(); ++i)
			o[i] = i;
		std::stable_sort(o.begin(), o.end(), [&](size_t a, size_t b) { return T.t[a] < T.t[b]; });
		slamnrm::Trajectory S;
		for (size_t i : o)
			S.t.push_back(T.t[i]), S.x.push_back(T.x[i]), S.y.push_back(T.y[i]), S.z.push_back(T.z[i]);
		T = S;
	}
	if (shufflePoints)
	{
		std::vector<size_t> o(tm.size());
		for (size_t i = 0; i < o.size(); ++i)
			o[i] = i;
		std::shuffle(o.begin(), o.end(), rng);
		std::vector<float> x2;
		std::vector<double> t2;
		for (size_t i : o)
			x2.insert(x2.end(), {xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]}), t2.push_back(tm[i]);
		xyz = x2, tm = t2;
	}
	slamnrm::Input in;
	in.xyz = xyz.data();
	in.n = xyz.size() / 3;
	in.time = [&tm](size_t i) { return tm[i]; };
	in.trajectory = &T;
	slamnrm::Params p;
	slamnrm::Output out;
	slamnrm::Report rep;
	const bool ok = slamnrm::compute(in, p, out, rep, [](const char*, double) { return true; });
	printf("  ok=%d err=%s rangeP50=%.1f rangeP99=%.1f parts %d runs %d\n", int(ok), rep.error.c_str(), rep.rangeP50, rep.rangeP99, rep.trajParts, rep.pointRuns);
	int f = 0;
	if (!ok)
		return 1;
	size_t floorUp = 0, floorN = 0, wallIn = 0, wallN = 0;
	for (size_t i = 0; i < in.n; ++i)
	{
		const float* n = &out.normals[3 * i];
		if (std::fabs(xyz[3 * i + 2]) < 0.01 && std::fabs(xyz[3 * i + 1]) < 3.5)
			++floorN, floorUp += n[2] > 0.9f;
		else if (std::fabs(xyz[3 * i + 1] - 4.0f) < 0.01f && xyz[3 * i + 2] > 0.3f)
			++wallN, wallIn += n[1] < -0.9f;
	}
	printf("  floor up %.1f %%, wall towards the scanner %.1f %%\n", 100.0 * floorUp / floorN, 100.0 * wallIn / wallN);
	f += !(floorUp > 0.97 * floorN && wallIn > 0.97 * wallN);
	return f;
}

int main()
{
	// far apart: any part choice by distance works; overlapping in space: the points' order tells their scan
	check(runCase("scans 200 m apart, times from 0", 200, false, false) == 0, "far apart scans, clocks from 0");
	check(runCase("scans overlapping in space, times from 0", 15, false, false) == 0, "overlapping scans (points in scan order)");
	check(runCase("overlapping, the trajectory sorted by time", 15, true, false) == 0, "overlapping scans, trajectory sorted by time (interleaved)");
	check(runCase("far apart, points shuffled", 200, true, true) == 0, "far apart scans, points in no order");
	printf(fails ? "FAIL\n" : "OK\n");
	return fails ? 1 : 0;
}
