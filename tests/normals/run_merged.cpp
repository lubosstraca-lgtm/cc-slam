// three scans merged into one cloud and their three trajectories into one (in CloudCompare: one after another):
// their GPS times overlap (scans of different days in GPS week seconds) - the normals must still be computed and
// face the scanner of their own scan
#include "SlamNormalsCore.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
static int fails = 0;
static void check(bool ok, const char* what)
{
	printf("%s %s\n", ok ? "  ok" : "  !!", what);
	fails += !ok;
}
int main()
{
	std::vector<float> xyz;
	std::vector<double> tm;
	slamnrm::Trajectory T;
	std::mt19937 rng(5);
	std::uniform_real_distribution<double> u(0, 1);
	for (int scan = 0; scan < 3; ++scan)
	{
		const double ox = 200.0 * scan; // the scans far apart, their times the same 1000..1060 s
		for (int i = 0; i <= 600; ++i)
		{
			const double t = 1000 + 0.1 * i;
			T.t.push_back(t), T.x.push_back(ox + 0.5 * (t - 1000)), T.y.push_back(0), T.z.push_back(1.8);
		}
		for (int i = 0; i < 60000; ++i)
		{
			const double t = 1000 + 60 * u(rng);
			const double sx = ox + 0.5 * (t - 1000);
			// a floor around the scanner and a wall 4 m to the side
			if (i % 3)
				xyz.insert(xyz.end(), {float(sx - 4 + 8 * u(rng)), float(-4 + 8 * u(rng)), float(0.002 * (u(rng) - 0.5))});
			else
				xyz.insert(xyz.end(), {float(sx - 4 + 8 * u(rng)), float(4.0 + 0.002 * (u(rng) - 0.5)), float(3 * u(rng))});
			tm.push_back(t);
		}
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
	printf("ok=%d err=%s rangeP50=%.1f rangeP99=%.1f\n", int(ok), rep.error.c_str(), rep.rangeP50, rep.rangeP99);
	check(ok, "merged scans with overlapping times: computed");
	if (ok)
	{
		size_t floorUp = 0, floorN = 0, wallIn = 0, wallN = 0;
		for (size_t i = 0; i < in.n; ++i)
		{
			const float* n = &out.normals[3 * i];
			if (std::fabs(xyz[3 * i + 2]) < 0.01 && std::fabs(xyz[3 * i + 1]) < 3.5)
				++floorN, floorUp += n[2] > 0.9f;
			else if (std::fabs(xyz[3 * i + 1] - 4.0f) < 0.01f && xyz[3 * i + 2] > 0.3f)
				++wallN, wallIn += n[1] < -0.9f;
		}
		printf("  floor up %zu / %zu, wall towards the scanner %zu / %zu\n", floorUp, floorN, wallIn, wallN);
		check(floorUp > 0.97 * floorN && wallIn > 0.97 * wallN, "normals face their own scanner");
	}
	printf(fails ? "FAIL\n" : "OK\n");
	return fails ? 1 : 0;
}
