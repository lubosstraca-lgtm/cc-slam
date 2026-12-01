// GCP detection on synthetic SLAM-like targets: several passes with different intensity levels
#include "GcpCore.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

struct Cloud
{
	std::vector<double> xyz, t;
	std::vector<float> I;
};

// a target on a plane through `o` with axes e1, e2 (unit), pattern(u, v) -> reflectance 0..1
template <class F>
static void scan(Cloud& c, const double o[3], const double e1[3], const double e2[3], double half, F pattern, std::mt19937& rng)
{
	std::uniform_real_distribution<double> U(-half, half);
	std::normal_distribution<double> N(0, 1);
	const double nrm[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
	double t = 1000.0;
	for (int pass = 0; pass < 6; ++pass)
	{
		const double gain = 5 + 12 * (pass % 3), offset = 3 * pass; // every pass sees the target at another range
		for (int k = 0; k < 1500; ++k)
		{
			const double u = U(rng), v = U(rng), d = 0.002 * N(rng);
			for (int a = 0; a < 3; ++a)
				c.xyz.push_back(o[a] + u * e1[a] + v * e2[a] + d * nrm[a]);
			c.I.push_back(float(std::max(0.0, offset + gain * pattern(u, v) + 3 * N(rng))));
			c.t.push_back(t);
			t += 50;
		}
		t += 5e6; // next pass
	}
}

static int check(const char* name, const Cloud& c, gcp::Target type, const double truth[3], double tol)
{
	gcp::Points P;
	P.xyz = c.xyz.data(), P.intensity = c.I.data(), P.time = c.t.data(), P.n = c.I.size();
	const double seed[3] = {0, 0, 0};
	const gcp::Detection d = gcp::detect(P, type, seed, gcp::Params());
	const double e = std::sqrt((d.c[0] - truth[0]) * (d.c[0] - truth[0]) + (d.c[1] - truth[1]) * (d.c[1] - truth[1]) +
	                           (d.c[2] - truth[2]) * (d.c[2] - truth[2]));
	std::printf("%-22s ok=%d error %.1f mm, score %.2f, passes %d %s\n", name, d.ok, e * 1000, d.score, d.passes, d.message.c_str());
	return (d.ok && e < tol) ? 0 : 1;
}

int main()
{
	std::mt19937 rng(5);
	int fail = 0;
	// 1. horizontal checkerboard, squares 15 cm, rotated 20 deg, centre 4 / -3 cm from the given point
	{
		Cloud c;
		const double o[3] = {0.04, -0.03, 0.0}, a = 20 * 3.14159265 / 180;
		const double e1[3] = {std::cos(a), std::sin(a), 0}, e2[3] = {-std::sin(a), std::cos(a), 0};
		scan(c, o, e1, e2, 0.6, [](double u, double v) {
			if (std::fabs(u) > 0.15 || std::fabs(v) > 0.15)
				return 0.35; // asphalt
			return (u > 0) == (v > 0) ? 1.0 : 0.1;
		}, rng);
		fail += check("checker horizontal", c, gcp::TARGET_CHECKER, o, 0.004);
	}
	// 2. checkerboard on a wall (vertical plane x = 0.02), squares 10 cm
	{
		Cloud c;
		const double o[3] = {0.02, 0.05, -0.04};
		const double e1[3] = {0, 1, 0}, e2[3] = {0, 0, 1};
		scan(c, o, e1, e2, 0.6, [](double u, double v) {
			if (std::fabs(u) > 0.1 || std::fabs(v) > 0.1)
				return 0.5;
			return (u > 0) != (v > 0) ? 0.95 : 0.15;
		}, rng);
		fail += check("checker on a wall", c, gcp::TARGET_CHECKER, o, 0.004);
	}
	// 3. reflective foil 6 x 6 cm on a dark surface
	{
		Cloud c;
		const double o[3] = {-0.05, 0.07, 0.0};
		const double e1[3] = {1, 0, 0}, e2[3] = {0, 1, 0};
		scan(c, o, e1, e2, 0.6, [](double u, double v) { return (std::fabs(u) < 0.03 && std::fabs(v) < 0.03) ? 1.0 : 0.2; }, rng);
		fail += check("reflective foil 6 cm", c, gcp::TARGET_MARK, o, 0.006);
	}
	std::printf(fail ? "FAIL\n" : "all GCP tests OK\n");
	return fail ? 1 : 0;
}
