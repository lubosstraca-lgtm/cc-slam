// TreeSeg V2 engine test: synthetic scene (terrain, single trees, a multi-stem tree, a tree under a
// neighbour's crown, a wall). Checks the number of trees, positions, DBH and flags.
#include "TreeSeg2Core.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace
{
std::mt19937 rng(7);
double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
double N(double s) { return std::normal_distribution<double>(0, s)(rng); }

void stem(std::vector<float>& P, double x, double y, double r, double h, double ax = 0, double ay = 0)
{
	for (int i = 0; i < int(h * r * 9000); ++i)
	{
		double z = U(0, h), a = U(0, 2 * M_PI), rr = r * (1 - 0.01 * z) * (1 + 0.06 * std::sin(5 * a + x)) + N(0.006); // bark: lobes + roughness
		P.insert(P.end(), {float(x + ax * z + rr * std::cos(a)), float(y + ay * z + rr * std::sin(a)), float(z + 0.02 * x)});
	}
}
void crown(std::vector<float>& P, double x, double y, double z0, double rad, int cnt)
{
	for (int i = 0; i < cnt; ++i)
	{
		double u = U(-1, 1), a = U(0, 2 * M_PI), rr = rad * std::cbrt(U(0.3, 1));
		double s = std::sqrt(1 - u * u);
		P.insert(P.end(), {float(x + rr * s * std::cos(a)), float(y + rr * s * std::sin(a)), float(z0 + rad + 0.8 * rr * u + 0.02 * x)});
	}
}
} // namespace

int main()
{
	std::vector<float> P;
	// terrain 40 x 30 m, slightly sloped
	for (int i = 0; i < 400000; ++i)
	{
		double x = U(0, 40), y = U(0, 30);
		P.insert(P.end(), {float(x), float(y), float(0.02 * x + N(0.01))});
	}
	// 1: single tree DBH 30 cm
	stem(P, 6, 8, 0.15, 5);
	crown(P, 6, 8, 4, 3.0, 60000);
	// 2: single tree DBH 20 cm, tilted 10 degrees
	stem(P, 16, 22, 0.10, 4.5, 0.17, 0);
	crown(P, 16.8, 22, 3.5, 2.5, 40000);
	// 3: multi-stem tree: two stems from one base (DBH 18 and 14 cm)
	stem(P, 26, 8, 0.09, 4.5, 0.12, 0.0);
	stem(P, 26.15, 8, 0.07, 4.5, -0.0, 0.12);
	crown(P, 26.4, 8.4, 4, 3.2, 70000);
	// 4: small tree under the crown of a big one (DBH 12 cm, own crown lower, no own top)
	stem(P, 33, 20, 0.22, 8);
	crown(P, 33, 20, 6.5, 4.0, 120000);
	stem(P, 35.6, 21.5, 0.06, 3);
	crown(P, 35.8, 21.5, 2.5, 1.0, 5000);
	// wall 6 x 3 m (not a tree)
	for (int i = 0; i < 120000; ++i)
	{
		double t = U(0, 6), z = U(0, 3);
		P.insert(P.end(), {float(10 + t), float(26 + 0.02 * N(1)), float(z + 0.02 * (10 + t))});
	}
	const size_t n = P.size() / 3;
	treeseg2::Params p;
	treeseg2::Result r = treeseg2::detect(P.data(), n, p);
	if (!r.ok)
	{
		std::printf("FAIL: %s\n", r.error.c_str());
		return 1;
	}
	std::printf("%s", r.log.c_str());
	const double origin[3] = {0, 0, 0};
	std::printf("%s", treeseg2::treesToCsv(r, origin).c_str());
	struct Exp
	{
		double x, y, dbh;
		uint32_t mustHave;
	};
	const Exp exp[] = {{6, 8, 0.30, treeseg2::F_STEM_MEASURED | treeseg2::F_OWN_TOP},
	                   {16, 22, 0.20, treeseg2::F_STEM_MEASURED},
	                   {26.07, 8, std::sqrt(0.18 * 0.18 + 0.14 * 0.14), treeseg2::F_MULTI_STEM},
	                   {33, 20, 0.44, treeseg2::F_STEM_MEASURED | treeseg2::F_OWN_TOP},
	                   {35.6, 21.5, 0.12, treeseg2::F_STEM_MEASURED}};
	int fails = 0;
	for (const Exp& e : exp)
	{
		const treeseg2::Tree* best = nullptr;
		double bd = 1e9;
		for (const auto& t : r.trees)
		{
			double d = std::hypot(t.x - e.x, t.y - e.y);
			if (d < bd)
			{
				bd = d;
				best = &t;
			}
		}
		// DBH at 1.3 m of the synthetic stems (radius shrinks 1 % per metre)
		const double dbh = e.dbh * (1 - 0.013);
		if (!best || bd > 0.1 || std::fabs(best->dbh - dbh) > 0.02 || (best->flags & e.mustHave) != e.mustHave)
		{
			std::printf("FAIL tree at %.2f %.2f: %s\n", e.x, e.y,
			            best ? (std::to_string(bd) + " m away, DBH " + std::to_string(best->dbh) + ", " + treeseg2::flagText(best->flags)).c_str() : "missing");
			++fails;
		}
	}
	if (r.trees.size() != 5)
	{
		std::printf("FAIL: %zu trees instead of 5 (the wall must not be a tree)\n", r.trees.size());
		++fails;
	}
	// points of the trees: the stems are labelled as stems
	size_t stemPts = 0;
	for (size_t i = 0; i < n; ++i)
		stemPts += r.cls[i] == treeseg2::CLS_STEM ? 1 : 0;
	if (stemPts < 12000)
	{
		std::printf("FAIL: only %zu stem points\n", stemPts);
		++fails;
	}
	std::printf(fails ? "treeseg2: %d FAIL\n" : "treeseg2: all OK\n", fails);
	return fails ? 1 : 0;
}
