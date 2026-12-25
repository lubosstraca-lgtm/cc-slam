// V2: the ready-made profiles (rails, guardrails, concrete barriers, kerbs...) followed in synthetic
// scans: the object along a road with a bend, a grade and a cross slope, only what a scanner on one side
// sees (occlusion in the section), noise, ballast / posts around, rough clicks anywhere on the object.
// Checked: found, both ends, the measured lines against the true ones, no result on a bare road.
#include "ProfilePresets.h"
#include "TraceV2.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using edgecore::Vertex;
using P2 = std::array<double, 2>;

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Path // plan: straight 6 m, then a bend; grade along
{
	double R = 120, grade = 0.02;
	void at(double s, Vertex& o, double& th) const
	{
		th = 0;
		double x = s, y = 0;
		if (s > 6)
		{
			th = (s - 6) / R;
			x = 6 + R * std::sin(th), y = R * (1 - std::cos(th));
		}
		o = {x, y, grade * s};
	}
	//! section coordinates (across = to the right of the travel direction, as in the tracing) -> 3D
	Vertex point(double s, double a, double b) const
	{
		Vertex o;
		double th;
		at(s, o, th);
		return {o[0] + a * std::sin(th), o[1] - a * std::cos(th), o[2] + b};
	}
	//! 3D -> s, across, up
	std::array<double, 3> inv(const Vertex& p) const
	{
		double s = p[0], a = -p[1];
		if (p[0] > 6)
		{
			const double dx = p[0] - 6, dy = R - p[1];
			s = 6 + R * std::atan2(dx, dy);
			a = std::hypot(dx, dy) - R;
		}
		return {s, a, p[2] - grade * s};
	}
};

bool crosses(const P2& p, const P2& q, const P2& a, const P2& b)
{
	auto o = [](const P2& u, const P2& v, const P2& w) { return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]); };
	return o(p, q, a) * o(p, q, b) < 0 && o(a, b, p) * o(a, b, q) < 0;
}

struct Case
{
	std::string id;
	double tilt = 0;        // cross slope / cant (radians)
	double dx = 0, dy = 0;  // true offsets of group 1 (width, height)
	P2 scanner{-3.0, 1.8};  // in the section
	double sigma = 0.006, spacing = 0.012;
	double tol = 0.012;     // allowed error of a measured line (m)
	bool mirrored = false;
	bool posts = false;
};
} // namespace

int main(int argc, char** argv)
{
	const char* only = argc > 1 ? argv[1] : "";
	const int runs = argc > 2 ? atoi(argv[2]) : 2;
	const double kSig = argc > 3 ? atof(argv[3]) : 1, kSp = argc > 4 ? atof(argv[4]) : 1;
	const double d = kPi / 180;
	std::vector<Case> cases = {
	    {"track-49E1", 0, 0, 0, {0.75, 1.8}},      {"track-60E1", 5.0 * d, 0, 0, {0.75, 1.8}}, {"rail-49E1", 0, 0, 0, {-1.0, 1.8}},
	    {"rail-60E1", 2 * d, 0, 0, {-2.5, 1.8}},   {"rail-R65", 0, 0, 0, {1.0, 1.8}},          {"beam-310", 3 * d, 0, 0, {-3, 1.6}, 0.006, 0.012, 0.015, false, true},
	    {"beam-350", 0, 0, 0, {-3, 1.6}, 0.006, 0.012, 0.015, true, true}, {"nj-080", 2 * d, 0.05, 0}, {"nj-100", 1.5 * d, 0, 0}, {"nj-120", 0, -0.02, 0, {-3, 2.2}, 0.006, 0.012, 0.016},
	    {"nj-100", 0, 0, 0, {-3, 0.9}},            {"nj-100-1", 0, 0, 0},                      {"nj-120-1", 2 * d, 0.03, 0, {-3, 2.0}, 0.006, 0.012, 0.015, true},
	    {"kerb-15", 0, 0, 0},                      {"kerb-15", 0, 0, -0.08},                   {"kerb-low", 0, 0, 0.0},
	    {"kerb-gutter", 0, 0, 0.02, {-3, 1.8}, 0.006, 0.012, 0.015, true}, {"wall", 0, 0, 0.3}, {"channel-60", 0, 0, -0.04},
	};
	int fails = 0, total = 0, good = 0;
	const Path path;
	for (const Case& c : cases)
	{
		if (*only && c.id.find(only) == std::string::npos)
			continue;
		const edgecore::ProfilePreset* pre = edgecore::findPreset(c.id);
		if (!pre)
		{
			printf("no preset %s\n", c.id.c_str());
			return 1;
		}
		edgecore::VecProfile text;
		if (!edgecore::vecProfileFromText(edgecore::vecProfileToText(pre->P), text) || text.v.size() != pre->P.v.size() || text.partial != pre->P.partial ||
		    text.v.back().gap != pre->P.v.back().gap || text.v[1].name != pre->P.v[1].name)
		{
			printf("   !! %s: text and back\n", c.id.c_str());
			++fails;
		}
		const edgecore::VecProfile T = c.mirrored ? pre->P.mirrored() : pre->P;
		edgecore::VecFit truth;
		truth.gx.assign(T.groups.size(), 0.0), truth.gy.assign(T.groups.size(), 0.0);
		for (size_t g = 0; g < T.groups.size(); ++g)
			truth.gx[g] = g == 0 && c.dx != 0 ? (c.mirrored ? -c.dx : c.dx) : 0, truth.gy[g] = c.dy;
		truth.rot = c.tilt;
		const auto V = edgecore::vecApply(T, truth);
		const P2 scan = {c.mirrored ? -c.scanner[0] : c.scanner[0], c.scanner[1]};
		for (int run = 0; run < runs; ++run)
		{
			std::mt19937 rng(unsigned(17 + 101 * run));
			std::normal_distribution<double> noise(0.0, c.sigma * kSig);
			std::uniform_real_distribution<double> U(0.0, 1.0);
			// the section: the object, then the ground beside it
			const bool railway = c.id.compare(0, 4, "rail") == 0 || c.id.compare(0, 5, "track") == 0;
			std::vector<std::array<P2, 2>> seg;
			for (size_t k = 0; k < T.segments(); ++k)
				if (!T.v[k].gap)
					seg.push_back({V[k], V[(k + 1) % V.size()]});
			// a true rail: the web with its two sides and the foot
			if (railway)
			{
				const bool s49 = c.id.find("49") != std::string::npos;
				const double foot = s49 ? 0.0625 : 0.075, zf = s49 ? -0.1215 : -0.142, web = s49 ? 0.007 : 0.0085;
				seg.clear();
				for (size_t k = 0; k < T.segments(); ++k)
					if (!T.v[k].gap)
						seg.push_back({V[k], V[k + 1]});
				const double cs = std::cos(c.tilt), sn = std::sin(c.tilt);
				for (const auto& q : T.v)
					if (q.name.compare(0, 6, "temeno") == 0)
						for (double sg : {-1.0, 1.0})
						{
							auto P = [&](double x, double y) { return P2{cs * (q.x + sg * x) - sn * y, sn * (q.x + sg * x) + cs * y}; };
							const double head = -pre->P.v[0].x, under = pre->P.v[0].y, hh = -0.051;
							seg.push_back({P(head, under), P(web, hh)});
							seg.push_back({P(web, hh), P(web, zf)});
							seg.push_back({P(web, zf), P(foot, zf - 0.018)});
						}
			}
			const size_t nObj = seg.size();
			double x0 = 1e9, x1 = -1e9;
			for (const auto& q : V)
				x0 = std::min(x0, q[0]), x1 = std::max(x1, q[0]);
			double rough = 0;
			auto ground = [&](double a, double b, double za, double zb) { seg.push_back({P2{a, za}, P2{b, zb}}); };
			if (railway)
			{
				rough = 0.015;
				// sleepers / ballast at the foot: beyond the outer feet and between the rails
				const double z = c.id.find("49") != std::string::npos ? -0.145 : -0.165, sl = std::tan(c.tilt);
				ground(-1.1, -0.08, z - 1.1 * sl, z - 0.08 * sl);
				ground(0.08, 1.42, z + 0.08 * sl, z + 1.42 * sl);
				if (c.id.compare(0, 5, "track") == 0)
					ground(1.60, 2.6, z + 1.60 * sl, z + 2.6 * sl);
			}
			else if (c.posts)
				ground(-2, 2, -0.45, -0.45);
			else if (c.id.compare(0, 2, "nj") == 0)
				ground(-2, 0, -2 * std::tan(c.tilt), 0), ground(x1, x1 + 1.5, V.back()[1], V.back()[1]);
			else
			{
				const P2 l = V.front()[0] < V.back()[0] ? V.front() : V.back(), r = V.front()[0] < V.back()[0] ? V.back() : V.front();
				const double z = c.id == "wall" ? 0.1 : r[1];
				ground(l[0] - 1.5, l[0], l[1], l[1]), ground(r[0], r[0] + 1.0, z, z);
			}
			// points seen from the scanner
			const double s0 = 1.0, s1 = 19.0, h = c.spacing * kSp;
			std::vector<float> X;
			std::vector<P2> clicksOn;
			auto put = [&](double s, double a, double b, double extra) {
				const Vertex q = path.point(s, a + noise(rng), b + noise(rng) + extra);
				X.insert(X.end(), {float(q[0]), float(q[1]), float(q[2])});
			};
			for (size_t k = 0; k < seg.size(); ++k)
			{
				const P2 p = seg[k][0], q = seg[k][1];
				const double L = std::hypot(q[0] - p[0], q[1] - p[1]);
				for (double t = 0.5 * h; t < L; t += h)
				{
					const P2 w = {p[0] + (q[0] - p[0]) * t / L, p[1] + (q[1] - p[1]) * t / L};
					const P2 w2 = {w[0] + 1e-4 * (scan[0] - w[0]), w[1] + 1e-4 * (scan[1] - w[1])};
					bool vis = true;
					for (size_t j = 0; j < nObj && vis; ++j)
						vis = !crosses(scan, w2, seg[j][0], seg[j][1]);
					if (!vis)
						continue;
					if (k < nObj)
						clicksOn.push_back(w);
					for (double s = k < nObj ? s0 : s0 - 2; s <= (k < nObj ? s1 : s1 + 2); s += h)
						put(s + h * (U(rng) - 0.5), w[0], w[1], k >= nObj && rough > 0 ? rough * std::sin(23 * s + 31 * w[0]) * std::cos(17 * w[0]) : 0.0);
				}
			}
			if (c.posts)
				for (double s = s0 + 0.5; s < s1; s += 2)
					for (double y = -0.45; y < 0.28; y += h)
						for (double a = 0; a < 0.10; a += h)
							put(s, (c.mirrored ? -1 : 1) * 0.12, y, 0), put(s + a, (c.mirrored ? -1 : 1) * 0.12, y, 0);
			edgecore::TileSource::Access acc;
			acc.xyz = X.data();
			acc.n = X.size() / 3;
			const edgecore::TileSource src(acc, 0.01, 6.0);
			// two clicks on random seen parts of the object
			// (of a track: both on the same rail, the direction comes from them)
			double side = 0;
			auto click = [&](double s) {
				P2 w;
				do
					w = clicksOn[size_t(U(rng) * double(clicksOn.size() - 1))];
				while (side != 0 && (w[0] - 0.75) * side < 0);
				if (c.id.compare(0, 5, "track") == 0)
					side = w[0] - 0.75;
				return path.point(s, w[0], w[1]);
			};
			const double sa = 6 + 3 * U(rng), sb = sa + 0.8 + 1.5 * U(rng);
			const Vertex a = click(sa), b = click(sb);
			v2::Params p;
			p.minConf = 0.45;
			const clock_t t0 = clock();
			const v2::ProfileResult R = v2::traceProfile(src, pre->P, a, b, p);
			const double sec = double(clock() - t0) / CLOCKS_PER_SEC;
			double e0 = 1e9, e1 = -1e9;
			std::string lines;
			bool ok = R.ok;
			size_t mirroredBack = 0;
			if (R.ok)
			{
				for (const size_t vi : R.followed)
				{
					// against the true vertex in the section of the station (a symmetric track: rails may be swapped)
					std::vector<double> err;
					double ma = 0, mb = 0;
					const bool flipped = R.mirrored != c.mirrored;
					size_t ti = vi;
					if (flipped)
						++mirroredBack;
					// (the same object from its other side)
					if (flipped && (c.id.compare(0, 5, "track") == 0 || (c.id.compare(0, 2, "nj") == 0 && c.id.back() == '0') || c.id == "channel-60"))
						ti = R.used.v.size() - 1 - vi;
					for (const auto& S : R.section)
					{
						const auto q = path.inv(S[vi]);
						e0 = std::min(e0, q[0]), e1 = std::max(e1, q[0]);
						err.push_back(std::hypot(q[1] - V[ti][0], q[2] - V[ti][1]));
						ma += (q[1] - V[ti][0]) / double(R.section.size()), mb += (q[2] - V[ti][1]) / double(R.section.size());
					}
					std::sort(err.begin(), err.end());
					const double e95 = err[size_t(0.95 * double(err.size() - 1))];
					const bool un = R.used.vertexUnseen(vi);
					char t[160];
					snprintf(t, sizeof t, "  %s%s %.1f/%.1f (%+.0f %+.0f)", R.used.v[vi].name.c_str(), un ? " (unseen)" : "", 1000 * err[err.size() / 2], 1000 * e95, 1000 * ma, 1000 * mb);
					lines += t;
					if (!un && err[err.size() / 2] > c.tol * std::max(1.0, kSig))
						ok = false;
				}
				ok = ok && e0 < s0 + 0.15 && e0 > s0 - 0.12 && e1 > s1 - 0.15 && e1 < s1 + 0.12;
			}
			++total, good += ok;
			printf("%s %-11s %s%-9s %5.2f - %5.2f m, %zu st, place %.2f, expect %.2f, %.2f s%s |mm med/p95%s\n", ok ? "  " : "!!", c.id.c_str(), R.ok ? "" : R.error.c_str(), "", e0, e1,
			       R.st.size(), R.placeCoverage, R.used.expect, sec, mirroredBack ? ", turned" : "", lines.c_str());
			if (std::getenv("DUMP") && R.ok)
			{
				const size_t m = std::getenv("AT") ? size_t(atof(std::getenv("AT")) * double(R.st.size() - 1)) : R.st.size() / 2;
				Vertex h, v;
				edgecore::sectionFrame(R.st[m].dir, h, v);
				FILE* f = fopen("/tmp/o/dump.txt", "w");
				for (const auto& q : edgecore::sectionPoints(src, R.st[m].pos, R.st[m].dir, 1.8, 0.06))
					fprintf(f, "p %f %f\n", q.a, q.b);
				for (const auto& q : R.section[m])
				{
					const Vertex e = {q[0] - R.st[m].pos[0], q[1] - R.st[m].pos[1], q[2] - R.st[m].pos[2]};
					fprintf(f, "v %f %f\n", e[0] * h[0] + e[1] * h[1] + e[2] * h[2], e[0] * v[0] + e[1] * v[1] + e[2] * v[2]);
				}
				fclose(f);
			}
			// the bare ground beside the object: nothing there
			if (run == 0)
			{
				const double off = railway ? -0.95 : c.posts ? -1.3 : c.id.compare(0, 2, "nj") == 0 ? -1.4 : -1.3 - 0.2;
				double gz = 0;
				for (size_t k = nObj; k < seg.size(); ++k)
					if (off >= seg[k][0][0] && off <= seg[k][1][0])
						gz = seg[k][0][1] + (seg[k][1][1] - seg[k][0][1]) * (off - seg[k][0][0]) / (seg[k][1][0] - seg[k][0][0]);
				const v2::ProfileResult N = v2::traceProfile(src, pre->P, path.point(8, off, gz), path.point(9.2, off, gz), p);
				if (N.ok)
				{
					printf("!! %-11s on the bare ground: %.2f m\n", c.id.c_str(), N.length);
					++fails;
				}
			}
		}
	}
	printf("%d of %d traces good\n", good, total);
	fails += total - good;
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
