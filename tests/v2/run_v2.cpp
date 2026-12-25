// Line tracing V2 on scenes that imitate the reported problems:
//  1 end of a white line with a 1 m step            4 kerb with a lowered driveway and a parked car
//  2 dashed, worn paint, intensity seam (2 passes)  5 kerb in a curve (radius 6 m)
//  3 marking visible only in the colours            6 continuation: a click beside the line is refused
//  7 kerb crossed by an intensity seam (auto: the weight moves to the shape)
#include "TraceV2.h"

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <cstdlib>

using edgecore::Vertex;

struct Cloud
{
	std::vector<float> xyz, in;
	std::vector<uint8_t> rgb;
	void add(double x, double y, double z, double i, int r, int g, int b)
	{
		xyz.insert(xyz.end(), {float(x), float(y), float(z)});
		in.push_back(float(i));
		rgb.insert(rgb.end(), {uint8_t(std::clamp(r, 0, 255)), uint8_t(std::clamp(g, 0, 255)), uint8_t(std::clamp(b, 0, 255))});
	}
	edgecore::TileSource source(bool withI = true, bool withC = true) const
	{
		edgecore::TileSource::Access a;
		a.xyz = xyz.data();
		a.n = xyz.size() / 3;
		if (withI)
			a.intensity = [this](size_t i) { return in[i]; };
		if (withC)
			a.color = [this](size_t i, uint8_t c[3]) { c[0] = rgb[3 * i], c[1] = rgb[3 * i + 1], c[2] = rgb[3 * i + 2]; };
		return edgecore::TileSource(a, 0.01, 6.0);
	}
};

static int fails = 0;
static std::mt19937 rng(11);
static void check(bool ok, const char* what)
{
	if (!ok)
	{
		printf("   !! %s\n", what);
		++fails;
	}
}

static void weights(const v2::Result& R)
{
	printf("   cues:");
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		printf(" %s %.0f%%", v2::cueName(c), 100 * R.meanW[size_t(c)]);
	printf("  (stations %zu, sections %zu)\n", R.st.size(), R.probes);
}

//! the original tracing (V1) the way the vector tool runs it, for comparison
static std::vector<Vertex> v1(const edgecore::PointSource& src, const Vertex& a, const Vertex& b, bool marking, double step, double dashGap = 0)
{
	edgecore::LineTraceParams p;
	p.step = float(step);
	p.dashGap = float(dashGap);
	if (marking)
	{
		const edgecore::ChannelChoice ch = edgecore::chooseLineChannels(src, a, b, p);
		int c = ch.channels & (edgecore::CH_INTENSITY | edgecore::CH_COLOR);
		if (!c)
			c = ch.available[1] ? int(edgecore::CH_INTENSITY) : int(edgecore::CH_COLOR);
		p.channels = c;
		p.forceFeature = edgecore::FEAT_STRIPE;
	}
	else
		p.forceFeature = edgecore::FEAT_CORNER;
	edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p);
	std::vector<Vertex> out;
	if (!T.ok)
		return out;
	edgecore::LineTemplate B = edgecore::mirroredTemplate(T);
	const Vertex d = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
	const double n = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
	const Vertex dir = {d[0] / n, d[1] / n, d[2] / n};
	const auto F = edgecore::traceLine(src, T, T.seedB, dir, p);
	const auto R = edgecore::traceLine(src, B, T.seedA, {-dir[0], -dir[1], -dir[2]}, p);
	out.assign(R.pts.rbegin(), R.pts.rend());
	out.push_back(T.seedA);
	out.push_back(T.seedB);
	out.insert(out.end(), F.pts.begin(), F.pts.end());
	return out;
}

static void v1report(const char* what, const std::vector<Vertex>& pts, const std::function<double(const Vertex&)>& err)
{
	double x0 = 1e9, x1 = -1e9, worst = 0;
	for (const auto& q : pts)
		x0 = std::min(x0, q[0]), x1 = std::max(x1, q[0]), worst = std::max(worst, err(q));
	printf("   V1 for comparison (%s): %s x %.3f - %.3f, worst %.4f\n", what, pts.empty() ? "nothing" : "", x0, x1, worst);
}

int main(int argc, char** argv)
{
	const int only = argc > 1 ? atoi(argv[1]) : 0;
	auto run = [&](int k) { rng.seed(unsigned(100 + k)); return only == 0 || only == k; };
	std::normal_distribution<double> nz(0, 0.003), ni(0, 6), nc(0, 8);
	std::uniform_real_distribution<double> U(0, 1);
	const double h = 0.012;

	// ------------------------------------------------------------------ 1 end of a solid line
	if (run(1))
	{
		Cloud C;
		for (double x = -2; x <= 22; x += h)
			for (double y = -2.5; y <= 2.5; y += h)
			{
				const bool paint = std::fabs(y) <= 0.075 && x >= 2.0 && x <= 17.37;
				C.add(x + nz(rng), y + nz(rng), nz(rng), (paint ? 140 : 35) + ni(rng), paint ? 235 : 70, paint ? 235 : 70, paint ? 230 : 72);
			}
		const auto src = C.source();
		v2::Params p;
		p.mode = v2::MODE_MARKING;
		p.stepMax = 1.0;
		const Vertex a = {4, 0.03, 0}, b = {5, -0.02, 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double x0 = 1e9, x1 = -1e9, lat = 0, mean = 0;
		for (const auto& s : R.st)
		{
			mean += std::fabs(s.pos[1]) / double(R.st.size());
			x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]), lat = std::max(lat, std::fabs(s.pos[1]));
			if (getenv("V2_ST") && std::fabs(s.pos[1]) > 0.006)
				printf("    off %.3f %.4f conf %.2f\n", s.pos[0], s.pos[1], s.conf);
		}
		printf("1 solid line, step 1 m: ok %d, from %.3f to %.3f (true 2.000 - 17.370), width %.3f, worst lateral %.4f mean %.4f, ends %s / %s\n", int(R.ok), x0, x1, T.width,
		       lat, mean, R.stopBack.c_str(), R.stopFront.c_str());
		weights(R);
		v1report("step 1 m", v1(src, a, b, true, 1.0), [](const Vertex& q) { return std::fabs(q[1]); });
		check(R.ok && std::fabs(x0 - 2.0) < 0.025 && std::fabs(x1 - 17.37) < 0.025 && lat < 0.015 && mean < 0.005, "solid line ends / position");
		// 6 continuation: a click 0.5 m beside the line beyond its end is refused, one on the line accepted
		const Vertex end = R.st.back().pos, endDir = R.st.back().dir;
		const v2::ClickCheck bad = v2::checkClick(src, T, end, endDir, Vertex{19.5, 0.5, 0}, true, p);
		const v2::ClickCheck good = v2::checkClick(src, T, Vertex{15, 0, 0}, Vertex{1, 0, 0}, Vertex{16.2, 0.04, 0}, true, p);
		printf("6 continuation: click beside the line ok %d (%s), click on the line ok %d snapped y %.4f\n", int(bad.ok), bad.why.c_str(), int(good.ok), good.snapped[1]);
		check(!bad.ok && good.ok && std::fabs(good.snapped[1]) < 0.01, "continuation check");
	}
	// ------------------------------------------------------------------ 2 dashed, worn, seam
	if (run(2))
	{
		Cloud C;
		int dashes = 0;
		for (double x0 = 0; x0 < 60; x0 += 9)
			++dashes;
		for (double x = -2; x <= 62; x += h)
			for (double y = -1.5; y <= 1.5; y += h)
			{
				const double ph = std::fmod(x + 100 * 9, 9.0);
				bool paint = std::fabs(y) <= 0.06 && ph < 3.0 && x >= 0 && x < 60;
				if (paint && U(rng) < 0.3)
					paint = false; // worn paint
				double i = (paint ? 120 : 32) + ni(rng);
				if (x > 30)
					i = 1.6 * i + 20; // another pass of the scanner
				C.add(x + nz(rng), y + nz(rng), nz(rng), i, paint ? 225 : 75, paint ? 225 : 75, paint ? 220 : 78);
			}
		const auto src = C.source();
		v2::Params p;
		p.mode = v2::MODE_MARKING;
		p.stepMax = 1.0;
		p.keepGaps = true;
		p.maxGap = 10;
		const Vertex a = {9.5, 0.02, 0}, b = {10.8, -0.01, 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		// ends of every piece
		double worst = 0;
		int pieces = 0;
		for (size_t k = 0; k < R.st.size();)
		{
			size_t e = k;
			while (e + 1 < R.st.size() && R.st[e + 1].piece == R.st[k].piece)
				++e;
			const double s0 = R.st[k].pos[0], s1 = R.st[e].pos[0];
			const double t0 = 9.0 * std::round(s0 / 9.0), t1 = t0 + 3.0;
			worst = std::max({worst, std::fabs(s0 - t0), std::fabs(s1 - t1)});
			if (getenv("V2_ST"))
				printf("    piece %d: %.3f - %.3f\n", R.st[k].piece, s0, s1);
			++pieces;
			k = e + 1;
		}
		printf("2 dashed 3/6 m, worn, seam at 30 m: ok %d, pieces %d (true %d), worst dash end %.3f, ends %s / %s\n", int(R.ok), pieces, dashes, worst, R.stopBack.c_str(),
		       R.stopFront.c_str());
		weights(R);
		// continuation by a click: without jumps it stops at the end of the dash; a click on the next dash
		// continues, a click 1.5 m aside is refused
		{
			v2::Params q = p;
			q.maxGap = 0.3;
			q.both = false;
			v2::Template T2 = v2::learn(src, a, b, q);
			const v2::Result A = v2::trace(src, T2, a, b, q);
			const Vertex end = A.st.back().pos, endDir = A.st.back().dir;
			const v2::ClickCheck bad = v2::checkClick(src, T2, end, endDir, Vertex{18.5, 1.5, 0}, true, q);
			const v2::ClickCheck good = v2::checkClick(src, T2, end, endDir, Vertex{18.6, 0.03, 0}, true, q);
			std::vector<Vertex> hist;
			for (const auto& s : A.st)
				hist.push_back(s.pos);
			v2::Result E;
			if (good.ok)
				E = v2::extend(src, T2, end, good.snapped, true, q, hist);
			double e0 = 1e9, e1 = -1e9;
			for (const auto& s : E.st)
				e0 = std::min(e0, s.pos[0]), e1 = std::max(e1, s.pos[0]);
			printf("   continuation: stopped at %.3f, click beside ok %d (%s), click on the next dash ok %d -> %.3f - %.3f (dash 18.000 - 21.000)\n", end[0],
			       int(bad.ok), bad.why.c_str(), int(good.ok), e0, e1);
			check(std::fabs(end[0] - 12.0) < 0.03 && !bad.ok && good.ok && std::fabs(e0 - 18.0) < 0.03 && std::fabs(e1 - 21.0) < 0.03, "continuation by a click");
		}
		v1report("step 1 m, dash gap 10 m", v1(src, a, b, true, 1.0, 10.0), [](const Vertex& q) { return std::fabs(q[1]); });
		check(R.ok && pieces == dashes && worst < 0.05, "dashed line pieces / ends");
	}
	// ------------------------------------------------------------------ 3 only in the colours
	if (run(3))
	{
		Cloud C;
		for (double x = -1; x <= 26; x += h)
			for (double y = -2; y <= 2; y += h)
			{
				const bool paint = std::fabs(y - 0.3 * std::sin(x / 6)) <= 0.07 && x >= 0 && x <= 25;
				C.add(x + nz(rng), y + nz(rng), nz(rng), 50 + ni(rng), int((paint ? 220 : 90) + nc(rng)), int((paint ? 195 : 90) + nc(rng)), int((paint ? 40 : 92) + nc(rng)));
			}
		const auto src = C.source();
		v2::Params p;
		p.mode = v2::MODE_MARKING; // markings have their own tool (auto = edge or boundary)
		p.stepMax = 0.5;
		const Vertex a = {5, 0.3 * std::sin(5 / 6.0), 0}, b = {6, 0.3 * std::sin(1.0), 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double lat = 0, x0 = 1e9, x1 = -1e9;
		for (const auto& s : R.st)
		{
			lat = std::max(lat, std::fabs(s.pos[1] - 0.3 * std::sin(s.pos[0] / 6))), x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]);
			if (getenv("V2_ST") && std::fabs(s.pos[1] - 0.3 * std::sin(s.pos[0] / 6)) > 0.01)
				printf("    off %.3f %.4f conf %.2f\n", s.pos[0], s.pos[1] - 0.3 * std::sin(s.pos[0] / 6), s.conf);
		}
		printf("3 colour only (curved): ok %d, %.2f - %.2f, worst lateral %.4f\n", int(R.ok), x0, x1, lat);
		weights(R);
		check(R.ok && x0 < 0.1 && x1 > 24.9 && lat < 0.015 && R.meanW[v2::CUE_COLOR] > 0.5f, "colour-only marking");
	}
	// ------------------------------------------------------------------ 4 kerb, driveway, parked car
	if (run(4))
	{
		Cloud C;
		auto H = [](double x) { return x < 12 ? 0.14 : x < 13 ? 0.14 - 0.11 * (x - 12) : x < 16 ? 0.03 : x < 17 ? 0.03 + 0.11 * (x - 16) : 0.14; };
		for (double x = -1; x <= 36; x += h)
		{
			const bool hidden = x > 22 && x < 25.5; // car in front of the kerb: road and face not seen
			for (double y = -2.5; y <= 0; y += h)
				if (!(hidden && y > -1.6))
					C.add(x + nz(rng), y + nz(rng), nz(rng), 30 + ni(rng), 60, 60, 62);
			for (double z = 0; z <= H(x); z += h)
				if (!hidden)
					C.add(x + nz(rng), nz(rng), z + nz(rng), 60 + ni(rng), 150, 150, 150);
			for (double y = 0; y <= 1.8; y += h)
				C.add(x + nz(rng), y + nz(rng), H(x) + nz(rng), 60 + ni(rng), 150, 150, 150);
			if (hidden) // the car body
				for (double z = 0.35; z <= 1.4; z += 0.03)
					C.add(x + nz(rng), -0.25 + nz(rng), z, 90, 200, 20, 20);
		}
		const auto src = C.source();
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		p.stepMax = 0.5;
		p.maxGap = 5;
		const Vertex a = {3, 0.02, 0.01}, b = {3.8, 0.03, 0.0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double x0 = 1e9, x1 = -1e9, worst = 0;
		for (const auto& s : R.st)
		{
			x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]);
			if (!s.bridged)
				worst = std::max(worst, std::hypot(s.pos[1], s.pos[2]));
		}
		if (getenv("V2_ST"))
			for (const auto& st : R.st)
				printf("    %.3f %.3f %.3f conf %.2f %s\n", st.pos[0], st.pos[1], st.pos[2], st.conf, st.bridged ? "B" : "");
		printf("4 kerb foot, driveway 12-17 m, car 22-25.5 m: ok %d, %.2f - %.2f, worst foot %.4f, ends %s / %s\n", int(R.ok), x0, x1, worst, R.stopBack.c_str(), R.stopFront.c_str());
		weights(R);
		v1report("step 0.5 m", v1(src, a, b, false, 0.5), [](const Vertex& q) { return std::hypot(q[1], q[2]); });
		check(R.ok && x0 < -0.5 && x1 > 35.5 && worst < 0.02, "kerb through driveway and car");
	}
	// ------------------------------------------------------------------ 5 kerb in a curve
	if (run(5))
	{
		Cloud C;
		const double Rr = 6.0;
		// straight along x (y = 0) to x = 0, then an arc of radius 6 turning left, centre (0, 6)
		auto addKerbAt = [&](double px, double py, double nx, double ny) {
			for (double w = 0; w <= 1.5; w += h) // road on the right side (outside)
				C.add(px - nx * w + nz(rng), py - ny * w + nz(rng), nz(rng), 30 + ni(rng), 60, 60, 60);
			for (double z = 0; z <= 0.14; z += h)
				C.add(px + nz(rng), py + nz(rng), z + nz(rng), 60 + ni(rng), 150, 150, 150);
			for (double w = 0; w <= 1.2; w += h)
				C.add(px + nx * w + nz(rng), py + ny * w + nz(rng), 0.14 + nz(rng), 60 + ni(rng), 150, 150, 150);
		};
		for (double x = -10; x <= 0; x += h)
			addKerbAt(x, 0, 0, 1);
		for (double t = 0; t <= 0.5 * 3.14159265; t += h / Rr)
			addKerbAt(Rr * std::sin(t), Rr - Rr * std::cos(t), -std::sin(t), std::cos(t));
		const auto src = C.source();
		v2::Params p;
		p.mode = v2::MODE_EDGE;
		p.stepMax = 0.5;
		const Vertex a = {-8, 0.02, 0}, b = {-7, 0.01, 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double worst = 0, ymax = -1e9;
		for (const auto& s : R.st)
		{
			const double e = s.pos[0] <= 0 ? std::fabs(s.pos[1]) : std::fabs(std::hypot(s.pos[0], s.pos[1] - Rr) - Rr);
			worst = std::max(worst, e), ymax = std::max(ymax, s.pos[1]);
		}
		if (getenv("V2_ST"))
			for (const auto& st : R.st)
				printf("    %.3f %.3f %.3f conf %.2f %s\n", st.pos[0], st.pos[1], st.pos[2], st.conf, st.bridged ? "B" : "");
		printf("5 kerb in a curve r 6 m: ok %d, reached y %.2f (end 6.00), worst %.4f, ends %s / %s\n", int(R.ok), ymax, worst, R.stopBack.c_str(), R.stopFront.c_str());
		weights(R);
		check(R.ok && ymax > 5.8 && worst < 0.015, "kerb in a curve");
	}
	// ------------------------------------------------------------------ 7 kerb with an intensity seam
	if (run(7))
	{
		Cloud C;
		for (double x = -1; x <= 25; x += h)
		{
			const double g = x > 10 ? 2.2 : 1.0; // another pass: brighter, and the road / sidewalk contrast flips
			for (double y = -2; y <= 0; y += h)
				C.add(x + nz(rng), y + nz(rng), nz(rng), (x > 10 ? 70 : 30) * g + ni(rng), 80, 80, 80);
			for (double z = 0; z <= 0.12; z += h)
				C.add(x + nz(rng), nz(rng), z + nz(rng), 50 * g + ni(rng), 140, 140, 140);
			for (double y = 0; y <= 1.5; y += h)
				C.add(x + nz(rng), y + nz(rng), 0.12 + nz(rng), (x > 10 ? 25 : 60) * g + ni(rng), 140, 140, 140);
		}
		const auto src = C.source();
		v2::Params p; // auto: everything
		p.stepMax = 0.5;
		const Vertex a = {2, 0.01, 0}, b = {3, 0.02, 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double x1 = -1e9, worst = 0;
		for (const auto& s : R.st)
		{
			x1 = std::max(x1, s.pos[0]), worst = std::max(worst, std::fabs(s.pos[1]));
			if (getenv("V2_ST") && std::fabs(s.pos[1]) > 0.01)
				printf("    off %.3f %.4f %.4f conf %.2f\n", s.pos[0], s.pos[1], s.pos[2], s.conf);
		}
		printf("7 kerb, auto, intensity contrast flips at 10 m: ok %d, reached %.2f, worst lateral %.4f, intensity reliability %.2f\n", int(R.ok), x1, worst,
		       T.rel[v2::CUE_INTENSITY]);
		weights(R);
		check(R.ok && x1 > 24.5 && worst < 0.02, "kerb across an intensity seam");
	}
	// ------------------------------------------------------------------ 8 grass / asphalt, a marking 45 cm away
	if (run(8))
	{
		Cloud C;
		for (double x = -1; x <= 21; x += h)
			for (double y = -1.5; y <= 1.5; y += h)
			{
				const bool grass = y > 0.0 && x < 20.0;
				const bool paint = std::fabs(y + 0.45) <= 0.06;
				if (grass)
					C.add(x + nz(rng), y + nz(rng), 0.01 + 3 * nz(rng), 55 + 2 * ni(rng), int(60 + nc(rng)), int(120 + nc(rng)), int(50 + nc(rng)));
				else
					C.add(x + nz(rng), y + nz(rng), nz(rng), (paint ? 140 : 30) + ni(rng), paint ? 235 : 70, paint ? 235 : 70, paint ? 230 : 72);
			}
		const auto src = C.source();
		v2::Params p; // auto: edge or boundary, never the marking
		p.stepMax = 0.5;
		const Vertex a = {5, 0.03, 0}, b = {6, 0.02, 0};
		v2::Template T = v2::learn(src, a, b, p);
		const v2::Result R = v2::trace(src, T, a, b, p);
		double x0 = 1e9, x1 = -1e9, worst = 0;
		for (const auto& s : R.st)
			x0 = std::min(x0, s.pos[0]), x1 = std::max(x1, s.pos[0]), worst = std::max(worst, std::fabs(s.pos[1]));
		printf("8 grass / asphalt with a marking 45 cm away, auto: ok %d, mode %d (3 = boundary), %.2f - %.2f, worst lateral %.4f\n", int(R.ok), int(T.mode), x0, x1, worst);
		weights(R);
		check(R.ok && T.mode == v2::MODE_BOUNDARY && x0 < -0.9 && x1 > 19.9 && x1 < 20.1 && worst < 0.03, "grass / asphalt boundary");
	}
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
