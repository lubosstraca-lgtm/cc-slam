// Synthetic checks of the line tracer (curb foot along a curve with an occluded stretch) and of
// the pipe follower (pipe with a 90 degree elbow, only the half facing the scanner visible).
#include "LineCore.h"
#include "TraceCore.h"

#include <cmath>
#include <functional>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using edgecore::Vertex;

namespace
{
std::mt19937 rng(11);
std::normal_distribution<float> noise(0.f, 0.003f);

struct Cloud
{
	std::vector<float> xyz, nrm;
	void add(double x, double y, double z, double nx, double ny, double nz)
	{
		xyz.insert(xyz.end(), {float(x) + noise(rng), float(y) + noise(rng), float(z) + noise(rng)});
		const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
		nrm.insert(nrm.end(), {float(nx / l), float(ny / l), float(nz / l)});
	}
	size_t size() const { return xyz.size() / 3; }
};

// curb line: straight 6 m along +x, arc R = 8 m turning left by 60 deg, straight 5 m
const double S1 = 6.0, R = 8.0, ANG = 60.0 * 3.14159265358979 / 180.0, S2 = R * ANG, S3 = 5.0, STOT = S1 + S2 + S3;
void curbAt(double s, double& x, double& y, double& tx, double& ty)
{
	if (s <= S1)
	{
		x = s, y = 0, tx = 1, ty = 0;
		return;
	}
	if (s <= S1 + S2)
	{
		const double a = (s - S1) / R;
		x = S1 + R * std::sin(a), y = R * (1 - std::cos(a)), tx = std::cos(a), ty = std::sin(a);
		return;
	}
	const double a = ANG;
	const double x2 = S1 + R * std::sin(a), y2 = R * (1 - std::cos(a));
	x = x2 + (s - S1 - S2) * std::cos(a), y = y2 + (s - S1 - S2) * std::sin(a), tx = std::cos(a), ty = std::sin(a);
}

double distToTruth(const Vertex& p)
{
	double best = 1e9;
	for (double s = -0.5; s <= STOT + 0.5; s += 0.005)
	{
		double x, y, tx, ty;
		curbAt(std::max(0.0, std::min(STOT, s)), x, y, tx, ty);
		if (s < 0 || s > STOT)
			x += tx * (s < 0 ? s : s - STOT), y += ty * (s < 0 ? s : s - STOT);
		best = std::min(best, std::sqrt((p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y) + p[2] * p[2]));
	}
	return best;
}
} // namespace

int main()
{
	int fails = 0;
	// ------------------------------------------------------------------ curb
	{
		Cloud C;
		const double h = 0.015, curbH = 0.14;
		for (double s = -0.5; s <= STOT + 0.5; s += h)
		{
			if (s > 9.0 && s < 10.0)
				continue; // a parked car hides 1 m of the curb (and the road there)
			double x, y, tx, ty;
			curbAt(std::max(0.0, std::min(STOT, s)), x, y, tx, ty);
			if (s < 0 || s > STOT)
				x += tx * (s < 0 ? s : s - STOT), y += ty * (s < 0 ? s : s - STOT);
			const double lx = -ty, ly = tx; // left = sidewalk side
			for (double w = 0.005; w <= 3.0; w += h) // road (to the right), cross-fall 2 % away from the curb
				C.add(x - lx * w, y - ly * w, -0.02 * w, 0.02 * -lx, 0.02 * -ly, 1);
			for (double z = 0.0; z <= curbH; z += h) // curb face toward the road
				C.add(x, y, z, -lx, -ly, 0);
			for (double w = 0.0; w <= 2.0; w += h) // sidewalk
				C.add(x + lx * w, y + ly * w, curbH, 0, 0, 1);
		}
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
		const edgecore::IndexSource src(idx);
		edgecore::LineTraceParams p;
		const Vertex a = {1.0, 0.0, 0.0}, b = {1.6, 0.0, 0.0};
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p);
		if (!T.ok)
		{
			printf("template failed: %s\n", T.error.c_str());
			return 1;
		}
		const Vertex fwd = {1, 0, 0}, back = {-1, 0, 0};
		edgecore::LineTemplate T2 = edgecore::mirroredTemplate(T);
		edgecore::LineTraceResult F = edgecore::traceLine(src, T, b, fwd, p);
		// the parked car stops the line; a click beyond it (3 cm off the foot) continues it
		if (F.stop == "no points" || F.stop == "lost")
		{
			const Vertex end = F.pts.empty() ? b : F.pts.back();
			const Vertex prev = F.pts.size() > 4 ? F.pts[F.pts.size() - 5] : a;
			double x, y, tx, ty;
			curbAt(10.6, x, y, tx, ty);
			const Vertex q = {x + 0.03 * ty, y - 0.03 * tx, 0.02};
			const Vertex ed = {end[0] - prev[0], end[1] - prev[1], end[2] - prev[2]};
			const edgecore::LineExtension X = edgecore::extendLine(src, T, end, ed, q, p);
			double addLen = 0;
			Vertex pp = end;
			for (const Vertex& v : X.pts)
				addLen += std::sqrt((v[0] - pp[0]) * (v[0] - pp[0]) + (v[1] - pp[1]) * (v[1] - pp[1]) + (v[2] - pp[2]) * (v[2] - pp[2])), pp = v;
			printf("  stopped at %.2f m (%s); click beyond the car: confidence %.2f, corner %d, added %.2f m (%s)\n", F.length, F.stop.c_str(),
			       X.snapConfidence, X.corner, addLen, X.forward.stop.c_str());
			F.length += addLen;
			F.pts.insert(F.pts.end(), X.pts.begin(), X.pts.end());
			F.stop = X.forward.stop;
		}
		const edgecore::LineTraceResult B = edgecore::traceLine(src, T2, a, back, p);
		double worst = 0, sum = 0;
		for (const edgecore::LineTraceResult* r : {static_cast<const edgecore::LineTraceResult*>(&F), &B})
			for (const Vertex& v : r->pts)
			{
				const double d = distToTruth(v);
				worst = std::max(worst, d);
				if (getenv("DBG") && d > 0.01)
					printf("  dev %.4f at (%.3f %.3f %.3f)\n", d, v[0], v[1], v[2]);
				sum += d;
			}
		const size_t nAll = F.pts.size() + B.pts.size();
		printf("curb: points %zu, self score %.3f\n", C.size(), T.selfScore);
		printf("  forward %.2f m (%s), backward %.2f m (%s), stations %zu, mean dev %.4f m, worst %.4f m\n", F.length, F.stop.c_str(), B.length,
		       B.stop.c_str(), nAll, sum / double(std::max<size_t>(1, nAll)), worst);
		if (F.length < STOT - 1.6 || B.length < 1.2 || worst > 0.035 || sum / double(std::max<size_t>(1, nAll)) > 0.003)
			++fails;
		// snapping a rough click onto the feature
		Vertex q = {12.0, 0.0, 0.0};
		{
			double x, y, tx, ty;
			curbAt(12.0, x, y, tx, ty);
			q = {x - 0.03 * -ty, y - 0.03 * tx, 0.05}; // 3 cm off, 5 cm up
			const float conf = edgecore::snapToLine(src, T, Vertex{tx, ty, 0}, p, q);
			printf("  snap: confidence %.2f, distance to the curb foot after snap %.4f m\n", conf, distToTruth(q));
			if (distToTruth(q) > 0.015)
				++fails;
		}
	}
	// ------------------------------------------------------------------ sharp corner (L-shaped curb)
	{
		Cloud C;
		const double h = 0.015, curbH = 0.14;
		// sidewalk = {x <= 5, y >= 0}, road elsewhere; foot line (-1,0) -> (5,0) -> (5,5)
		for (double x = -1.5; x <= 7.5; x += h)
			for (double y = -2.5; y <= 5.5; y += h)
			{
				if (x <= 5 && y >= 0)
					C.add(x, y, curbH, 0, 0, 1);
				else
					C.add(x, y, 0, 0, 0, 1);
			}
		for (double x = -1.5; x <= 5; x += h)
			for (double z = 0; z <= curbH; z += h)
				C.add(x, 0, z, 0, -1, 0);
		for (double y = 0; y <= 5.5; y += h)
			for (double z = 0; z <= curbH; z += h)
				C.add(5, y, z, 1, 0, 0);
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
		const edgecore::IndexSource src(idx);
		edgecore::LineTraceParams p;
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, Vertex{1, 0, 0}, Vertex{1.6, 0, 0}, p);
		const edgecore::LineTraceResult F = edgecore::traceLine(src, T, Vertex{1.6, 0, 0}, Vertex{1, 0, 0}, p);
		const Vertex end = F.pts.empty() ? Vertex{1.6, 0, 0} : F.pts.back();
		const edgecore::LineExtension X = edgecore::extendLine(src, T, end, Vertex{1, 0, 0}, Vertex{5.02, 2.0, 0.01}, p);
		double worst = 0, cornerErr = 1e9, ymax = 0;
		for (const Vertex& v : X.pts)
		{
			const double d = v[1] < 0.05 ? std::fabs(v[1]) + std::fabs(v[2]) : std::fabs(v[0] - 5) + std::fabs(v[2]);
			worst = std::max(worst, d);
			ymax = std::max(ymax, v[1]);
			cornerErr = std::min(cornerErr, std::hypot(v[0] - 5, v[1]));
		}
		printf("corner: first leg ends at x %.2f (%s), continuation: corner %d (closest vertex to the true corner %.3f m), reaches y %.2f (%s), worst %.4f\n", end[0],
		       F.stop.c_str(), X.corner, cornerErr, ymax, X.forward.stop.c_str(), worst);
		if (!X.corner || cornerErr > 0.02 || ymax < 5.0 || worst > 0.02)
			++fails;
	}
	// ------------------------------------------------------------------ dashed line: 6 m paint, 12 m gaps, gentle curve (R 300 m)
	{
		std::vector<float> X;
		std::vector<float> I;
		const double Rc = 300.0, w = 0.15;
		auto lineY = [&](double x) { return x * x / (2 * Rc); };
		auto paintAt = [&](double x) { const double m = std::fmod(x + 1.0, 18.0); return m >= 0 && m < 6.0; }; // dashes from x = -1, 17, 35 ...
		for (double x = -2; x <= 44; x += 0.012)
			for (double dy = -0.6; dy <= 0.6; dy += 0.01)
			{
				const double y = lineY(x) + dy;
				X.insert(X.end(), {float(x), float(y), float(0.003 * noise(rng))});
				const bool paint = std::fabs(dy) * std::cos(std::atan(x / Rc)) < 0.5 * w && paintAt(x);
				I.push_back(float((paint ? 120.0 : 6.0) + 2.0 * noise(rng) / 0.003));
			}
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		acc.intensity = [&I](size_t i) { return I[i]; };
		const edgecore::TileSource src(acc, 0.01, 6.0);
		edgecore::LineTraceParams p;
		p.dashGap = 15;
		const Vertex a = {0.5, lineY(0.5) + 0.02, 0}, b = {1.5, lineY(1.5) + 0.02, 0};
		p.channels = edgecore::chooseLineChannels(src, a, b, p).channels;
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p);
		const Vertex d = {b[0] - a[0], b[1] - a[1], 0};
		const double dl = std::hypot(d[0], d[1]);
		const edgecore::LineTraceResult F = edgecore::traceLine(src, T, T.seedB, Vertex{d[0] / dl, d[1] / dl, 0}, p);
		double worst = 0, wsum = 0;
		int wn = 0;
		for (size_t k = 0; k < F.pts.size(); ++k)
		{
			worst = std::max(worst, std::fabs(F.pts[k][1] - lineY(F.pts[k][0])));
			if (F.width[k] > 0)
				wsum += F.width[k], ++wn;
		}
		// the dash ends (exact): 5, 17, 23, 35, 41
		double endErr = 0;
		std::vector<size_t> st{0};
		for (size_t b2 : F.breaks)
			st.push_back(b2);
		st.push_back(F.pts.size());
		for (size_t pc = 0; pc + 1 < st.size(); ++pc)
		{
			const size_t s0 = st[pc], s1 = st[pc + 1] - 1;
			if (s1 < s0 + 12)
				continue;
			const Vertex dd = {F.pts[s1 - 2][0] - F.pts[s1 - 10][0], F.pts[s1 - 2][1] - F.pts[s1 - 10][1], 0};
			bool found = false;
			const Vertex e1 = edgecore::stripeEnd(src, T, F.pts[s1 - 2], dd, 0.5, &found);
			const double want1 = 5.0 + 18.0 * double(pc);
			endErr = std::max(endErr, found ? std::fabs(e1[0] - want1) : 1.0);
			if (pc)
			{
				const Vertex d0 = {F.pts[s0 + 2][0] - F.pts[s0 + 10][0], F.pts[s0 + 2][1] - F.pts[s0 + 10][1], 0};
				const Vertex e0 = edgecore::stripeEnd(src, T, F.pts[s0 + 2], d0, 0.5, &found);
				endErr = std::max(endErr, found ? std::fabs(e0[0] - (want1 - 6.0)) : 1.0);
			}
		}
		printf("dashed: channels %d feature %d, traced to x %.2f (%s), pieces %zu, worst %.4f, width %.3f (true %.3f), worst dash end %.3f\n", p.channels,
		       edgecore::templateFeature(T), F.pts.empty() ? 0.0 : F.pts.back()[0], F.stop.c_str(), F.breaks.size() + 1, worst, wn ? wsum / wn : 0.0, w, endErr);
		if (edgecore::templateFeature(T) != edgecore::FEAT_STRIPE || F.breaks.size() + 1 < 3 || worst > 0.01 || std::fabs(wsum / std::max(1, wn) - w) > 0.015 ||
		    endErr > 0.03)
			++fails;
	}
	// ------------------------------------------------------------------ saved profile (rail): learnt at one place, found and followed elsewhere
	{
		std::vector<float> X;
		auto railY = [](double x) { return 0.002 * x * x; };
		// rail: head 7 x 4 cm (top at 0.17), web 1.6 cm, foot 15 x 1.2 cm, on a bed; scanned from above / one side
		auto addRect = [&](double x, double y0, double z0, double y1, double z1) {
			for (double y = y0; y <= y1 + 1e-9; y += 0.005)
				X.insert(X.end(), {float(x), float(railY(x) + y), float(z1 + 0.001 * noise(rng) / 0.003)});
			for (double z = z0; z <= z1 + 1e-9; z += 0.005)
				X.insert(X.end(), {float(x), float(railY(x) + y0), float(z)}), X.insert(X.end(), {float(x), float(railY(x) + y1), float(z)});
		};
		for (double x = 0; x <= 30; x += 0.01)
		{
			addRect(x, -0.035, 0.13, 0.035, 0.17);
			addRect(x, -0.008, 0.012, 0.008, 0.13);
			addRect(x, -0.075, 0.0, 0.075, 0.012);
			for (double y = -0.6; y <= 0.6; y += 0.02)
				if (std::fabs(y) > 0.08)
					X.insert(X.end(), {float(x), float(railY(x) + y), float(-0.02 + 0.002 * noise(rng) / 0.003)});
		}
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		const edgecore::TileSource src(acc, 0.005, 6.0);
		edgecore::LineTraceParams p;
		p.halfWidth = 0.2f;
		const Vertex a = {2.0, railY(2.0) - 0.035, 0.17}, b = {3.0, railY(3.0) - 0.035, 0.17};
		const edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p, {{0.0, 0.0}, {0.0, -0.17}});
		edgecore::LineTemplate P;
		const bool reload = edgecore::templateFromText(edgecore::templateToText(T), P);
		double worst[2] = {0, 0};
		float conf[2] = {0, 0};
		double len[2] = {0, 0};
		for (int rev = 0; rev < 2; ++rev)
		{
			Vertex a2 = {20.0, railY(20.0) + 0.05, 0.12}, b2 = {21.0, railY(21.0) + 0.05, 0.12};
			if (rev)
				std::swap(a2, b2);
			const edgecore::ProfilePlacement PL = edgecore::placeProfile(src, P, a2, b2, 0.3);
			const Vertex d = {b2[0] - a2[0], b2[1] - a2[1], 0};
			const double dl = std::hypot(d[0], d[1]);
			edgecore::LineTemplate tpl = PL.tpl;
			const edgecore::LineTraceResult F = edgecore::traceLine(src, tpl, PL.origin, Vertex{d[0] / dl, d[1] / dl, 0}, p);
			conf[rev] = PL.confidence;
			len[rev] = F.length;
			for (const auto& v : F.lines[0])
				worst[rev] = std::max(worst[rev], std::hypot(v[1] - (railY(v[0]) - 0.035), v[2] - 0.17));
			if (F.lines[0].empty())
				worst[rev] = 1;
		}
		printf("profile preset: template ok %d, reload %d, placed conf %.2f / reversed %.2f, traced %.1f / %.1f m, worst %.4f / %.4f\n", T.ok, reload, conf[0], conf[1], len[0],
		       len[1], worst[0], worst[1]);
		if (!T.ok || !reload || conf[0] < 0.8f || conf[1] < 0.8f || len[0] < 8.5 || len[1] < 19 || worst[0] > 0.01 || worst[1] > 0.01)
			++fails;
	}
	// ------------------------------------------------------------------ road marking by intensity (flat: no geometry)
	{
		std::vector<float> X;
		std::vector<float> I;
		auto lineY = [](double x) { return 0.8 * std::sin(x / 3.0); }; // S-curve
		for (double x = -1; x <= 16; x += 0.012)
			for (double y = -3; y <= 3; y += 0.012)
			{
				X.insert(X.end(), {float(x), float(y), float(0.003 * noise(rng))});
				const bool paint = std::fabs(y - lineY(x)) < 0.06;
				I.push_back(float((paint ? 200.0 : 40.0) + 8.0 * noise(rng) / 0.003));
			}
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		acc.intensity = [&I](size_t i) { return I[i]; };
		const edgecore::TileSource src(acc, 0.01, 6.0);
		edgecore::LineTraceParams p;
		p.channels = edgecore::CH_INTENSITY;
		const Vertex a = {1.0, lineY(1.0), 0}, b = {1.5, lineY(1.5), 0};
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p);
		const Vertex d = {b[0] - a[0], b[1] - a[1], 0};
		const double dl = std::hypot(d[0], d[1]);
		const edgecore::LineTraceResult F = edgecore::traceLine(src, T, b, Vertex{d[0] / dl, d[1] / dl, 0}, p);
		double worst = 0, sum = 0;
		for (const Vertex& v : F.pts)
		{
			const double e = std::fabs(v[1] - lineY(v[0])) * std::cos(std::atan(0.8 / 3.0 * std::cos(v[0] / 3.0)));
			worst = std::max(worst, e);
			sum += e;
		}
		{
			edgecore::LineTraceParams pa;
			const edgecore::ChannelChoice ch = edgecore::chooseLineChannels(src, a, b, pa);
			printf("marking: automatic channels %d (geometry q %.2f c %.2f u %.2f, intensity q %.2f c %.2f u %.2f)\n", ch.channels, ch.quality[0], ch.consistency[0],
			       ch.uniqueness[0], ch.quality[1], ch.consistency[1], ch.uniqueness[1]);
			if (!(ch.channels & edgecore::CH_INTENSITY))
				++fails;
		}
		printf("marking (intensity only): template ok %d self %.2f, traced %.2f m (%s), mean dev %.4f, worst %.4f, tiles %zu\n", T.ok, T.selfScore, F.length,
		       F.stop.c_str(), sum / double(std::max<size_t>(1, F.pts.size())), worst, src.tilesBuilt());
		if (!T.ok || F.length < 13.5 || worst > 0.02)
			++fails;
	}
	// ------------------------------------------------------------------ automatic channels on a curb with uninformative intensity
	{
		std::vector<float> X, I;
		for (double x = -0.5; x <= 4; x += 0.012)
		{
			for (double w = 0.005; w <= 2.0; w += 0.012)
				X.insert(X.end(), {float(x), float(-w), 0.f}), I.push_back(float(60 + 40 * noise(rng) / 0.003));
			for (double z = 0; z <= 0.14; z += 0.012)
				X.insert(X.end(), {float(x), 0.f, float(z)}), I.push_back(float(60 + 40 * noise(rng) / 0.003));
			for (double w = 0.0; w <= 1.5; w += 0.012)
				X.insert(X.end(), {float(x), float(w), 0.14f}), I.push_back(float(60 + 40 * noise(rng) / 0.003));
		}
		edgecore::TileSource::Access acc;
		acc.xyz = X.data();
		acc.n = X.size() / 3;
		acc.intensity = [&I](size_t i) { return I[i]; };
		const edgecore::TileSource src(acc, 0.01, 6.0);
		edgecore::LineTraceParams pa;
		const edgecore::ChannelChoice ch = edgecore::chooseLineChannels(src, Vertex{1.0, 0, 0}, Vertex{1.6, 0, 0}, pa);
		printf("curb: automatic channels %d (geometry q %.2f c %.2f u %.2f, intensity q %.2f c %.2f u %.2f)\n", ch.channels, ch.quality[0], ch.consistency[0],
		       ch.uniqueness[0], ch.quality[1], ch.consistency[1], ch.uniqueness[1]);
		if (ch.channels != edgecore::CH_GEOMETRY)
			++fails;
	}
	// ------------------------------------------------------------------ two lines at once: curb foot + top, lowered at a driveway
	{
		Cloud C;
		const double h = 0.012;
		auto curbH = [](double x) { return x < 8 ? 0.14 : (x < 9 ? 0.14 - 0.11 * (x - 8) : (x < 11 ? 0.03 : (x < 12 ? 0.03 + 0.11 * (x - 11) : 0.14))); };
		for (double x = -0.5; x <= 18; x += h)
		{
			const double H = curbH(x);
			for (double w = 0.005; w <= 2.0; w += h) // road (y < 0)
				C.add(x, -w, 0, 0, 0, 1);
			for (double z = 0; z <= H; z += h) // curb face
				C.add(x, 0, z, 0, -1, 0);
			for (double w = 0.0; w <= 1.5; w += h) // sidewalk
				C.add(x, w, H, 0, 0, 1);
		}
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.012f);
		const edgecore::IndexSource src(idx);
		edgecore::LineTraceParams p;
		const Vertex a = {1.0, 0, 0}, b = {1.6, 0, 0};
		edgecore::LineTemplate T = edgecore::makeLineTemplate(src, a, b, p, {{0.0, 0.0}, {0.0, 0.14}});
		const edgecore::LineTraceResult F = edgecore::traceLine(src, T, b, Vertex{1, 0, 0}, p);
		double wFoot = 0, wTop = 0;
		for (size_t k = 0; k < F.pts.size(); ++k)
		{
			const Vertex& f = F.lines[0][k];
			const Vertex& t = F.lines[1][k];
			wFoot = std::max(wFoot, std::hypot(f[1], f[2]));
			wTop = std::max(wTop, std::hypot(t[1], t[2] - curbH(t[0])));
		}
		if (getenv("DBG"))
			for (size_t k = 0; k < F.pts.size(); k += 3)
				printf("   x %.2f conf %.2f foot (%.3f %.3f) top (%.3f %.3f) true top %.3f\n", F.pts[k][0], F.score[k], F.lines[0][k][1], F.lines[0][k][2], F.lines[1][k][1],
				       F.lines[1][k][2], curbH(F.lines[1][k][0]));
		printf("curb foot + top: traced %.2f m (%s), worst foot %.4f m, worst top %.4f m (lowered from 14 to 3 cm)\n", F.length, F.stop.c_str(), wFoot, wTop);
		if (F.length < 15.0 || wFoot > 0.02 || wTop > 0.025)
			++fails;
		// kerb height along the foot line
		const std::vector<double> hs = edgecore::stepHeights(src, F.lines[0]);
		double worstH = 0;
		int nH = 0;
		for (size_t k = 0; k < hs.size(); ++k)
			if (!std::isnan(hs[k]) && F.lines[0][k][0] > 1 && F.lines[0][k][0] < 16)
				worstH = std::max(worstH, std::fabs(hs[k] - curbH(F.lines[0][k][0]))), ++nH;
		printf("kerb height along the line: %d stations, worst %.4f m\n", nH, worstH);
		if (nH < 100 || worstH > 0.02)
			++fails;
	}
	// ------------------------------------------------------------------ pipe with an elbow
	{
		Cloud C;
		const double r = 0.08, bend = 0.25, z0 = 1.5;
		const double sx = 1.5, sy = -3.0, sz = 1.0; // scanner
		auto ring = [&](const Vertex& c, const Vertex& t) {
			const Vertex ref = std::fabs(t[2]) < 0.9 ? Vertex{0, 0, 1} : Vertex{1, 0, 0};
			Vertex e1 = {t[1] * ref[2] - t[2] * ref[1], t[2] * ref[0] - t[0] * ref[2], t[0] * ref[1] - t[1] * ref[0]};
			const double l = std::sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
			for (double& v : e1)
				v /= l;
			const Vertex e2 = {t[1] * e1[2] - t[2] * e1[1], t[2] * e1[0] - t[0] * e1[2], t[0] * e1[1] - t[1] * e1[0]};
			for (double ph = 0; ph < 2 * 3.14159265; ph += 0.012 / r)
			{
				const Vertex n = {std::cos(ph) * e1[0] + std::sin(ph) * e2[0], std::cos(ph) * e1[1] + std::sin(ph) * e2[1], std::cos(ph) * e1[2] + std::sin(ph) * e2[2]};
				const Vertex p = {c[0] + r * n[0], c[1] + r * n[1], c[2] + r * n[2]};
				if (n[0] * (sx - p[0]) + n[1] * (sy - p[1]) + n[2] * (sz - p[2]) <= 0)
					continue; // back side not seen
				C.add(p[0], p[1], p[2], n[0], n[1], n[2]);
			}
		};
		for (double x = 0; x <= 3.0; x += 0.012)
			ring({x, 0, z0}, {1, 0, 0});
		for (double a = 0; a <= 3.14159265 / 2; a += 0.012 / bend)
			ring({3.0 + bend * std::sin(a), bend * (1 - std::cos(a)), z0}, {std::cos(a), std::sin(a), 0});
		for (double y = bend; y <= bend + 2.0; y += 0.012)
			ring({3.0 + bend, y, z0}, {0, 1, 0});
		for (double x = -1; x <= 5; x += 0.02) // floor
			for (double y = -2; y <= 3; y += 0.02)
				C.add(x, y, 0, 0, 0, 1);
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
		if (getenv("ESTN"))
			idx.estimateNormals(16); // the cloud without normals: estimated, not oriented
		if (getenv("LAZYN"))
			idx.enableLazyNormals(); // ... only where the tracing looks
		edgecore::PipeParams pp;
		const float click[3] = {1.0f, float(-r * 0.7071), float(z0 + r * 0.7071)};
		const edgecore::Pipe P = edgecore::tracePipe(idx, click, pp);
		if (!P.ok)
		{
			printf("pipe failed: %s\n", P.error.c_str());
			return 1;
		}
		// axis truth distance
		auto axisDist = [&](const Vertex& v) {
			double best = 1e9;
			for (double x = 0; x <= 3.0; x += 0.005)
				best = std::min(best, std::sqrt((v[0] - x) * (v[0] - x) + v[1] * v[1] + (v[2] - z0) * (v[2] - z0)));
			for (double a = 0; a <= 3.14159265 / 2; a += 0.005)
			{
				const double x = 3.0 + bend * std::sin(a), y = bend * (1 - std::cos(a));
				best = std::min(best, std::sqrt((v[0] - x) * (v[0] - x) + (v[1] - y) * (v[1] - y) + (v[2] - z0) * (v[2] - z0)));
			}
			for (double y = bend; y <= bend + 2.0; y += 0.005)
				best = std::min(best, std::sqrt((v[0] - 3.0 - bend) * (v[0] - 3.0 - bend) + (v[1] - y) * (v[1] - y) + (v[2] - z0) * (v[2] - z0)));
			return best;
		};
		double worst = 0;
		for (const Vertex& v : P.axis)
		{
			worst = std::max(worst, axisDist(v));
			if (getenv("DBG") && axisDist(v) > 0.008)
				printf("  axis off %.4f at (%.3f %.3f %.3f)\n", axisDist(v), v[0], v[1], v[2]);
		}
		const double truthLen = 3.0 + bend * 3.14159265 / 2 + 2.0;
		printf("pipe: points %zu, radius %.4f (true %.3f), length %.2f m (true %.2f), stations %zu, axis worst %.4f m, ends: %s / %s, surface pts %zu\n",
		       C.size(), P.radius, r, P.length, truthLen, P.axis.size(), worst, P.stopA.c_str(), P.stopB.c_str(), P.members.size());
		if (std::fabs(P.radius - r) > 0.006 || P.length < truthLen - 0.4 || worst > 0.015)
			++fails;
	}
	// ------------------------------------------------------------------ conical column (tapering)
	{
		Cloud C;
		const double rb = 0.20, rt = 0.12, H = 6.0, cx = 2.0, cy = 1.0;
		const double sx = -2.0, sy = -3.0;
		for (double z = 0.02; z <= H; z += 0.012)
		{
			const double r = rb + (rt - rb) * z / H;
			const double k = (rb - rt) / H; // normal tilt of a cone
			for (double ph = 0; ph < 2 * 3.14159265; ph += 0.012 / r)
			{
				const double nx = std::cos(ph), ny = std::sin(ph), l = std::sqrt(1 + k * k);
				const double x = cx + r * nx, y = cy + r * ny;
				if (nx * (sx - x) + ny * (sy - y) <= 0)
					continue;
				C.add(x, y, z, nx / l, ny / l, k / l);
			}
		}
		for (double x = -1; x <= 5; x += 0.02)
			for (double y = -2; y <= 4; y += 0.02)
				C.add(x, y, 0, 0, 0, 1);
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
		if (getenv("ESTN"))
			idx.estimateNormals(16); // the cloud without normals: estimated, not oriented
		if (getenv("LAZYN"))
			idx.enableLazyNormals(); // ... only where the tracing looks
		edgecore::PipeParams pp;
		const double zc = 1.5, rc = rb + (rt - rb) * zc / H;
		const float click[3] = {float(cx - rc * 0.7071), float(cy - rc * 0.7071), float(zc)};
		const edgecore::Pipe P = edgecore::tracePipe(idx, click, pp);
		double zmin = 1e9, zmax = -1e9;
		for (const Vertex& v : P.axis)
			zmin = std::min(zmin, v[2]), zmax = std::max(zmax, v[2]);
		const double r0 = P.radii.empty() ? 0 : P.radii.front(), r1 = P.radii.empty() ? 0 : P.radii.back();
		printf("cone column: ok %d, z %.2f – %.2f (true 0 – %.1f), radius ends %.3f / %.3f (true %.2f / %.2f), ends: %s / %s\n", int(P.ok), zmin, zmax, H, r0, r1, rb,
		       rt, P.stopA.c_str(), P.stopB.c_str());
		if (!P.ok || zmax - zmin < H - 0.6 || std::fabs(std::max(r0, r1) - rb) > 0.02 || std::fabs(std::min(r0, r1) - rt) > 0.02)
			++fails;
	}
	// ------------------------------------------------------------------ square column (prism), rotated
	{
		Cloud C;
		const double A = 0.40, B = 0.30, H = 4.0, cx = 1.0, cy = 2.0, ang = 20 * 3.14159265 / 180;
		const double ct = std::cos(ang), st = std::sin(ang);
		const double sx = -3.0, sy = -2.0;
		for (double z = 0.01; z <= H; z += 0.01)
			for (int f = 0; f < 4; ++f)
			{
				const double side = (f % 2 == 0) ? A : B, other = (f % 2 == 0) ? B : A;
				for (double t = -0.5 * side; t <= 0.5 * side; t += 0.01)
				{
					double u, v, nu, nv;
					if (f == 0) u = t, v = -0.5 * B, nu = 0, nv = -1;
					else if (f == 1) u = 0.5 * A, v = t, nu = 1, nv = 0;
					else if (f == 2) u = t, v = 0.5 * B, nu = 0, nv = 1;
					else u = -0.5 * A, v = t, nu = -1, nv = 0;
					(void)other;
					const double x = cx + ct * u - st * v, y = cy + st * u + ct * v, nx = ct * nu - st * nv, ny = st * nu + ct * nv;
					if (nx * (sx - x) + ny * (sy - y) <= 0)
						continue;
					C.add(x, y, z, nx, ny, 0);
				}
			}
		for (double x = -1; x <= 3; x += 0.02)
			for (double y = 0; y <= 4; y += 0.02)
				C.add(x, y, 0, 0, 0, 1);
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.01f);
		if (getenv("ESTN"))
			idx.estimateNormals(16); // the cloud without normals: estimated, not oriented
		if (getenv("LAZYN"))
			idx.enableLazyNormals(); // ... only where the tracing looks
		// click on face 0 (seen from the scanner)
		const float click[3] = {float(cx + st * 0.5 * B), float(cy - ct * 0.5 * B), 1.2f};
		edgecore::PrismParams pp;
		const edgecore::Prism P = edgecore::tracePrism(idx, click, pp);
		const double sa = std::max(P.a, P.b), sb = std::min(P.a, P.b);
		double da = std::fmod(P.angle * 180 / 3.14159265 - 20 + 360, 90.0);
		da = std::min(da, 90 - da);
		printf("prism: ok %d (%s), sides %.3f × %.3f (true %.2f × %.2f), angle off %.2f°, centre off %.4f m, z %.2f – %.2f, rms %.4f\n", int(P.ok), P.error.c_str(), sa, sb, A,
		       B, da, std::hypot(P.cx - cx, P.cy - cy), P.z0, P.z1, P.rms);
		if (!P.ok || std::fabs(sa - A) > 0.02 || std::fabs(sb - B) > 0.02 || da > 1.5 || std::hypot(P.cx - cx, P.cy - cy) > 0.02 || P.z1 - P.z0 < H - 0.3)
			++fails;
	}
	// ------------------------------------------------------------------ poles: stepped round, tapering lattice, lattice with a break, tilted
	{
		const double PI_ = 3.14159265358979;
		auto ground = [](Cloud& C, double cx, double cy) {
			for (double x = cx - 3; x <= cx + 3; x += 0.03)
				for (double y = cy - 3; y <= cy + 3; y += 0.03)
					C.add(x, y, 0, 0, 0, 1);
		};
		// round: seen from one side (-y), radius by height, axis leaning by `lean` m per m (in x)
		auto round = [&](Cloud& C, double cx, double cy, double H, double lean, const std::function<double(double)>& r) {
			for (double z = 0; z <= H; z += 0.012)
			{
				const double rr = r(z), ox = lean * z;
				for (double a = PI_; a <= 2 * PI_; a += 0.012 / rr)
					C.add(cx + ox + rr * std::cos(a), cy + rr * std::sin(a), z, std::cos(a), std::sin(a), 0);
			}
		};
		// lattice: 4 corner angles and bracing, side w(z)
		auto lattice = [&](Cloud& C, double cx, double cy, double H, const std::function<double(double)>& w) {
			for (double z = 0; z <= H; z += 0.012)
			{
				const double h = 0.5 * w(z);
				for (int sx : {-1, 1})
					for (int sy : {-1, 1})
						for (double f = 0; f <= 0.05; f += 0.012)
							C.add(cx + sx * (h - f), cy + sy * h, z, 0, sy, 0), C.add(cx + sx * h, cy + sy * (h - f), z, sx, 0, 0);
				const double t = std::fmod(z, 0.8) / 0.8;
				const double u = (t < 0.5 ? 2 * t : 2 - 2 * t) * 2 * h - h;
				C.add(cx + u, cy - h, z, 0, -1, 0), C.add(cx + u, cy + h, z, 0, 1, 0), C.add(cx - h, cy + u, z, -1, 0, 0), C.add(cx + h, cy + u, z, 1, 0, 0);
			}
		};
		struct Case
		{
			const char* name;
			int kind; // 0 stepped round, 1 tapering lattice, 2 lattice with a break, 3 tilted round, 4 two round side by side, 5 two lattices side by side,
			          // 6 tapering lattice with things fixed to it
		};
		for (const Case K : {Case{"stepped round pole", 0}, Case{"tapering lattice mast", 1}, Case{"lattice: taper then straight", 2}, Case{"tilted round pole", 3},
		                     Case{"two round poles 16 cm apart", 4}, Case{"two lattice masts 30 cm apart", 5},
		                     Case{"tapering lattice with a bracket, a sign, a cantilever and insulators", 6}})
		{
			Cloud C;
			ground(C, 0, 0);
			float click[3] = {0, 0, 1.5f};
			if (K.kind == 0)
			{
				round(C, 0, 0, 8, 0, [](double z) { return z < 3 ? 0.15 : 0.10; });
				click[0] = 0, click[1] = -0.15f;
			}
			else if (K.kind == 1)
			{
				lattice(C, 0, 0, 10, [](double z) { return 1.0 - 0.08 * z; });
				click[0] = 0.2f, click[1] = -0.5f + 0.04f * 1.5f;
			}
			else if (K.kind == 2)
			{
				lattice(C, 0, 0, 10, [](double z) { return z < 4 ? 1.0 - 0.1 * z : 0.6; });
				click[0] = 0.2f, click[1] = -0.5f + 0.05f * 1.5f;
			}
			else if (K.kind == 3)
			{
				round(C, 0, 0, 8, std::tan(5 * PI_ / 180), [](double) { return 0.12; });
				click[0] = float(std::tan(5 * PI_ / 180) * 1.5), click[1] = -0.12f;
			}
			else if (K.kind == 4)
			{
				round(C, 0, 0, 8, 0, [](double) { return 0.12; });
				round(C, 0.40, 0, 8, 0, [](double) { return 0.12; });
				click[0] = 0, click[1] = -0.12f;
			}
			else if (K.kind == 6)
			{
				lattice(C, 0, 0, 10, [](double z) { return 1.0 - 0.08 * z; });
				// a bracket box on +x at 6.0-6.5 m (0.4 m out), a sign on -y at 2.5-3.3 m (0.3 m out, 0.8 m wide),
				// a cantilever tube along +x at 7.5 m (3 m), a second one at 8.6 m, insulators on top (to 10.6 m)
				for (double z = 6.0; z <= 6.5; z += 0.012)
					for (double t = 0; t <= 0.4; t += 0.012)
						for (double y = -0.15; y <= 0.15; y += 0.03)
							C.add(0.5 * (1.0 - 0.08 * z) + t, y, z, 1, 0, 0);
				for (double z = 2.5; z <= 3.3; z += 0.012)
					for (double x = -0.4; x <= 0.4; x += 0.012)
						C.add(x, -0.5 * (1.0 - 0.08 * z) - 0.3, z, 0, -1, 0);
				for (double zc : {7.5, 8.6})
					for (double x = 0; x <= 3.0; x += 0.012)
						for (double a = 0; a < 2 * PI_; a += 0.3)
							C.add(x, 0.03 * std::cos(a), zc + 0.03 * std::sin(a), 0, std::cos(a), std::sin(a));
				for (double z = 10.0; z <= 10.6; z += 0.012)
					for (double a = 0; a < 2 * PI_; a += 0.2)
						for (double xo : {-0.25, 0.25})
							C.add(xo + 0.08 * std::cos(a), 0.08 * std::sin(a), z, std::cos(a), std::sin(a), 0);
				click[0] = 0.2f, click[1] = -0.5f + 0.04f * 1.5f;
			}
			else
			{
				lattice(C, 0, 0, 10, [](double) { return 0.6; });
				lattice(C, 0.9, 0, 10, [](double) { return 0.6; });
				click[0] = 0.1f, click[1] = -0.3f;
			}
			edgecore::Index idx;
			idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
			edgecore::PoleParams pp;
			const edgecore::PoleFit P = edgecore::tracePole(idx, click, pp);
			printf("%s: ok %d (%s) %s%s, %zu pieces, z %.2f – %.2f, tilt %.3f, rms %.4f\n", K.name, int(P.ok), P.error.c_str(), P.round ? "round" : "box",
			       P.lattice ? " lattice" : "", P.pieces.size(), P.base[2], P.top[2], P.tilt, P.rms);
			for (const auto& q : P.pieces)
				printf("    %.2f – %.2f: r %.3f → %.3f, a %.3f → %.3f, b %.3f → %.3f\n", q.z0, q.z1, q.r0, q.r1, q.a0, q.a1, q.b0, q.b1);
			bool ok = P.ok && P.base[2] < 0.1 && P.top[2] > (K.kind == 1 || K.kind == 2 || K.kind == 5 || K.kind == 6 ? 9.6 : 7.6);
			if (K.kind == 4)
				ok = ok && P.round && P.pieces.size() == 1 && std::fabs(P.pieces[0].r0 - 0.12) < 0.01 && std::hypot(P.base[0], P.base[1]) < 0.02;
			if (K.kind == 5)
				ok = ok && !P.round && P.pieces.size() == 1 && std::fabs(P.pieces[0].a0 - 0.6) < 0.05 && std::fabs(P.pieces[0].b0 - 0.6) < 0.05 &&
				     std::hypot(P.base[0], P.base[1]) < 0.05;
			if (K.kind == 0)
				ok = ok && P.round && P.pieces.size() == 2 && std::fabs(P.pieces[0].z1 - 3) < 0.15 && std::fabs(P.pieces[0].r0 - 0.15) < 0.01 &&
				     std::fabs(P.pieces[0].r1 - 0.15) < 0.01 && std::fabs(P.pieces[1].r0 - 0.10) < 0.01 && std::fabs(P.pieces[1].r1 - 0.10) < 0.01;
			if (K.kind == 6)
			{
				// at most 2 pieces, joined without a step, the sizes of the mast (not of what is fixed to it)
				ok = ok && !P.round && P.pieces.size() <= 2 && std::fabs(P.pieces.front().a0 - 1.0) < 0.06 && std::fabs(P.pieces.front().b0 - 1.0) < 0.06;
				for (size_t i = 0; ok && i < P.pieces.size(); ++i)
				{
					const auto& q = P.pieces[i];
					const double zz[2] = {q.z0, q.z1}, aa[2] = {q.a0, q.a1}, bb[2] = {q.b0, q.b1};
					for (int e = 0; e < 2; ++e)
						if (zz[e] > 0.2 && zz[e] < 9.8)
							ok = ok && std::fabs(aa[e] - (1.0 - 0.08 * zz[e])) < 0.06 && std::fabs(bb[e] - (1.0 - 0.08 * zz[e])) < 0.06;
					if (i > 0)
						ok = ok && std::fabs(q.a0 - P.pieces[i - 1].a1) < 0.005 && std::fabs(q.b0 - P.pieces[i - 1].b1) < 0.005;
				}
				ok = ok && std::hypot(P.base[0], P.base[1]) < 0.05;
			}
			if (K.kind == 1)
				ok = ok && !P.round && P.lattice && P.pieces.size() == 1 && std::fabs(P.pieces[0].a0 - 1.0) < 0.05 && std::fabs(P.pieces[0].a1 - 0.2) < 0.05 &&
				     std::fabs(P.pieces[0].b1 - 0.2) < 0.05;
			if (K.kind == 2)
				ok = ok && !P.round && P.pieces.size() == 2 && std::fabs(P.pieces[0].z1 - 4) < 0.3 && std::fabs(P.pieces[0].a0 - 1.0) < 0.05 &&
				     std::fabs(P.pieces[1].a0 - 0.6) < 0.05 && std::fabs(P.pieces[1].a1 - 0.6) < 0.05;
			if (K.kind == 3)
				ok = ok && P.round && P.pieces.size() == 1 && std::fabs(P.tilt - 8 * std::tan(5 * PI_ / 180)) < 0.05 && std::fabs(P.pieces[0].r0 - 0.12) < 0.01;
			if (!ok)
				++fails;
		}
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails ? 1 : 0;
}
