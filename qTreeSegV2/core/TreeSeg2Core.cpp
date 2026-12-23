#include "TreeSeg2Core.h"

#include "TreeTerrain.h"
#include "TreeGrow.h"
#include "SymEigen3.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <numeric>
#include <queue>
#include <sstream>
#include <thread>
#include <unordered_map>

namespace treeseg2
{
namespace
{
constexpr double kPi = 3.14159265358979323846; // M_PI is not standard (MSVC)


struct CancelledEx
{
};

int threadCount(int t)
{
	return t > 0 ? t : int(std::max(1u, std::thread::hardware_concurrency()));
}

//! runs f(i) for i in [0, n) on several threads (dynamic scheduling)
template <class F>
void parallelIdx(size_t n, int threads, F&& f)
{
	const int nt = std::min<int>(threadCount(threads), int(std::max<size_t>(1, n)));
	std::atomic<size_t> next{0};
	auto worker = [&]() {
		for (size_t i; (i = next.fetch_add(1)) < n;)
			f(i);
	};
	std::vector<std::thread> pool;
	for (int t = 1; t < nt; ++t)
		pool.emplace_back(worker);
	worker();
	for (auto& th : pool)
		th.join();
}

//! circle in a horizontal slice
struct Arc
{
	int k = 0;      // slice
	double h = 0;   // slice centre above the terrain
	double cx = 0, cy = 0, r = 0;
	double cov = 0; // angular coverage (deg)
	double rms = 0;
	double inl = 0; // inlier ratio
};

struct Pt2
{
	double x, y;
};

struct CircleFit
{
	bool ok = false;
	double cx = 0, cy = 0, r = 0, rms = 0, cov = 0, inl = 0;
};

// geometric least squares (Gauss-Newton) from a start
void refineCircle(const std::vector<Pt2>& p, double& cx, double& cy, double& r)
{
	for (int it = 0; it < 8; ++it)
	{
		double JtJ[3][3] = {{0}}, Jtr[3] = {0};
		for (const Pt2& q : p)
		{
			double dx = q.x - cx, dy = q.y - cy, d = std::hypot(dx, dy);
			if (d < 1e-9)
				continue;
			double J[3] = {-dx / d, -dy / d, -1.0}, res = d - r;
			for (int a = 0; a < 3; ++a)
			{
				Jtr[a] += J[a] * res;
				for (int b = 0; b < 3; ++b)
					JtJ[a][b] += J[a] * J[b];
			}
		}
		// solve 3x3 (Cramer)
		auto det3 = [](const double M[3][3]) {
			return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
			       M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
		};
		double D = det3(JtJ);
		if (std::fabs(D) < 1e-18)
			return;
		double s[3];
		for (int c = 0; c < 3; ++c)
		{
			double M[3][3];
			for (int a = 0; a < 3; ++a)
				for (int b = 0; b < 3; ++b)
					M[a][b] = (b == c) ? -Jtr[a] : JtJ[a][b];
			s[c] = det3(M) / D;
		}
		cx += s[0];
		cy += s[1];
		r += s[2];
		if (std::fabs(s[0]) + std::fabs(s[1]) + std::fabs(s[2]) < 1e-5)
			break;
	}
}

constexpr int kMinCovered = 8; // 15-degree sectors on the circle: 120 degrees in all
constexpr int kMinRun = 6;     // ... and 90 degrees in one piece
double circleTol(double r)
{
	return std::min(0.03, std::max(0.012, 0.06 * r));
}

//! evaluation of a circle on the points: inliers on the circle, points inside it (a stem is hollow
//! in a slice, a shrub is not), angular coverage
CircleFit evalCircle(const std::vector<Pt2>& pts, double cx, double cy, double r)
{
	CircleFit f;
	f.cx = cx;
	f.cy = cy;
	f.r = r;
	const double tol = circleTol(r);
	double ss = 0;
	size_t cnt = 0, inside = 0;
	int bins[24] = {0};
	for (const Pt2& q : pts)
	{
		const double dx = q.x - cx, dy = q.y - cy;
		if (std::fabs(dx) > r + tol || std::fabs(dy) > r + tol)
			continue;
		const double d = std::hypot(dx, dy);
		if (std::fabs(d - r) < tol)
		{
			ss += (d - r) * (d - r);
			++cnt;
			int bi = int(std::floor((std::atan2(dy, dx) + kPi) / (2 * kPi) * 24));
			++bins[std::min(23, std::max(0, bi))];
		}
		else if (d < r - 2 * tol)
			++inside;
	}
	// covered 15-degree sectors and the longest continuous arc (several separate stems on one big
	// "circle" cover separate sectors, a real stem a continuous arc)
	int covered = 0, run = 0, best = 0;
	for (int bb : bins)
		covered += bb >= 2 ? 1 : 0;
	for (int i = 0; i < 48; ++i)
	{
		run = bins[i % 24] >= 2 ? run + 1 : 0;
		best = std::max(best, std::min(run, 24));
	}
	f.rms = cnt ? std::sqrt(ss / double(cnt)) : 1;
	f.cov = covered * 15.0;
	f.inl = double(cnt);
	// inside: relative to the inliers (a shrub has as many points inside as on the "circle")
	const int minRun = r > 0.3 ? std::max(kMinRun, 8) : kMinRun;
	f.ok = cnt >= 10 && covered >= kMinCovered && best >= minRun && double(inside) <= 0.15 * double(cnt) + 2;
	return f;
}

//! up to maxCircles stems in a window of a slice: RANSAC with the second and third point near the
//! first one (stems among shrubs), score = points on the circle minus points inside it
void findCircles(std::vector<Pt2> pts, double maxR, uint32_t seed, int maxCircles, std::vector<CircleFit>& out)
{
	uint32_t s = seed * 2654435761u + 12345u;
	auto rnd = [&]() {
		s = s * 1664525u + 1013904223u;
		return s >> 8;
	};
	for (int found = 0; found < maxCircles; ++found)
	{
		const size_t m = pts.size();
		if (m < 10)
			return;
		double bestScore = 9;
		double bx = 0, by = 0, br = 0;
		std::vector<size_t> nb;
		for (int it = 0; it < 400; ++it)
		{
			const Pt2& a = pts[rnd() % m];
			// two more points near the first (tried at random): mostly within 0.45 m (stems up to ~1 m, a
			// stem next to a fence or a hedge), sometimes within 2 * maxR (the thickest stems)
			const double reach = (it % 5 == 4) ? 2 * maxR : std::min(0.45, 2 * maxR);
			const Pt2* bc[2] = {nullptr, nullptr};
			for (int t = 0, got = 0; t < 60 && got < 2; ++t)
			{
				const Pt2& q = pts[rnd() % m];
				const double d = std::hypot(q.x - a.x, q.y - a.y);
				if (d > 0.02 && d < reach && (got == 0 || std::hypot(q.x - bc[0]->x, q.y - bc[0]->y) > 0.02))
					bc[got++] = &q;
			}
			if (!bc[1])
				continue;
			const Pt2 &b = *bc[0], &c = *bc[1];
			double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
			if (std::fabs(d) < 1e-12)
				continue;
			double a2 = a.x * a.x + a.y * a.y, b2 = b.x * b.x + b.y * b.y, c2 = c.x * c.x + c.y * c.y;
			double ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
			double uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
			double r = std::hypot(a.x - ux, a.y - uy);
			if (r < 0.03 || r > maxR)
				continue;
			const double tol = circleTol(r);
			size_t cnt = 0, inside = 0;
			for (const Pt2& q : pts)
			{
				const double dx = q.x - ux, dy = q.y - uy;
				if (std::fabs(dx) > r + tol || std::fabs(dy) > r + tol)
					continue;
				const double dd = std::hypot(dx, dy);
				if (std::fabs(dd - r) < tol)
					++cnt;
				else if (dd < r - 2 * tol)
					++inside;
			}
			const double score = double(cnt) - 3.0 * double(inside);
			if (score > bestScore)
			{
				bestScore = score;
				bx = ux;
				by = uy;
				br = r;
			}
		}
		if (br <= 0)
			return;
		// refine on the inliers (twice)
		std::vector<Pt2> in;
		bool okR = true;
		for (int pass = 0; pass < 2 && okR; ++pass)
		{
			const double tol = circleTol(br);
			in.clear();
			for (const Pt2& q : pts)
				if (std::fabs(std::hypot(q.x - bx, q.y - by) - br) < 1.5 * tol)
					in.push_back(q);
			if (in.size() < 8)
			{
				okR = false;
				break;
			}
			refineCircle(in, bx, by, br);
			okR = br > 0.03 && br < maxR;
		}
		if (!okR)
			return;
		CircleFit f = evalCircle(pts, bx, by, br);
		if (!f.ok)
			return;
		out.push_back(f);
		// remove its points (on and inside the circle) and look for the next stem
		const double tol = circleTol(br);
		std::vector<Pt2> rest;
		for (const Pt2& q : pts)
			if (std::hypot(q.x - bx, q.y - by) > br + 1.5 * tol)
				rest.push_back(q);
		pts.swap(rest);
	}
}

struct DisjointSet
{
	std::vector<int> p;
	explicit DisjointSet(size_t n) : p(n) { std::iota(p.begin(), p.end(), 0); }
	int find(int a)
	{
		while (p[a] != a)
			a = p[a] = p[p[a]];
		return a;
	}
	void unite(int a, int b)
	{
		a = find(a);
		b = find(b);
		if (a != b)
			p[std::max(a, b)] = std::min(a, b);
	}
};

//! weighted line fit v = a + b*(h - hm)
void lineFit(const std::vector<double>& h, const std::vector<double>& v, const std::vector<double>& w, double hm, double& a, double& b)
{
	double sw = 0, sh = 0, sv = 0, shh = 0, shv = 0;
	for (size_t i = 0; i < h.size(); ++i)
	{
		double x = h[i] - hm;
		sw += w[i];
		sh += w[i] * x;
		sv += w[i] * v[i];
		shh += w[i] * x * x;
		shv += w[i] * x * v[i];
	}
	double D = sw * shh - sh * sh;
	if (sw <= 0)
	{
		a = b = 0;
		return;
	}
	if (std::fabs(D) < 1e-12)
	{
		a = sv / sw;
		b = 0;
		return;
	}
	b = (sw * shv - sh * sv) / D;
	a = (sv - b * sh) / sw;
}

//! stem from a chain of arcs
bool stemFromArcs(std::vector<Arc> arcs, const treeterrain::Raster& dtm, Stem& s)
{
	for (int pass = 0; pass < 2; ++pass)
	{
		if (arcs.size() < 3)
			return false;
		std::vector<double> h, X, Y, R, W;
		double hm = 0, sw = 0;
		for (const Arc& a : arcs)
		{
			double w = std::max(0.2, a.cov / 360.0) * std::max(0.2, a.inl);
			h.push_back(a.h);
			X.push_back(a.cx);
			Y.push_back(a.cy);
			R.push_back(a.r);
			W.push_back(w);
			hm += w * a.h;
			sw += w;
		}
		hm /= sw;
		double x0, bx, y0, by, r0, br;
		lineFit(h, X, W, hm, x0, bx);
		lineFit(h, Y, W, hm, y0, by);
		lineFit(h, R, W, hm, r0, br);
		// residuals
		std::vector<double> dc(arcs.size()), dr(arcs.size());
		double sc = 0, sr = 0;
		for (size_t i = 0; i < arcs.size(); ++i)
		{
			dc[i] = std::hypot(X[i] - (x0 + bx * (h[i] - hm)), Y[i] - (y0 + by * (h[i] - hm)));
			dr[i] = R[i] - (r0 + br * (h[i] - hm));
			sc += dc[i] * dc[i];
			sr += dr[i] * dr[i];
		}
		const double n = double(arcs.size());
		const double sigC = std::sqrt(sc / n), sigR = std::sqrt(sr / n);
		if (pass == 0)
		{
			// drop outlying circles (a branch, a neighbouring sapling) once
			std::vector<Arc> keep;
			for (size_t i = 0; i < arcs.size(); ++i)
				if (dc[i] <= 2.5 * sigC + 0.02 && std::fabs(dr[i]) <= 2.5 * sigR + 0.015)
					keep.push_back(arcs[i]);
			if (keep.size() < arcs.size() && keep.size() >= 3)
			{
				arcs.swap(keep);
				continue;
			}
		}
		// taper: radius may not grow with height, nor fall faster than 6 cm per metre
		double rMed;
		{
			std::vector<double> rs = R;
			std::nth_element(rs.begin(), rs.begin() + rs.size() / 2, rs.end());
			rMed = rs[rs.size() / 2];
		}
		double r13;
		if (br > 0.01 || br < -0.06 || h.size() < 4)
			r13 = rMed;
		else
			r13 = r0 + br * (1.3 - hm);
		if (!(r13 > 0.01))
			return false;
		s.ax = bx;
		s.ay = by;
		// base at the terrain (the axis meets the terrain; heights are above the local terrain)
		s.x = x0 - bx * hm;
		s.y = y0 - by * hm;
		s.z = dtm.valid() ? dtm.height(s.x, s.y) : 0;
		s.dbh = 2 * r13;
		s.dbhSigma = 2 * std::sqrt(sigR * sigR / n + 0.003 * 0.003);
		s.posSigma = std::sqrt(sigC * sigC / n + 0.005 * 0.005);
		s.tiltDeg = std::atan(std::hypot(bx, by)) * 180 / kPi;
		s.hFrom = 1e9;
		s.hTo = -1e9;
		double cov = 0, rmsRel = 0;
		std::vector<int> ks;
		for (const Arc& a : arcs)
		{
			s.hFrom = std::min(s.hFrom, a.h);
			s.hTo = std::max(s.hTo, a.h);
			cov += a.cov;
			rmsRel += a.rms / a.r;
			ks.push_back(a.k);
		}
		std::sort(ks.begin(), ks.end());
		s.slices = int(std::unique(ks.begin(), ks.end()) - ks.begin());
		s.coverage = cov / n;
		s.rmsRel = rmsRel / n;
		s.irregular = sigR > 0.15 * r13 + 0.005 || r13 > 0.6; // DBH over 1.2 m: a column, a planter, a kiosk?
		s.poleLike = s.rmsRel < 0.035 && std::fabs(br) < 0.004 && sigR < 0.004 && s.coverage > 200 && s.slices >= 5;
		return true;
	}
	return false;
}

} // namespace

std::string flagText(uint32_t f)
{
	std::string t;
	auto add = [&](uint32_t bit, const char* s) {
		if (f & bit)
		{
			if (!t.empty())
				t += ", ";
			t += s;
		}
	};
	add(F_STEM_MEASURED, "kmeň zmeraný");
	add(F_OWN_TOP, "vlastný vrchol");
	add(F_UNDER_CANOPY, "pod korunou suseda");
	add(F_HIDDEN_STEM, "kmeň nenájdený (poloha odhadnutá)");
	add(F_MULTI_STEM, "viackmeňový");
	add(F_POLE_LIKE, "stĺp?");
	add(F_STRUCTURE_LIKE, "rovné plochy (stavba?)");
	add(F_HEIGHT_INCOMPLETE, "pri okraji dát");
	add(F_DBH_IRREGULAR, "nepravidelný prierez");
	add(F_SMALL, "malý / mladý strom");
	add(F_STEM_PARTIAL, "kmeň zmeraný len vyššie");
	add(F_CHECK, "skontrolovať");
	return t;
}

std::string treesToCsv(const Result& r, const double o[3])
{
	std::ostringstream s;
	s.setf(std::ios::fixed);
	s << "ID;X;Y;Z;poloha_pm_cm;kmene;DBH_cm;DBH_pm_cm;obvod130_cm;vyska_m;koruna_m2;naklon_deg;skore;znacky\n";
	for (const Tree& t : r.trees)
	{
		double tilt = 0;
		for (int si : t.stems)
			tilt = std::max(tilt, r.stems[size_t(si)].tiltDeg);
		s.precision(3);
		s << t.id << ';' << t.x + o[0] << ';' << t.y + o[1] << ';' << t.z + o[2] << ';';
		s.precision(1);
		s << t.posSigma * 100 << ';' << t.stems.size() << ';';
		if (t.dbh > 0)
			s << t.dbh * 100 << ';' << t.dbhSigma * 100 << ';' << t.dbh * kPi * 100 << ';';
		else
			s << ";;;";
		s << t.height << ';' << t.crownArea << ';' << tilt << ';';
		s.precision(2);
		s << t.score << ';' << flagText(t.flags) << '\n';
	}
	return s.str();
}

Result detect(const float* xyz, size_t n, const Params& p, const Progress& progress)
{
	Result R;
	std::ostringstream log;
	log.setf(std::ios::fixed);
	log.precision(2);
	auto report = [&](const char* stage, double f) {
		if (progress && !progress(stage, f))
			throw CancelledEx{};
	};
	try
	{
		if (n == 0)
		{
			R.error = "empty cloud";
			return R;
		}
		// ------------------------------------------------------------------ 1. terrain
		report("Terén", 0);
		treeterrain::Params gp;
		gp.threads = p.threads;
		gp.useNormals = false;
		treeterrain::Result G;
		if (p.ground)
		{
			std::vector<float> gxyz;
			for (size_t i = 0; i < n; ++i)
				if (p.ground[i])
					gxyz.insert(gxyz.end(), xyz + 3 * i, xyz + 3 * i + 3);
			treeterrain::External ext;
			ext.xyz = gxyz.data();
			ext.n = gxyz.size() / 3;
			ext.alignHeight = false;
			G = treeterrain::classify(xyz, n, {}, gp, ext.n > 100 ? &ext : nullptr, [&](const char*, double f) {
				report("Terén", f);
				return true;
			});
		}
		else
			G = treeterrain::classify(xyz, n, {}, gp, nullptr, [&](const char*, double f) {
				report("Terén", f);
				return true;
			});
		if (!G.ok)
		{
			R.error = "terrain: " + G.error;
			return R;
		}
		const std::vector<float>& hag = G.hag;
		auto isGround = [&](size_t i) { return p.ground ? p.ground[i] != 0 : G.ground[i] != 0; };
		log << "Terén: " << G.groundCount << " bodov\n";

		if (p.grow)
		{
			std::vector<uint8_t> gr(n);
			for (size_t i = 0; i < n; ++i) gr[i] = isGround(i);
			treegrow::Params tp;
			tp.minHeight = p.minHeightNoStem;
			tp.minHeightStem = std::min(p.minHeightStem, p.minHeightNoStem);
			tp.threads = p.threads;
			const treegrow::Result T = treegrow::segment(xyz, n, hag.data(), gr.data(), tp, [&](const char* st, double f) { report(st, f); return true; });
			if (!T.ok) { R.error = T.error; R.cancelled = T.error == "cancelled"; return R; }
			log << T.log;
			report("Kmene stromov", 0.9);
			R.treeId = T.treeId;
			R.hag = hag;
			R.cls.assign(n, CLS_UNCLASSIFIED);
			const size_t K = T.trees.size();
			// points of the lowest 2.2 m of every tree near its base: DBH and foot
			std::vector<std::vector<uint32_t>> foot(K);
			std::vector<float> topH(K, 0.f);
			std::vector<std::map<std::pair<int, int>, int>> cells(K);
			R.trees.resize(K);
			for (size_t i = 0; i < n; ++i)
			{
				if (gr[i]) { R.cls[i] = CLS_GROUND; continue; }
				const int32_t t = T.treeId[i];
				if (t <= 0) { if (!T.structure[i] && hag[i] > 0.2f && hag[i] < 5.f) R.cls[i] = CLS_UNDERSTORY; continue; }
				R.cls[i] = CLS_CROWN;
				const size_t k = size_t(t - 1);
				++R.trees[k].points;
				if (hag[i] < 3.0f && T.trees[k].kind == treegrow::K_STEM && std::hypot(xyz[3 * i] - T.trees[k].x, xyz[3 * i + 1] - T.trees[k].y) < 1.0) foot[k].push_back(uint32_t(i));
			}
			for (size_t i = 0; i < n; ++i) if (T.treeId[i] > 0) ++cells[size_t(T.treeId[i] - 1)][{int(std::floor(xyz[3 * i] / 0.25)), int(std::floor(xyz[3 * i + 1] / 0.25))}];
			// slice by slice: the stem is followed from the foot up; every circle must continue the previous one
			std::vector<std::vector<Arc>> chain(K);
			std::vector<std::vector<std::vector<Arc>>> more(K); // further stems of a tree that forks below 1.3 m
			parallelIdx(K, p.threads, [&](size_t k) {
				if (T.trees[k].kind != treegrow::K_STEM) return;
				auto circles = [&](double h, double x, double y, double reach, uint32_t seed) {
					std::vector<Pt2> pts;
					for (uint32_t i : foot[k]) if (std::fabs(hag[i] - h) < 0.09 && std::hypot(xyz[3 * i] - x, xyz[3 * i + 1] - y) < reach) pts.push_back({double(xyz[3 * i]), double(xyz[3 * i + 1])});
					if (pts.size() > 1500) { std::vector<Pt2> t2; const size_t st = pts.size() / 1500 + 1; for (size_t q = 0; q < pts.size(); q += st) t2.push_back(pts[q]); pts.swap(t2); }
					std::vector<CircleFit> f;
					findCircles(pts, 0.6, uint32_t(k * 131) + seed, 4, f);
					return f;
				};
				auto arcOf = [](const CircleFit& c, int q, double h) { Arc a; a.k = q; a.h = h; a.cx = c.cx; a.cy = c.cy; a.r = c.r; a.cov = c.cov; a.rms = c.rms; a.inl = std::min(1.0, c.cov / 360.0); return a; };
				auto follow = [&](double px, double py, double pr, int from, int to, double reach, std::vector<Arc>& out) {
					for (int q = from; q != to; q += to > from ? 1 : -1)
					{
						const double h = 0.3 + 0.15 * q;
						const std::vector<CircleFit> f = circles(h, px, py, reach, uint32_t(q));
						const CircleFit* best = nullptr; double bd = pr > 0 ? std::min(0.35, 0.10 + pr) : 0.35;
						for (const CircleFit& c : f)
						{
							const double d = std::hypot(c.cx - px, c.cy - py) + (pr > 0 ? 1.5 * std::fabs(c.r - pr) : 0);
							if (d < bd && (pr <= 0 || c.r < 1.5 * pr + 0.02)) { bd = d; best = &c; }
						}
						if (!best) continue;
						out.push_back(arcOf(*best, q, h));
						px = best->cx; py = best->cy; pr = best->r;
					}
				};
				follow(T.trees[k].x, T.trees[k].y, 0, 0, 12, 0.75, chain[k]);
				if (chain[k].size() < 3) return;
				// other stems at breast height
				const int qb = 7; const double hb = 0.3 + 0.15 * qb;
				std::vector<std::vector<Arc>*> known{&chain[k]};
				auto at = [&](const std::vector<Arc>& c) { const Arc* b2 = &c[0]; for (const Arc& q : c) if (std::fabs(q.h - hb) < std::fabs(b2->h - hb)) b2 = &q; return *b2; };
				for (const CircleFit& c : circles(hb, T.trees[k].x, T.trees[k].y, 0.9, 77))
				{
					bool dup = c.r < 0.3 * at(chain[k]).r || c.r > 1.5 * at(chain[k]).r;
					auto same = [&](const std::vector<Arc>& q) { const Arc a = at(q); return std::hypot(a.cx - c.cx, a.cy - c.cy) < 0.8 * (a.r + c.r); };
					dup = dup || same(chain[k]);
					for (auto& q : more[k]) dup = dup || same(q);
					if (dup) continue;
					std::vector<Arc> down, up;
					follow(c.cx, c.cy, c.r, qb, 12, 0.5, up);
					follow(c.cx, c.cy, c.r, qb - 1, -1, 0.5, down);
					std::reverse(down.begin(), down.end());
					down.insert(down.end(), up.begin(), up.end());
					if (up.size() >= 3 && down.size() >= 6) more[k].push_back(down);
				}
			});
			R.stems.clear();
			size_t nd = 0, nc = 0, small = 0;
			for (size_t k = 0; k < K; ++k)
			{
				Tree& t = R.trees[k];
				const treegrow::Tree& g = T.trees[k];
				t.id = g.id;
				t.x = g.x; t.y = g.y; t.height = g.height; t.topX = g.x; t.topY = g.y;
				t.posSigma = g.kind == treegrow::K_STEM ? 0.10 : 0.5;
				t.crownArea = double(cells[k].size()) * 0.0625;
				t.flags = F_OWN_TOP;
				Stem st;
				if (g.kind != treegrow::K_STEM) t.flags |= F_HIDDEN_STEM;
				else if (chain[k].size() >= 3 && stemFromArcs(chain[k], G.dtm, st))
				{
					// foot: the lowest circle, not the axis extrapolated from above
					const Arc& lo = chain[k].front();
					st.x = lo.cx - st.ax * lo.h; st.y = lo.cy - st.ay * lo.h;
					if (std::hypot(st.x - lo.cx, st.y - lo.cy) > 0.15) { st.x = lo.cx; st.y = lo.cy; }
					t.x = st.x; t.y = st.y; t.posSigma = st.posSigma;
					t.dbh = st.dbh; t.dbhSigma = st.dbhSigma;
					t.flags |= F_STEM_MEASURED;
					if (st.irregular) t.flags |= F_DBH_IRREGULAR;
					st.tree = int(k);
					t.stems = {int(R.stems.size())};
					R.stems.push_back(st);
					++nd;
					for (auto& c : more[k])
					{
						Stem s2;
						if (!stemFromArcs(c, G.dtm, s2) || s2.tiltDeg > 35) continue;
						s2.tree = int(k);
						t.stems.push_back(int(R.stems.size()));
						R.stems.push_back(s2);
						// equivalent DBH, position = mean of the bases weighted by the cross-section
						const double A1 = t.dbh * t.dbh, A2 = s2.dbh * s2.dbh, d = std::sqrt(A1 + A2);
						t.dbhSigma = std::sqrt(std::pow(t.dbh * t.dbhSigma, 2) + std::pow(s2.dbh * s2.dbhSigma, 2)) / d;
						t.x = (t.x * A1 + s2.x * A2) / (A1 + A2); t.y = (t.y * A1 + s2.y * A2) / (A1 + A2);
						t.dbh = d;
						t.flags |= F_MULTI_STEM;
					}
				}
				else if (!foot[k].empty())
				{
					double sx = 0, sy = 0, m = 0;
					for (uint32_t i : foot[k]) if (hag[i] < 0.7f && std::hypot(xyz[3 * i] - g.x, xyz[3 * i + 1] - g.y) < 0.35) { sx += xyz[3 * i]; sy += xyz[3 * i + 1]; ++m; }
					if (m > 5) { t.x = sx / m; t.y = sy / m; }
				}
				t.z = G.dtm.valid() ? G.dtm.height(t.x, t.y) : 0;
				if ((t.dbh > 0 && t.dbh < p.minDbh) || (t.dbh <= 0 && t.height < 3.0)) { t.flags |= F_SMALL; ++small; }
				t.score = g.kind == treegrow::K_STEM ? (t.dbh > 0 ? 0.9 : 0.7) : 0.55;
				if (g.uncertain) t.score -= 0.25;
				if (t.flags & F_DBH_IRREGULAR) t.score -= 0.1;
				if (g.uncertain || t.score < 0.5) { t.flags |= F_CHECK; ++nc; }
			}
			for (size_t k = 0; k < K; ++k) if (!R.trees[k].stems.empty())
			{
				for (int si : R.trees[k].stems) { const Stem& st = R.stems[size_t(si)];
				for (uint32_t i : foot[k]) if (std::hypot(xyz[3 * i] - st.xAt(hag[i]), xyz[3 * i + 1] - st.yAt(hag[i])) < 0.5 * st.dbh + 0.05) R.cls[i] = CLS_STEM; }
			}
			log << "DBH zmerané pri " << nd << " stromoch, malé / mladé " << small << ", na kontrolu " << nc << "\n";
			report("Hotovo", 1);
			R.log = log.str();
			R.ok = true;
			return R;
		}

		// ------------------------------------------------------------------ 2. stems from below
		report("Kmene", 0);
		const int nSlices = std::max(1, int(std::floor((p.sliceTo - p.sliceFrom) / p.sliceStep + 1e-6)) + 1);
		std::vector<std::vector<uint32_t>> slicePts{size_t(nSlices)};
		for (size_t i = 0; i < n; ++i)
		{
			const double h = hag[i];
			if (!(h > p.sliceFrom - p.sliceThickness) || h > p.sliceTo + p.sliceThickness || isGround(i))
				continue;
			int k = int(std::lround((h - p.sliceFrom) / p.sliceStep));
			if (k < 0 || k >= nSlices || std::fabs(h - (p.sliceFrom + k * p.sliceStep)) > 0.5 * p.sliceThickness)
				continue;
			slicePts[size_t(k)].push_back(uint32_t(i));
		}
		std::vector<std::vector<Arc>> sliceArcs{size_t(nSlices)};
		std::atomic<int> slicesDone{0};
		parallelIdx(size_t(nSlices), p.threads, [&](size_t k) {
			const std::vector<uint32_t>& idx = slicePts[k];
			const double cs = 0.03;
			// cells
			std::vector<std::pair<uint64_t, uint32_t>> key(idx.size());
			for (size_t j = 0; j < idx.size(); ++j)
			{
				const float* P = xyz + 3 * size_t(idx[j]);
				uint64_t ix = uint64_t(int64_t(std::floor(P[0] / cs)) + (1 << 30)), iy = uint64_t(int64_t(std::floor(P[1] / cs)) + (1 << 30));
				key[j] = {(ix << 32) | iy, idx[j]};
			}
			std::sort(key.begin(), key.end());
			std::vector<uint64_t> cellKey;
			std::vector<size_t> cellStart;
			for (size_t j = 0; j < key.size(); ++j)
				if (j == 0 || key[j].first != key[j - 1].first)
				{
					cellKey.push_back(key[j].first);
					cellStart.push_back(j);
				}
			cellStart.push_back(key.size());
			std::unordered_map<uint64_t, int> cellOf;
			cellOf.reserve(cellKey.size() * 2);
			for (size_t c = 0; c < cellKey.size(); ++c)
				cellOf[cellKey[c]] = int(c);
			DisjointSet ds(cellKey.size());
			for (size_t c = 0; c < cellKey.size(); ++c)
			{
				const int64_t ix = int64_t(cellKey[c] >> 32), iy = int64_t(cellKey[c] & 0xffffffffu);
				for (int dx = -2; dx <= 2; ++dx)
					for (int dy = -2; dy <= 2; ++dy)
					{
						if (dx < 0 || (dx == 0 && dy <= 0))
							continue; // each pair once
						auto it = cellOf.find((uint64_t(ix + dx) << 32) | uint64_t(iy + dy));
						if (it != cellOf.end())
							ds.unite(int(c), it->second);
					}
			}
			std::unordered_map<int, std::vector<int>> comp;
			for (size_t c = 0; c < cellKey.size(); ++c)
				comp[ds.find(int(c))].push_back(int(c));
			std::vector<Arc> arcs;
			for (auto& cc : comp)
			{
				size_t cnt = 0;
				double mnx = 1e30, mny = 1e30, mxx = -1e30, mxy = -1e30;
				for (int c : cc.second)
				{
					cnt += cellStart[size_t(c) + 1] - cellStart[size_t(c)];
					const double x = double(int64_t(cellKey[size_t(c)] >> 32) - (1 << 30)) * cs, y = double(int64_t(cellKey[size_t(c)] & 0xffffffffu) - (1 << 30)) * cs;
					mnx = std::min(mnx, x);
					mxx = std::max(mxx, x);
					mny = std::min(mny, y);
					mxy = std::max(mxy, y);
				}
				if (cnt < 12)
					continue;
				std::vector<Pt2> all;
				all.reserve(cnt);
				for (int c : cc.second)
					for (size_t j = cellStart[size_t(c)]; j < cellStart[size_t(c) + 1]; ++j)
					{
						const float* P = xyz + 3 * size_t(key[j].second);
						all.push_back({double(P[0]), double(P[1])});
					}
				// windows: the whole cluster, or overlapping windows over a large one (stems among shrubs, a hedge)
				const double win = 1.6, step = 0.8;
				const int wx = std::max(1, int(std::ceil((mxx - mnx + cs - win) / step)) + 1), wy = std::max(1, int(std::ceil((mxy - mny + cs - win) / step)) + 1);
				for (int a = 0; a < wx; ++a)
					for (int b = 0; b < wy; ++b)
					{
						const double x0 = mnx + a * step, y0 = mny + b * step;
						std::vector<Pt2> pts;
						for (const Pt2& q : all)
							if ((wx == 1 || (q.x >= x0 && q.x < x0 + win)) && (wy == 1 || (q.y >= y0 && q.y < y0 + win)))
								pts.push_back(q);
						if (pts.size() < 12)
							continue;
						if (pts.size() > 700)
						{
							// thin evenly (keeps the shape)
							std::vector<Pt2> t;
							const double st = double(pts.size()) / 700.0;
							for (double f = 0; size_t(f) < pts.size(); f += st)
								t.push_back(pts[size_t(f)]);
							pts.swap(t);
						}
						std::vector<CircleFit> fits;
						findCircles(pts, p.maxStemRadius, uint32_t(cc.first) * 31u + uint32_t(a * 977 + b) + uint32_t(k) * 7919u, 3, fits);
						for (const CircleFit& f : fits)
						{
							Arc ar;
							ar.k = int(k);
							ar.h = p.sliceFrom + double(k) * p.sliceStep;
							ar.cx = f.cx;
							ar.cy = f.cy;
							ar.r = f.r;
							ar.cov = f.cov;
							ar.rms = f.rms;
							ar.inl = std::min(1.0, f.cov / 360.0);
							arcs.push_back(ar);
						}
					}
			}
			// the same stem found from overlapping windows: keep the better circle
			{
				std::sort(arcs.begin(), arcs.end(), [](const Arc& a, const Arc& b) { return a.cov * a.r > b.cov * b.r; });
				std::vector<Arc> keep;
				for (const Arc& a : arcs)
				{
					bool dup = false;
					for (const Arc& b : keep)
						if (std::hypot(a.cx - b.cx, a.cy - b.cy) < 0.5 * std::max(a.r, b.r) + 0.02)
						{
							dup = true;
							break;
						}
					if (!dup)
						keep.push_back(a);
				}
				arcs.swap(keep);
			}
			std::sort(arcs.begin(), arcs.end(), [](const Arc& a, const Arc& b) { return a.cx != b.cx ? a.cx < b.cx : a.cy < b.cy; });
			sliceArcs[k] = std::move(arcs);
			++slicesDone;
		});
		report("Kmene", 0.5);
		std::vector<Arc> arcs;
		std::vector<int> arcStart;
		for (auto& sa : sliceArcs)
		{
			arcStart.push_back(int(arcs.size()));
			arcs.insert(arcs.end(), sa.begin(), sa.end());
		}
		arcStart.push_back(int(arcs.size()));
		std::vector<std::vector<uint32_t>>().swap(slicePts);
		if (const char* dbg = std::getenv("TREESEG2_ARCS"))
		{
			FILE* fa = std::fopen(dbg, "w");
			for (const Arc& a : arcs)
				std::fprintf(fa, "%d %.3f %.4f %.4f %.4f %.0f %.4f\n", a.k, a.h, a.cx, a.cy, a.r, a.cov, a.rms);
			std::fclose(fa);
		}
		// link circles of different slices: mutual best match upwards / downwards
		const size_t A = arcs.size();
		std::vector<int> up(A, -1), down(A, -1);
		std::vector<double> upCost(A, 1e30), downCost(A, 1e30);
		for (size_t a = 0; a < A; ++a)
		{
			const Arc& u = arcs[a];
			for (int k = u.k + 1; k <= std::min(nSlices - 1, u.k + 3); ++k)
				for (int b = arcStart[size_t(k)]; b < arcStart[size_t(k) + 1]; ++b)
				{
					const Arc& v = arcs[size_t(b)];
					const double dh = v.h - u.h, d = std::hypot(v.cx - u.cx, v.cy - u.cy);
					const double dmax = 0.08 + 0.3 * dh + 0.15 * std::max(u.r, v.r);
					const double rr = v.r / u.r;
					if (d > dmax || ((rr < 0.65 || rr > 1.55) && std::fabs(v.r - u.r) > 0.03))
						continue;
					const double cost = d / dmax + 0.5 * (k - u.k - 1) + std::fabs(std::log(rr));
					if (cost < upCost[a])
					{
						upCost[a] = cost;
						up[a] = b;
					}
					if (cost < downCost[size_t(b)])
					{
						downCost[size_t(b)] = cost;
						down[size_t(b)] = int(a);
					}
				}
		}
		std::vector<std::vector<Arc>> chains;
		for (size_t a = 0; a < A; ++a)
		{
			const bool hasDown = down[a] >= 0 && up[size_t(down[a])] == int(a);
			if (hasDown)
				continue; // not the start of a chain
			std::vector<Arc> ch;
			for (int c = int(a); c >= 0;)
			{
				ch.push_back(arcs[size_t(c)]);
				int nx = up[size_t(c)];
				c = (nx >= 0 && down[size_t(nx)] == c) ? nx : -1;
			}
			if (ch.size() >= 2)
				chains.push_back(std::move(ch));
		}
		// chains split by an occlusion: same axis, disjoint height ranges -> one stem
		{
			DisjointSet ds(chains.size());
			for (size_t i = 0; i < chains.size(); ++i)
				for (size_t j = i + 1; j < chains.size(); ++j)
				{
					const Arc &ti = chains[i].back(), &bj = chains[j].front(), &tj = chains[j].back(), &bi = chains[i].front();
					const Arc* lo = nullptr;
					const Arc* hi = nullptr;
					if (ti.k < bj.k)
					{
						lo = &ti;
						hi = &bj;
					}
					else if (tj.k < bi.k)
					{
						lo = &tj;
						hi = &bi;
					}
					else
						continue;
					const double dh = hi->h - lo->h, d = std::hypot(hi->cx - lo->cx, hi->cy - lo->cy);
					if (dh <= 1.5 && d <= 0.06 + 0.2 * dh + 0.2 * std::max(lo->r, hi->r) && std::fabs(std::log(hi->r / lo->r)) < 0.4)
						ds.unite(int(i), int(j));
				}
			std::map<int, std::vector<Arc>> merged;
			for (size_t i = 0; i < chains.size(); ++i)
			{
				auto& m = merged[ds.find(int(i))];
				m.insert(m.end(), chains[i].begin(), chains[i].end());
			}
			for (auto& m : merged)
			{
				Stem s;
				if (stemFromArcs(m.second, G.dtm, s))
					R.stems.push_back(s);
			}
		}
		// the same stem twice (a chain broken at a buttress or a branch, a half circle seen from one
		// side next to the full one): axes closer than their radii -> keep the better measured one.
		// A thick "stem" seen only on a small arc is not believed at all.
		{
			std::vector<uint8_t> dup(R.stems.size(), 0);
			auto quality = [](const Stem& s) { return s.slices * s.coverage * (1.0 - std::min(0.9, s.rmsRel)); };
			for (size_t a = 0; a < R.stems.size(); ++a)
			{
				const Stem& s = R.stems[a];
				if (s.dbh > 0.6 && s.coverage < 180)
					dup[a] = 1;
			}
			for (size_t a = 0; a < R.stems.size(); ++a)
				for (size_t b = a + 1; b < R.stems.size(); ++b)
				{
					if (dup[a] || dup[b])
						continue;
					Stem &A_ = R.stems[a], &B_ = R.stems[b];
					const double h = std::max(1.3, std::max(std::min(A_.hFrom, B_.hFrom), 0.0));
					if (std::hypot(A_.xAt(h) - B_.xAt(h), A_.yAt(h) - B_.yAt(h)) >= 0.35 * (A_.dbh + B_.dbh))
						continue;
					const bool keepA = quality(A_) >= quality(B_);
					Stem& keep = keepA ? A_ : B_;
					const Stem& other = keepA ? B_ : A_;
					keep.hFrom = std::min(keep.hFrom, other.hFrom);
					keep.hTo = std::max(keep.hTo, other.hTo);
					dup[keepA ? b : a] = 1;
				}
			std::vector<Stem> keep;
			for (size_t a = 0; a < R.stems.size(); ++a)
				if (!dup[a])
					keep.push_back(R.stems[a]);
			if (keep.size() < R.stems.size())
				log << "Kmene nájdené dvakrát alebo nepravdepodobne hrubé: " << R.stems.size() - keep.size() << "\n";
			R.stems.swap(keep);
		}
		// a "stem" starting above the lower part of another stem, next to its axis, is a fork / a
		// leader above it (one stem, DBH below the fork), not a tree of its own
		{
			std::vector<uint8_t> branch(R.stems.size(), 0);
			for (size_t a = 0; a < R.stems.size(); ++a)
			{
				const Stem& s = R.stems[a];
				if (s.hFrom < 1.6)
					continue;
				for (size_t b = 0; b < R.stems.size(); ++b)
				{
					const Stem& o = R.stems[b];
					if (a == b || o.hFrom > s.hFrom - 0.5)
						continue;
					const double h = s.hFrom;
					if (std::hypot(s.xAt(h) - o.xAt(h), s.yAt(h) - o.yAt(h)) <= 0.5 * (s.dbh + o.dbh) + 0.35)
					{
						branch[a] = 1;
						break;
					}
				}
			}
			std::vector<Stem> keep;
			for (size_t a = 0; a < R.stems.size(); ++a)
				if (!branch[a])
					keep.push_back(R.stems[a]);
			if (keep.size() < R.stems.size())
				log << "Vidlice nad 1,3 m (časť kmeňa, nie strom): " << R.stems.size() - keep.size() << "\n";
			R.stems.swap(keep);
		}
		size_t thin = 0;
		for (const Stem& s : R.stems)
			thin += s.dbh < p.minDbh ? 1 : 0;
		log << "Kmene: " << A << " kružníc v " << nSlices << " rezoch, " << R.stems.size() << " kmeňov (" << thin << " tenších ako "
		    << p.minDbh * 100 << " cm)\n";
		report("Kmene", 1);

		// ------------------------------------------------------------------ 3. canopy height model, tops, crowns
		report("Koruny", 0);
		double mn[3] = {1e30, 1e30, 1e30}, mx[3] = {-1e30, -1e30, -1e30};
		for (size_t i = 0; i < n; ++i)
			for (int d = 0; d < 3; ++d)
			{
				mn[d] = std::min(mn[d], double(xyz[3 * i + d]));
				mx[d] = std::max(mx[d], double(xyz[3 * i + d]));
			}
		const double cell = p.chmCell;
		R.cell = cell;
		R.x0 = mn[0];
		R.y0 = mn[1];
		R.nx = int((mx[0] - mn[0]) / cell) + 1;
		R.ny = int((mx[1] - mn[1]) / cell) + 1;
		const int NX = R.nx, NY = R.ny;
		const size_t NC = size_t(NX) * size_t(NY);
		auto cellOf = [&](double x, double y) -> long {
			int i = int((x - R.x0) / cell), j = int((y - R.y0) / cell);
			if (i < 0 || j < 0 || i >= NX || j >= NY)
				return -1;
			return long(j) * NX + i;
		};
		std::vector<float> raw(NC, 0.f);
		std::vector<uint8_t> data(NC, 0);
		for (size_t i = 0; i < n; ++i)
		{
			long c = cellOf(xyz[3 * i], xyz[3 * i + 1]);
			if (c < 0)
				continue;
			data[size_t(c)] = 1;
			if (!isGround(i) && hag[i] > 0.3f)
				raw[size_t(c)] = std::max(raw[size_t(c)], hag[i]);
		}
		R.chm.assign(NC, 0.f);
		for (int j = 0; j < NY; ++j)
			for (int i = 0; i < NX; ++i)
			{
				double s = 0, w = 0;
				for (int dj = -1; dj <= 1; ++dj)
					for (int di = -1; di <= 1; ++di)
					{
						int a = i + di, b = j + dj;
						if (a < 0 || b < 0 || a >= NX || b >= NY)
							continue;
						const size_t c = size_t(b) * NX + size_t(a);
						if (!data[c])
							continue;
						double ww = (di ? 1 : 2) * (dj ? 1 : 2);
						s += ww * raw[c];
						w += ww;
					}
				R.chm[size_t(j) * NX + size_t(i)] = w > 0 ? float(s / w) : 0.f;
			}
		const std::vector<float>& S = R.chm;
		// tops: highest in a window growing with the height
		std::vector<int> tops;
		for (int j = 0; j < NY; ++j)
			for (int i = 0; i < NX; ++i)
			{
				const size_t c = size_t(j) * NX + size_t(i);
				const float h = S[c];
				if (h < p.minTreeHeight)
					continue;
				const double rad = std::min(4.0, std::max(1.0, 0.6 + 0.08 * h));
				const int rc = int(std::ceil(rad / cell));
				bool top = true;
				for (int dj = -rc; dj <= rc && top; ++dj)
					for (int di = -rc; di <= rc; ++di)
					{
						if (di * di + dj * dj > rc * rc || (!di && !dj))
							continue;
						int a = i + di, b = j + dj;
						if (a < 0 || b < 0 || a >= NX || b >= NY)
							continue;
						const size_t c2 = size_t(b) * NX + size_t(a);
						if (S[c2] > h || (S[c2] == h && c2 < c))
						{
							top = false;
							break;
						}
					}
				if (top)
					tops.push_back(int(c));
			}
		// watershed from the tops (highest first)
		R.region.assign(NC, -1);
		std::map<std::pair<int, int>, float> saddle;
		{
			using QE = std::pair<float, int>;
			std::priority_queue<QE> pq;
			for (size_t t = 0; t < tops.size(); ++t)
			{
				R.region[size_t(tops[t])] = int(t);
				pq.push({S[size_t(tops[t])], tops[t]});
			}
			while (!pq.empty())
			{
				const int c = pq.top().second;
				pq.pop();
				const int i = c % NX, j = c / NX, L = R.region[size_t(c)];
				for (int dj = -1; dj <= 1; ++dj)
					for (int di = -1; di <= 1; ++di)
					{
						int a = i + di, b = j + dj;
						if ((!di && !dj) || a < 0 || b < 0 || a >= NX || b >= NY)
							continue;
						const int c2 = b * NX + a;
						const int L2 = R.region[size_t(c2)];
						if (L2 >= 0)
						{
							if (L2 != L)
							{
								auto key = std::make_pair(std::min(L, L2), std::max(L, L2));
								float sv = std::min(S[size_t(c)], S[size_t(c2)]);
								auto it = saddle.find(key);
								if (it == saddle.end() || it->second < sv)
									saddle[key] = sv;
							}
							continue;
						}
						if (S[size_t(c2)] < 1.0f || S[size_t(c2)] > S[size_t(c)] + 0.15f)
							continue;
						R.region[size_t(c2)] = L;
						pq.push({S[size_t(c2)], c2});
					}
			}
		}
		const int NR = int(tops.size());
		// data boundary: cells farther than 1 m from any point (holes inside a sparse crown do not count)
		std::vector<uint8_t> near(NC, 0);
		{
			const int rc = std::max(1, int(std::round(1.0 / cell)));
			std::vector<uint8_t> tmp(NC, 0);
			for (int j = 0; j < NY; ++j)
				for (int i = 0; i < NX; ++i)
				{
					uint8_t v = 0;
					for (int d = -rc; d <= rc && !v; ++d)
						if (i + d >= 0 && i + d < NX)
							v = data[size_t(j) * NX + size_t(i + d)];
					tmp[size_t(j) * NX + size_t(i)] = v;
				}
			for (int j = 0; j < NY; ++j)
				for (int i = 0; i < NX; ++i)
				{
					uint8_t v = 0;
					for (int d = -rc; d <= rc && !v; ++d)
						if (j + d >= 0 && j + d < NY)
							v = tmp[size_t(j + d) * NX + size_t(i)];
					near[size_t(j) * NX + size_t(i)] = v;
				}
		}
		std::vector<double> regArea(size_t(NR), 0), topH(size_t(NR), 0);
		std::vector<uint8_t> regEdge(size_t(NR), 0);
		for (size_t c = 0; c < NC; ++c)
		{
			const int L = R.region[c];
			if (L < 0)
				continue;
			regArea[size_t(L)] += cell * cell;
			const int i = int(c % size_t(NX)), j = int(c / size_t(NX));
			if (i == 0 || j == 0 || i == NX - 1 || j == NY - 1)
				regEdge[size_t(L)] = 1;
			else
				for (int d = 0; d < 4; ++d)
				{
					const size_t c2 = c + (d == 0 ? 1 : d == 1 ? size_t(-1) : d == 2 ? size_t(NX) : size_t(-NX));
					if (!near[c2])
						regEdge[size_t(L)] = 1;
				}
		}
		for (int t = 0; t < NR; ++t)
			topH[size_t(t)] = S[size_t(tops[size_t(t)])];
		report("Koruny", 0.5);

		// planar surfaces in the crowns (walls, fences, roofs): planar 0.3 m voxels above 1.5 m
		std::vector<double> regPlanar(size_t(NR), 0), regVox(size_t(NR), 0);
		{
			struct Acc
			{
				int n = 0;
				float s[3] = {0, 0, 0}, ss[6] = {0, 0, 0, 0, 0, 0};
			};
			const double vs = 0.3;
			std::unordered_map<uint64_t, Acc> vox;
			vox.reserve(1 << 20);
			for (size_t i = 0; i < n; i += 2)
			{
				if (isGround(i) || hag[i] < 1.5f)
					continue;
				const float* P = xyz + 3 * i;
				const int64_t ix = int64_t(std::floor(P[0] / vs)), iy = int64_t(std::floor(P[1] / vs)), iz = int64_t(std::floor(P[2] / vs));
				const uint64_t k = (uint64_t(ix + (1 << 20)) << 42) | (uint64_t(iy + (1 << 20)) << 21) | uint64_t(iz + (1 << 20));
				Acc& a = vox[k];
				const float x = float(P[0] - (ix + 0.5) * vs), y = float(P[1] - (iy + 0.5) * vs), z = float(P[2] - (iz + 0.5) * vs);
				++a.n;
				a.s[0] += x;
				a.s[1] += y;
				a.s[2] += z;
				a.ss[0] += x * x;
				a.ss[1] += x * y;
				a.ss[2] += x * z;
				a.ss[3] += y * y;
				a.ss[4] += y * z;
				a.ss[5] += z * z;
			}
			for (auto& kv : vox)
			{
				const Acc& a = kv.second;
				if (a.n < 8)
					continue;
				const double ix = double(int64_t(kv.first >> 42) - (1 << 20)), iy = double(int64_t((kv.first >> 21) & 0x1fffff) - (1 << 20));
				const long c = cellOf((ix + 0.5) * vs, (iy + 0.5) * vs);
				if (c < 0 || R.region[size_t(c)] < 0)
					continue;
				const double m = a.n, mx_ = a.s[0] / m, my = a.s[1] / m, mz = a.s[2] / m;
				double C[3][3] = {{a.ss[0] / m - mx_ * mx_, a.ss[1] / m - mx_ * my, a.ss[2] / m - mx_ * mz}, {0, a.ss[3] / m - my * my, a.ss[4] / m - my * mz}, {0, 0, a.ss[5] / m - mz * mz}};
				C[1][0] = C[0][1];
				C[2][0] = C[0][2];
				C[2][1] = C[1][2];
				double w[3], V[3][3];
				slamnrm::eigenSym3(C, w, V);
				const int L = R.region[size_t(c)];
				regVox[size_t(L)] += 1;
				if (w[2] > 1e-9 && (w[1] - w[0]) / w[2] > 0.6 && w[0] < 0.0004)
					regPlanar[size_t(L)] += 1;
			}
		}
		std::vector<uint8_t> regStructure(size_t(NR), 0);
		for (int L = 0; L < NR; ++L)
			regStructure[size_t(L)] = regVox[size_t(L)] >= 10 && regPlanar[size_t(L)] > p.structureMax * regVox[size_t(L)];
		report("Koruny", 1);

		// ------------------------------------------------------------------ 4. pairing
		report("Párovanie", 0);
		auto regionNear = [&](double x, double y, double maxD) -> int {
			long c = cellOf(x, y);
			if (c >= 0 && R.region[size_t(c)] >= 0)
				return R.region[size_t(c)];
			const int rc = int(std::ceil(maxD / cell));
			int best = -1;
			double bd = 1e30;
			const int i0 = int((x - R.x0) / cell), j0 = int((y - R.y0) / cell);
			for (int dj = -rc; dj <= rc; ++dj)
				for (int di = -rc; di <= rc; ++di)
				{
					int a = i0 + di, b = j0 + dj;
					if (a < 0 || b < 0 || a >= NX || b >= NY)
						continue;
					const int L = R.region[size_t(b) * NX + size_t(a)];
					const double d = di * di + dj * dj;
					if (L >= 0 && d < bd && d <= rc * rc)
					{
						bd = d;
						best = L;
					}
				}
			return best;
		};
		// stems per region (thick enough to matter; the thinnest ones are shrubs)
		std::vector<std::vector<int>> regStems{size_t(NR)};
		std::vector<uint8_t> regShrubStem(size_t(NR), 0);
		std::vector<int> stemRegion(R.stems.size(), -1);
		for (size_t s = 0; s < R.stems.size(); ++s)
		{
			const Stem& st = R.stems[s];
			const int L = regionNear(st.xAt(st.hTo), st.yAt(st.hTo), 1.5);
			stemRegion[s] = L;
			if (L < 0)
				continue;
			if (st.dbh >= 0.7 * p.minDbh)
				regStems[size_t(L)].push_back(int(s));
			else
				regShrubStem[size_t(L)] = 1;
		}
		// a top without a stem joins a neighbouring crown with a stem when the valley between them is shallow
		DisjointSet regDs{size_t(NR)};
		for (int pass = 0; pass < 3; ++pass)
		{
			std::vector<uint8_t> hasStem(size_t(NR), 0);
			for (int L = 0; L < NR; ++L)
				if (!regStems[size_t(L)].empty())
					hasStem[size_t(regDs.find(L))] = 1;
			for (int L = 0; L < NR; ++L)
			{
				if (regDs.find(L) != L || hasStem[size_t(L)])
					continue;
				int best = -1;
				double bestRatio = p.crownSaddle;
				for (auto& kv : saddle)
				{
					int other = kv.first.first == L ? kv.first.second : kv.first.second == L ? kv.first.first : -1;
					if (other < 0)
						continue;
					const int ro = regDs.find(other);
					if (ro == L || !hasStem[size_t(ro)])
						continue;
					const double ratio = kv.second / std::min(topH[size_t(L)], topH[size_t(other)]);
					if (ratio >= bestRatio)
					{
						bestRatio = ratio;
						best = ro;
					}
				}
				if (best >= 0)
					regDs.unite(L, best);
			}
		}
		// final crowns
		std::map<int, std::vector<int>> crowns; // root -> regions
		for (int L = 0; L < NR; ++L)
			crowns[regDs.find(L)].push_back(L);

		std::vector<int> regionTreeOwner(size_t(NR), -1);
		for (auto& cr : crowns)
		{
			std::vector<int> stems;
			double area = 0, hMax = 0, tx = 0, ty = 0;
			bool structure = false, edge = false, shrub = false;
			for (int L : cr.second)
			{
				stems.insert(stems.end(), regStems[size_t(L)].begin(), regStems[size_t(L)].end());
				area += regArea[size_t(L)];
				structure = structure || regStructure[size_t(L)];
				edge = edge || regEdge[size_t(L)];
				shrub = shrub || regShrubStem[size_t(L)];
				if (topH[size_t(L)] > hMax)
				{
					hMax = topH[size_t(L)];
					const int c = tops[size_t(L)];
					tx = R.x0 + (c % NX + 0.5) * cell;
					ty = R.y0 + (c / NX + 0.5) * cell;
				}
			}
			auto newTree = [&](uint32_t flags) -> Tree& {
				R.trees.emplace_back();
				Tree& t = R.trees.back();
				t.flags = flags | (structure ? F_STRUCTURE_LIKE : 0u) | (edge ? F_HEIGHT_INCOMPLETE : 0u);
				t.height = hMax;
				t.topX = tx;
				t.topY = ty;
				t.crownArea = area;
				return t;
			};
			if (stems.empty())
			{
				// a top without a stem: a tree with a hidden stem, unless it looks like a structure or a shrub
				if (structure || area < 3.0)
					continue;
				if (shrub || hMax < std::max(p.minTreeHeight, p.hiddenMinHeight))
				{
					// low crown without a stem of tree size: shrubs, a thicket
					for (int L : cr.second)
						regShrubStem[size_t(L)] = 1;
					continue;
				}
				// ... and terrain seen near it (else the top is a far-away crown at the edge of the scan)
				bool terrainSeen = false;
				if (G.dtm.valid())
				{
					const double gc = G.dtm.cell;
					const int rc = int(std::ceil(5.0 / gc)), gi = int((tx - G.dtm.x0) / gc), gj = int((ty - G.dtm.y0) / gc);
					for (int dj = -rc; dj <= rc && !terrainSeen; ++dj)
						for (int di = -rc; di <= rc; ++di)
						{
							const int a = gi + di, b = gj + dj;
							if (a >= 0 && b >= 0 && a < G.dtm.nx && b < G.dtm.ny && di * di + dj * dj <= rc * rc &&
							    G.dtm.mask[size_t(b) * size_t(G.dtm.nx) + size_t(a)] == 2)
							{
								terrainSeen = true;
								break;
							}
						}
				}
				if (!terrainSeen)
					continue;
				Tree& t = newTree(F_HIDDEN_STEM | F_OWN_TOP | F_CHECK);
				t.x = tx;
				t.y = ty;
				t.z = G.dtm.valid() ? G.dtm.height(tx, ty) : 0;
				t.posSigma = std::sqrt(area / kPi) * 0.3; // a guess: the stem is somewhere under the top
				for (int L : cr.second)
					regionTreeOwner[size_t(L)] = int(R.trees.size()) - 1;
				continue;
			}
			// several stems in one crown: bases close together = one multi-stem tree, else separate trees
			DisjointSet sd(stems.size());
			for (size_t a = 0; a < stems.size(); ++a)
				for (size_t b = a + 1; b < stems.size(); ++b)
				{
					const Stem &A_ = R.stems[size_t(stems[a])], &B_ = R.stems[size_t(stems[b])];
					if (A_.hFrom >= 1.6 || B_.hFrom >= 1.6)
						continue; // a stem seen only higher up: its base is extrapolated, no grouping by it
					if (std::hypot(A_.x - B_.x, A_.y - B_.y) <= p.multiStemBase + 0.5 * (A_.dbh + B_.dbh) * 0.5)
						sd.unite(int(a), int(b));
				}
			std::map<int, std::vector<int>> groups;
			for (size_t a = 0; a < stems.size(); ++a)
				groups[sd.find(int(a))].push_back(stems[a]);
			// the group nearest to the top owns it
			int owner = -1;
			double od = 1e30;
			for (auto& g : groups)
				for (int s : g.second)
				{
					const Stem& st = R.stems[size_t(s)];
					const double d = std::hypot(st.xAt(st.hTo) - tx, st.yAt(st.hTo) - ty);
					if (d < od)
					{
						od = d;
						owner = g.first;
					}
				}
			for (auto& g : groups)
			{
				double sumD2 = 0, sumS2 = 0, wx = 0, wy = 0, wz = 0, w = 0, ps = 0;
				uint32_t fl = F_STEM_MEASURED;
				for (int s : g.second)
				{
					const Stem& st = R.stems[size_t(s)];
					sumD2 += st.dbh * st.dbh;
					sumS2 += st.dbh * st.dbh * st.dbhSigma * st.dbhSigma;
					const double ww = st.dbh * st.dbh;
					wx += ww * st.x;
					wy += ww * st.y;
					wz += ww * st.z;
					w += ww;
					ps = std::max(ps, st.posSigma);
					if (st.poleLike)
						fl |= F_POLE_LIKE;
					if (st.irregular)
						fl |= F_DBH_IRREGULAR;
					if (st.hFrom >= 1.6)
						fl |= F_STEM_PARTIAL;
				}
				const double dbh = std::sqrt(sumD2);
				if (dbh < p.minDbh)
					continue; // shrub layer
				fl |= g.first == owner ? F_OWN_TOP : F_UNDER_CANOPY;
				if (g.second.size() > 1)
					fl |= F_MULTI_STEM;
				Tree& t = newTree(fl);
				t.stems = g.second;
				t.dbh = dbh;
				t.dbhSigma = std::sqrt(sumS2) / dbh;
				t.x = wx / w;
				t.y = wy / w;
				t.z = wz / w;
				t.posSigma = ps;
				const int ti = int(R.trees.size()) - 1;
				for (int s : g.second)
					R.stems[size_t(s)].tree = ti;
				if (g.first == owner)
					for (int L : cr.second)
						regionTreeOwner[size_t(L)] = ti;
			}
		}
		// stems without any crown region (low trees, poles, a crown outside the data)
		for (size_t s = 0; s < R.stems.size(); ++s)
		{
			Stem& st = R.stems[s];
			if (st.tree >= 0 || stemRegion[s] >= 0 || st.dbh < p.minDbh)
				continue;
			R.trees.emplace_back();
			Tree& t = R.trees.back();
			t.flags = F_STEM_MEASURED | F_CHECK | (st.poleLike ? F_POLE_LIKE : 0u) | (st.irregular ? F_DBH_IRREGULAR : 0u);
			t.stems = {int(s)};
			t.dbh = st.dbh;
			t.dbhSigma = st.dbhSigma;
			t.x = st.x;
			t.y = st.y;
			t.z = st.z;
			t.posSigma = st.posSigma;
			st.tree = int(R.trees.size()) - 1;
		}
		report("Párovanie", 0.5);

		// ------------------------------------------------------------------ per point: coarse TreeID / TreeClass
		R.treeId.assign(n, 0);
		R.cls.assign(n, CLS_UNCLASSIFIED);
		// trees of each crown root (owner + trees under it) for the Voronoi split
		std::vector<std::vector<int>> rootTrees{size_t(NR)};
		for (size_t ti = 0; ti < R.trees.size(); ++ti)
			for (int s : R.trees[ti].stems)
				if (stemRegion[size_t(s)] >= 0)
				{
					auto& v = rootTrees[size_t(regDs.find(stemRegion[size_t(s)]))];
					if (std::find(v.begin(), v.end(), int(ti)) == v.end())
						v.push_back(int(ti));
				}
		for (int L = 0; L < NR; ++L)
			if (regionTreeOwner[size_t(L)] >= 0)
			{
				auto& v = rootTrees[size_t(regDs.find(L))];
				if (std::find(v.begin(), v.end(), regionTreeOwner[size_t(L)]) == v.end())
					v.push_back(regionTreeOwner[size_t(L)]);
			}
		// stem lookup grid (2 m)
		std::unordered_map<uint64_t, std::vector<int>> stemGrid;
		auto gkey = [](double x, double y) { return (uint64_t(int64_t(std::floor(x / 2)) + (1 << 30)) << 32) | uint64_t(int64_t(std::floor(y / 2)) + (1 << 30)); };
		for (size_t s = 0; s < R.stems.size(); ++s)
		{
			const Stem& st = R.stems[s];
			for (double h : {0.0, st.hTo + 1.0})
			{
				auto& v = stemGrid[gkey(st.xAt(h), st.yAt(h))];
				if (std::find(v.begin(), v.end(), int(s)) == v.end())
					v.push_back(int(s));
			}
		}
		// tree position in a crown with several trees: axis at 3 m (or the top for a hidden stem)
		auto treeXY = [&](int ti, double& x, double& y) {
			const Tree& t = R.trees[size_t(ti)];
			if (t.stems.empty())
			{
				x = t.topX;
				y = t.topY;
				return;
			}
			const Stem& st = R.stems[size_t(t.stems[0])];
			x = st.xAt(std::max(st.hTo, 3.0));
			y = st.yAt(std::max(st.hTo, 3.0));
		};
		std::vector<size_t> treePts(R.trees.size(), 0);
		std::vector<float> treeTop(R.trees.size(), 0.f);
		for (size_t i = 0; i < n; ++i)
		{
			if (isGround(i))
			{
				R.cls[i] = CLS_GROUND;
				continue;
			}
			const float h = hag[i];
			const float* P = xyz + 3 * i;
			// stem points: close to a stem axis, up to a little above the measured part
			int stemTree = -1;
			bool shrubStem = false;
			auto it = stemGrid.find(gkey(P[0], P[1]));
			if (it != stemGrid.end())
				for (int s : it->second)
				{
					const Stem& st = R.stems[size_t(s)];
					if (h > st.hTo + 1.0 || h < -0.2f)
						continue;
					const double r = 0.5 * st.dbh;
					if (std::hypot(P[0] - st.xAt(h), P[1] - st.yAt(h)) <= r + 0.06)
					{
						if (st.tree >= 0)
							stemTree = st.tree;
						else
							shrubStem = true;
						break;
					}
				}
			if (stemTree >= 0)
			{
				R.treeId[i] = stemTree + 1;
				R.cls[i] = CLS_STEM;
				++treePts[size_t(stemTree)];
				treeTop[size_t(stemTree)] = std::max(treeTop[size_t(stemTree)], h);
				continue;
			}
			if (shrubStem)
			{
				R.cls[i] = CLS_UNDERSTORY;
				continue;
			}
			if (h < 0.25f)
				continue;
			const long c = cellOf(P[0], P[1]);
			const int L = c >= 0 ? R.region[size_t(c)] : -1;
			if (L < 0)
				continue;
			const std::vector<int>& cand = rootTrees[size_t(regDs.find(L))];
			int ti = -1;
			if (cand.size() == 1)
				ti = cand[0];
			else if (cand.size() > 1)
			{
				double bd = 1e30;
				for (int t : cand)
				{
					double x, y;
					treeXY(t, x, y);
					const double d = std::hypot(P[0] - x, P[1] - y);
					if (d < bd)
					{
						bd = d;
						ti = t;
					}
				}
			}
			if (ti < 0)
			{
				if (regShrubStem[size_t(L)])
					R.cls[i] = CLS_UNDERSTORY;
				continue;
			}
			R.treeId[i] = ti + 1;
			R.cls[i] = CLS_CROWN;
			++treePts[size_t(ti)];
			treeTop[size_t(ti)] = std::max(treeTop[size_t(ti)], h);
		}
		R.hag = G.hag;

		// ------------------------------------------------------------------ 5. score, numbering
		std::vector<uint8_t> drop(R.trees.size(), 0);
		for (size_t ti = 0; ti < R.trees.size(); ++ti)
		{
			Tree& t = R.trees[ti];
			t.points = treePts[ti];
			if (!(t.flags & F_OWN_TOP) || t.height <= 0)
				t.height = treeTop[ti];
			double s = 0;
			if (t.flags & F_STEM_MEASURED)
			{
				double q = 0;
				for (int si : t.stems)
				{
					const Stem& st = R.stems[size_t(si)];
					q = std::max(q, std::min(1.0, st.slices / 6.0) * std::min(1.0, st.coverage / 240.0) * (1 - std::min(1.0, st.rmsRel / 0.25)));
				}
				s += 0.45 * q;
			}
			if (t.flags & F_HIDDEN_STEM)
				s += 0.25 * std::min(1.0, t.height / 10.0);
			else if (t.flags & F_OWN_TOP)
				s += 0.3;
			else if (t.flags & F_UNDER_CANOPY)
				s += 0.15;
			if (!(t.flags & F_STRUCTURE_LIKE))
				s += 0.15;
			if (t.flags & F_MULTI_STEM)
				s -= 0.05;
			if (t.flags & F_POLE_LIKE)
				s -= 0.3;
			if (t.flags & F_DBH_IRREGULAR)
				s -= 0.1;
			// height vs. DBH: a thick "stem" under a low crown is a column, a planter, a pole with a sign ...
			if (t.dbh > 0 && t.height < 2.0 + 8.0 * t.dbh)
			{
				s -= 0.25;
				t.flags |= F_CHECK;
				if ((t.flags & (F_STRUCTURE_LIKE | F_POLE_LIKE | F_DBH_IRREGULAR)) || t.height < 0.5 * (2.0 + 8.0 * t.dbh))
					drop[ti] = 1;
			}
			// a smooth cylinder among planar surfaces without a crown of its own: a pole, a lamp post
			if ((t.flags & F_POLE_LIKE) && (t.flags & F_STRUCTURE_LIKE) && (!(t.flags & F_OWN_TOP) || t.height < 8.0))
				drop[ti] = 1;
			t.score = std::max(0.0, std::min(1.0, s + 0.1));
			if (t.flags & F_STEM_PARTIAL)
				t.score = std::max(0.0, t.score - 0.15);
			if (t.score < 0.6 || (t.flags & (F_HIDDEN_STEM | F_POLE_LIKE | F_STRUCTURE_LIKE | F_DBH_IRREGULAR | F_STEM_PARTIAL)))
				t.flags |= F_CHECK;
		}
		// numbering by position (rows of 10 m from the north, west to east); point ids follow
		std::vector<int> order;
		size_t dropped = 0;
		for (size_t ti = 0; ti < R.trees.size(); ++ti)
			if (drop[ti])
				++dropped;
			else
				order.push_back(int(ti));
		std::sort(order.begin(), order.end(), [&](int a, int b) {
			const Tree &A_ = R.trees[size_t(a)], &B_ = R.trees[size_t(b)];
			const long ra = long(std::floor(-A_.y / 10)), rb = long(std::floor(-B_.y / 10));
			return ra != rb ? ra < rb : A_.x < B_.x;
		});
		std::vector<int> newIdx(R.trees.size(), -1);
		std::vector<Tree> sorted;
		for (size_t k = 0; k < order.size(); ++k)
		{
			newIdx[size_t(order[k])] = int(k);
			sorted.push_back(R.trees[size_t(order[k])]);
			sorted.back().id = int(k) + 1;
		}
		R.trees.swap(sorted);
		for (Stem& st : R.stems)
			if (st.tree >= 0)
				st.tree = newIdx[size_t(st.tree)];
		for (size_t i = 0; i < n; ++i)
			if (R.treeId[i] > 0)
			{
				R.treeId[i] = newIdx[size_t(R.treeId[i] - 1)] + 1; // 0 for a dropped one
				if (R.treeId[i] == 0)
					R.cls[i] = CLS_UNCLASSIFIED;
			}
		R.regionTree.assign(size_t(NR), -1);
		for (int L = 0; L < NR; ++L)
		{
			const auto& v = rootTrees[size_t(regDs.find(L))];
			if (regionTreeOwner[size_t(L)] >= 0)
				R.regionTree[size_t(L)] = newIdx[size_t(regionTreeOwner[size_t(L)])];
			if (R.regionTree[size_t(L)] < 0)
				for (int t : v)
					if (newIdx[size_t(t)] >= 0)
					{
						R.regionTree[size_t(L)] = newIdx[size_t(t)];
						break;
					}
		}

		size_t sure = 0, under = 0, hidden = 0, multi = 0, check = 0;
		for (const Tree& t : R.trees)
		{
			sure += (t.flags & F_STEM_MEASURED) && (t.flags & F_OWN_TOP) ? 1 : 0;
			under += (t.flags & F_UNDER_CANOPY) ? 1 : 0;
			hidden += (t.flags & F_HIDDEN_STEM) ? 1 : 0;
			multi += (t.flags & F_MULTI_STEM) ? 1 : 0;
			check += (t.flags & F_CHECK) ? 1 : 0;
		}
		log << "Koruny: " << NR << " vrcholov v CHM\n";
		if (dropped)
			log << "Vyradené (hrubý \"kmeň\" pod nízkou korunou, stĺp medzi rovnými plochami): " << dropped << "\n";
		log << "Stromy: " << R.trees.size() << " (kmeň + vrchol " << sure << ", pod korunou suseda " << under << ", kmeň nenájdený " << hidden
		    << ", viackmeňové " << multi << "), na kontrolu " << check << "\n";
		report("Párovanie", 1);
		R.log = log.str();
		R.ok = true;
	}
	catch (const CancelledEx&)
	{
		R.cancelled = true;
		R.error = "cancelled";
	}
	catch (const std::bad_alloc&)
	{
		R.error = "not enough memory";
	}
	return R;
}

} // namespace treeseg2
