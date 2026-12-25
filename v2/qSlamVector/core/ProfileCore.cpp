#include "ProfileCore.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>

namespace edgecore
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

inline double dot3(const Vertex& a, const Vertex& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Vertex sub3(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vertex add3(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vertex mul3(const Vertex& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
inline double norm3(const Vertex& a)
{
	return std::sqrt(dot3(a, a));
}
inline Vertex unit3(const Vertex& a)
{
	const double n = norm3(a);
	return n > 1e-12 ? mul3(a, 1.0 / n) : Vertex{1, 0, 0};
}

//! distance of (x, y) from segment p-q
double segDist(double x, double y, const std::array<double, 2>& p, const std::array<double, 2>& q)
{
	const double dx = q[0] - p[0], dy = q[1] - p[1], l2 = dx * dx + dy * dy;
	double t = l2 > 0 ? ((x - p[0]) * dx + (y - p[1]) * dy) / l2 : 0;
	t = std::max(0.0, std::min(1.0, t));
	return std::hypot(x - p[0] - t * dx, y - p[1] - t * dy);
}

struct Cost
{
	double sum = 0;
	size_t near = 0;
	double sq = 0;
};

Cost cost(const std::vector<SectionPt>& pts, const std::vector<std::array<double, 2>>& V, bool closed, double tol)
{
	const double T = 3 * tol, T2 = T * T;
	Cost c;
	const size_t ns = closed ? V.size() : V.size() - 1;
	// only points around the profile's box matter (the rest cost T2 each, a constant)
	double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
	for (const auto& v : V)
		x0 = std::min(x0, v[0]), x1 = std::max(x1, v[0]), y0 = std::min(y0, v[1]), y1 = std::max(y1, v[1]);
	for (const SectionPt& p : pts)
	{
		if (p.a < x0 - T || p.a > x1 + T || p.b < y0 - T || p.b > y1 + T)
		{
			c.sum += T2;
			continue;
		}
		double d = 1e300;
		for (size_t k = 0; k < ns; ++k)
			d = std::min(d, segDist(p.a, p.b, V[k], V[(k + 1) % V.size()]));
		if (d < T)
		{
			c.sum += d * d;
			if (d < tol)
				++c.near, c.sq += d * d;
		}
		else
			c.sum += T2;
	}
	return c;
}

//! share of the profile's length that has a point within tol (1 cm samples)
double coverage(const std::vector<SectionPt>& pts, const std::vector<std::array<double, 2>>& V, bool closed, double tol)
{
	const size_t ns = closed ? V.size() : V.size() - 1;
	size_t total = 0, seen = 0;
	const double lim = 1.5 * tol;
	for (size_t k = 0; k < ns; ++k)
	{
		const auto& p = V[k];
		const auto& q = V[(k + 1) % V.size()];
		const double L = std::hypot(q[0] - p[0], q[1] - p[1]);
		const int n = std::max(1, int(L / 0.01));
		for (int i = 0; i < n; ++i)
		{
			const double t = (i + 0.5) / n, x = p[0] + t * (q[0] - p[0]), y = p[1] + t * (q[1] - p[1]);
			++total;
			for (const SectionPt& s : pts)
				if (std::fabs(s.a - x) < lim && std::fabs(s.b - y) < lim && std::hypot(s.a - x, s.b - y) < lim)
				{
					++seen;
					break;
				}
		}
	}
	return total ? double(seen) / double(total) : 0;
}
} // namespace

// ------------------------------------------------------------------------------------- profile

std::vector<size_t> VecProfile::followed() const
{
	std::vector<size_t> out;
	for (size_t k = 0; k < v.size(); ++k)
		if (v[k].follow)
			out.push_back(k);
	if (out.empty() && !v.empty())
	{
		size_t best = 0;
		double bd = 1e300;
		for (size_t k = 0; k < v.size(); ++k)
		{
			const double d = std::hypot(v[k].x, v[k].y);
			if (d < bd)
				bd = d, best = k;
		}
		out.push_back(best);
	}
	return out;
}

VecProfile VecProfile::mirrored() const
{
	VecProfile m = *this;
	for (auto& q : m.v)
		q.x = -q.x;
	for (auto& g : m.groups)
	{
		const double a = -g.dxMax, b = -g.dxMin;
		g.dxMin = a, g.dxMax = b;
	}
	return m;
}

double VecProfile::extent() const
{
	double e = 0;
	for (const auto& q : v)
		e = std::max(e, std::max(std::fabs(q.x), std::fabs(q.y)));
	double gmax = 0;
	for (const auto& g : groups)
		gmax = std::max({gmax, std::fabs(g.dxMin), std::fabs(g.dxMax), std::fabs(g.dyMin), std::fabs(g.dyMax)});
	return e + gmax;
}

std::string vecProfileToText(const VecProfile& p)
{
	std::ostringstream o;
	o.precision(6);
	o << "SNVEC 1\n" << p.v.size() << ' ' << p.groups.size() << ' ' << int(p.closed) << '\n';
	for (const auto& q : p.v)
		o << q.x << ' ' << q.y << ' ' << int(q.follow) << ' ' << q.group << '\n';
	for (const auto& g : p.groups)
		o << g.dxMin << ' ' << g.dxMax << ' ' << g.dyMin << ' ' << g.dyMax << ' ' << (g.name.empty() ? std::string("-") : g.name) << '\n';
	return o.str();
}

bool vecProfileFromText(const std::string& s, VecProfile& out)
{
	std::istringstream in(s);
	std::string magic;
	int ver = 0;
	in >> magic >> ver;
	if (magic != "SNVEC" || ver != 1)
		return false;
	VecProfile p;
	size_t nv = 0, ng = 0;
	int closed = 0;
	in >> nv >> ng >> closed;
	if (!in || nv > 10000 || ng > 100)
		return false;
	p.closed = closed != 0;
	p.v.resize(nv);
	for (auto& q : p.v)
	{
		int f = 0;
		in >> q.x >> q.y >> f >> q.group;
		q.follow = f != 0;
	}
	p.groups.resize(ng);
	for (auto& g : p.groups)
	{
		in >> g.dxMin >> g.dxMax >> g.dyMin >> g.dyMax >> g.name;
		if (g.name == "-")
			g.name.clear();
	}
	if (!in)
		return false;
	for (auto& q : p.v)
		if (q.group < 0 || q.group > int(ng))
			q.group = 0;
	out = std::move(p);
	return true;
}

bool vecProfileFromDxf(const std::string& path, VecProfile& out, std::string& error)
{
	std::ifstream f(path);
	if (!f)
	{
		error = "cannot open";
		return false;
	}
	// group code / value pairs
	std::vector<std::pair<int, std::string>> G;
	std::string code, val;
	while (std::getline(f, code) && std::getline(f, val))
	{
		auto trim = [](std::string& s) {
			while (!s.empty() && (s.back() == '\r' || s.back() == ' ' || s.back() == '\t'))
				s.pop_back();
			size_t i = 0;
			while (i < s.size() && (s[i] == ' ' || s[i] == '\t'))
				++i;
			s = s.substr(i);
		};
		trim(code), trim(val);
		try
		{
			G.emplace_back(std::stoi(code), val);
		}
		catch (...)
		{
			error = "not a DXF (text) file";
			return false;
		}
	}
	std::vector<std::array<double, 2>> pts;
	bool closed = false;
	std::vector<std::array<double, 4>> segs; // LINE entities
	for (size_t i = 0; i < G.size(); ++i)
	{
		if (G[i].first != 0)
			continue;
		const std::string& e = G[i].second;
		if (e == "LWPOLYLINE" && pts.empty())
		{
			double x = 0;
			bool hasX = false;
			for (size_t k = i + 1; k < G.size() && G[k].first != 0; ++k)
			{
				if (G[k].first == 70)
					closed = (std::stoi(G[k].second) & 1) != 0;
				else if (G[k].first == 10)
					x = std::stod(G[k].second), hasX = true;
				else if (G[k].first == 20 && hasX)
					pts.push_back({x, std::stod(G[k].second)}), hasX = false;
			}
		}
		else if (e == "POLYLINE" && pts.empty())
		{
			for (size_t k = i + 1; k < G.size() && G[k].first != 0; ++k)
				if (G[k].first == 70)
					closed = (std::stoi(G[k].second) & 1) != 0;
			for (size_t k = i + 1; k < G.size(); ++k)
			{
				if (G[k].first != 0)
					continue;
				if (G[k].second == "SEQEND")
					break;
				if (G[k].second == "VERTEX")
				{
					double x = 0, y = 0;
					for (size_t m = k + 1; m < G.size() && G[m].first != 0; ++m)
						if (G[m].first == 10)
							x = std::stod(G[m].second);
						else if (G[m].first == 20)
							y = std::stod(G[m].second);
					pts.push_back({x, y});
				}
			}
		}
		else if (e == "LINE")
		{
			std::array<double, 4> s{0, 0, 0, 0};
			for (size_t k = i + 1; k < G.size() && G[k].first != 0; ++k)
				if (G[k].first == 10)
					s[0] = std::stod(G[k].second);
				else if (G[k].first == 20)
					s[1] = std::stod(G[k].second);
				else if (G[k].first == 11)
					s[2] = std::stod(G[k].second);
				else if (G[k].first == 21)
					s[3] = std::stod(G[k].second);
			segs.push_back(s);
		}
	}
	if (pts.empty() && !segs.empty())
	{
		// chain of LINEs: follow end to start
		std::vector<bool> used(segs.size(), false);
		pts.push_back({segs[0][0], segs[0][1]});
		pts.push_back({segs[0][2], segs[0][3]});
		used[0] = true;
		for (bool grew = true; grew;)
		{
			grew = false;
			for (size_t k = 0; k < segs.size(); ++k)
			{
				if (used[k])
					continue;
				const auto& e = pts.back();
				if (std::hypot(segs[k][0] - e[0], segs[k][1] - e[1]) < 1e-4)
					pts.push_back({segs[k][2], segs[k][3]}), used[k] = grew = true;
				else if (std::hypot(segs[k][2] - e[0], segs[k][3] - e[1]) < 1e-4)
					pts.push_back({segs[k][0], segs[k][1]}), used[k] = grew = true;
			}
		}
		if (pts.size() > 2 && std::hypot(pts.front()[0] - pts.back()[0], pts.front()[1] - pts.back()[1]) < 1e-4)
			pts.pop_back(), closed = true;
	}
	if (pts.size() < 2)
	{
		error = "no polyline in the DXF";
		return false;
	}
	// drawing units: a profile is under a few metres; larger numbers are millimetres
	double ext = 0;
	for (const auto& q : pts)
		ext = std::max(ext, std::max(std::fabs(q[0] - pts[0][0]), std::fabs(q[1] - pts[0][1])));
	const double s = ext > 20 ? 0.001 : 1.0;
	// origin: the lowest, then leftmost vertex
	size_t o = 0;
	for (size_t k = 1; k < pts.size(); ++k)
		if (pts[k][1] < pts[o][1] - 1e-9 || (std::fabs(pts[k][1] - pts[o][1]) < 1e-9 && pts[k][0] < pts[o][0]))
			o = k;
	VecProfile p;
	p.closed = closed;
	for (const auto& q : pts)
	{
		VecVertex v;
		v.x = (q[0] - pts[o][0]) * s;
		v.y = (q[1] - pts[o][1]) * s;
		p.v.push_back(v);
	}
	out = std::move(p);
	return true;
}

// ------------------------------------------------------------------------------------- fitting

std::vector<std::array<double, 2>> vecApply(const VecProfile& P, const VecFit& f)
{
	std::vector<std::array<double, 2>> V;
	V.reserve(P.v.size());
	for (const auto& q : P.v)
	{
		double x = q.x + f.da, y = q.y + f.db;
		if (q.group > 0 && size_t(q.group) <= f.gx.size())
			x += f.gx[size_t(q.group - 1)], y += f.gy[size_t(q.group - 1)];
		V.push_back({x, y});
	}
	return V;
}

VecFit fitVecProfile(const std::vector<SectionPt>& ptsIn, const VecProfile& P, const VecFit& init, double searchA, double searchB, double tol, bool grid)
{
	// only the points that the profile can reach, at most ~1500 of them (even thinning)
	std::vector<SectionPt> pts;
	{
		double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
		for (const auto& q : P.v)
			x0 = std::min(x0, q.x), x1 = std::max(x1, q.x), y0 = std::min(y0, q.y), y1 = std::max(y1, q.y);
		double gx0 = 0, gx1 = 0, gy0 = 0, gy1 = 0;
		for (const auto& g : P.groups)
			gx0 = std::min(gx0, g.dxMin), gx1 = std::max(gx1, g.dxMax), gy0 = std::min(gy0, g.dyMin), gy1 = std::max(gy1, g.dyMax);
		const double m = 3 * tol;
		x0 += init.da - searchA + gx0 - m, x1 += init.da + searchA + gx1 + m;
		y0 += init.db - searchB + gy0 - m, y1 += init.db + searchB + gy1 + m;
		for (const SectionPt& q : ptsIn)
			if (q.a >= x0 && q.a <= x1 && q.b >= y0 && q.b <= y1)
				pts.push_back(q);
		if (pts.size() > 1500)
		{
			const double st = double(pts.size()) / 1500.0;
			std::vector<SectionPt> t;
			for (double k = 0; k < double(pts.size()); k += st)
				t.push_back(pts[size_t(k)]);
			pts.swap(t);
		}
	}
	VecFit F = init;
	const size_t ng = P.groups.size();
	F.gx.resize(ng, 0.0), F.gy.resize(ng, 0.0);
	for (size_t g = 0; g < ng; ++g)
	{
		F.gx[g] = std::max(P.groups[g].dxMin, std::min(P.groups[g].dxMax, F.gx[g]));
		F.gy[g] = std::max(P.groups[g].dyMin, std::min(P.groups[g].dyMax, F.gy[g]));
	}
	if (P.v.size() < 2 || pts.size() < 5)
		return F;
	const double a0 = init.da, b0 = init.db;
	auto eval = [&](const VecFit& f) { return cost(pts, vecApply(P, f), P.closed, tol).sum; };
	double best = eval(F);
	if (grid)
	{
		// coarse grid of the shift (groups at their start values), then of every group alone
		const double st = std::max(0.01, std::min(searchA, searchB) / 15);
		VecFit g = F;
		for (double da = -searchA; da <= searchA + 1e-9; da += st)
			for (double db = -searchB; db <= searchB + 1e-9; db += st)
			{
				g.da = a0 + da, g.db = b0 + db;
				const double c = eval(g);
				if (c < best)
					best = c, F.da = g.da, F.db = g.db;
			}
		for (size_t k = 0; k < ng; ++k)
			for (int axis = 0; axis < 2; ++axis)
			{
				const double lo = axis ? P.groups[k].dyMin : P.groups[k].dxMin, hi = axis ? P.groups[k].dyMax : P.groups[k].dxMax;
				if (hi - lo < 1e-6)
					continue;
				VecFit h = F;
				for (double t = lo; t <= hi + 1e-9; t += std::max(0.005, (hi - lo) / 30))
				{
					(axis ? h.gy[k] : h.gx[k]) = t;
					const double c = eval(h);
					if (c < best)
						best = c, F = h;
				}
			}
	}
	// coordinate descent with halving steps
	double step = grid ? 0.01 : std::max(0.004, std::min(searchA, searchB) / 4);
	while (step > 0.0005)
	{
		bool improved = false;
		for (int k = 0; k < int(2 + 2 * ng); ++k)
		{
			double* x;
			double lo, hi;
			if (k == 0)
				x = &F.da, lo = a0 - searchA, hi = a0 + searchA;
			else if (k == 1)
				x = &F.db, lo = b0 - searchB, hi = b0 + searchB;
			else
			{
				const size_t g = size_t((k - 2) / 2);
				const bool yAxis = (k - 2) % 2 == 1;
				x = yAxis ? &F.gy[g] : &F.gx[g];
				lo = yAxis ? P.groups[g].dyMin : P.groups[g].dxMin;
				hi = yAxis ? P.groups[g].dyMax : P.groups[g].dxMax;
				if (hi - lo < 1e-6)
					continue;
			}
			for (double s : {step, -step})
			{
				const double old = *x;
				*x = std::max(lo, std::min(hi, old + s));
				const double c = eval(F);
				if (c < best - 1e-12)
				{
					best = c;
					improved = true;
					break;
				}
				*x = old;
			}
		}
		if (!improved)
			step *= 0.5;
	}
	const auto V = vecApply(P, F);
	const Cost c = cost(pts, V, P.closed, tol);
	F.near = c.near;
	F.rms = c.near ? std::sqrt(c.sq / double(c.near)) : 0;
	F.coverage = coverage(pts, V, P.closed, tol);
	F.ok = c.near >= 5;
	return F;
}

// ------------------------------------------------------------------------------------- tracing

namespace
{
struct Station
{
	Vertex o;
	VecFit fit;
};

//! frame of a section across `dir`: h across (horizontal), v up
void frameOf(const Vertex& dir, Vertex& h, Vertex& v)
{
	sectionFrame(dir, h, v);
}

std::vector<Station> follow(const PointSource& src, const VecProfile& P, const Vertex& start, const VecFit& startFit, const Vertex& dirIn, const VecTraceParams& p,
                            std::string& stop)
{
	std::vector<Station> out;
	Vertex o = start, t = unit3(dirIn);
	VecFit prev = startFit;
	const double half = P.extent() + p.search + 0.08;
	const double maxTurn = p.maxTurnDeg * kPi / 180.0;
	double len = 0, gap = 0;
	stop = "max length";
	while (len < p.maxLength)
	{
		const Vertex pred = add3(o, mul3(t, p.step));
		const std::vector<SectionPt> pts = sectionPoints(src, pred, t, half, p.slab);
		VecFit init = prev;
		init.da = 0, init.db = 0;
		const VecFit f = pts.size() >= 10 ? fitVecProfile(pts, P, init, p.search, p.search, p.tol, false) : VecFit{};
		len += p.step;
		if (f.ok && f.coverage >= p.minCoverage)
		{
			Vertex h, v;
			frameOf(t, h, v);
			const Vertex q = add3(pred, add3(mul3(h, f.da), mul3(v, f.db)));
			// direction: from the last confident station, turned at most maxTurn
			const Vertex nd = unit3(sub3(q, o));
			const double ang = std::acos(std::max(-1.0, std::min(1.0, dot3(nd, t))));
			if (gap == 0 && ang > maxTurn)
			{
				stop = "turn";
				break;
			}
			if (gap > 0 && !out.empty())
			{
				// bridged stations straight between the last good one and this one
				const Vertex s = out.back().o;
				const int nb = int(std::round(gap / p.step));
				for (int k = 1; k <= nb; ++k)
				{
					Station b;
					b.o = add3(s, mul3(sub3(q, s), double(k) / (nb + 1)));
					b.fit = prev;
					b.fit.coverage = 0;
					out.push_back(b);
				}
			}
			t = unit3(add3(mul3(t, 0.6), mul3(nd, 0.4)));
			o = q;
			prev = f;
			out.push_back({q, f});
			gap = 0;
		}
		else
		{
			gap += p.step;
			o = pred;
			if (gap > p.maxGap + 1e-9)
			{
				stop = pts.size() < 10 ? "no points" : "lost";
				break;
			}
		}
	}
	// a stretch bridged at the end is not kept: the line ends at the last fitted station
	return out;
}
} // namespace

VecTraceResult traceVecProfile(const PointSource& src, const VecProfile& Pin, const Vertex& a, const Vertex& b, bool both, const VecTraceParams& p)
{
	VecTraceResult R;
	if (Pin.v.size() < 2)
	{
		R.error = "profile has fewer than 2 vertices";
		return R;
	}
	const Vertex dir = unit3(sub3(b, a));
	// placement at b: the profile as drawn and mirrored, the better one
	const double half = Pin.extent() + p.placeSearch + 0.1;
	const std::vector<SectionPt> pts = sectionPoints(src, b, dir, half, 0.06);
	if (pts.size() < 20)
	{
		R.error = "no points";
		return R;
	}
	VecFit best;
	VecProfile P = Pin;
	double bestScore = -1;
	for (int m = 0; m < 2; ++m)
	{
		const VecProfile Q = m ? Pin.mirrored() : Pin;
		const VecFit f = fitVecProfile(pts, Q, VecFit{}, p.placeSearch, p.placeSearch, p.tol, true);
		const double score = f.coverage - 0.5 * f.rms / p.tol * 0.1;
		if (f.ok && score > bestScore)
			bestScore = score, best = f, P = Q, R.mirrored = m == 1;
	}
	R.placeCoverage = best.coverage;
	if (!best.ok || best.coverage < p.minCoverage)
	{
		R.error = "not found";
		return R;
	}
	Vertex h, v;
	frameOf(dir, h, v);
	const Vertex ob = add3(b, add3(mul3(h, best.da), mul3(v, best.db)));
	std::string stopF, stopB;
	std::vector<Station> F = follow(src, P, ob, best, dir, p, stopF);
	std::vector<Station> B;
	// fits of the mirrored profile (looking back) in the forward profile's terms: across flips
	auto toForward = [](VecFit f) {
		f.da = -f.da;
		for (double& g : f.gx)
			g = -g;
		return f;
	};
	// the clicked stretch a -> b: refit at a, and back from a when wanted
	{
		const VecProfile M = P.mirrored();
		const VecFit atA = toForward(best); // the same relation, seen from the other side
		const std::vector<SectionPt> pa = sectionPoints(src, a, mul3(dir, -1), half, 0.06);
		const VecFit fa = pa.size() >= 10 ? fitVecProfile(pa, M, atA, 0.1, 0.1, p.tol, false) : VecFit{};
		Vertex hb, vb;
		frameOf(mul3(dir, -1), hb, vb);
		if (fa.ok && fa.coverage >= p.minCoverage)
		{
			const Vertex oa = add3(a, add3(mul3(hb, fa.da), mul3(vb, fa.db)));
			if (both)
				B = follow(src, M, oa, fa, mul3(dir, -1), p, stopB);
			else
				stopB = "start";
			Station sa;
			sa.o = oa;
			sa.fit = fa;
			B.insert(B.begin(), sa);
		}
		else
			stopB = both ? "lost" : "start";
	}
	// stations in travel order: back (reversed), b, forward
	std::vector<Station> all;
	for (auto it = B.rbegin(); it != B.rend(); ++it)
	{
		Station s = *it;
		s.fit = toForward(s.fit);
		all.push_back(s);
	}
	{
		Station sb;
		sb.o = ob;
		sb.fit = best;
		all.push_back(sb);
	}
	all.insert(all.end(), F.begin(), F.end());
	R.stopA = stopB, R.stopB = stopF;
	// 3D lines along the followed vertices: the applied profile (groups) at each station, in the
	// frame of the local direction
	R.followed = P.followed();
	R.lines.assign(R.followed.size(), {});
	for (size_t k = 0; k < all.size(); ++k)
	{
		const Vertex d = unit3(sub3(all[std::min(all.size() - 1, k + 1)].o, all[k == 0 ? 0 : k - 1].o));
		Vertex hh, vv;
		frameOf(all.size() > 1 ? d : dir, hh, vv);
		VecFit shape = all[k].fit;
		shape.da = 0, shape.db = 0;
		const auto V = vecApply(P, shape);
		for (size_t f = 0; f < R.followed.size(); ++f)
		{
			// vertex relative to the origin; the origin's own group offset does not move the station
			const auto& q = V[R.followed[f]];
			R.lines[f].push_back(add3(all[k].o, add3(mul3(hh, q[0]), mul3(vv, q[1]))));
		}
		R.origin.push_back(all[k].o);
		R.rms.push_back(all[k].fit.rms);
		R.coverage.push_back(all[k].fit.coverage);
		R.groupDx.push_back(all[k].fit.gx);
		R.groupDy.push_back(all[k].fit.gy);
		if (k)
			R.length += norm3(sub3(all[k].o, all[k - 1].o));
	}
	R.ok = all.size() >= 2;
	if (!R.ok)
		R.error = "too short";
	return R;
}

} // namespace edgecore
