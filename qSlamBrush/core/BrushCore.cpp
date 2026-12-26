#include "BrushCore.h"

#include "TraceCore.h"
#include "TraceV2.h"
#include "WireNet.h"
#include "SymEigen3.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <thread>
#include <unordered_map>

namespace brush
{
namespace
{
using edgecore::TracePt;
//! internal: the free end of a surface (reported as K_EDGE)
constexpr int K_END = 100;
constexpr double kPi = 3.14159265358979323846;

Vertex sub(const Vertex& a, const Vertex& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vertex add(const Vertex& a, const Vertex& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vertex mul(const Vertex& a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
double dot(const Vertex& a, const Vertex& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vertex cross(const Vertex& a, const Vertex& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double norm(const Vertex& a) { return std::sqrt(dot(a, a)); }
Vertex unit(const Vertex& a)
{
	const double l = norm(a);
	return l > 1e-12 ? mul(a, 1.0 / l) : Vertex{1, 0, 0};
}
double dist(const Vertex& a, const Vertex& b) { return norm(sub(a, b)); }
double median(std::vector<double> v)
{
	if (v.empty())
		return 0;
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
	return v[v.size() / 2];
}
double lengthOf(const std::vector<Vertex>& p)
{
	double L = 0;
	for (size_t i = 1; i < p.size(); ++i)
		L += dist(p[i - 1], p[i]);
	return L;
}
double lineDist(const Vertex& p, const Vertex& c, const Vertex& d)
{
	const Vertex r = sub(p, c);
	return norm(sub(r, mul(d, dot(r, d))));
}
//! least-squares line of p[a..b]
void fitLine3(const std::vector<Vertex>& p, size_t a, size_t b, Vertex& c, Vertex& d)
{
	c = {0, 0, 0};
	const double n = double(b - a + 1);
	for (size_t i = a; i <= b; ++i)
		c = add(c, p[i]);
	c = mul(c, 1.0 / n);
	double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
	for (size_t i = a; i <= b; ++i)
	{
		const Vertex r = sub(p[i], c);
		for (size_t x = 0; x < 3; ++x)
			for (size_t y = 0; y < 3; ++y)
				A[x][y] += r[x] * r[y];
	}
	double w[3], V[3][3];
	slamnrm::eigenSym3(A, w, V);
	d = unit({V[0][2], V[1][2], V[2][2]});
	if (dot(d, sub(p[b], p[a])) < 0)
		d = mul(d, -1);
}

// ------------------------------------------------------------------------------- the stroke on the screen

//! the path of the stroke, by its length in pixels
struct Path
{
	std::vector<std::array<double, 2>> p;
	std::vector<double> s;
	double length = 0;
	explicit Path(const std::vector<std::array<double, 2>>& in)
	{
		for (const auto& q : in)
			if (p.empty() || std::hypot(q[0] - p.back()[0], q[1] - p.back()[1]) >= 1.0)
			{
				length += p.empty() ? 0.0 : std::hypot(q[0] - p.back()[0], q[1] - p.back()[1]);
				p.push_back(q);
				s.push_back(length);
			}
	}
	//! t = along the path (pixels), returns the distance from it; beyond an end t is outside 0..length
	double at(double x, double y, double& t) const
	{
		double best = 1e300;
		for (size_t i = 0; i + 1 < p.size(); ++i)
		{
			const double dx = p[i + 1][0] - p[i][0], dy = p[i + 1][1] - p[i][1], L = std::hypot(dx, dy);
			const double u = ((x - p[i][0]) * dx + (y - p[i][1]) * dy) / (L * L);
			const double c = std::clamp(u, i == 0 ? -1e9 : 0.0, i + 2 == p.size() ? 1e9 : 1.0);
			const double d = std::hypot(x - p[i][0] - c * dx, y - p[i][1] - c * dy);
			if (d < best)
				best = d, t = s[i] + c * L;
		}
		return best;
	}
};

struct VHit
{
	Vertex p;
	double t, u; //!< along (pixels), distance from the path / radius
};

//! the visible points of one connected surface under the stroke
struct Layer
{
	std::vector<VHit> hits;
	double coverage = 0;
	std::vector<Vertex> centre; //!< its course under the middle of the brush, one point per station
	std::vector<double> ct;     //!< along the stroke (pixels)
	double half = 0.1;          //!< (m) half width of the brush on it
};

struct CellKey
{
	size_t operator()(const std::array<int, 3>& k) const { return size_t(k[0]) * 73856093u ^ size_t(k[1]) * 19349663u ^ size_t(k[2]) * 83492791u; }
};

//! connected surfaces: hits closer than ~g are together
std::vector<std::vector<size_t>> connected(const std::vector<VHit>& H, double g)
{
	std::unordered_map<std::array<int, 3>, std::vector<size_t>, CellKey> cells;
	for (size_t i = 0; i < H.size(); ++i)
		cells[{int(std::floor(H[i].p[0] / g)), int(std::floor(H[i].p[1] / g)), int(std::floor(H[i].p[2] / g))}].push_back(i);
	std::unordered_map<std::array<int, 3>, char, CellKey> done;
	std::vector<std::vector<size_t>> out;
	for (const auto& c : cells)
	{
		if (done[c.first])
			continue;
		done[c.first] = 1;
		std::vector<std::array<int, 3>> todo = {c.first};
		std::vector<size_t> part;
		while (!todo.empty())
		{
			const std::array<int, 3> k = todo.back();
			todo.pop_back();
			const auto& in = cells[k];
			part.insert(part.end(), in.begin(), in.end());
			for (int x = -1; x <= 1; ++x)
				for (int y = -1; y <= 1; ++y)
					for (int z = -1; z <= 1; ++z)
					{
						const std::array<int, 3> n = {k[0] + x, k[1] + y, k[2] + z};
						if (cells.count(n) && !done[n])
							done[n] = 1, todo.push_back(n);
					}
		}
		out.push_back(std::move(part));
	}
	return out;
}

std::vector<Layer> layersOf(const std::vector<VHit>& H, double pathLen)
{
	std::vector<Layer> out;
	if (H.size() < 8)
		return out;
	// spacing of the hits: neighbours in the order they were read
	std::vector<double> sp;
	for (size_t i = 1; i < H.size(); ++i)
		sp.push_back(dist(H[i].p, H[i - 1].p));
	const double g = std::clamp(4.0 * median(sp), 0.12, 0.8);
	const int bins = 40;
	for (const auto& part : connected(H, g))
	{
		if (part.size() < 8)
			continue;
		std::array<char, 40> seen{};
		Layer L;
		for (size_t i : part)
		{
			L.hits.push_back(H[i]);
			seen[size_t(std::clamp(int(H[i].t / pathLen * bins), 0, bins - 1))] = 1;
		}
		L.coverage = double(std::accumulate(seen.begin(), seen.end(), 0)) / bins;
		out.push_back(std::move(L));
	}
	std::sort(out.begin(), out.end(), [](const Layer& a, const Layer& b) { return a.coverage > b.coverage; });
	// a surface behind things in front of it falls apart: its pieces are put together when they do not overlap
	for (size_t i = 0; i < out.size(); ++i)
		for (size_t j = i + 1; j < out.size();)
		{
			double a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
			for (const VHit& h : out[i].hits)
				a0 = std::min(a0, h.t), a1 = std::max(a1, h.t);
			for (const VHit& h : out[j].hits)
				b0 = std::min(b0, h.t), b1 = std::max(b1, h.t);
			if (out[j].coverage >= 0.05 && (b0 > a1 - 0.02 * pathLen || b1 < a0 + 0.02 * pathLen))
			{
				out[i].hits.insert(out[i].hits.end(), out[j].hits.begin(), out[j].hits.end());
				out[i].coverage += out[j].coverage;
				out.erase(out.begin() + std::ptrdiff_t(j));
			}
			else
				++j;
		}
	while (!out.empty() && (out.size() > 3 || out.back().coverage < 0.4))
		out.pop_back();
	return out;
}

//! course of a layer under the stroke
bool centreOf(Layer& L, double pathLen)
{
	const int bins = std::clamp(int(pathLen / 8), 6, 60);
	std::vector<std::vector<const VHit*>> B(static_cast<size_t>(bins));
	for (const VHit& h : L.hits)
		B[size_t(std::clamp(int(h.t / pathLen * bins), 0, bins - 1))].push_back(&h);
	std::vector<Vertex> c;
	std::vector<double> ct;
	for (const auto& b : B)
	{
		// the hits nearest to the path
		std::vector<const VHit*> s = b;
		if (s.empty())
			continue;
		std::sort(s.begin(), s.end(), [](const VHit* a, const VHit* q) { return a->u < q->u; });
		s.resize(std::max<size_t>(1, std::min(s.size(), std::max<size_t>(3, s.size() / 3))));
		std::array<std::vector<double>, 4> v;
		for (const VHit* h : s)
		{
			for (size_t k = 0; k < 3; ++k)
				v[k].push_back(h->p[k]);
			v[3].push_back(h->t);
		}
		c.push_back({median(v[0]), median(v[1]), median(v[2])});
		ct.push_back(median(v[3]));
	}
	if (c.size() < 4)
		return false;
	// smoothed: the hand is not steady and the hits jump over the relief of the line itself
	std::vector<Vertex> q = c;
	for (size_t i = 0; i < c.size(); ++i)
	{
		const size_t r = std::min({size_t(3), i, c.size() - 1 - i});
		Vertex m{0, 0, 0};
		for (size_t k = i - r; k <= i + r; ++k)
			m = add(m, c[k]);
		q[i] = mul(m, 1.0 / double(2 * r + 1));
	}
	L.centre = q, L.ct = ct;
	// the brush on the surface: how far the hits reach from the middle
	std::vector<double> w;
	for (const VHit& h : L.hits)
	{
		if (h.u < 0.75)
			continue;
		size_t k = 0;
		for (size_t i = 1; i < ct.size(); ++i)
			if (std::fabs(ct[i] - h.t) < std::fabs(ct[k] - h.t))
				k = i;
		const Vertex d = unit(sub(q[std::min(q.size() - 1, k + 1)], q[k ? k - 1 : 0]));
		w.push_back(lineDist(h.p, q[k], d));
	}
	L.half = std::clamp(w.empty() ? 0.1 : median(w) * 1.25, 0.05, 1.0);
	return lengthOf(q) > 1e-3;
}

// ------------------------------------------------------------------------------- stations along the stroke

struct Station
{
	Vertex c, t, h, v; //!< centre, along, across, up
	double s = 0;      //!< (m) along
};
struct SPt
{
	double a, b, s, i; //!< across, up, along, brightness
};

Vertex frameRef(const std::vector<Vertex>& line)
{
	const Vertex d = unit(sub(line.back(), line.front()));
	return std::fabs(d[2]) < 0.8 ? Vertex{0, 0, 1} : (std::fabs(d[0]) < std::fabs(d[1]) ? Vertex{1, 0, 0} : Vertex{0, 1, 0});
}
void setFrame(Station& S, const Vertex& dir, const Vertex& ref)
{
	S.t = unit(dir);
	S.v = unit(sub(ref, mul(S.t, dot(ref, S.t))));
	S.h = cross(S.t, S.v);
}

std::vector<Station> stationsAlong(const std::vector<Vertex>& line, double ds, const Vertex& ref, double span)
{
	std::vector<double> s(line.size(), 0);
	for (size_t i = 1; i < line.size(); ++i)
		s[i] = s[i - 1] + dist(line[i - 1], line[i]);
	const double L = s.back();
	auto at = [&](double x) {
		if (x <= 0)
			return line.front();
		if (x >= L)
			return line.back();
		size_t i = size_t(std::upper_bound(s.begin(), s.end(), x) - s.begin());
		i = std::clamp<size_t>(i, 1, line.size() - 1);
		const double d = s[i] - s[i - 1];
		return d > 1e-12 ? add(line[i - 1], mul(sub(line[i], line[i - 1]), (x - s[i - 1]) / d)) : line[i];
	};
	std::vector<Station> out;
	const int n = std::max(2, int(std::ceil(L / ds)));
	for (int k = 0; k <= n; ++k)
	{
		Station S;
		S.s = L * k / n;
		S.c = at(S.s);
		setFrame(S, sub(at(std::min(L, S.s + span)), at(std::max(0.0, S.s - span))), ref);
		out.push_back(S);
	}
	return out;
}

struct Section
{
	std::vector<SPt> p;
};
//! points of the section: +-A across, +-B up, +-slab along. bright = intensity, or the lightness of the colour
Section cut(const PointSource& src, const Station& S, double A, double B, double slab)
{
	Section out;
	std::vector<TracePt> q;
	src.query(S.c, std::sqrt(A * A + B * B + slab * slab), q);
	const bool inten = src.hasIntensity();
	for (const TracePt& p : q)
	{
		const Vertex r = {p.x - S.c[0], p.y - S.c[1], p.z - S.c[2]};
		const double s = dot(r, S.t);
		if (std::fabs(s) > slab)
			continue;
		const double a = dot(r, S.h), b = dot(r, S.v);
		if (std::fabs(a) > A || std::fabs(b) > B)
			continue;
		out.p.push_back({a, b, s, inten ? double(p.i) : 0.30 * p.r + 0.59 * p.g + 0.11 * p.b});
	}
	return out;
}

// ------------------------------------------------------------------------------- corners in a section

struct Cand
{
	double a = 0, b = 0;
	double score = 0;
	double r = 0;                                 //!< corner: radius it was measured with; stripe: width
	std::array<double, 2> d1{{1, 0}}, d2{{0, 1}}; //!< corner: directions of the two surfaces
	double x1 = 0, x2 = 0;                        //!< corner: how far they reach
	double base = 0, contrast = 0;                //!< stripe / boundary: brightness beside it, difference
	Vertex p{0, 0, 0};
};

struct Mom
{
	double n = 0, a = 0, b = 0, aa = 0, ab = 0, bb = 0;
	void put(double x, double y) { n += 1, a += x, b += y, aa += x * x, ab += x * y, bb += y * y; }
	Mom minus(const Mom& o) const { return {n - o.n, a - o.a, b - o.b, aa - o.aa, ab - o.ab, bb - o.bb}; }
	//! line: centroid, direction, sum of squared distances
	double line(double& ca, double& cb, double& ua, double& ub) const
	{
		ca = a / n, cb = b / n;
		const double A = aa - n * ca * ca, B = ab - n * ca * cb, C = bb - n * cb * cb;
		const double th = 0.5 * std::atan2(2 * B, A - C);
		ua = std::cos(th), ub = std::sin(th);
		return std::max(0.0, A * ub * ub - 2 * B * ua * ub + C * ua * ua);
	}
};

//! two surfaces meeting near (ga, gb) within the radius R
bool fitCorner(const std::vector<SPt>& all, double ga, double gb, double R, Cand& out)
{
	static thread_local std::vector<std::array<double, 2>> P;
	P.clear();
	for (const SPt& p : all)
	{
		const double x = p.a - ga, y = p.b - gb;
		if (x * x + y * y <= R * R)
			P.push_back({x, y});
	}
	if (P.size() < 16)
		return false;
	if (P.size() > 400)
	{
		const size_t k = P.size() / 300;
		size_t j = 0;
		for (size_t i = 0; i < P.size(); i += k)
			P[j++] = P[i];
		P.resize(j);
	}
	Mom all1;
	for (const auto& p : P)
		all1.put(p[0], p[1]);
	double ca, cb, ua, ub;
	const double rms1 = std::sqrt(all1.line(ca, cb, ua, ub) / all1.n);
	if (rms1 < std::max(0.005, 0.045 * R))
		return false; // flat
	// the best split by a line through the middle
	double best = 1e300;
	int bestDeg = 0;
	for (int deg = 0; deg < 180; deg += 10)
	{
		const double ux = std::cos(deg * kPi / 180), uy = std::sin(deg * kPi / 180);
		Mom m;
		for (const auto& p : P)
			if (p[0] * uy - p[1] * ux > 0)
				m.put(p[0], p[1]);
		const Mom o = all1.minus(m);
		if (m.n < 6 || o.n < 6)
			continue;
		double x1, x2, x3, x4;
		const double c = m.line(x1, x2, x3, x4) + o.line(x1, x2, x3, x4);
		if (c < best)
			best = c, bestDeg = deg;
	}
	if (best > 1e299)
		return false;
	std::vector<char> sel(P.size());
	{
		const double ux = std::cos(bestDeg * kPi / 180), uy = std::sin(bestDeg * kPi / 180);
		for (size_t i = 0; i < P.size(); ++i)
			sel[i] = P[i][0] * uy - P[i][1] * ux > 0 ? 0 : 1;
	}
	double L[2][4];
	double rms = 0, tol = 0;
	size_t in = 0;
	for (int it = 0; it < 6; ++it)
	{
		Mom m[2];
		for (size_t i = 0; i < P.size(); ++i)
			if (sel[i] < 2)
				m[size_t(sel[i])].put(P[i][0], P[i][1]);
		if (m[0].n < 6 || m[1].n < 6)
			return false;
		const double e = m[0].line(L[0][0], L[0][1], L[0][2], L[0][3]) + m[1].line(L[1][0], L[1][1], L[1][2], L[1][3]);
		in = size_t(m[0].n + m[1].n);
		rms = std::sqrt(e / double(in));
		if (it == 5)
			break;
		tol = it < 1 ? 1e9 : std::max(0.008, 2.5 * rms);
		for (size_t i = 0; i < P.size(); ++i)
		{
			double d[2];
			for (size_t k = 0; k < 2; ++k)
				d[k] = std::fabs((P[i][0] - L[k][0]) * L[k][3] - (P[i][1] - L[k][1]) * L[k][2]);
			sel[i] = std::min(d[0], d[1]) > tol ? 2 : (d[0] <= d[1] ? 0 : 1);
		}
	}
	const double share = double(in) / double(P.size());
	if (share < 0.7 || rms > 0.008 + 0.03 * R || rms > 0.55 * rms1)
		return false;
	const double den = L[0][2] * L[1][3] - L[0][3] * L[1][2];
	if (std::fabs(den) < std::sin(20 * kPi / 180))
		return false;
	const double s = ((L[1][0] - L[0][0]) * L[1][3] - (L[1][1] - L[0][1]) * L[1][2]) / den;
	const double xa = L[0][0] + s * L[0][2], xb = L[0][1] + s * L[0][3];
	if (std::hypot(xa, xb) > 0.5 * R)
		return false;
	double ext[2] = {0, 0};
	for (size_t k = 0; k < 2; ++k)
	{
		std::vector<double> t;
		for (size_t i = 0; i < P.size(); ++i)
			if (size_t(sel[i]) == k)
				t.push_back((P[i][0] - xa) * L[k][2] + (P[i][1] - xb) * L[k][3]);
		if (std::accumulate(t.begin(), t.end(), 0.0) < 0)
		{
			L[k][2] = -L[k][2], L[k][3] = -L[k][3];
			for (double& x : t)
				x = -x;
		}
		std::sort(t.begin(), t.end());
		// reaches away from the corner, begins at it, and does not run through it (a crossing, a T)
		ext[k] = t[size_t(0.95 * double(t.size() - 1))];
		if (ext[k] < 0.5 * R || t[size_t(0.05 * double(t.size() - 1))] > 0.4 * R || t[size_t(0.12 * double(t.size() - 1))] < -std::max(0.012, 0.15 * R))
			return false;
	}
	// a round thing (a pole, a pipe) is not a corner: a circle would explain the points as well
	{
		double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, sxz = 0, syz = 0, sz = 0, m = 0;
		for (size_t i = 0; i < P.size(); ++i)
			if (sel[i] < 2)
			{
				const double x = P[i][0], y = P[i][1], z = x * x + y * y;
				sx += x, sy += y, sz += z, sxx += x * x, sxy += x * y, syy += y * y, sxz += x * z, syz += y * z, m += 1;
			}
		const double A = sxx - sx * sx / m, B = sxy - sx * sy / m, C = syy - sy * sy / m, D = sxz - sx * sz / m, E = syz - sy * sz / m;
		const double det = A * C - B * B;
		if (std::fabs(det) > 1e-15)
		{
			const double cx = 0.5 * (D * C - E * B) / det, cy = 0.5 * (A * E - B * D) / det;
			const double rad = std::sqrt(std::max(0.0, sz / m - 2 * (cx * sx + cy * sy) / m + cx * cx + cy * cy));
			double e = 0;
			for (size_t i = 0; i < P.size(); ++i)
				if (sel[i] < 2)
				{
					const double q = std::hypot(P[i][0] - cx, P[i][1] - cy) - rad;
					e += q * q;
				}
			if (std::sqrt(e / m) < 1.1 * rms)
				return false;
		}
	}
	const double bend = 180 - std::acos(std::clamp(L[0][2] * L[1][2] + L[0][3] * L[1][3], -1.0, 1.0)) * 180 / kPi;
	if (bend < 22 || bend > 160)
		return false;
	out = Cand{};
	out.a = ga + xa, out.b = gb + xb;
	out.r = R;
	out.d1 = {L[0][2], L[0][3]}, out.d2 = {L[1][2], L[1][3]};
	out.x1 = ext[0], out.x2 = ext[1];
	out.score = std::min(1.0, bend / 50) * share * (1 - rms / rms1) * std::min(1.0, double(P.size()) / 40);
	return true;
}

const double kRadii[] = {0.05, 0.08, 0.13, 0.22};

//! a surface that ends here with nothing going on behind the end (the top of a wall seen from the street, eaves)
bool fitEnd(const std::vector<SPt>& all, double ga, double gb, Cand& out)
{
	const double R = 0.15, clear = 0.07;
	static thread_local std::vector<std::array<double, 2>> P;
	P.clear();
	for (const SPt& p : all)
		if (std::hypot(p.a - ga, p.b - gb) <= R)
			P.push_back({p.a - ga, p.b - gb});
	if (P.size() < 14)
		return false;
	std::vector<char> in(P.size(), 1);
	double ca = 0, cb = 0, ua = 1, ub = 0, rms = 0;
	for (int it = 0; it < 4; ++it)
	{
		Mom m;
		for (size_t i = 0; i < P.size(); ++i)
			if (in[i])
				m.put(P[i][0], P[i][1]);
		if (m.n < 10)
			return false;
		rms = std::sqrt(m.line(ca, cb, ua, ub) / m.n);
		const double tol = std::max(0.008, 2.0 * rms);
		for (size_t i = 0; i < P.size(); ++i)
			in[i] = std::fabs((P[i][0] - ca) * ub - (P[i][1] - cb) * ua) <= tol;
	}
	if (rms > 0.008)
		return false;
	std::vector<double> t;
	for (size_t i = 0; i < P.size(); ++i)
		if (in[i])
			t.push_back((P[i][0] - ca) * ua + (P[i][1] - cb) * ub);
	std::sort(t.begin(), t.end());
	// the end nearer to the seed
	double e0 = t.front(), e1 = t.back();
	const double s = -ca * ua - cb * ub; // the seed along the line
	double e = e1;
	if (std::fabs(e0 - s) < std::fabs(e1 - s))
		ua = -ua, ub = -ub, e = -e0;
	const double ea = ca + e * ua, eb = cb + e * ub;
	if (std::hypot(ea, eb) > 0.05)
		return false;
	// the surface is whole up to its end; behind it there is nothing (a rounded edge of a few cm may be there)
	std::array<char, 10> cell{};
	size_t beyond = 0, on = 0;
	for (const SPt& p : all)
	{
		const double x = p.a - ga - ea, y = p.b - gb - eb, d = std::hypot(x, y);
		if (d > R)
			continue;
		const double a = x * ua + y * ub;
		if (a > 0.0 && d > clear)
			++beyond;
		else if (std::fabs(x * ub - y * ua) < 0.012 && a <= 0)
			++on, cell[size_t(std::min(9, int(-a / R * 10)))] = 1;
		else if (d > clear && a > -clear)
			++beyond;
	}
	const int filled = std::accumulate(cell.begin(), cell.end(), 0);
	if (filled < 8 || on < 12 || double(beyond) > 0.03 * double(on))
		return false;
	out = Cand{};
	out.a = ga + ea, out.b = gb + eb;
	out.r = R;
	out.d1 = out.d2 = {-ua, -ub};
	out.score = 0.7 * (0.5 + 0.05 * filled) * std::min(1.0, double(on) / 25);
	return true;
}

std::vector<Cand> endsOf(const Section& S, double A, double B)
{
	std::vector<Cand> found;
	std::unordered_map<int64_t, char> cells;
	for (const SPt& p : S.p)
	{
		if (std::fabs(p.a) > A || std::fabs(p.b) > B)
			continue;
		char& c = cells[int64_t(std::floor(p.a / 0.03)) * 100003 + int64_t(std::floor(p.b / 0.03))];
		if (c)
			continue;
		c = 1;
		Cand e, f;
		if (!fitEnd(S.p, p.a, p.b, e) || !fitEnd(S.p, e.a, e.b, f) || std::fabs(f.a) > A || std::fabs(f.b) > B)
			continue;
		bool dup = false;
		for (const Cand& o : found)
			dup = dup || std::hypot(o.a - f.a, o.b - f.b) < 0.03;
		if (!dup)
			found.push_back(f);
	}
	return found;
}

//! every corner in the section within +-A across the middle
std::vector<Cand> cornersOf(const Section& S, double A, double B)
{
	std::vector<Cand> found;
	// one seed per 3 cm cell
	std::unordered_map<int64_t, char> cells;
	for (const SPt& p : S.p)
	{
		if (std::fabs(p.a) > A || std::fabs(p.b) > B)
			continue;
		const int64_t k = int64_t(std::floor(p.a / 0.03)) * 100003 + int64_t(std::floor(p.b / 0.03));
		if (cells[k])
			continue;
		cells[k] = 1;
		for (double r : kRadii)
		{
			Cand c;
			if (!fitCorner(S.p, p.a, p.b, r, c))
				continue;
			// again in the middle of the found corner: only a real one is found twice at the same place
			Cand d;
			if (!fitCorner(S.p, c.a, c.b, r, d) || std::hypot(d.a - c.a, d.b - c.b) > 0.25 * r)
				continue;
			if (std::fabs(d.a) <= A && std::fabs(d.b) <= B)
				found.push_back(d);
		}
	}
	// a larger neighbourhood tells more: it counts a little more
	auto rank = [](const Cand& c) { return c.score * (1 + 0.6 * c.r); };
	std::sort(found.begin(), found.end(), [&](const Cand& x, const Cand& y) { return rank(x) > rank(y); });
	std::vector<Cand> out;
	for (const Cand& c : found)
	{
		bool dup = false;
		for (const Cand& o : out)
			dup = dup || std::hypot(o.a - c.a, o.b - c.b) < 0.03;
		if (!dup)
			out.push_back(c);
		if (out.size() >= 14)
			break;
	}
	return out;
}

// ------------------------------------------------------------------------------- brightness across a section

struct Profile
{
	double a0 = 0;
	double cell = 0.01;
	std::vector<double> v, z; //!< brightness, height; NaN = no points
	std::vector<double> c1, c2; //!< running sums (value, count)
	double mean(double from, double to, double* cnt = nullptr) const
	{
		const int i0 = std::clamp(int(std::lround((from - a0) / cell)), 0, int(v.size())), i1 = std::clamp(int(std::lround((to - a0) / cell)), 0, int(v.size()));
		const double n = i1 > i0 ? c2[size_t(i1)] - c2[size_t(i0)] : 0;
		if (cnt)
			*cnt = i1 > i0 ? n / double(i1 - i0) : 0;
		return n > 0 ? (c1[size_t(i1)] - c1[size_t(i0)]) / n : 0;
	}
};
//! brightness and height of the flat surface across the section
Profile profileOf(const Section& S, double A)
{
	Profile R;
	R.a0 = -A;
	const size_t n = size_t(std::ceil(2 * A / R.cell));
	std::vector<std::vector<std::array<double, 2>>> bin(n);
	for (const SPt& p : S.p)
	{
		const int i = int(std::floor((p.a + A) / R.cell));
		if (i >= 0 && i < int(n))
			bin[size_t(i)].push_back({p.b, p.i});
	}
	R.v.assign(n, std::nan("")), R.z = R.v;
	for (size_t i = 0; i < n; ++i)
	{
		if (bin[i].empty())
			continue;
		std::vector<double> b, v;
		for (const auto& q : bin[i])
			b.push_back(q[0]);
		R.z[i] = median(b);
		for (const auto& q : bin[i])
			if (std::fabs(q[0] - R.z[i]) < 0.03)
				v.push_back(q[1]);
		if (!v.empty())
			R.v[i] = median(v);
	}
	R.c1.assign(n + 1, 0), R.c2 = R.c1;
	for (size_t i = 0; i < n; ++i)
	{
		const bool ok = std::isfinite(R.v[i]);
		R.c1[i + 1] = R.c1[i] + (ok ? R.v[i] : 0);
		R.c2[i + 1] = R.c2[i] + (ok ? 1 : 0);
	}
	return R;
}
double heightAt(const Profile& P, double a)
{
	std::vector<double> z;
	for (int k = -2; k <= 2; ++k)
	{
		const int i = int(std::floor((a - P.a0) / P.cell)) + k;
		if (i >= 0 && i < int(P.z.size()) && std::isfinite(P.z[size_t(i)]))
			z.push_back(P.z[size_t(i)]);
	}
	return z.empty() ? std::nan("") : median(z);
}
double roughness(const Profile& P, double from, double to)
{
	const double m = P.mean(from, to);
	double s = 0, n = 0;
	for (size_t i = 0; i < P.v.size(); ++i)
	{
		const double a = P.a0 + (double(i) + 0.5) * P.cell;
		if (a >= from && a < to && std::isfinite(P.v[i]))
			s += (P.v[i] - m) * (P.v[i] - m), n += 1;
	}
	return n > 1 ? std::sqrt(s / n) : 0;
}

// ------------------------------------------------------------------------------- a step between two surfaces

//! height of the ground across the section: every bin has the height of its lowest points
Profile groundOf(const Section& S, double A)
{
	Profile R;
	R.a0 = -A;
	R.cell = double(S.p.size()) < 3.0 * 2 * A / 0.01 ? 0.02 : 0.01; // a sparse cloud
	const size_t n = size_t(std::ceil(2 * A / R.cell));
	std::vector<std::vector<double>> bin(n);
	for (const SPt& p : S.p)
	{
		const int i = int(std::floor((p.a + A) / R.cell));
		if (i >= 0 && i < int(n))
			bin[size_t(i)].push_back(p.b);
	}
	R.z.assign(n, std::nan(""));
	for (size_t i = 0; i < n; ++i)
	{
		std::vector<double>& b = bin[i];
		if (b.empty())
			continue;
		std::sort(b.begin(), b.end());
		const double lo = b[b.size() / 20];
		b.erase(std::upper_bound(b.begin(), b.end(), lo + 0.03), b.end());
		R.z[i] = b[b.size() / 2];
	}
	return R;
}

//! every step of the ground within +-A: two nearly level surfaces, one higher than the other, with a short way
//! between them - upright as on a new kerb, or rounded as on an old one or a low border of a pavement
std::vector<Cand> stepsOf(const Section& S, double A, double minH, double maxH)
{
	const double wide = 0.24, narrow = 0.10;
	const Profile P = groundOf(S, A + wide + 0.10);
	const int n = int(P.z.size());
	std::vector<Mom> sum(size_t(n) + 1);
	for (int i = 0; i < n; ++i)
	{
		sum[size_t(i) + 1] = sum[size_t(i)];
		if (std::isfinite(P.z[size_t(i)]))
			sum[size_t(i) + 1].put(P.a0 + (i + 0.5) * P.cell, P.z[size_t(i)]);
	}
	struct Side
	{
		double z = 0, slope = 0, rms = 0;
	};
	// the level surface between two places, continued to `at`
	auto side = [&](double from, double to, double at, Side& o) {
		const int i0 = std::max(0, int(std::lround((from - P.a0) / P.cell))), i1 = std::min(n, int(std::lround((to - P.a0) / P.cell)));
		if (i1 - i0 < 5)
			return false;
		const Mom m = sum[size_t(i1)].minus(sum[size_t(i0)]);
		if (m.n < std::max(4.0, 0.6 * (i1 - i0)))
			return false;
		double ca, cb, ua, ub;
		const double e = m.line(ca, cb, ua, ub);
		if (std::fabs(ub) > 0.45 * std::fabs(ua))
			return false;
		o.slope = ub / ua, o.z = cb + o.slope * (at - ca), o.rms = std::sqrt(e / m.n);
		return o.rms < 0.012;
	};
	std::vector<Cand> found;
	for (double a = -A; a <= A; a += P.cell)
	{
		Cand best;
		for (double g : {0.015, 0.03, 0.05, 0.075})
			for (double r1 : {wide, narrow})
				for (double r2 : {wide, narrow})
				{
					Side l, r;
					if (!side(a - g - r1, a - g, a, l) || !side(a + g, a + g + r2, a, r) || std::fabs(l.slope - r.slope) > 0.25)
						continue;
					const double h = r.z - l.z, H = std::fabs(h);
					if (H < minH || H > maxH || H < 0.35 * g || H < 3.5 * (l.rms + r.rms) * 0.5)
						continue;
					const double q = H / (H + 1.5 * (l.rms + r.rms) + 0.25 * g + (r1 < wide ? 0.004 : 0) + (r2 < wide ? 0.004 : 0));
					if (q <= best.score)
						continue;
					// where the ground leaves the lower surface and comes to the upper one
					double x[3] = {0, 0, 0};
					bool ok[3] = {false, false, false};
					double pa = 0, pf = -1;
					const double level[3] = {0.12, 0.5, 0.88};
					bool any = false;
					for (int k = 0; k < n; ++k)
					{
						// from the lower side to the upper one
						const int i = h > 0 ? k : n - 1 - k;
						const double at = P.a0 + (i + 0.5) * P.cell;
						if (std::fabs(at - a) > g + 0.06 || !std::isfinite(P.z[size_t(i)]))
							continue;
						const double zl = l.z + l.slope * (at - a), zr = r.z + r.slope * (at - a), f = (P.z[size_t(i)] - (h > 0 ? zl : zr)) / std::max(0.01, std::fabs(zr - zl));
						for (int j = 0; j < 3; ++j)
							if (any && !ok[j] && pf < level[j] && f >= level[j])
								x[j] = pa + (at - pa) * (level[j] - pf) / std::max(1e-6, f - pf), ok[j] = true;
						pa = at, pf = f, any = true;
					}
					if (!ok[0] || !ok[1] || !ok[2])
						continue;
					const double w = (x[2] - x[0]) / 0.76; // signed, the whole way
					if (std::fabs(w) > 0.16 || std::fabs(w) > 0.05 + 2.2 * H || w * h < 0 || std::fabs(x[1] - a) > 0.03)
						continue;
					best = Cand{};
					best.score = q;
					best.r = H;
					best.contrast = h;
					best.a = x[1];
					best.x1 = x[1] - 0.5 * w, best.x2 = x[1] + 0.5 * w;
					best.d1 = {best.x1, h > 0 ? l.z + l.slope * (best.x1 - a) : r.z + r.slope * (best.x1 - a)};
					best.d2 = {best.x2, h > 0 ? r.z + r.slope * (best.x2 - a) : l.z + l.slope * (best.x2 - a)};
					best.b = 0.5 * (best.d1[1] + best.d2[1]);
				}
		if (best.score > 0)
			found.push_back(best);
	}
	std::sort(found.begin(), found.end(), [](const Cand& p, const Cand& q) { return p.score > q.score; });
	std::vector<Cand> out;
	for (const Cand& c : found)
	{
		bool dup = std::fabs(c.a) > A;
		for (const Cand& o : out)
			dup = dup || std::fabs(o.a - c.a) < 0.05;
		if (!dup)
			out.push_back(c);
		if (out.size() >= 5)
			break;
	}
	return out;
}

//! painted stripes: brighter than the surface on both sides of them. `width` 0 = any usual one
std::vector<Cand> stripesOf(const Profile& P, double A, double width)
{
	std::vector<Cand> found;
	static const double W[] = {0.08, 0.10, 0.12, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50};
	for (double w : W)
	{
		if (width > 0 && std::fabs(w - width) > 0.35 * width)
			continue;
		const double fl = 0.10; // the strips beside it
		for (double a = -A; a <= A; a += P.cell)
		{
			double n0, n1, n2;
			const double in = P.mean(a - 0.5 * w + 0.01, a + 0.5 * w - 0.01, &n0);
			const double l = P.mean(a - 0.5 * w - 0.02 - fl, a - 0.5 * w - 0.02, &n1), r = P.mean(a + 0.5 * w + 0.02, a + 0.5 * w + 0.02 + fl, &n2);
			if (n0 < 0.5 || n1 < 0.4 || n2 < 0.4)
				continue;
			const double side = std::max(l, r), con = in - side;
			if (con <= 0 || in < 1.25 * side + 1e-9)
				continue;
			const double nl = roughness(P, a - 0.5 * w - 0.02 - fl, a - 0.5 * w - 0.02), nr = roughness(P, a + 0.5 * w + 0.02, a + 0.5 * w + 0.02 + fl),
			             ni = roughness(P, a - 0.5 * w + 0.01, a + 0.5 * w - 0.01);
			const double noise = std::max({nl, nr, 0.5 * ni, 0.03 * in});
			const double q = con / noise;
			if (q < 2.5)
				continue;
			// flat: paint lies on the surface
			const double z0 = heightAt(P, a), z1 = heightAt(P, a - 0.5 * w - 0.05), z2 = heightAt(P, a + 0.5 * w + 0.05);
			if (!std::isfinite(z0) || !std::isfinite(z1) || !std::isfinite(z2) || std::fabs(z0 - 0.5 * (z1 + z2)) > 0.02 || std::fabs(z1 - z2) > 0.35 * (w + 0.1))
				continue;
			Cand c;
			c.a = a, c.b = z0, c.r = w;
			c.base = 0.5 * (l + r), c.contrast = in - c.base;
			c.score = std::min(1.0, q / 8) * std::min(1.0, (in / std::max(side, 1e-9) - 1) / 1.0) * (0.8 + 0.2 * std::min(1.0, w / 0.2));
			c.score *= 1 - 0.5 * std::fabs(l - r) / std::max(con + std::fabs(l - r), 1e-9);
			found.push_back(c);
		}
	}
	std::sort(found.begin(), found.end(), [](const Cand& x, const Cand& y) { return x.score > y.score; });
	std::vector<Cand> out;
	for (const Cand& c : found)
	{
		bool dup = false;
		for (const Cand& o : out)
			dup = dup || std::fabs(o.a - c.a) < 0.5 * (o.r + c.r);
		if (!dup)
			out.push_back(c);
		if (out.size() >= 6)
			break;
	}
	return out;
}

//! the exact middle and width: where the brightness passes the half between the paint and the surface
bool refineStripe(const Profile& P, Cand& c)
{
	const double half = c.base + 0.5 * c.contrast;
	auto smooth = [&](double a) { double n; const double m = P.mean(a - 0.015, a + 0.015, &n); return n > 0 ? m : std::nan(""); };
	double e[2];
	for (int k = 0; k < 2; ++k)
	{
		const double sg = k ? 1 : -1;
		double prev = smooth(c.a), x = 0;
		bool ok = false;
		for (x = P.cell; x < c.r + 0.10; x += P.cell)
		{
			const double v = smooth(c.a + sg * x);
			if (!std::isfinite(v))
				continue;
			if (std::isfinite(prev) && prev >= half && v < half)
			{
				x -= P.cell * (half - v) / std::max(1e-9, prev - v);
				ok = true;
				break;
			}
			prev = v;
		}
		if (!ok)
			return false;
		e[k] = c.a + sg * x;
	}
	if (e[1] - e[0] < 0.04 || e[1] - e[0] > 0.7)
		return false;
	c.a = 0.5 * (e[0] + e[1]);
	c.r = e[1] - e[0];
	const double z = heightAt(P, c.a);
	if (std::isfinite(z))
		c.b = z;
	return true;
}

//! the border of two surfaces: brightness steps and stays
std::vector<Cand> bordersOf(const Profile& P, double A)
{
	std::vector<Cand> found;
	const double w = 0.14;
	for (double a = -A; a <= A; a += P.cell)
	{
		double n1, n2;
		const double l = P.mean(a - 0.015 - w, a - 0.015, &n1), r = P.mean(a + 0.015, a + 0.015 + w, &n2);
		if (n1 < 0.6 || n2 < 0.6)
			continue;
		const double hi = std::max(l, r), lo = std::min(l, r);
		if (hi < 1.35 * lo + 1e-9)
			continue;
		const double noise = std::max({roughness(P, a - 0.015 - w, a - 0.015), roughness(P, a + 0.015, a + 0.015 + w), 0.03 * hi});
		const double q = (hi - lo) / noise;
		if (q < 2.5)
			continue;
		Cand c;
		c.a = a, c.b = heightAt(P, a);
		if (!std::isfinite(c.b))
			continue;
		c.base = lo, c.contrast = r - l;
		c.d1 = {r > l ? 1.0 : -1.0, 0};
		c.score = std::min(1.0, q / 8) * std::min(1.0, hi / std::max(lo, 1e-9) - 1);
		found.push_back(c);
	}
	std::sort(found.begin(), found.end(), [](const Cand& x, const Cand& y) { return x.score > y.score; });
	std::vector<Cand> out;
	for (const Cand& c : found)
	{
		bool dup = false;
		for (const Cand& o : out)
			dup = dup || std::fabs(o.a - c.a) < 0.10;
		if (!dup)
			out.push_back(c);
		if (out.size() >= 5)
			break;
	}
	return out;
}

// ------------------------------------------------------------------------------- linking along the stroke

struct Track
{
	std::vector<int> st;   //!< stations
	std::vector<Cand> c;
	double coverage = 0;   //!< share of the stations
	double score = 0;      //!< mean of the candidates
};

double turn(const std::array<double, 2>& a, const std::array<double, 2>& b) { return std::acos(std::clamp(a[0] * b[0] + a[1] * b[1], -1.0, 1.0)); }

//! how unlike two candidates are (0 = the same feature, > 1 = something else)
double unlike(const Cand& a, const Cand& b, int kind)
{
	if (kind == K_EDGE || kind == K_END)
	{
		const double s1 = std::max(turn(a.d1, b.d1), turn(a.d2, b.d2)), s2 = std::max(turn(a.d1, b.d2), turn(a.d2, b.d1));
		return std::min(s1, s2) / (35 * kPi / 180);
	}
	if (kind == K_MARKING)
		return std::fabs(std::log(a.r / b.r)) / 0.7;
	if (kind == K_KERB) // up or down on the same side, of a similar height
		return a.contrast * b.contrast > 0 ? std::fabs(a.r - b.r) / (0.02 + 0.5 * std::max(a.r, b.r)) : 9.0;
	return a.contrast * b.contrast > 0 ? 0.0 : 9.0;
}

//! the best chain of candidates from one end of the stroke to the other
Track link(const std::vector<Station>& S, const std::vector<std::vector<Cand>>& C, int kind, int maxSkip)
{
	struct Node
	{
		double v = 0;
		int pi = -1, pk = -1;
	};
	std::vector<std::vector<Node>> N(C.size());
	double best = 0;
	int bi = -1, bk = -1;
	for (size_t i = 0; i < C.size(); ++i)
	{
		N[i].resize(C[i].size());
		for (size_t k = 0; k < C[i].size(); ++k)
		{
			Node& n = N[i][k];
			n.v = C[i][k].score;
			for (int back = 1; back <= maxSkip && int(i) - back >= 0; ++back)
			{
				const size_t j = i - size_t(back);
				const double ds = S[i].s - S[j].s;
				for (size_t m = 0; m < C[j].size(); ++m)
				{
					const Vertex d = sub(C[i][k].p, C[j][m].p);
					const Vertex t = unit(add(S[i].t, S[j].t));
					const double side = norm(sub(d, mul(t, dot(d, t)))), room = 0.025 + 0.7 * std::min(ds, 0.6);
					if (side > room)
						continue;
					const double u = unlike(C[i][k], C[j][m], kind);
					if (u > 1)
						continue;
					const double v = N[j][m].v + C[i][k].score - 0.35 * side / room - 0.25 * u - 0.10 * std::min(back - 1, 6);
					if (v > n.v)
						n.v = v, n.pi = int(j), n.pk = int(m);
				}
			}
			if (n.v > best)
				best = n.v, bi = int(i), bk = int(k);
		}
	}
	Track T;
	while (bi >= 0)
	{
		T.st.push_back(bi);
		T.c.push_back(C[size_t(bi)][size_t(bk)]);
		const Node n = N[size_t(bi)][size_t(bk)];
		bi = n.pi, bk = n.pk;
	}
	std::reverse(T.st.begin(), T.st.end());
	std::reverse(T.c.begin(), T.c.end());
	T.coverage = double(T.st.size()) / double(std::max<size_t>(1, S.size()));
	for (const Cand& c : T.c)
		T.score += c.score / double(T.c.size());
	return T;
}

//! stations off their neighbours are dropped (a stone, a leaf, another edge taken for one station)
void dropOutliers(Track& T, double limit)
{
	for (int round = 0; round < 3; ++round)
	{
		const size_t n = T.c.size();
		if (n < 5)
			return;
		std::vector<double> e(n, 0);
		for (size_t i = 0; i < n; ++i)
		{
			// line through the neighbours without it
			std::vector<Vertex> q;
			for (size_t k = i >= 3 ? i - 3 : 0; k <= std::min(n - 1, i + 3); ++k)
				if (k != i)
					q.push_back(T.c[k].p);
			Vertex c, d;
			fitLine3(q, 0, q.size() - 1, c, d);
			e[i] = lineDist(T.c[i].p, c, d);
		}
		const double tol = std::max(limit, 4 * median(e));
		Track R = T;
		R.st.clear(), R.c.clear();
		for (size_t i = 0; i < n; ++i)
		{
			// a bend makes its neighbours look wrong too: only the worst one of a neighbourhood goes
			bool worst = e[i] > tol;
			for (size_t k = i >= 2 ? i - 2 : 0; worst && k <= std::min(n - 1, i + 2); ++k)
				worst = e[k] <= e[i];
			if (!worst)
				R.st.push_back(T.st[i]), R.c.push_back(T.c[i]);
		}
		if (R.c.size() == n)
			return;
		T.st = R.st, T.c = R.c;
	}
}

std::vector<Vertex> pointsOf(const Track& T)
{
	std::vector<Vertex> p;
	for (const Cand& c : T.c)
		p.push_back(c.p);
	return p;
}

struct Context
{
	const PointSource& src;
	const Stroke& stroke;
	const Path& path;
	const Params& prm;
	//! inside of the brush (a little more than what was seen: the hand is not exact)
	bool under(const Vertex& p, double* u = nullptr, double* t = nullptr, double room = 1.15) const
	{
		double x, y, tt = 0;
		if (!stroke.project(p, x, y))
			return false;
		const double d = path.at(x, y, tt) / stroke.radiusPx;
		if (u)
			*u = d;
		if (t)
			*t = tt;
		return d <= room && tt >= -stroke.radiusPx && tt <= path.length + stroke.radiusPx;
	}
	//! how central a line is under the brush: 1 in the middle, 0.6 at its border
	double central(const std::vector<Vertex>& p) const
	{
		std::vector<double> u;
		for (const Vertex& q : p)
		{
			double x;
			if (under(q, &x, nullptr, 9))
				u.push_back(std::min(1.0, x));
		}
		return 1 - 0.4 * median(u);
	}
};

//! a grid of the visible points: a candidate has to be on a surface that is seen, not behind it
struct Seen
{
	double g = 0.1;
	std::unordered_map<std::array<int, 3>, char, CellKey> cell;
	Seen(const std::vector<VHit>& H, double grid)
	    : g(grid)
	{
		for (const VHit& h : H)
			cell[{int(std::floor(h.p[0] / g)), int(std::floor(h.p[1] / g)), int(std::floor(h.p[2] / g))}] = 1;
	}
	bool near_(const Vertex& p) const
	{
		const int x = int(std::floor(p[0] / g)), y = int(std::floor(p[1] / g)), z = int(std::floor(p[2] / g));
		for (int i = -1; i <= 1; ++i)
			for (int j = -1; j <= 1; ++j)
				for (int k = -1; k <= 1; ++k)
					if (cell.count({x + i, y + j, z + k}))
						return true;
		return false;
	}
};

//! the track measured again: the sections now stand across the line itself and are longer along it
Track remeasure(const Context& X, const std::vector<Station>& S, const Track& T, int kind, double ds, const Vertex& ref, std::vector<Station>& out)
{
	out.clear();
	Track R;
	const size_t n = T.c.size();
	const std::vector<Vertex> P = pointsOf(T);
	// the usual size of the corner / width of the stripe
	std::vector<double> rs;
	for (const Cand& c : T.c)
		rs.push_back(c.r);
	const double r0 = median(rs);
	const double slab = std::clamp(0.5 * ds, 0.03, 0.10);
	for (size_t i = 0; i < n; ++i)
	{
		// direction from the neighbours within ~0.5 m
		size_t a = i, b = i;
		while (a > 0 && (i - a < 2 || dist(P[a - 1], P[i]) < 0.5) && dist(P[a - 1], P[i]) < 2.0)
			--a;
		while (b + 1 < n && (b - i < 2 || dist(P[b + 1], P[i]) < 0.5) && dist(P[b + 1], P[i]) < 2.0)
			++b;
		if (a == b)
			continue;
		Vertex c, d;
		fitLine3(P, a, b, c, d);
		Station Q = S[size_t(T.st[i])];
		const Vertex on = add(c, mul(d, dot(sub(P[i], c), d)));
		Q.c = lineDist(P[i], c, d) < 0.03 ? on : P[i];
		if (dot(d, Q.t) < 0)
			d = mul(d, -1);
		setFrame(Q, d, ref);
		Cand best;
		bool ok = false;
		if (kind == K_END)
			ok = fitEnd(cut(X.src, Q, 0.25, 0.25, slab).p, 0, 0, best) && std::hypot(best.a, best.b) < 0.05 && unlike(best, T.c[i], kind) < 1;
		else if (kind == K_KERB)
		{
			for (const Cand& e : stepsOf(cut(X.src, Q, 0.45, 0.45, slab), 0.06, 0.7 * X.prm.minKerb, X.prm.maxKerb))
				if (unlike(e, T.c[i], kind) < 1.2 && (!ok || std::fabs(e.a) < std::fabs(best.a)))
					best = e, ok = true;
		}
		else if (kind == K_EDGE)
		{
			const Section C = cut(X.src, Q, 0.30, 0.30, slab);
			Cand e;
			for (double r : {r0, T.c[i].r})
			{
				ok = fitCorner(C.p, 0, 0, r, e) && std::hypot(e.a, e.b) < 0.05 && unlike(e, T.c[i], kind) < 1.2;
				Cand f;
				if (ok && fitCorner(C.p, e.a, e.b, r, f) && std::hypot(e.a - f.a, e.b - f.b) < 0.03)
					e = f;
				if (ok)
					break;
			}
			best = e;
		}
		else
		{
			const Section C = cut(X.src, Q, 0.75, 0.15, std::max(slab, 0.05));
			const Profile F = profileOf(C, 0.75);
			std::vector<Cand> all = kind == K_MARKING ? stripesOf(F, 0.10, r0) : bordersOf(F, 0.10);
			if (!all.empty())
			{
				best = all.front();
				ok = kind == K_MARKING ? refineStripe(F, best) : unlike(best, T.c[i], kind) < 1;
				if (kind == K_BOUNDARY && ok)
				{
					// where the brightness passes the middle of both sides
					const double l = F.mean(best.a - 0.155, best.a - 0.015), r = F.mean(best.a + 0.015, best.a + 0.155), m = 0.5 * (l + r);
					double cost = 1e300, at = best.a;
					for (double a1 = best.a - 0.06; a1 <= best.a + 0.06; a1 += F.cell)
					{
						const double q = std::fabs(F.mean(a1 - 0.02, a1 + 0.02) - m);
						if (q < cost)
							cost = q, at = a1;
					}
					best.a = at;
				}
			}
		}
		if (!ok)
			continue;
		best.p = add(Q.c, add(mul(Q.h, best.a), mul(Q.v, best.b)));
		R.st.push_back(T.st[i]);
		R.c.push_back(best);
		out.push_back(Q);
	}
	R.coverage = double(R.st.size()) / double(std::max<size_t>(1, S.size()));
	for (const Cand& c : R.c)
		R.score += c.score / double(R.c.size());
	return R;
}

//! where exactly the line ends: from its last station on in 2 cm steps while the same thing is still there
void extendEnds(const Context& X, Track& T, const std::vector<Station>& Q, int kind, double ds, double r0)
{
	for (int side = 0; side < 2; ++side)
	{
		const size_t n = T.c.size();
		if (n < 3)
			return;
		const size_t e = side ? n - 1 : 0;
		const size_t m = std::min<size_t>(n - 1, 5);
		Vertex c, d;
		fitLine3(pointsOf(T), side ? n - 1 - m : 0, side ? n - 1 : m, c, d);
		const Vertex go = side ? d : mul(d, -1);
		const Vertex from = add(c, mul(d, dot(sub(T.c[e].p, c), d)));
		double last = 0;
		int miss = 0;
		// thin sections find the end exactly; in a sparse cloud they would be empty
		const bool sparse = cut(X.src, Q[e], 0.25, 0.25, 0.02).p.size() < 60;
		for (double x = 0.02; x <= 1.5 * ds + 0.05 && miss < 3; x += 0.02)
		{
			Station S = Q[e];
			S.c = add(from, mul(go, x));
			setFrame(S, d, frameRef({Vertex{0, 0, 0}, d}));
			bool ok = false;
			double t = 0;
			if (X.under(S.c, nullptr, &t) && t >= 0 && t <= X.path.length)
			{
				if (kind == K_EDGE)
				{
					Cand q;
					ok = fitCorner(cut(X.src, S, 0.25, 0.25, sparse ? 0.05 : 0.02).p, 0, 0, r0, q) && std::hypot(q.a, q.b) < 0.03;
				}
				else if (kind == K_KERB)
				{
					for (const Cand& q : stepsOf(cut(X.src, S, 0.45, 0.45, sparse ? 0.05 : 0.02), 0.04, 0.7 * X.prm.minKerb, X.prm.maxKerb))
						ok = ok || (std::fabs(q.r - r0) < 0.01 + 0.3 * r0 && std::fabs(q.a) < 0.03);
				}
				else if (kind == K_END)
				{
					Cand q;
					ok = fitEnd(cut(X.src, S, 0.2, 0.2, sparse ? 0.05 : 0.02).p, 0, 0, q) && std::hypot(q.a, q.b) < 0.03;
				}
				else if (kind == K_MARKING)
				{
					const Profile F = profileOf(cut(X.src, S, 0.45, 0.10, sparse ? 0.04 : 0.015), 0.45);
					double k = 0;
					const double v = F.mean(-0.3 * r0, 0.3 * r0, &k);
					ok = k > 0.2 && v > T.c[e].base + 0.5 * T.c[e].contrast;
				}
			}
			if (ok)
				last = x, miss = 0;
			else
				++miss;
		}
		T.c[e].p = add(from, mul(go, last));
	}
}

//! a measured track -> drawn pieces (split where it was not seen for longer than maxGap)
Line drawn(const Track& T, double maxGap, double tol, double& noise, double& length)
{
	Line L;
	std::vector<Vertex> run;
	std::vector<double> ns;
	auto flush = [&]() {
		if (run.size() >= 3 && lengthOf(run) > 0.05)
		{
			double e = 0;
			L.pieces.push_back(fitPolyline(run, tol, &e));
			ns.push_back(e);
			length += lengthOf(L.pieces.back());
		}
		run.clear();
	};
	for (const Cand& c : T.c)
	{
		if (!run.empty() && dist(run.back(), c.p) > maxGap)
			flush();
		run.push_back(c.p);
		L.stations.push_back(c.p);
	}
	flush();
	noise = median(ns);
	return L;
}

//! an edge in words: from the viewer it is an inner or an outer one
struct EdgeType
{
	bool inner = false;
	bool upright = false; //!< the edge itself is vertical
	bool foot = false;    //!< a level surface against an upright one going up
	bool brow = false;    //!< a level surface and an upright one going down
	double wallReach = 0;
	std::string name;
};
EdgeType edgeType(const Context& X, const Track& T, const std::vector<Station>& Q)
{
	EdgeType E;
	double in = 0, up = 0, foot = 0, brow = 0, bend = 0;
	std::vector<double> reach;
	for (size_t i = 0; i < T.c.size(); ++i)
	{
		const Cand& c = T.c[i];
		const Station& S = Q[i];
		const Vertex a = add(mul(S.h, c.d1[0]), mul(S.v, c.d1[1])), b = add(mul(S.h, c.d2[0]), mul(S.v, c.d2[1]));
		in += dot(add(a, b), X.stroke.view) < 0 ? 1 : 0;
		up += std::fabs(S.t[2]) > 0.8 ? 1 : 0;
		bend += (180 - turn(c.d1, c.d2) * 180 / kPi);
		for (int k = 0; k < 2; ++k)
		{
			const Vertex &w = k ? b : a, &f = k ? a : b;
			if (std::fabs(f[2]) < 0.45 && std::fabs(w[2]) > 0.75)
				(w[2] > 0 ? foot : brow) += 1;
		}
	}
	const double n = double(T.c.size());
	E.inner = in > 0.5 * n, E.upright = up > 0.5 * n, E.foot = foot > 0.5 * n, E.brow = brow > 0.5 * n;
	E.name = E.upright ? (E.inner ? "zvislý kút" : "zvislý roh") : E.foot && E.inner ? "päta steny" : E.inner ? "vnútorná hrana" : "hrana";
	return E;
}

//! how high the upright surface at the foot goes (m, up to 1): a wall or only a step
double wallHeight(const Context& X, const Track& T, const std::vector<Station>& Q)
{
	std::vector<double> H;
	const size_t step = std::max<size_t>(1, T.c.size() / 12);
	for (size_t i = 0; i < T.c.size(); i += step)
	{
		Station S = Q[i];
		S.c = add(T.c[i].p, mul(S.v, 0.5));
		const Section C = cut(X.src, S, 0.20, 0.5, 0.05);
		std::array<char, 20> seen{};
		for (const SPt& p : C.p)
			if (std::fabs(p.a) < 0.05)
				seen[size_t(std::clamp(int((p.b + 0.5) * 20), 0, 19))] = 1;
		int k = 1, miss = 0, top = 0;
		for (; k < 20 && miss < 2; ++k)
			if (seen[size_t(k)])
				top = k + 1, miss = 0;
			else
				++miss;
		H.push_back(top * 0.05);
	}
	return median(H);
}

// ------------------------------------------------------------------------------- lines on surfaces

struct EdgeTrack
{
	Track T;
	std::vector<Station> Q;
	EdgeType type;
	double score = 0;
};

double quality(double coverage, double score) { return std::clamp(coverage, 0.0, 1.0) * std::clamp(0.45 + 0.75 * score, 0.0, 1.0); }

void surfaceLines(const Context& X, const Layer& L, Result& R)
{
	const Params& prm = X.prm;
	const double len = lengthOf(L.centre);
	const double ds = std::clamp(len / 60, 0.05, 0.40);
	const Vertex ref = frameRef(L.centre);
	const std::vector<Station> S = stationsAlong(L.centre, ds, ref, std::max(0.3, 2 * ds));
	R.stations = std::max(R.stations, int(S.size()));
	const double A = std::clamp(1.2 * L.half + 0.03, 0.08, 1.1);
	const bool wantEdge = prm.kinds & (1u << K_EDGE), wantCorner = prm.kinds & ((1u << K_EDGE) | (1u << K_KERB)), wantKerb = (prm.kinds & (1u << K_KERB)) && std::fabs(unit(sub(L.centre.back(), L.centre.front()))[2]) < 0.5, wantPaint = prm.kinds & (1u << K_MARKING), wantBorder = prm.kinds & (1u << K_BOUNDARY);
	const bool bright = X.src.hasIntensity() || X.src.hasColor();
	const Seen seen(L.hits, std::clamp(0.6 * L.half, 0.08, 0.30));
	std::vector<std::vector<Cand>> corners(S.size()), ends(S.size()), steps(S.size()), paint(S.size()), border(S.size());
	auto keep = [&](std::vector<Cand>& C, const Station& Q, bool wide = false) {
		std::vector<Cand> out;
		for (Cand& c : C)
		{
			c.p = add(Q.c, add(mul(Q.h, c.a), mul(Q.v, c.b)));
			double u = 0;
			bool in = X.under(c.p, &u);
			// a wide stripe near to the eye: some of it under the brush is enough
			for (double f : {-0.4, 0.4})
				if (!in && wide)
					in = X.under(add(c.p, mul(Q.h, f * c.r)));
			if (in && seen.near_(c.p))
			{
				c.score *= 1 - 0.25 * std::min(1.0, u);
				out.push_back(c);
			}
		}
		C.swap(out);
	};
	const double slab = std::clamp(0.35 * ds, 0.02, 0.05);
	const double W = A + (wantPaint || wantBorder || wantKerb ? 0.40 : 0.22);
	std::vector<Section> cuts(S.size()), wide(S.size());
	size_t thin = 0;
	for (size_t i = 0; i < S.size(); ++i)
	{
		// the source is not for more threads
		cuts[i] = cut(X.src, S[i], W, std::max(0.35, A + 0.2), slab);
		if (double(cuts[i].p.size()) < 500 * W && std::min(0.12, 0.5 * ds) > slab) // a sparse cloud: longer along the line
			++thin, wide[i] = cut(X.src, S[i], W, std::max(0.35, A + 0.2), std::min(0.12, 0.5 * ds));
	}
	if (wantCorner || wantKerb)
	{
		std::atomic<size_t> next{0};
		std::vector<std::thread> pool;
		for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t)
			pool.emplace_back([&]() {
				for (size_t i; (i = next++) < S.size();)
				{
					const Section& all = wide[i].p.empty() ? cuts[i] : wide[i];
					if (all.p.size() >= 20)
					{
						if (wantCorner)
							corners[i] = cornersOf(all, A, A), ends[i] = endsOf(all, A, A);
						if (wantKerb)
							steps[i] = stepsOf(all, A, 0.7 * prm.minKerb, prm.maxKerb);
					}
				}
			});
		for (std::thread& t : pool)
			t.join();
	}
	for (size_t i = 0; i < S.size(); ++i)
	{
		const Section& C = cuts[i];
		if (C.p.size() < 20)
			continue;
		if (wantCorner)
			keep(corners[i], S[i]), keep(ends[i], S[i]);
		if (wantKerb)
			keep(steps[i], S[i]);
		if (bright && (wantPaint || wantBorder))
		{
			const Profile P = profileOf(C, W);
			if (wantPaint)
			{
				paint[i] = stripesOf(P, A + 0.12, 0);
				keep(paint[i], S[i], true);
			}
			if (wantBorder)
			{
				border[i] = bordersOf(P, A);
				keep(border[i], S[i]);
			}
		}
	}
	const int skip = std::clamp(int(prm.maxGap / ds), 3, 40);

	// ---- edges of two surfaces. Few points agree on an edge by chance more easily (grass): more of it has to be seen
	const double needEdge = std::max(prm.minCoverage, 2 * thin > S.size() ? 0.7 : 0.0);
	std::vector<EdgeTrack> E;
	for (int round = 0; wantCorner && round < 9; ++round)
	{
		EdgeTrack e;
		const int kind = round < 6 ? int(K_EDGE) : K_END;
		auto& pool = kind == K_END ? ends : corners;
		e.T = link(S, pool, kind, skip);
		if (e.T.coverage < 0.6 * prm.minCoverage || e.T.c.size() < 4)
		{
			if (round < 6)
				round = 5;
			else
				break;
			continue;
		}
		for (size_t k = 0; k < e.T.st.size(); ++k)
		{
			auto& C = pool[size_t(e.T.st[k])];
			const Cand m = e.T.c[k];
			C.erase(std::remove_if(C.begin(), C.end(), [&](const Cand& c) { return std::hypot(c.a - m.a, c.b - m.b) < 0.025; }), C.end());
		}
		dropOutliers(e.T, 0.02);
		Track T = remeasure(X, S, e.T, kind, ds, ref, e.Q);
		dropOutliers(T, 0.012);
		T = remeasure(X, S, T, kind, ds, ref, e.Q);
		if (T.c.size() < 4 || T.coverage < needEdge)
			continue;
		std::vector<double> rr;
		for (const Cand& c : T.c)
			rr.push_back(c.r);
		e.T = T;
		e.type = edgeType(X, T, e.Q);
		extendEnds(X, e.T, e.Q, kind, ds, median(rr));
		if (kind == K_END)
		{
			// only a really straight or evenly bent border is an edge; the border of a scan shadow is not
			double noise = 0, l = 0;
			drawn(e.T, prm.maxGap, prm.tolerance, noise, l);
			if (noise > 0.010)
				continue;
			e.type = EdgeType{};
			e.type.name = "okraj plochy";
		}
		e.score = quality(T.coverage, T.score) * X.central(pointsOf(T));
		// the same line found again (its candidates were a little aside)
		bool dup = false;
		for (const EdgeTrack& o : E)
		{
			std::vector<double> d;
			for (const Cand& c : e.T.c)
			{
				double b = 1e300;
				for (size_t k = 1; k < o.T.c.size(); ++k)
				{
					const Vertex a = o.T.c[k - 1].p, q = sub(o.T.c[k].p, a);
					const double t = std::clamp(dot(sub(c.p, a), q) / std::max(1e-12, dot(q, q)), 0.0, 1.0);
					b = std::min(b, dist(c.p, add(a, mul(q, t))));
				}
				d.push_back(b);
			}
			dup = dup || median(d) < (kind == K_END ? 0.04 : 0.015);
		}
		if (!dup)
			E.push_back(std::move(e));
	}
	auto toFound = [&](const std::vector<std::pair<const Track*, int>>& T, int kind, const std::string& what, double score) {
		Found F;
		F.kind = kind, F.what = what, F.score = score;
		F.coverage = 1;
		for (size_t k = 0; k < T.size(); ++k)
		{
			double noise = 0, l = 0;
			Line D = drawn(*T[k].first, prm.maxGap, prm.tolerance, noise, l);
			D.role = T[k].second;
			F.coverage = std::min(F.coverage, T[k].first->coverage);
			if (k == 0)
				F.noise = noise, F.length = l;
			if (!D.pieces.empty())
				F.lines.push_back(std::move(D));
		}
		return F;
	};
	// ---- kerbs: a step of the ground, drawn by its foot and its top
	for (int round = 0; wantKerb && round < 3; ++round)
	{
		Track T = link(S, steps, K_KERB, skip);
		if (T.coverage < 0.6 * prm.minCoverage || T.c.size() < 4)
			break;
		for (size_t k = 0; k < T.st.size(); ++k)
		{
			auto& C = steps[size_t(T.st[k])];
			const double a = T.c[k].a;
			C.erase(std::remove_if(C.begin(), C.end(), [&](const Cand& c) { return std::fabs(c.a - a) < 0.06; }), C.end());
		}
		dropOutliers(T, 0.03);
		std::vector<Station> Q;
		Track M = remeasure(X, S, T, K_KERB, ds, ref, Q);
		dropOutliers(M, 0.02);
		M = remeasure(X, S, M, K_KERB, ds, ref, Q);
		if (M.c.size() < 4 || M.coverage < prm.minCoverage)
			continue;
		std::vector<double> hs, dh;
		for (const Cand& c : M.c)
			hs.push_back(c.r);
		const double h = median(hs);
		for (double x : hs)
			dh.push_back(std::fabs(x - h));
		if (h < prm.minKerb || median(dh) > 0.004 + 0.25 * h)
			continue;
		Track foot = M, top = M;
		for (size_t k = 0; k < M.c.size(); ++k)
		{
			const Station& q = Q[k];
			foot.c[k].p = add(q.c, add(mul(q.h, M.c[k].d1[0]), mul(q.v, M.c[k].d1[1])));
			top.c[k].p = add(q.c, add(mul(q.h, M.c[k].d2[0]), mul(q.v, M.c[k].d2[1])));
		}
		dropOutliers(foot, 0.015), dropOutliers(top, 0.015);
		// on a sharp kerb its edges were measured as corners as well, much more exactly
		for (Track* t : {&foot, &top})
			for (const EdgeTrack& e : E)
			{
				std::vector<double> d;
				for (const Cand& c : t->c)
				{
					double b = 1e300;
					for (size_t k = 1; k < e.T.c.size(); ++k)
					{
						const Vertex a = e.T.c[k - 1].p, q = sub(e.T.c[k].p, a);
						b = std::min(b, dist(c.p, add(a, mul(q, std::clamp(dot(sub(c.p, a), q) / std::max(1e-12, dot(q, q)), 0.0, 1.0)))));
					}
					d.push_back(b);
				}
				if (e.T.coverage >= 0.7 * M.coverage && median(d) < 0.03)
				{
					*t = e.T;
					break;
				}
			}
		Track ends2 = M;
		extendEnds(X, ends2, Q, K_KERB, ds, h);
		for (Track* t : {&foot, &top})
			for (int e = 0; e < 2 && t->c.size() > 3; ++e)
			{
				// both lines end where the step ends
				Vertex &p = e ? t->c.back().p : t->c.front().p, m = e ? ends2.c.back().p : ends2.c.front().p;
				const Station& q = e ? Q.back() : Q.front();
				p = add(p, mul(q.t, dot(sub(m, p), q.t)));
			}
		Found F = toFound({{&foot, R_FOOT}, {&top, R_TOP}}, K_KERB, "obrubník", quality(M.coverage, M.score) * X.central(pointsOf(M)));
		F.size = h;
		if (F.lines.size() != 2 || F.noise > 0.015)
			continue;
		for (EdgeTrack& e : E)
		{
			std::vector<double> d;
			for (const Cand& c : e.T.c)
			{
				double b = 1e300;
				for (const Cand& q : M.c)
					b = std::min(b, dist(c.p, q.p));
				d.push_back(b);
			}
			if (median(d) < ds + 0.12) // offered as the single line after the kerb
				e.score = std::min(e.score, 0.9 * F.score);
		}
		R.options.push_back(std::move(F));
	}
	for (EdgeTrack& e : E)
	{
		if (!wantEdge)
			break;
		std::string name = e.type.name;
		double score = e.score;
		if (e.type.foot && e.type.inner)
		{
			const double h = wallHeight(X, e.T, e.Q);
			if (h < 0.35)
				name = "vnútorná hrana";
		}
		else if (e.type.brow && !e.type.inner)
			name = "horná hrana";
		Found F = toFound({{&e.T, R_LINE}}, K_EDGE, name, score);
		if (!F.lines.empty())
			R.options.push_back(std::move(F));
	}

	// ---- painted lines, borders of surfaces
	for (int kind : {K_MARKING, K_BOUNDARY})
	{
		auto& C = kind == K_MARKING ? paint : border;
		for (int round = 0; round < 3; ++round)
		{
			if (!bright || !(prm.kinds & (1u << kind)))
				break;
			Track T = link(S, C, kind, kind == K_MARKING ? std::max(skip, int(12.5 / ds)) : skip);
			const double need = kind == K_MARKING ? 0.22 : prm.minCoverage;
			if (T.coverage < need || T.c.size() < 4)
				break;
			for (size_t k = 0; k < T.st.size(); ++k)
			{
				auto& c = C[size_t(T.st[k])];
				const Cand m = T.c[k];
				c.erase(std::remove_if(c.begin(), c.end(), [&](const Cand& q) { return std::fabs(q.a - m.a) < 0.08; }), c.end());
			}
			dropOutliers(T, 0.03);
			std::vector<Station> Q;
			Track M = remeasure(X, S, T, kind, ds, ref, Q);
			dropOutliers(M, 0.015);
			M = remeasure(X, S, M, kind, ds, ref, Q);
			if (M.c.size() < 4 || M.coverage < need)
				continue;
			// the same width all along
			std::vector<double> w, dw;
			for (const Cand& c : M.c)
				w.push_back(c.r);
			const double w0 = median(w);
			for (double x : w)
				dw.push_back(std::fabs(x - w0));
			if (kind == K_MARKING && median(dw) > 0.02 + 0.08 * w0)
				continue;
			// dashes: runs of seen stations; what is missing in between is a gap in the paint
			std::vector<std::pair<size_t, size_t>> runs;
			for (size_t k = 0; k < M.st.size(); ++k)
				if (runs.empty() || M.st[k] - M.st[k - 1] > std::max(2, int(0.5 / ds)))
					runs.push_back({k, k});
				else
					runs.back().second = k;
			if (kind == K_MARKING)
			{
				// a gap in the measuring is a gap in the paint only when there is none: looked at every 10 cm
				std::vector<std::pair<size_t, size_t>> joined = {runs.front()};
				for (size_t r = 1; r < runs.size(); ++r)
				{
					const Cand &a = M.c[joined.back().second], &b = M.c[runs[r].first];
					const double L1 = dist(a.p, b.p);
					double yes = 0, all = 0;
					for (double x = 0.1; x < L1 - 0.05 && all < 60; x += std::max(0.1, L1 / 60))
					{
						Station G = Q[joined.back().second];
						G.c = add(a.p, mul(sub(b.p, a.p), x / L1));
						setFrame(G, sub(b.p, a.p), ref);
						double n = 0;
						const double v = profileOf(cut(X.src, G, 0.45, 0.12, 0.03), 0.45).mean(-0.25 * w0, 0.25 * w0, &n);
						if (n <= 0)
							continue;
						all += 1;
						yes += v > 0.5 * (a.base + b.base) + 0.4 * 0.5 * (a.contrast + b.contrast) ? 1 : 0;
					}
					if (all < 1 ? L1 < prm.maxGap : yes >= 0.6 * all)
						joined.back().second = runs[r].second;
					else
						joined.push_back(runs[r]);
				}
				runs = joined;
			}
			Track whole = M;
			double seenLen = 0, noise = 0;
			Line D;
			bool dashed = kind == K_MARKING && runs.size() > 1;
			std::vector<double> ns;
			for (const auto& r : runs)
			{
				Track P;
				P.st.assign(M.st.begin() + std::ptrdiff_t(r.first), M.st.begin() + std::ptrdiff_t(r.second) + 1);
				P.c.assign(M.c.begin() + std::ptrdiff_t(r.first), M.c.begin() + std::ptrdiff_t(r.second) + 1);
				if (P.c.size() < 3)
					continue;
				const std::vector<Station> q(Q.begin() + std::ptrdiff_t(r.first), Q.begin() + std::ptrdiff_t(r.second) + 1);
				if (kind == K_MARKING)
					extendEnds(X, P, q, kind, ds, w0);
				Line d = drawn(P, 1e9, prm.tolerance, noise, seenLen);
				ns.push_back(noise);
				D.stations.insert(D.stations.end(), d.stations.begin(), d.stations.end());
				D.pieces.insert(D.pieces.end(), d.pieces.begin(), d.pieces.end());
			}
			if (D.pieces.empty())
				continue;
			// a broken line has dashes and gaps, both of them of a similar length; anything else that shows
			// only here and there is not a line
			const double total = S.back().s - S.front().s;
			double cov = M.coverage;
			if (kind == K_MARKING && cov < prm.minCoverage)
			{
				if (!dashed && D.pieces.size() < 2 && seenLen < 0.5)
					continue;
				// covered by the pattern: from the first dash to the last one
				const double span = S[size_t(M.st.back())].s - S[size_t(M.st.front())].s;
				if (D.pieces.size() >= 2 && span > prm.minCoverage * total)
					cov = 0.9 * span / total;
				else
					continue;
			}
			if (dashed && !prm.dashes)
			{
				D.pieces.clear();
				double l = 0;
				D.pieces = drawn(whole, 1e9, prm.tolerance, noise, l).pieces;
			}
			Found F;
			F.kind = kind;
			F.what = kind == K_MARKING ? (dashed && D.pieces.size() > 1 ? "prerušovaná čiara" : "plná čiara") : "rozhranie povrchov";
			F.coverage = cov;
			F.score = quality(cov, M.score) * X.central(D.stations) * (kind == K_BOUNDARY ? 0.55 : 1.0);
			F.length = seenLen, F.noise = median(ns);
			F.size = kind == K_MARKING ? w0 : 0;
			F.lines.push_back(std::move(D));
			R.options.push_back(std::move(F));
		}
	}
}

// ------------------------------------------------------------------------------- wires

//! a straight piece of something thin: nothing goes on to the side of it. Judged by stretches of 10 cm, so
//! that a dropper, a clamp or a crossing wire at one place does not matter
bool alone(const PointSource& src, const Vertex& c0, const Vertex& d0)
{
	std::vector<TracePt> q;
	src.query(c0, 0.45, q);
	Vertex c = c0, d = d0;
	std::vector<Vertex> own;
	// the axis exactly here
	for (int it = 0; it < 3; ++it)
	{
		own.clear();
		for (const TracePt& p : q)
		{
			const Vertex v = {p.x, p.y, p.z};
			if (std::fabs(dot(sub(v, c), d)) < 0.35 && lineDist(v, c, d) < (it ? 0.05 : 0.08))
				own.push_back(v);
		}
		if (own.size() < 4)
			return false;
		Vertex m, e;
		fitLine3(own, 0, own.size() - 1, m, e);
		if (std::fabs(dot(e, d)) > 0.9)
			c = m, d = e;
		else
			break;
	}
	std::array<double, 8> in{}, ring{}, wide{};
	for (const TracePt& p : q)
	{
		const Vertex v = {p.x, p.y, p.z};
		const double a = dot(sub(v, c), d) + 0.4, e = lineDist(v, c, d);
		if (a < 0 || a >= 0.8)
			continue;
		const size_t k = std::min<size_t>(7, size_t(a / 0.1));
		(e < 0.05 ? in : e < 0.13 ? ring : wide)[k] += e < 0.25 ? 1 : 0;
	}
	const double all = std::accumulate(in.begin(), in.end(), 0.0);
	if (all < 4)
		return false;
	// few points: together
	if (all < 40)
		return std::accumulate(ring.begin(), ring.end(), 0.0) + std::accumulate(wide.begin(), wide.end(), 0.0) < 0.35 * all;
	int clean = 0, used = 0;
	for (size_t k = 0; k < 8; ++k)
		if (in[k] >= 0.25 * all / 8)
			++used, clean += ring[k] <= 0.15 * in[k] ? 1 : 0;
	return used >= 4 && clean >= 0.6 * used;
}

//! enough points for a surface, or a wire measured very densely
bool elongated(const std::vector<TracePt>& q, const Vertex& c)
{
	std::vector<Vertex> p;
	for (size_t i = 0; i < q.size(); i += 1 + q.size() / 400)
		if (std::hypot(q[i].x - c[0], q[i].y - c[1], q[i].z - c[2]) < 0.25)
			p.push_back({q[i].x, q[i].y, q[i].z});
	if (p.size() < 8)
		return false;
	Vertex m, d;
	fitLine3(p, 0, p.size() - 1, m, d);
	size_t in = 0;
	for (const Vertex& v : p)
		in += lineDist(v, m, d) < 0.06;
	return in > 0.5 * double(p.size());
}

void wires(const Context& X, const std::vector<VHit>& H, Result& R)
{
	const double L = X.path.length;
	const int bins = 14;
	std::vector<std::vector<Vertex>> seeds(static_cast<size_t>(bins));
	for (const VHit& h : H)
	{
		auto& b = seeds[size_t(std::clamp(int(h.t / L * bins), 0, bins - 1))];
		bool dup = false;
		for (const Vertex& q : b)
			dup = dup || dist(q, h.p) < 0.10;
		if (!dup && b.size() < 60)
			b.push_back(h.p);
	}
	v2::WireParams wp;
	wp.smooth = true;
	struct Got
	{
		std::vector<v2::Station> st;
	};
	std::vector<Got> got, bad; //!< bad: followed, but no wire (not followed again from every point of it)
	int tries = 0;
	for (int k = 0; k < bins && got.size() < 4; ++k)
	{
		// from the middle of the stroke outwards
		const int b = std::clamp(bins / 2 + (k % 2 ? -(k + 1) / 2 : k / 2), 0, bins - 1);
		for (const Vertex& s : seeds[size_t(b)])
		{
			if (got.size() >= 4 || tries > 400)
				break;
			auto on = [&](const std::vector<Got>& G, double r) {
				for (const Got& g : G)
					for (size_t i = 1; i < g.st.size(); ++i)
					{
						const Vertex a = g.st[i - 1].pos, d = sub(g.st[i].pos, a);
						const double t = std::clamp(dot(sub(s, a), d) / std::max(1e-12, dot(d, d)), 0.0, 1.0);
						if (dist(s, add(a, mul(d, t))) < r)
							return true;
					}
				return false;
			};
			if (on(got, 0.12) || on(bad, 0.05))
				continue;
			// cheap look first: a wire has few points around
			std::vector<TracePt> q;
			X.src.query(s, 0.25, q);
			if (q.size() < 4 || (q.size() > 900 && !elongated(q, s)))
				continue;
			++tries;
			v2::WireTpl T = v2::learnWire(X.src, s, wp);
			if (!T.ok || !alone(X.src, T.at, T.dir))
				continue;
			// along the stroke, not across it
			double x0, y0, x1, y1, t0 = 0, t1 = 0;
			if (!X.stroke.project(sub(T.at, mul(T.dir, 0.5)), x0, y0) || !X.stroke.project(add(T.at, mul(T.dir, 0.5)), x1, y1))
				continue;
			X.path.at(x0, y0, t0), X.path.at(x1, y1, t1);
			if (std::fabs(t1 - t0) < 0.7 * std::hypot(x1 - x0, y1 - y0))
				continue;
			T.memory = true;
			// followed only as far as the stroke goes
			double far_ = 0;
			for (int side : {-1, 1})
				for (double x = 1; x < 400; x *= 1.15)
				{
					double px, py, t = 0;
					if (!X.stroke.project(add(T.at, mul(T.dir, side * x)), px, py))
						break;
					X.path.at(px, py, t);
					far_ = std::max(far_, x);
					if (t < 0 || t > L)
						break;
				}
			wp.maxLength = 3 + 1.1 * far_;
			v2::Result W = v2::traceWire(X.src, T, wp);
			if (!W.ok)
				continue;
			// a wire hangs in the air all along, not only at one place (a rail of a barrier, an edge)
			int free_ = 0, all = 0;
			for (size_t i = 0; i < W.st.size(); i += std::max<size_t>(1, W.st.size() / 25))
				if (X.under(W.st[i].pos, nullptr, nullptr, 1.5))
					++all, free_ += alone(X.src, W.st[i].pos, W.st[i].dir) ? 1 : 0;
			(all && free_ >= 0.6 * all ? got : bad).push_back({W.st});
		}
	}
	for (const Got& g : got)
	{
		// the part under the stroke
		std::vector<double> t(g.st.size(), 0), u(g.st.size(), 9);
		for (size_t i = 0; i < g.st.size(); ++i)
			X.under(g.st[i].pos, &u[i], &t[i], 1e9);
		std::vector<Vertex> best;
		std::vector<Vertex> run;
		std::array<char, 40> seen{}, bestSeen{};
		auto flush = [&]() {
			if (run.size() >= 2 && lengthOf(run) > lengthOf(best))
				best = run, bestSeen = seen;
			run.clear();
			seen.fill(0);
		};
		auto in = [&](size_t i) { return u[i] <= 1.25 && t[i] >= 0 && t[i] <= L; };
		auto mark = [&](double a, double b) {
			for (int k = int(std::min(a, b) / L * 40); k <= int(std::max(a, b) / L * 40); ++k)
				if (k >= 0 && k < 40)
					seen[size_t(k)] = 1;
		};
		for (size_t i = 0; i < g.st.size(); ++i)
		{
			if (!in(i))
			{
				// the end of the stroke lies between two stations
				if (!run.empty() && u[i] <= 2.5 && (t[i] < 0 || t[i] > L))
				{
					const double e = t[i] < 0 ? 0 : L, f = (e - t[i - 1]) / (t[i] - t[i - 1]);
					if (std::isfinite(f) && f >= 0 && f <= 1)
						run.push_back(add(g.st[i - 1].pos, mul(sub(g.st[i].pos, g.st[i - 1].pos), f))), mark(t[i - 1], e);
				}
				flush();
				continue;
			}
			if (run.empty() && i > 0 && u[i - 1] <= 2.5 && (t[i - 1] < 0 || t[i - 1] > L))
			{
				const double e = t[i - 1] < 0 ? 0 : L, f = (e - t[i - 1]) / (t[i] - t[i - 1]);
				if (std::isfinite(f) && f >= 0 && f <= 1)
					run.push_back(add(g.st[i - 1].pos, mul(sub(g.st[i].pos, g.st[i - 1].pos), f))), mark(e, t[i]);
			}
			// the stretch from the station before it
			mark(i > 0 && in(i - 1) ? t[i - 1] : t[i], t[i]);
			run.push_back(g.st[i].pos);
		}
		flush();
		const double cov = double(std::accumulate(bestSeen.begin(), bestSeen.end(), 0)) / 40;
		if (best.size() < 2 || cov < X.prm.minCoverage || lengthOf(best) < 0.5)
			continue;
		Found F;
		F.kind = K_WIRE;
		F.what = "vodič";
		F.coverage = cov;
		F.score = std::min(1.0, 1.05 * cov) * X.central(best);
		Line D;
		D.stations = best;
		D.pieces.push_back(fitPolyline(best, X.prm.tolerance, &F.noise));
		F.length = lengthOf(D.pieces.front());
		F.lines.push_back(std::move(D));
		R.options.push_back(std::move(F));
	}
}

// ------------------------------------------------------------------------------- pipes

//! mean distance of the points of a section from the two lines that explain them best (a corner)
double cornerRms(const std::vector<std::array<double, 2>>& P)
{
	Mom all;
	for (const auto& p : P)
		all.put(p[0], p[1]);
	double best = 1e300;
	for (int deg = 0; deg < 180; deg += 15)
	{
		const double ux = std::cos(deg * kPi / 180), uy = std::sin(deg * kPi / 180), cx = all.a / all.n, cy = all.b / all.n;
		std::vector<char> on(P.size());
		for (size_t i = 0; i < P.size(); ++i)
			on[i] = (P[i][0] - cx) * uy - (P[i][1] - cy) * ux > 0;
		for (int it = 0; it < 5; ++it)
		{
			Mom m[2];
			for (size_t i = 0; i < P.size(); ++i)
				m[size_t(on[i])].put(P[i][0], P[i][1]);
			if (m[0].n < 5 || m[1].n < 5)
				break;
			double l[2][4];
			for (int k = 0; k < 2; ++k)
				m[k].line(l[k][0], l[k][1], l[k][2], l[k][3]);
			double e = 0;
			for (size_t i = 0; i < P.size(); ++i)
			{
				double d[2];
				for (int k = 0; k < 2; ++k)
					d[k] = std::fabs((P[i][0] - l[k][0]) * l[k][3] - (P[i][1] - l[k][1]) * l[k][2]);
				on[i] = d[1] < d[0];
				e += std::min(d[0], d[1]) * std::min(d[0], d[1]);
			}
			best = std::min(best, std::sqrt(e / double(P.size())));
		}
	}
	return best;
}

void pipes(const Context& X, const Layer& L, Result& R)
{
	// a small working cloud around the stroke
	const double reach = std::clamp(2 * L.half + 0.25, 0.3, 1.3);
	const double len = lengthOf(L.centre);
	const double vox = std::clamp(L.half / 12, 0.01, 0.02);
	if (len > 60)
		return;
	std::unordered_map<std::array<int, 3>, char, CellKey> cell;
	std::vector<float> xyz;
	std::vector<TracePt> q;
	for (const Station& S : stationsAlong(L.centre, 0.7 * reach, frameRef(L.centre), 0.3))
	{
		X.src.query(S.c, 1.3 * reach, q);
		for (const TracePt& p : q)
		{
			char& c = cell[{int(std::floor(p.x / vox)), int(std::floor(p.y / vox)), int(std::floor(p.z / vox))}];
			if (c)
				continue;
			c = 1;
			xyz.insert(xyz.end(), {p.x, p.y, p.z});
		}
		if (xyz.size() > 3 * 3000000)
			return;
	}
	const size_t n = xyz.size() / 3;
	if (n < 60)
		return;
	std::vector<float> nrm(3 * n, 0.f);
	edgecore::Index idx;
	if (!idx.build(xyz.data(), nrm.data(), n, float(vox)))
		return;
	idx.enableLazyNormals();
	edgecore::PipeParams pp;
	pp.minRadius = 0.02f;
	pp.maxRadius = float(std::clamp(1.3 * L.half + 0.1, 0.10, 0.60));
	pp.maxLength = float(len + 1);
	struct Got
	{
		edgecore::Pipe P;
		int votes = 1;
	};
	std::vector<Got> got;
	for (double f : {0.5, 0.3, 0.7, 0.15, 0.85})
	{
		// the visible points nearest to the middle of the stroke there
		const VHit* h = nullptr;
		double b = 1e300;
		for (const VHit& v : L.hits)
		{
			const double d = std::fabs(v.t - f * X.path.length) / X.stroke.radiusPx + 1.0 * v.u;
			if (d < b)
				b = d, h = &v;
		}
		if (!h)
			continue;
		const float c[3] = {float(h->p[0]), float(h->p[1]), float(h->p[2])};
		edgecore::Pipe P = edgecore::tracePipe(idx, c, pp);
		if (!P.ok || P.axis.size() < 2)
			continue;
		bool same = false;
		for (Got& g : got)
			if (std::fabs(g.P.radius - P.radius) < 0.15 * g.P.radius + 0.004)
			{
				double d = 1e300;
				for (size_t i = 1; i < g.P.axis.size(); ++i)
					d = std::min(d, lineDist(P.axis[P.axis.size() / 2], g.P.axis[i - 1], unit(sub(g.P.axis[i], g.P.axis[i - 1]))));
				if (d < 0.3 * P.radius + 0.01)
				{
					++g.votes, same = true;
					if (P.length > g.P.length)
						g.P = P;
					break;
				}
			}
		if (!same)
			got.push_back({P, 1});
	}
	// parts of one straight thing (a pole of steps, a pipe with a flange): on one axis
	struct Part
	{
		std::vector<const edgecore::Pipe*> P;
		int votes = 0;
	};
	std::vector<Part> parts;
	std::sort(got.begin(), got.end(), [](const Got& a, const Got& b) { return a.P.length > b.P.length; });
	for (const Got& g : got)
	{
		if (g.P.rms > 0.004 + 0.06 * g.P.radius || g.P.length < 3 * g.P.radius)
			continue;
		bool put = false;
		for (Part& p : parts)
		{
			const edgecore::Pipe& o = *p.P.front();
			const Vertex d = unit(sub(o.axis.back(), o.axis.front()));
			if (std::fabs(dot(d, unit(sub(g.P.axis.back(), g.P.axis.front())))) > std::cos(4 * kPi / 180) && lineDist(g.P.axis[g.P.axis.size() / 2], o.axis.front(), d) < 0.02 + 0.2 * o.radius &&
			    lineDist(o.axis[o.axis.size() / 2], o.axis.front(), d) < 0.1)
			{
				p.P.push_back(&g.P), p.votes += g.votes, put = true;
				break;
			}
		}
		if (!put)
			parts.push_back({{&g.P}, g.votes});
	}
	for (const Part& part : parts)
	{
		if (part.votes < 2)
			continue;
		// how much of the circle is seen, how much of it is something else
		std::array<char, 40> along{};
		std::vector<std::pair<double, Vertex>> ax;
		std::vector<double> arcs, clean, radii;
		int round = 0, square = 0;
		for (const edgecore::Pipe* pp1 : part.P)
		{
			// the axis in steps of 5 cm, so that it ends where the stroke does
			edgecore::Pipe P;
			P.radius = pp1->radius;
			for (size_t i = 0; i < pp1->axis.size(); ++i)
			{
				const bool each = pp1->radii.size() == pp1->axis.size();
				const Vertex &b = pp1->axis[i], &a = pp1->axis[i ? i - 1 : 0];
				const double rb = each ? pp1->radii[i] : P.radius, ra = each ? pp1->radii[i ? i - 1 : 0] : P.radius;
				const int m = i ? std::max(1, int(std::ceil(dist(a, b) / 0.05))) : 1;
				for (int k = 1; k <= m; ++k)
					P.axis.push_back(add(a, mul(sub(b, a), double(k) / m))), P.radii.push_back(ra + (rb - ra) * k / m);
			}
			double t0 = -1;
			for (size_t i = 0; i < P.axis.size(); ++i)
			{
				double t = 0;
				if (!X.under(P.axis[i], nullptr, &t, 2.0) || t < 0 || t > X.path.length)
				{
					t0 = -1;
					continue;
				}
				ax.push_back({t, P.axis[i]});
				const double from = t0 >= 0 && std::fabs(t - t0) < 0.12 * X.path.length ? t0 : t;
				for (int k = int(std::min(t, from) / X.path.length * 40); k <= int(std::max(t, from) / X.path.length * 40); ++k)
					along[size_t(std::clamp(k, 0, 39))] = 1;
				t0 = t;
				const Vertex d = unit(sub(P.axis[std::min(P.axis.size() - 1, i + 1)], P.axis[i ? i - 1 : 0]));
				const Vertex e1 = unit(cross(d, std::fabs(d[2]) < 0.9 ? Vertex{0, 0, 1} : Vertex{1, 0, 0})), e2 = cross(d, e1);
				const double r0 = P.radii.size() == P.axis.size() ? P.radii[i] : P.radius;
				X.src.query(P.axis[i], 1.8 * r0 + 0.05, q);
				std::array<char, 36> arc{};
				double on = 0, off = 0;
				const double tol = std::max(0.008, 0.12 * r0);
				std::vector<std::array<double, 2>> sec;
				double miss = 0;
				for (const TracePt& p : q)
				{
					const Vertex r = {p.x - P.axis[i][0], p.y - P.axis[i][1], p.z - P.axis[i][2]};
					if (std::fabs(dot(r, d)) > std::max(0.03, 0.5 * r0))
						continue;
					const double x = dot(r, e1), y = dot(r, e2), e = std::hypot(x, y);
					if (std::fabs(e - r0) < tol)
						arc[size_t(std::clamp(int((std::atan2(y, x) + kPi) / (2 * kPi) * 36), 0, 35))] = 1, on += 1;
					else if (e < 1.35 * r0 + 0.01)
						off += 1;
					if (e < 1.35 * r0 + 0.01)
						sec.push_back({x, y}), miss += (e - r0) * (e - r0);
				}
				// the edge of a kerb is not a pipe: two flat faces explain its points at least as well
				if (sec.size() >= 12)
					(cornerRms(sec) < std::sqrt(miss / double(sec.size())) ? square : round) += 1;
				arcs.push_back(10.0 * std::accumulate(arc.begin(), arc.end(), 0));
				clean.push_back(on / std::max(1.0, on + off));
				radii.push_back(r0);
			}
		}
		const double cov = double(std::accumulate(along.begin(), along.end(), 0)) / 40, arc = median(arcs), pure = median(clean);
		if (ax.size() < 2 || cov < X.prm.minCoverage || arc < 110 || pure < 0.65 || square > round)
			continue;
		std::sort(ax.begin(), ax.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
		Found F;
		F.kind = K_PIPE;
		const Vertex d = unit(sub(ax.back().second, ax.front().second));
		F.what = std::fabs(d[2]) > 0.9 ? "zvislá rúra alebo stĺp" : "rúra";
		F.coverage = cov;
		F.size = 2 * median(radii);
		// the axis lies behind the visible surface: how central it is is not decided by it
		F.score = std::min(1.0, 1.1 * cov) * std::min(1.0, 0.5 + 0.5 * pure) * std::min(1.0, 0.6 + 0.4 * arc / 160);
		Line D;
		for (const auto& a : ax)
			D.stations.push_back(a.second);
		D.pieces.push_back(fitPolyline(D.stations, std::max(X.prm.tolerance, 0.10 * median(radii)), &F.noise));
		F.length = lengthOf(D.pieces.front());
		F.lines.push_back(std::move(D));
		R.options.push_back(std::move(F));
	}
}
} // namespace

// ------------------------------------------------------------------------------- drawing

std::vector<Vertex> fitPolyline(const std::vector<Vertex>& in, double tol, double* noise)
{
	std::vector<Vertex> P;
	for (const Vertex& p : in)
		if (P.empty() || dist(P.back(), p) > 0.004)
			P.push_back(p);
	if (noise)
		*noise = 0;
	const size_t n = P.size();
	if (n < 3)
		return P;
	// scatter of the points: against the line of their neighbours
	std::vector<double> e;
	for (size_t i = 1; i + 1 < n; ++i)
	{
		const Vertex d = sub(P[i + 1], P[i - 1]);
		e.push_back(lineDist(P[i], P[i - 1], unit(d)) * 0.82);
	}
	const double sg = 1.48 * median(e);
	const double lim = tol + 2.5 * sg;
	// split at the farthest point until every stretch is straight within the limit (against its own fitted line)
	std::vector<size_t> br = {0, n - 1};
	auto fitted = [&](size_t a, size_t b, Vertex& c, Vertex& d) {
		if (b - a >= 2)
			fitLine3(P, a, b, c, d);
		else
			c = P[a], d = unit(sub(P[b], P[a]));
	};
	std::vector<std::pair<size_t, size_t>> todo = {{0, n - 1}};
	while (!todo.empty())
	{
		const auto [a, b] = todo.back();
		todo.pop_back();
		if (b - a < 2)
			continue;
		Vertex c, d;
		fitted(a, b, c, d);
		double worst = 0;
		for (size_t i = a; i <= b; ++i)
			worst = std::max(worst, lineDist(P[i], c, d));
		if (worst <= lim)
			continue;
		// the split point: farthest from the chord
		const Vertex ch = unit(sub(P[b], P[a]));
		size_t at = a + 1;
		double far_ = -1;
		for (size_t i = a + 1; i < b; ++i)
			if (const double q = lineDist(P[i], P[a], ch); q > far_)
				far_ = q, at = i;
		br.push_back(at);
		todo.push_back({a, at});
		todo.push_back({at, b});
	}
	std::sort(br.begin(), br.end());
	// breaks that are not needed any more
	for (size_t k = 1; k + 1 < br.size();)
	{
		Vertex c, d;
		fitted(br[k - 1], br[k + 1], c, d);
		double worst = 0;
		for (size_t i = br[k - 1]; i <= br[k + 1]; ++i)
			worst = std::max(worst, lineDist(P[i], c, d));
		if (worst <= lim)
			br.erase(br.begin() + std::ptrdiff_t(k)), k = std::max<size_t>(1, k - 1);
		else
			++k;
	}
	struct Seg
	{
		Vertex c, d;
	};
	std::vector<Seg> G;
	for (size_t k = 0; k + 1 < br.size(); ++k)
	{
		size_t a = br[k], b = br[k + 1];
		// the points right at the bends belong to both sides: left out where enough others are
		if (b - a >= 6)
			a += k ? 1 : 0, b -= k + 2 < br.size() ? 1 : 0;
		Seg s;
		fitted(a, b, s.c, s.d);
		G.push_back(s);
	}
	auto onto = [](const Seg& s, const Vertex& p) { return add(s.c, mul(s.d, dot(sub(p, s.c), s.d))); };
	std::vector<Vertex> out = {onto(G.front(), P.front())};
	for (size_t k = 1; k < G.size(); ++k)
	{
		const Vertex p = P[br[k]];
		const Vertex mid = mul(add(onto(G[k - 1], p), onto(G[k], p)), 0.5);
		Vertex v = mid;
		if (dot(G[k - 1].d, G[k].d) < std::cos(12 * kPi / 180))
		{
			Vertex x;
			double s, t;
			const double near_ = std::max(0.10, 1.2 * std::max(dist(P[br[k]], P[br[k] - 1]), dist(P[br[k]], P[br[k] + 1])));
			if (edgecore::lineCorner(G[k - 1].c, G[k - 1].d, G[k].c, G[k].d, x, s, t) && dist(x, p) < near_)
				v = x;
		}
		out.push_back(v);
	}
	out.push_back(onto(G.back(), P.back()));
	if (noise)
	{
		double s = 0;
		for (size_t k = 0; k < G.size(); ++k)
			for (size_t i = br[k]; i < br[k + 1]; ++i)
			{
				const double q = lineDist(P[i], G[k].c, G[k].d);
				s += q * q;
			}
		*noise = std::sqrt(s / double(n - 1));
	}
	return out;
}

bool joinPieces(const std::vector<Vertex>& a, const std::vector<Vertex>& b, std::vector<Vertex>& out, double maxGap, double side)
{
	if (a.size() < 2 || b.size() < 2)
		return false;
	double best = 1e300;
	for (int ra = 0; ra < 2; ++ra)
		for (int rb = 0; rb < 2; ++rb)
		{
			std::vector<Vertex> A = a, B = b;
			if (ra)
				std::reverse(A.begin(), A.end());
			if (rb)
				std::reverse(B.begin(), B.end());
			const Vertex e = A.back(), d = unit(sub(e, A[A.size() - 2]));
			// B from where it passes the end of A
			std::vector<Vertex> rest;
			double gap = 0, off = 0;
			Vertex bd = unit(sub(B[1], B[0]));
			const double s0 = dot(sub(B[0], e), d);
			if (s0 >= 0)
				rest = B, gap = s0, off = lineDist(B[0], e, d);
			else
			{
				// overlap: the place on B beside the end of A
				size_t k = 1;
				bool ok = false;
				for (; k < B.size() && !ok; ++k)
				{
					const Vertex q = sub(B[k], B[k - 1]);
					const double t = dot(sub(e, B[k - 1]), q) / std::max(1e-12, dot(q, q));
					if (t >= 0 && t <= 1 && dist(e, add(B[k - 1], mul(q, t))) <= side)
					{
						off = dist(e, add(B[k - 1], mul(q, t)));
						bd = unit(q);
						rest.assign(B.begin() + std::ptrdiff_t(k), B.end());
						ok = true;
						break;
					}
				}
				if (!ok || rest.empty())
					rest.clear();
			}
			std::vector<Vertex> joined;
			double cost = 1e300;
			if (!rest.empty() && gap <= maxGap && off <= side + 0.1 * gap && dot(d, bd) > std::cos(20 * kPi / 180))
			{
				joined = A;
				// both ends of a short gap / the end in an overlap: one straight course through them
				if (dist(e, rest.front()) < 0.03)
					joined.pop_back();
				joined.insert(joined.end(), rest.begin(), rest.end());
				cost = gap + off;
			}
			else
			{
				// around a corner
				const Vertex b0 = B[0], c0 = unit(sub(B[1], B[0]));
				Vertex x;
				double s, t;
				if (std::fabs(dot(d, c0)) < std::cos(20 * kPi / 180) && edgecore::lineCorner(e, d, b0, mul(c0, -1), x, s, t) && std::fabs(s) <= maxGap &&
				    std::fabs(t) <= maxGap && lineDist(x, e, d) < side && -s < 0.5 * dist(e, A[A.size() - 2]) && -t < 0.5 * dist(B[0], B[1]))
				{
					joined = A;
					joined.back() = x;
					joined.insert(joined.end(), B.begin() + 1, B.end());
					cost = 0.1 + std::fabs(s) + std::fabs(t);
				}
			}
			if (cost < best && joined.size() >= 2)
				best = cost, out = joined;
		}
	if (best > 1e299)
		return false;
	// a vertex in a straight run is not needed
	for (size_t i = 1; i + 1 < out.size();)
	{
		if (lineDist(out[i], out[i - 1], unit(sub(out[i + 1], out[i - 1]))) < 0.004)
			out.erase(out.begin() + std::ptrdiff_t(i));
		else
			++i;
	}
	return true;
}

const char* kindName(int k)
{
	switch (k)
	{
	case K_KERB: return "Obrubník";
	case K_EDGE: return "Roh / hrana";
	case K_WIRE: return "Vodič";
	case K_PIPE: return "Rúra";
	case K_MARKING: return "Čiara na ceste";
	case K_BOUNDARY: return "Rozhranie povrchov";
	default: return "";
	}
}

Result recognise(const PointSource& src, const Stroke& s, const Params& p)
{
	Result R;
	const Path path(s.px);
	if (path.p.size() < 2 || path.length < 1.5 * s.radiusPx || !s.project)
	{
		R.error = "short";
		return R;
	}
	Context X{src, s, path, p};
	auto under = [&](const std::vector<Stroke::Hit>& in, std::vector<VHit>& out) {
		for (const auto& h : in)
		{
			double t = 0;
			const double d = path.at(h.x, h.y, t) / s.radiusPx;
			if (d <= 1.05 && t >= 0 && t <= path.length)
				out.push_back({h.p, t, d});
		}
	};
	std::vector<VHit> H, all;
	under(s.hits, H);
	under(s.thin, all);
	all.insert(all.end(), H.begin(), H.end());
	// a thin wire against the sky has a few visible pixels only
	if (all.size() >= 3 && (p.kinds & (1u << K_WIRE)))
		wires(X, all, R);
	if (H.size() < 8 && R.options.empty())
	{
		R.error = "no points";
		return R;
	}
	std::vector<Layer> layers = layersOf(H, path.length);
	for (Layer& L : layers)
	{
		if (!centreOf(L, path.length))
			continue;
		R.strokeLength = std::max(R.strokeLength, lengthOf(L.centre));
		if (lengthOf(L.centre) < 0.15)
			continue;
		if (p.kinds & (1u << K_PIPE))
			pipes(X, L, R);
		if (p.kinds & ((1u << K_KERB) | (1u << K_EDGE) | (1u << K_MARKING) | (1u << K_BOUNDARY)))
			surfaceLines(X, L, R);
	}
	std::stable_sort(R.options.begin(), R.options.end(), [](const Found& a, const Found& b) { return a.score > b.score; });
	// too weak ones are not offered at all
	R.options.erase(std::remove_if(R.options.begin(), R.options.end(), [](const Found& f) { return f.score < 0.30; }), R.options.end());
	if (R.options.size() > 6)
		R.options.resize(6);
	if (R.options.empty())
		R.error = R.strokeLength > 0 && R.strokeLength < 0.15 ? "short" : "nothing";
	return R;
}

} // namespace brush
