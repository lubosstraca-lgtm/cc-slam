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

struct Cost
{
	double sum = 0;
	size_t near = 0;
	double sq = 0;
};

//! the points as plain arrays: the distances to a segment are then computed several at a time
struct Pts
{
	std::vector<float> a, b;
	mutable std::vector<float> d2;
	explicit Pts(const std::vector<SectionPt>& p)
	{
		a.reserve(p.size()), b.reserve(p.size());
		for (const SectionPt& q : p)
			a.push_back(q.a), b.push_back(q.b);
		d2.resize(p.size());
	}
};

//! how far every place of the section is from the nearest point (up to `reach`), in 1 cm cells: says at
//! once how much of the profile has no points under it
struct Near
{
	static constexpr double cell = 0.01;
	double x0 = 0, y0 = 0, reach = 0.045;
	int nx = 0, ny = 0;
	std::vector<float> d2;
	double perCell = 1; //!< points per occupied cell

	Near(const std::vector<SectionPt>& pts, double r)
	    : reach(r)
	{
		double x1 = -1e300, y1 = -1e300;
		x0 = y0 = 1e300;
		for (const SectionPt& p : pts)
			x0 = std::min(x0, double(p.a)), x1 = std::max(x1, double(p.a)), y0 = std::min(y0, double(p.b)), y1 = std::max(y1, double(p.b));
		x0 -= r, y0 -= r;
		nx = int((x1 + r - x0) / cell) + 2, ny = int((y1 + r - y0) / cell) + 2;
		d2.assign(size_t(nx) * size_t(ny), float(r * r));
		// the points of one cell as their mean
		std::vector<std::array<float, 3>> sum(d2.size(), {0, 0, 0});
		for (const SectionPt& p : pts)
		{
			auto& c = sum[size_t(int((p.b - y0) / cell)) * size_t(nx) + size_t(int((p.a - x0) / cell))];
			c[0] += p.a, c[1] += p.b, c[2] += 1;
		}
		const int w = int(std::ceil(r / cell));
		size_t occupied = 0;
		for (int j = 0; j < ny; ++j)
			for (int i = 0; i < nx; ++i)
			{
				const auto& c = sum[size_t(j) * size_t(nx) + size_t(i)];
				if (c[2] == 0)
					continue;
				++occupied;
				const double a = c[0] / c[2], b = c[1] / c[2];
				for (int v = std::max(0, j - w); v <= std::min(ny - 1, j + w); ++v)
					for (int u = std::max(0, i - w); u <= std::min(nx - 1, i + w); ++u)
					{
						const double ex = x0 + (u + 0.5) * cell - a, ey = y0 + (v + 0.5) * cell - b;
						float& d = d2[size_t(v) * size_t(nx) + size_t(u)];
						d = std::min(d, float(ex * ex + ey * ey));
					}
			}
		perCell = double(pts.size()) / double(std::max<size_t>(1, occupied));
	}
	//! squared distances of samples along the profile (1 cm) beyond `free`, summed, cut off at `cut`
	double miss(const std::vector<std::array<double, 2>>& V, const VecProfile& P, double free, double cut) const
	{
		double sum = 0;
		const double c2 = (cut - free) * (cut - free);
		for (size_t k = 0; k < P.segments(); ++k)
		{
			if (P.v[k].gap || P.segUnseen(k))
				continue;
			const auto &p = V[k], &q = V[(k + 1) % V.size()];
			const double L = std::hypot(q[0] - p[0], q[1] - p[1]);
			const int n = std::max(1, int(L / 0.01 + 0.5));
			const double wgt = L / 0.01 / n;
			for (int i = 0; i < n; ++i)
			{
				const double t = (i + 0.5) / n;
				const int u = int(std::floor((p[0] + t * (q[0] - p[0]) - x0) / cell)), v = int(std::floor((p[1] + t * (q[1] - p[1]) - y0) / cell));
				double e = c2;
				if (u >= 0 && v >= 0 && u < nx && v < ny)
				{
					const double d = std::max(0.0, std::sqrt(double(d2[size_t(v) * size_t(nx) + size_t(u)])) - free);
					e = std::min(c2, d * d);
				}
				sum += wgt * e;
			}
		}
		return sum;
	}
};

//! points against the profile, cut off at T; at an open end the surface goes on as it runs there (a road
//! before a kerb, the web of a rail): its points neither pull the end towards them nor push it away
Cost cost(const Pts& pts, const std::vector<std::array<double, 2>>& V, const VecProfile& P, double tol, double T)
{
	const float T2 = float(T * T), t2 = float(tol * tol);
	const size_t n = pts.a.size(), ns = P.segments();
	const float *A = pts.a.data(), *B = pts.b.data();
	float* D = pts.d2.data();
	std::fill(pts.d2.begin(), pts.d2.end(), T2);
	for (size_t k = 0; k < ns; ++k)
	{
		if (P.v[k].gap)
			continue;
		const auto &p = V[k], &q = V[(k + 1) % V.size()];
		const float px = float(p[0]), py = float(p[1]), dx = float(q[0] - p[0]), dy = float(q[1] - p[1]);
		const float l2 = dx * dx + dy * dy, il = l2 > 1e-12f ? 1.f / l2 : 0.f;
		const bool openA = P.cutEnds && !P.closed && (k == 0 || P.v[k - 1].gap), openB = P.cutEnds && !P.closed && (k + 1 == ns || P.v[k + 1].gap);
		const float on = float(0.05 / std::max(1e-3, std::hypot(q[0] - p[0], q[1] - p[1]))); // 5 cm further
		const float lo = openA ? -on : 0.f, hi = openB ? 1.f + on : 1.f;
		for (size_t i = 0; i < n; ++i)
		{
			const float ux = A[i] - px, uy = B[i] - py;
			float t = (ux * dx + uy * dy) * il;
			t = t < lo ? lo : t;
			t = t > hi ? hi : t;
			const float ex = ux - t * dx, ey = uy - t * dy, e = ex * ex + ey * ey;
			D[i] = e < D[i] ? e : D[i];
		}
	}
	Cost c;
	for (size_t i = 0; i < n; ++i)
	{
		c.sum += D[i];
		if (D[i] < t2)
			++c.near, c.sq += D[i];
	}
	return c;
}

//! points in the places that should be empty
double intruders(const Pts& pts, const VecProfile& P, const VecFit& f)
{
	size_t n = 0;
	const float cs = float(std::cos(f.rot)), sn = float(std::sin(f.rot)), da = float(f.da), db = float(f.db);
	for (const auto& e : P.empty)
	{
		const float x0 = float(e[0]), x1 = float(e[1]), y0 = float(e[2]), y1 = float(e[3]);
		for (size_t i = 0; i < pts.a.size(); ++i)
		{
			const float a = pts.a[i] - da, b = pts.b[i] - db, x = cs * a + sn * b, y = cs * b - sn * a;
			n += size_t(x > x0) & size_t(x < x1) & size_t(y > y0) & size_t(y < y1);
		}
	}
	return double(n);
}

//! samples (1 cm) of segment k and how many of them have a point within tol
std::array<size_t, 2> segSeen(const std::vector<SectionPt>& pts, const std::vector<std::array<double, 2>>& V, size_t k, double tol)
{
	size_t total = 0, seen = 0;
	const double lim = 1.5 * tol;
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
	return {total, seen};
}

//! share of the profile's length that has a point within tol (of what is expected to be seen)
double coverage(const std::vector<SectionPt>& pts, const std::vector<std::array<double, 2>>& V, const VecProfile& P, double tol)
{
	size_t total = 0, seen = 0;
	for (size_t k = 0; k < P.segments(); ++k)
	{
		if (P.v[k].gap || P.segUnseen(k))
			continue;
		const auto c = segSeen(pts, V, k, tol);
		total += c[0], seen += c[1];
	}
	return total ? std::min(1.0, double(seen) / double(total) / std::max(0.1, P.expect)) : 0;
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

bool VecProfile::vertexUnseen(size_t k) const
{
	const size_t n = segments();
	bool any = false;
	for (size_t s : {k, k == 0 ? (closed ? n - 1 : n) : k - 1}) // the segments after and before it
		if (s < n && !v[s].gap)
		{
			if (!segUnseen(s))
				return false;
			any = true;
		}
	return any;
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
	for (auto& e : m.empty)
		e = {-e[1], -e[0], e[2], e[3]};
	m.tiltMin = -tiltMax, m.tiltMax = -tiltMin;
	for (auto& g : m.ghost)
		g[0] = -g[0];
	if (ref)
		m.ref = mirroredRef(*ref);
	m.hand = {-hand[0], hand[1], -hand[2]};
	return m;
}

double VecProfile::extent() const
{
	double e = 0;
	for (const auto& q : v)
		e = std::max(e, std::max(std::fabs(q.x), std::fabs(q.y)));
	double gmax = 0;
	for (const auto& g : groups)
		if (cutGroup <= 0 || &g != &groups[size_t(cutGroup - 1) % groups.size()]) // (only lower)
			gmax = std::max({gmax, std::fabs(g.dxMin), std::fabs(g.dxMax), std::fabs(g.dyMin), std::fabs(g.dyMax)});
	return e + gmax;
}

namespace
{
std::string word(std::string s) // one word in the text ("-" = none)
{
	for (char& c : s)
		if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '/')
			c = '_';
	return s.empty() ? std::string("-") : s;
}
} // namespace

std::string vecProfileToText(const VecProfile& p)
{
	// version 2 only when the profile has something the first version did not know (older plugins
	// refuse it instead of misreading it)
	bool v2 = p.partial || p.cutEnds || !p.empty.empty() || p.tiltMin != 0 || p.tiltMax != 0 || p.cutGroup > 0;
	for (const auto& q : p.v)
		v2 = v2 || q.gap || !q.name.empty();
	std::ostringstream o;
	o.precision(6);
	o << "SNVEC " << (v2 ? 2 : 1) << '\n' << p.v.size() << ' ' << p.groups.size() << ' ' << int(p.closed);
	if (v2)
	{
		o << ' ' << int(p.partial) + 2 * int(p.cutEnds) + 4 * p.cutGroup << ' ' << p.tiltMin << ' ' << p.tiltMax << ' ' << p.empty.size();
		for (const auto& e : p.empty)
			o << ' ' << e[0] << ' ' << e[1] << ' ' << e[2] << ' ' << e[3];
	}
	o << '\n';
	for (const auto& q : p.v)
	{
		o << q.x << ' ' << q.y << ' ' << int(q.follow) << ' ' << q.group;
		if (v2)
			o << ' ' << int(q.gap) << ' ' << word(q.name);
		o << '\n';
	}
	for (const auto& g : p.groups)
		o << g.dxMin << ' ' << g.dxMax << ' ' << g.dyMin << ' ' << g.dyMax << ' ' << word(g.name) << '\n';
	return o.str();
}

bool vecProfileFromText(const std::string& s, VecProfile& out)
{
	std::istringstream in(s);
	std::string magic;
	int ver = 0;
	in >> magic >> ver;
	if (magic != "SNVEC" || (ver != 1 && ver != 2))
		return false;
	VecProfile p;
	size_t nv = 0, ng = 0;
	int closed = 0;
	in >> nv >> ng >> closed;
	if (ver == 2)
	{
		int partial = 0;
		size_t ne = 0;
		in >> partial >> p.tiltMin >> p.tiltMax >> ne;
		if (!in || ne > 100)
			return false;
		p.empty.resize(ne);
		for (auto& e : p.empty)
			in >> e[0] >> e[1] >> e[2] >> e[3];
		p.partial = (partial & 1) != 0, p.cutEnds = (partial & 2) != 0, p.cutGroup = std::max(0, partial / 4);
	}
	if (!in || nv > 10000 || ng > 100)
		return false;
	p.closed = closed != 0;
	p.v.resize(nv);
	for (auto& q : p.v)
	{
		int f = 0;
		in >> q.x >> q.y >> f >> q.group;
		q.follow = f != 0;
		if (ver == 2)
		{
			int gap = 0;
			in >> gap >> q.name;
			q.gap = gap != 0;
			if (q.name == "-")
				q.name.clear();
			std::replace(q.name.begin(), q.name.end(), '_', ' ');
		}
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
	if (p.cutGroup > int(ng))
		p.cutGroup = 0;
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

namespace
{
//! how much of the places that should be empty is taken: the share of their width (1 cm columns) with any
//! point in it, 0..1, the worst of them. By width, because ground crossing such a place is a thin line
double filled(const std::vector<SectionPt>& pts, const VecProfile& P, const VecFit& f)
{
	double worst = 0;
	const double cs = std::cos(f.rot), sn = std::sin(f.rot);
	for (const auto& e : P.empty)
	{
		const int nx = std::max(1, int((e[1] - e[0]) / 0.01 + 0.5));
		std::vector<char> column(size_t(nx), 0);
		for (const SectionPt& p : pts)
		{
			const double a = p.a - f.da, b = p.b - f.db, x = cs * a + sn * b, y = -sn * a + cs * b;
			if (x > e[0] && x < e[1] && y > e[2] && y < e[3])
				column[size_t(std::min(nx - 1, int((x - e[0]) / 0.01)))] = 1;
		}
		worst = std::max(worst, double(std::count(column.begin(), column.end(), char(1))) / double(nx));
	}
	return worst;
}
} // namespace

std::vector<std::array<double, 2>> vecApply(const VecProfile& P, const VecFit& f)
{
	std::vector<std::array<double, 2>> V;
	V.reserve(P.v.size());
	const double cs = std::cos(f.rot), sn = std::sin(f.rot);
	for (const auto& q : P.v)
	{
		double x = q.x, y = q.y;
		if (q.group > 0 && size_t(q.group) <= f.gx.size())
			x += f.gx[size_t(q.group - 1)], y += f.gy[size_t(q.group - 1)];
		V.push_back({x, y});
	}
	if (P.cutGroup > 0 && size_t(P.cutGroup) <= f.gy.size() && f.gy[size_t(P.cutGroup - 1)] < -1e-6 && !V.empty())
	{
		// cut off at a lower height: the vertices above it go where the cut crosses the sides
		const size_t n = V.size();
		size_t top = 0;
		for (size_t k = 1; k < n; ++k)
			if (V[k][1] > V[top][1] + 1e-9)
				top = k;
		const double h = V[top][1] + f.gy[size_t(P.cutGroup - 1)];
		size_t i0 = 0, i1 = n - 1;
		while (i0 < top && V[i0][1] <= h)
			++i0;
		while (i1 > top && V[i1][1] <= h)
			--i1;
		auto cross = [&](size_t in, size_t outside) {
			const double t = (h - V[outside][1]) / (V[in][1] - V[outside][1]);
			return V[outside][0] + t * (V[in][0] - V[outside][0]);
		};
		const double xa = i0 > 0 ? cross(i0, i0 - 1) : V[i0][0], xb = i1 + 1 < n ? cross(i1, i1 + 1) : V[i1][0];
		for (size_t k = i0; k <= i1; ++k)
			V[k] = {k <= top ? xa : xb, h};
	}
	for (auto& q : V)
		q = {f.da + cs * q[0] - sn * q[1], f.db + sn * q[0] + cs * q[1]};
	return V;
}

VecFit vecFlip(VecFit f)
{
	f.da = -f.da;
	f.rot = -f.rot;
	for (double& g : f.gx)
		g = -g;
	return f;
}

namespace
{
//! one point per cell of `cell` (the first one in it)
std::vector<std::array<float, 2>> thinned(const std::vector<std::array<float, 2>>& p, double cell)
{
	std::vector<std::pair<std::pair<int, int>, size_t>> key;
	key.reserve(p.size());
	for (size_t k = 0; k < p.size(); ++k)
		key.push_back({{int(std::floor(p[k][0] / cell)), int(std::floor(p[k][1] / cell))}, k});
	std::sort(key.begin(), key.end());
	std::vector<std::array<float, 2>> out;
	for (size_t k = 0; k < key.size(); ++k)
		if (k == 0 || key[k].first != key[k - 1].first)
			out.push_back(p[key[k].second]);
	return out;
}

//! 1 on a point ... 0 at `tol` from the nearest one, on a grid round the points
struct NearGrid
{
	double x0 = 0, y0 = 0, cell = 0.003;
	int nx = 0, ny = 0;
	std::vector<float> v;
	void make(const std::vector<std::array<float, 2>>& p, double c, double tol)
	{
		cell = c;
		double x1 = -1e300, y1 = -1e300;
		x0 = y0 = 1e300;
		for (const auto& q : p)
			x0 = std::min(x0, double(q[0])), x1 = std::max(x1, double(q[0])), y0 = std::min(y0, double(q[1])), y1 = std::max(y1, double(q[1]));
		if (p.empty())
			x0 = x1 = y0 = y1 = 0;
		x0 -= tol + cell, y0 -= tol + cell;
		nx = int((x1 + tol + cell - x0) / cell) + 2, ny = int((y1 + tol + cell - y0) / cell) + 2;
		v.assign(size_t(nx) * size_t(ny), 0.f);
		const int w = int(std::ceil(tol / cell));
		const double t2 = 1.0 / (tol * tol);
		for (const auto& q : p)
		{
			const int i = int((q[0] - x0) / cell), j = int((q[1] - y0) / cell);
			for (int b = std::max(0, j - w); b <= std::min(ny - 1, j + w); ++b)
				for (int a = std::max(0, i - w); a <= std::min(nx - 1, i + w); ++a)
				{
					const double ex = x0 + a * cell - q[0], ey = y0 + b * cell - q[1];
					float& f = v[size_t(b) * size_t(nx) + size_t(a)];
					f = std::max(f, float(1.0 - (ex * ex + ey * ey) * t2));
				}
		}
	}
};
//! the grid's value at (x, y), between its nodes linearly
inline double gridAt(const std::vector<float>& v, int nx, int ny, double x0, double y0, double cell, double x, double y)
{
	const double u = (x - x0) / cell, w = (y - y0) / cell;
	if (!(u >= 0 && w >= 0 && u < nx - 1 && w < ny - 1))
		return 0;
	const int i = int(u), j = int(w);
	const double a = u - i, b = w - j;
	const float* p = &v[size_t(j) * size_t(nx) + size_t(i)];
	return (1 - b) * ((1 - a) * p[0] + a * p[1]) + b * ((1 - a) * p[nx] + a * p[nx + 1]);
}
void refGrid(VecRef& r)
{
	NearGrid g;
	g.make(r.pts, r.cell, r.tol);
	r.x0 = g.x0, r.y0 = g.y0, r.nx = g.nx, r.ny = g.ny;
	r.near.swap(g.v);
}
} // namespace

std::shared_ptr<const VecRef> mirroredRef(const VecRef& r)
{
	auto m = std::make_shared<VecRef>(r);
	for (auto& q : m->pts)
		q[0] = -q[0];
	refGrid(*m);
	return m;
}

std::shared_ptr<const VecRef> makeVecRef(const VecProfile& P, const std::vector<std::vector<SectionPt>>& sections, const std::vector<VecFit>& fits)
{
	auto R = std::make_shared<VecRef>();
	std::vector<std::array<float, 2>> all;
	double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
	for (size_t s = 0; s < sections.size() && s < fits.size(); ++s)
	{
		// the outline of the object there, unrotated
		VecFit f = fits[s];
		f.da = f.db = f.rot = 0;
		const auto V = vecApply(P, f);
		std::vector<std::array<double, 4>> seg;
		for (size_t k = 0; k < P.segments(); ++k)
			if (!P.v[k].gap)
				seg.push_back({V[k][0], V[k][1], V[(k + 1) % V.size()][0], V[(k + 1) % V.size()][1]});
		for (size_t k = 0; k + 1 < P.ghost.size(); k += 2)
			seg.push_back({P.ghost[k][0], P.ghost[k][1], P.ghost[k + 1][0], P.ghost[k + 1][1]});
		for (const auto& q : seg)
			x0 = std::min({x0, q[0], q[2]}), x1 = std::max({x1, q[0], q[2]}), y0 = std::min({y0, q[1], q[3]}), y1 = std::max({y1, q[1], q[3]});
		const double reach = std::hypot(x1 - x0, y1 - y0) > 0.5 && P.ghost.empty() ? 0.05 : 0.025;
		const double c = std::cos(fits[s].rot), n = std::sin(fits[s].rot);
		for (const SectionPt& p : sections[s])
		{
			const double x = c * p.a + n * p.b, y = -n * p.a + c * p.b;
			if (x < x0 - reach || x > x1 + reach || y < y0 - reach || y > y1 + reach)
				continue;
			for (const auto& q : seg)
			{
				const double dx = q[2] - q[0], dy = q[3] - q[1], L2 = dx * dx + dy * dy;
				const double t = L2 > 0 ? std::clamp(((x - q[0]) * dx + (y - q[1]) * dy) / L2, 0.0, 1.0) : 0.0;
				const double ex = x - q[0] - t * dx, ey = y - q[1] - t * dy;
				if (ex * ex + ey * ey < reach * reach)
				{
					all.push_back({float(x), float(y)});
					break;
				}
			}
		}
	}
	const double size = std::hypot(x1 - x0, y1 - y0);
	R->cell = std::clamp(size / 200, 0.003, 0.008);
	R->tol = 4 * R->cell;
	R->pts = thinned(all, R->cell);
	R->turns = size > 0.5;
	if (R->pts.size() < 15)
		return nullptr;
	refGrid(*R);
	return R;
}

bool snapToPoints(const std::vector<SectionPt>& pts, const VecProfile& P, VecFit& f, double reach)
{
	const size_t ng = P.groups.size();
	f.gx.resize(ng, 0.0), f.gy.resize(ng, 0.0);
	if (P.ghost.empty())
	{
		// shift, dimensions and (within its limits) the tilt; seen in part: again without the rest
		VecFit init = f;
		VecFit g = fitVecProfile(pts, P, init, reach, reach, 0.015, false);
		if (!g.ok || g.coverage < 0.15)
			return false;
		if (P.tiltMax - P.tiltMin < 1e-6)
			g.rot = f.rot;
		f = g;
		return true;
	}
	double size = 0.05;
	for (const auto& q : P.ghost)
		size = std::max({size, std::fabs(q[0]), std::fabs(q[1])});
	const bool turns = P.tiltMax - P.tiltMin > 1e-6;
	VecFit g = f;
	for (int it = 0; it < 40; ++it)
	{
		const double T = std::max(0.010, reach * std::pow(0.93, it));
		VecFit s = g;
		s.da = s.db = s.rot = 0;
		const auto V = vecApply(P, s);
		std::vector<std::array<double, 4>> seg;
		for (size_t k = 0; k < P.segments(); ++k)
			if (!P.v[k].gap)
				seg.push_back({V[k][0], V[k][1], V[(k + 1) % V.size()][0], V[(k + 1) % V.size()][1]});
		for (size_t k = 0; k + 1 < P.ghost.size(); k += 2)
			seg.push_back({P.ghost[k][0], P.ghost[k][1], P.ghost[k + 1][0], P.ghost[k + 1][1]});
		const double c = std::cos(g.rot), n = std::sin(g.rot);
		// least squares of the shift (and the rotation) from the distances along the normals
		double A[3][3] = {}, B[3] = {};
		size_t used = 0;
		for (const SectionPt& p : pts)
		{
			const double a = p.a - g.da, b = p.b - g.db, x = c * a + n * b, y = -n * a + c * b;
			double best = T * T, nx = 0, ny = 0;
			for (const auto& q : seg)
			{
				const double dx = q[2] - q[0], dy = q[3] - q[1], L2 = dx * dx + dy * dy;
				const double t = L2 > 0 ? std::clamp(((x - q[0]) * dx + (y - q[1]) * dy) / L2, 0.0, 1.0) : 0.0;
				const double ex = x - q[0] - t * dx, ey = y - q[1] - t * dy, d = ex * ex + ey * ey;
				if (d < best)
					best = d, nx = ex, ny = ey;
			}
			if (best >= T * T)
				continue;
			++used;
			const double d = std::sqrt(best), w = (1 - best / (T * T)) * (1 - best / (T * T));
			if (d < 1e-6)
				continue;
			nx /= d, ny /= d;
			const double J[3] = {nx, ny, turns ? x * ny - y * nx : 0.0};
			for (int i = 0; i < 3; ++i)
			{
				B[i] += w * J[i] * d;
				for (int j = 0; j < 3; ++j)
					A[i][j] += w * J[i] * J[j];
			}
		}
		if (used < 8)
			return false;
		// (what the points do not say stays)
		const double damp = 0.05 * double(used);
		A[0][0] += damp, A[1][1] += damp, A[2][2] += damp * size * size;
		double M[3][4];
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
				M[i][j] = A[i][j];
			M[i][3] = B[i];
		}
		for (int i = 0; i < 3; ++i)
			for (int r = 0; r < 3; ++r)
				if (r != i)
				{
					const double k = M[r][i] / M[i][i];
					for (int j = i; j < 4; ++j)
						M[r][j] -= k * M[i][j];
				}
		const double x = M[0][3] / M[0][0], y = M[1][3] / M[1][1], r = turns ? M[2][3] / M[2][2] : 0;
		g.da += c * x - n * y, g.db += n * x + c * y;
		if (turns)
			g.rot = std::clamp(g.rot + r, std::min(P.tiltMin, f.rot), std::max(P.tiltMax, f.rot));
	}
	if (std::hypot(g.da - f.da, g.db - f.db) > 2 * reach)
		return false;
	g.ok = true;
	f = g;
	return true;
}

bool guessPlace(const std::vector<SectionPt>& ptsIn, const VecProfile& P, VecFit& out)
{
	if (P.ghost.empty() || P.v.empty())
		return false;
	std::vector<std::array<double, 4>> seg;
	double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
	auto put = [&](double ax, double ay, double bx, double by) {
		seg.push_back({ax, ay, bx, by});
		x0 = std::min({x0, ax, bx}), x1 = std::max({x1, ax, bx}), y0 = std::min({y0, ay, by}), y1 = std::max({y1, ay, by});
	};
	for (size_t k = 0; k < P.segments(); ++k)
		if (!P.v[k].gap)
			put(P.v[k].x, P.v[k].y, P.v[(k + 1) % P.v.size()].x, P.v[(k + 1) % P.v.size()].y);
	for (size_t k = 0; k + 1 < P.ghost.size(); k += 2)
		put(P.ghost[k][0], P.ghost[k][1], P.ghost[k + 1][0], P.ghost[k + 1][1]);
	double px0 = 1e300, px1 = -1e300;
	for (const auto& q : P.v)
		px0 = std::min(px0, q.x), px1 = std::max(px1, q.x);
	std::vector<std::array<double, 2>> along; // every ~1 cm
	for (const auto& q : seg)
	{
		const int n = std::max(1, int(std::hypot(q[2] - q[0], q[3] - q[1]) / 0.01));
		for (int i = 0; i < n; ++i)
			along.push_back({q[0] + (q[2] - q[0]) * (i + 0.5) / n, q[1] + (q[3] - q[1]) * (i + 0.5) / n});
	}
	const bool two = std::any_of(P.v.begin(), P.v.end(), [](const VecVertex& q) { return q.gap; });
	const double reach = std::max({std::fabs(x0), std::fabs(x1), std::fabs(y0), std::fabs(y1)}) * 2 + 0.1;
	std::vector<std::array<float, 2>> t;
	for (const SectionPt& p : ptsIn)
		if (std::hypot(p.a, p.b) < reach)
			t.push_back({p.a, p.b});
	t = thinned(t, 0.004);
	std::vector<SectionPt> pts;
	for (const auto& q : t)
		pts.push_back({q[0], q[1], 0, 0, 0, 0});
	if (pts.size() < 15)
		return false;
	NearGrid G;
	G.make(t, 0.004, 0.012);
	const double least = 0.3;
	double best = least;
	for (size_t k = 0; k < along.size(); k += 2)
	{
		VecFit f;
		f.gx.assign(P.groups.size(), 0.0), f.gy.assign(P.groups.size(), 0.0);
		f.da = -along[k][0], f.db = -along[k][1];
		if (!snapToPoints(pts, P, f, 0.035))
			continue;
		const double c = std::cos(f.rot), n = std::sin(f.rot);
		// (of a track: of the rail that is there less)
		double half[2] = {0, 0}, all[2] = {0, 0};
		for (const auto& q : along)
		{
			const int side = two && q[0] > 0.5 * (x0 + x1);
			all[side] += 1;
			half[side] += gridAt(G.v, G.nx, G.ny, G.x0, G.y0, G.cell, f.da + c * q[0] - n * q[1], f.db + n * q[0] + c * q[1]);
		}
		const double on = two ? std::min(half[0] / std::max(1.0, all[0]), half[1] / std::max(1.0, all[1])) : half[0] / std::max(1.0, all[0]);
		// the points where the object should be, but which do not lie on it
		size_t in = 0, off = 0;
		double high[3] = {-1e300, -1e300, -1e300}; // the highest points over the profile itself: its top
		for (const auto& p : t)
		{
			const double a = p[0] - f.da, b = p[1] - f.db, x = c * a + n * b, y = -n * a + c * b;
			if (x > px0 - 0.01 && x < px1 + 0.01 && y < y1 + 0.15 && y > high[2])
				high[2] = y, std::sort(high, high + 3, [](double u, double v) { return u > v; });
			if (x < x0 || x > x1 || y < y0 + 0.02 || y > y1 + 0.10)
				continue;
			++in;
			double d = 1e300;
			for (const auto& q : seg)
			{
				const double dx = q[2] - q[0], dy = q[3] - q[1], l2 = dx * dx + dy * dy, u = l2 > 0 ? std::clamp(((x - q[0]) * dx + (y - q[1]) * dy) / l2, 0.0, 1.0) : 0;
				d = std::min(d, std::hypot(x - q[0] - u * dx, y - q[1] - u * dy));
			}
			off += d > 0.010;
		}
		// (a third of the outline is what one side shows)
		const double s = std::min(1.0, on / 0.3) * (in ? 1.0 - double(off) / double(in) : 0.0) * std::max(0.0, 1.0 - std::fabs(high[2] - y1) / 0.05);
		if (s > best)
			best = s, out = f;
	}
	return best > least;
}

RefFit fitVecRef(const std::vector<SectionPt>& pts, const VecRef& R, const VecFit& init, double gate)
{
	RefFit out;
	// the section thinned alike, within reach
	const double rx = std::max(std::fabs(R.x0), std::fabs(R.x0 + R.nx * R.cell)), ry = std::max(std::fabs(R.y0), std::fabs(R.y0 + R.ny * R.cell));
	const double reach = std::hypot(rx, ry) + gate + 0.08;
	std::vector<std::array<float, 2>> S;
	for (const SectionPt& p : pts)
		if (std::fabs(p.a - init.da) < reach && std::fabs(p.b - init.db) < reach)
			S.push_back({p.a, p.b});
	S = thinned(S, R.cell);
	if (S.size() < 8)
		return out;
	NearGrid G;
	G.make(S, R.cell, R.tol);
	const double diag = std::max(0.05, std::hypot(R.nx * R.cell, R.ny * R.cell));
	// the reference on the points, and the points round it on the reference
	auto score = [&](double da, double db, double rot) {
		const double c = std::cos(rot), n = std::sin(rot);
		double there = 0;
		for (const auto& q : R.pts)
			there += gridAt(G.v, G.nx, G.ny, G.x0, G.y0, G.cell, c * q[0] - n * q[1] + da, n * q[0] + c * q[1] + db);
		there /= double(R.pts.size());
		double on = 0;
		size_t in = 0;
		for (const auto& p : S)
		{
			const double a = p[0] - da, b = p[1] - db, x = c * a + n * b, y = -n * a + c * b;
			if (x < R.x0 || y < R.y0 || x > R.x0 + R.nx * R.cell || y > R.y0 + R.ny * R.cell)
				continue;
			const double v = gridAt(R.near, R.nx, R.ny, R.x0, R.y0, R.cell, x, y);
			on += v;
			++in;
		}
		return there * (0.7 + 0.3 * (in ? on / double(in) : 0.0));
	};
	double best[3] = {init.da, init.db, init.rot}, sc = -1;
	// a grid finer than the reach of a point, then smaller and smaller steps round the best one
	const double st = std::max(0.006, 0.6 * R.tol);
	const int n = gate > 0 ? int(std::ceil(gate / st)) : 0;
	const double stp = n ? gate / n : 0;
	for (int i = -n; i <= n; ++i)
		for (int j = -n; j <= n; ++j)
		{
			const double da = init.da + i * stp, db = init.db + j * stp;
			// (of two alike the one nearer to where it is expected)
			const double v = score(da, db, init.rot) - 0.05 * (std::hypot(i * stp, j * stp) / 0.1);
			if (v > sc)
				sc = v, best[0] = da, best[1] = db;
		}
	sc = score(best[0], best[1], best[2]);
	for (double h = std::max(0.002, 0.5 * stp); h > 0.0002; h *= 0.5)
		for (int it = 0; it < 12; ++it)
		{
			bool better = false;
			for (int k = 0; k < (R.turns ? 3 : 2); ++k)
				for (int sg : {-1, 1})
				{
					double t[3] = {best[0], best[1], best[2]};
					t[k] += sg * (k == 2 ? 2 * h / diag : h);
					if (std::fabs(t[0] - init.da) > gate + 1e-9 || std::fabs(t[1] - init.db) > gate + 1e-9 || std::fabs(t[2] - init.rot) > 0.026)
						continue;
					const double v = score(t[0], t[1], t[2]);
					if (v > sc + 1e-9)
						sc = v, std::copy(t, t + 3, best), better = true;
				}
			if (!better)
				break;
		}
	out.ok = true;
	out.da = best[0], out.db = best[1], out.rot = best[2], out.score = sc;
	double other = 0;
	const double d = std::max(0.03, 0.12 * diag);
	for (int sg : {-1, 1})
		for (double up : {-0.02, 0.0, 0.02})
			other = std::max(other, score(best[0] + sg * d, best[1] + up, best[2]));
	out.sharp = sc > 0 ? std::clamp((sc - other) / sc, 0.0, 1.0) : 0;
	return out;
}

std::vector<double> vecSegmentsSeen(const std::vector<SectionPt>& pts, const VecProfile& P, const VecFit& f, double tol)
{
	const auto V = vecApply(P, f);
	const size_t n = P.segments();
	std::vector<double> out(n, 1.0);
	std::vector<std::vector<SectionPt>> of(n);
	const double lim = 1.5 * tol;
	for (const SectionPt& p : pts)
	{
		size_t best = n;
		double bd = lim * lim;
		for (size_t k = 0; k < n; ++k)
		{
			if (P.v[k].gap)
				continue;
			const auto &u = V[k], &w = V[(k + 1) % V.size()];
			const double dx = w[0] - u[0], dy = w[1] - u[1], l2 = dx * dx + dy * dy;
			const double t = l2 > 0 ? std::max(0.0, std::min(1.0, ((p.a - u[0]) * dx + (p.b - u[1]) * dy) / l2)) : 0;
			const double ex = p.a - u[0] - t * dx, ey = p.b - u[1] - t * dy, e = ex * ex + ey * ey;
			if (e < bd)
				bd = e, best = k;
		}
		if (best < n)
			of[best].push_back(p);
	}
	for (size_t k = 0; k < n; ++k)
		if (!P.v[k].gap)
		{
			// a segment with next to no points of its own (but short ones between two seen ones)
			const auto &u = V[k], &w = V[(k + 1) % V.size()];
			const double L = std::hypot(w[0] - u[0], w[1] - u[1]);
			std::vector<SectionPt> own = of[k];
			if (L < 0.02 || double(own.size()) > 0.5 * L / 0.01)
				for (size_t j : {k == 0 ? n : k - 1, k + 1})
					if (j < n && !P.v[j].gap)
						own.insert(own.end(), of[j].begin(), of[j].end());
			const auto c = segSeen(own, V, k, tol);
			out[k] = double(c[1]) / double(std::max<size_t>(1, c[0]));
		}
	return out;
}

VecFit fitVecProfile(const std::vector<SectionPt>& ptsIn, const VecProfile& P, const VecFit& init, double searchA, double searchB, double tol, bool grid)
{
	// only the points that the profile can reach (near one of its segments - two rails have nothing
	// between them), at most ~1500 of them (even thinning)
	std::vector<SectionPt> pts;
	{
		double gx0 = 0, gx1 = 0, gy0 = 0, gy1 = 0;
		for (const auto& g : P.groups)
			gx0 = std::min(gx0, g.dxMin), gx1 = std::max(gx1, g.dxMax), gy0 = std::min(gy0, g.dyMin), gy1 = std::max(gy1, g.dyMax);
		const double m = 3 * tol, tilt = std::max(std::fabs(P.tiltMin), std::fabs(P.tiltMax));
		std::vector<std::array<double, 4>> box;
		for (size_t k = 0; k < P.segments(); ++k)
		{
			if (P.v[k].gap)
				continue;
			const VecVertex &p = P.v[k], &q = P.v[(k + 1) % P.v.size()];
			const double tx = tilt * std::max(std::fabs(p.y), std::fabs(q.y)), ty = tilt * std::max(std::fabs(p.x), std::fabs(q.x));
			box.push_back({std::min(p.x, q.x) + init.da - searchA + gx0 - m - tx, std::max(p.x, q.x) + init.da + searchA + gx1 + m + tx,
			               std::min(p.y, q.y) + init.db - searchB + gy0 - m - ty, std::max(p.y, q.y) + init.db + searchB + gy1 + m + ty});
		}
		for (const auto& e : P.empty)
		{
			const double tx = tilt * std::max(std::fabs(e[2]), std::fabs(e[3])), ty = tilt * std::max(std::fabs(e[0]), std::fabs(e[1]));
			box.push_back({e[0] + init.da - searchA - tx, e[1] + init.da + searchA + tx, e[2] + init.db - searchB - ty, e[3] + init.db + searchB + ty});
		}
		for (const SectionPt& q : ptsIn)
			for (const auto& b : box)
				if (q.a >= b[0] && q.a <= b[1] && q.b >= b[2] && q.b <= b[3])
				{
					pts.push_back(q);
					break;
				}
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
	F.rot = std::max(P.tiltMin, std::min(P.tiltMax, F.rot));
	const bool tilts = P.tiltMax - P.tiltMin > 1e-6;
	// (not what `init` had: it may be the fit of another place)
	F.ok = false, F.coverage = 0, F.near = 0, F.rms = 0, F.cost = 9 * tol * tol;
	if (P.v.size() < 2 || pts.size() < 5)
		return F;
	const double a0 = init.da, b0 = init.db;
	// both ways: the points should lie on the profile, and the profile should not run where there are none
	// (what is known to be unseen aside) - without the second a width could grow freely
	const Pts all(pts);
	const Near spread(pts, 3 * tol);
	// what nothing decides (the width of a barrier whose top is not seen, the tilt) stays as drawn
	const auto prior = [&](const VecFit& f) {
		double e = tilts ? std::pow(f.rot / std::max(std::fabs(P.tiltMin), std::fabs(P.tiltMax)), 2) : 0.0;
		for (size_t g = 0; g < ng; ++g)
		{
			const double rx = std::max(std::fabs(P.groups[g].dxMin), std::fabs(P.groups[g].dxMax)), ry = std::max(std::fabs(P.groups[g].dyMin), std::fabs(P.groups[g].dyMax));
			e += (rx > 0 ? std::pow(f.gx[g] / rx, 2) : 0.0) + (ry > 0 ? std::pow(f.gy[g] / ry, 2) : 0.0);
		}
		return 0.05 * spread.perCell * 4 * tol * tol * e;
	};
	// cut-off; narrower for the last steps (ground beside the foot pulls less) and for a small shape with
	// other surfaces close by (under the head of a rail its web)
	const double wide = P.empty.empty() ? 3 * tol : 2 * tol, narrow = P.empty.empty() ? 2 * tol : 1.5 * tol;
	double T = wide;
	auto eval = [&](const VecFit& f) {
		const auto V = vecApply(P, f);
		return cost(all, V, P, tol, T).sum + 9 * tol * tol * intruders(all, P, f) + spread.perCell * spread.miss(V, P, 0.5 * tol, T) + prior(f);
	};
	if (grid)
	{
		// the grid with a part of the points
		std::vector<SectionPt> few;
		for (size_t k = 0, st = pts.size() / 500 + 1; k < pts.size(); k += st)
			few.push_back(pts[k]);
		const Pts part(few);
		auto eval = [&](const VecFit& f) {
			const auto V = vecApply(P, f);
			return (cost(part, V, P, tol, wide).sum + 9 * tol * tol * intruders(part, P, f)) * (double(all.a.size()) / double(part.a.size())) + spread.perCell * spread.miss(V, P, 0.5 * tol, wide) + prior(f);
		};
		double best = eval(F);
		// coarse grid of the shift (groups at their start values), then of every group alone
		const double st = std::max(0.01, std::min(searchA, searchB) / 15);
		VecFit g = F;
		// a wide profile whose tilt is not known yet (init.ok: it comes from the last station): also tilted
		const std::vector<double> rots = tilts && !init.ok && 0.5 * (P.tiltMax - P.tiltMin) * P.extent() > 8 * tol
		                                     ? std::vector<double>{F.rot, P.tiltMin / 2, P.tiltMax / 2}
		                                     : std::vector<double>{F.rot};
		for (double r : rots)
			for (double da = -searchA; da <= searchA + 1e-9; da += st)
				for (double db = -searchB; db <= searchB + 1e-9; db += st)
				{
					g.da = a0 + da, g.db = b0 + db, g.rot = r;
					const double c = eval(g);
					if (c < best)
						best = c, F = g;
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
		if (tilts)
		{
			VecFit h = F;
			for (double t = P.tiltMin; t <= P.tiltMax + 1e-9; t += std::max(0.005, (P.tiltMax - P.tiltMin) / 24))
			{
				h.rot = t;
				const double c = eval(h);
				if (c < best)
					best = c, F.rot = t;
			}
		}
	}
	double best = eval(F);
	// where the top is cut off comes first: the whole would rather sink than have its top lowered
	const size_t cutG = P.cutGroup > 0 && size_t(P.cutGroup) <= ng && P.groups[size_t(P.cutGroup - 1)].dyMax - P.groups[size_t(P.cutGroup - 1)].dyMin > 1e-6 ? size_t(P.cutGroup - 1) : ng;
	const auto cutScan = [&]() {
		VecFit h = F;
		for (double t = P.groups[cutG].dyMin; t <= P.groups[cutG].dyMax + 1e-9; t += 0.01)
		{
			h.gy[cutG] = t;
			const double c = eval(h);
			if (c < best)
				best = c, F.gy[cutG] = t;
		}
	};
	if (cutG < ng)
		cutScan();
	if (std::min(searchA, searchB) >= 0.02)
	{
		// a small grid round the start: thin shapes (the head of a rail) have false places 1 - 3 cm away
		const VecFit c0 = F;
		VecFit g = F;
		const double r = 0.03, st = 0.0075;
		for (double da = -r; da <= r + 1e-9; da += st)
			for (double db = -r; db <= r + 1e-9; db += st)
			{
				g.da = std::max(a0 - searchA, std::min(a0 + searchA, c0.da + da));
				g.db = std::max(b0 - searchB, std::min(b0 + searchB, c0.db + db));
				const double c = eval(g);
				if (c < best)
					best = c, F = g;
			}
	}
	// coordinate descent with halving steps (the rotation: the same step at the far end of the profile)
	const double lever = std::max(0.05, P.extent());
	double step = grid ? 0.01 : std::max(0.004, std::min(searchA, searchB) / 4);
	while (step > 0.0005)
	{
		bool improved = false;
		for (int k = 0; k < int(2 + 2 * ng) + (tilts ? 1 : 0); ++k)
		{
			double* x;
			double lo, hi, scale = 1;
			if (k == int(2 + 2 * ng))
				x = &F.rot, lo = P.tiltMin, hi = P.tiltMax, scale = 1 / lever;
			else if (k == 0)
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
				*x = std::max(lo, std::min(hi, old + s * scale));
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
		if (cutG < ng)
			for (double s : {step, -step})
			{
				// up or down as a whole with the top staying where it is
				VecFit g = F;
				g.db = std::max(b0 - searchB, std::min(b0 + searchB, F.db + s));
				g.gy[cutG] = std::max(P.groups[cutG].dyMin, std::min(P.groups[cutG].dyMax, F.gy[cutG] - (g.db - F.db)));
				const double c = eval(g);
				if (c < best - 1e-12)
				{
					best = c, F = g, improved = true;
					break;
				}
			}
		if (!improved)
		{
			step *= 0.5;
			if (step < 0.004 && T > narrow)
				T = narrow, best = eval(F);
		}
	}
	const auto V = vecApply(P, F);
	const Cost c = cost(all, V, P, tol, 3 * tol);
	F.cost = c.sum / double(pts.size());
	F.near = c.near;
	F.rms = c.near ? std::sqrt(c.sq / double(c.near)) : 0;
	F.coverage = coverage(pts, V, P, tol) * std::max(0.0, 1.0 - 1.25 * filled(ptsIn, P, F));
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
	auto toForward = [](const VecFit& f) { return vecFlip(f); };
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
