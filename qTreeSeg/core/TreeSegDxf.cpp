#include "TreeSegDxf.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iomanip>
#include <locale>
#include <sstream>
#include <unordered_map>

namespace treeseg
{
namespace
{

using P2 = std::array<double, 2>;
using P3 = std::array<double, 3>;
using Line2 = std::vector<P2>;

// ------------------------------------------------------------- marching squares
// nodes at cell centres; returns polylines (closed ones repeat the first point)
std::vector<Line2> isolines(int nx, int ny, double x0, double y0, double cell, const std::function<float(int, int)>& val,
                            const std::function<bool(int, int)>& valid, double level)
{
	std::vector<std::pair<uint64_t, uint64_t>> segs;
	std::unordered_map<uint64_t, P2> pos;
	auto X = [&](double i) { return x0 + (i + 0.5) * cell; };
	auto Y = [&](double j) { return y0 + (j + 0.5) * cell; };
	auto hid = [&](int i, int j) { return (uint64_t(j) * uint64_t(nx) + uint64_t(i)) * 2; };
	auto vid = [&](int i, int j) { return (uint64_t(j) * uint64_t(nx) + uint64_t(i)) * 2 + 1; };
	for (int j = 0; j + 1 < ny; ++j)
		for (int i = 0; i + 1 < nx; ++i)
		{
			if (!valid(i, j) || !valid(i + 1, j) || !valid(i + 1, j + 1) || !valid(i, j + 1))
				continue;
			double v0 = val(i, j), v1 = val(i + 1, j), v2 = val(i + 1, j + 1), v3 = val(i, j + 1);
			int c = (v0 >= level ? 1 : 0) | (v1 >= level ? 2 : 0) | (v2 >= level ? 4 : 0) | (v3 >= level ? 8 : 0);
			if (c == 0 || c == 15)
				continue;
			auto t = [&](double a, double b) { return (level - a) / (b - a); };
			uint64_t e[4] = {hid(i, j), vid(i + 1, j), hid(i, j + 1), vid(i, j)};
			auto edgePt = [&](int k) -> P2 {
				switch (k)
				{
				case 0:
					return {X(i + t(v0, v1)), Y(j)};
				case 1:
					return {X(i + 1), Y(j + t(v1, v2))};
				case 2:
					return {X(i + t(v3, v2)), Y(j + 1)};
				default:
					return {X(i), Y(j + t(v0, v3))};
				}
			};
			auto add = [&](int a, int b) {
				pos[e[a]] = edgePt(a);
				pos[e[b]] = edgePt(b);
				segs.push_back({e[a], e[b]});
			};
			double centre = 0.25 * (v0 + v1 + v2 + v3);
			switch (c)
			{
			case 1: add(3, 0); break;
			case 2: add(0, 1); break;
			case 3: add(3, 1); break;
			case 4: add(1, 2); break;
			case 5:
				if (centre >= level) { add(0, 1); add(2, 3); }
				else { add(3, 0); add(1, 2); }
				break;
			case 6: add(0, 2); break;
			case 7: add(3, 2); break;
			case 8: add(2, 3); break;
			case 9: add(0, 2); break;
			case 10:
				if (centre >= level) { add(3, 0); add(1, 2); }
				else { add(0, 1); add(2, 3); }
				break;
			case 11: add(1, 2); break;
			case 12: add(1, 3); break;
			case 13: add(0, 1); break;
			case 14: add(3, 0); break;
			}
		}
	// chain segments
	std::unordered_map<uint64_t, std::vector<size_t>> at;
	for (size_t s = 0; s < segs.size(); ++s)
	{
		at[segs[s].first].push_back(s);
		at[segs[s].second].push_back(s);
	}
	std::vector<char> used(segs.size(), 0);
	std::vector<Line2> lines;
	auto walk = [&](size_t s0, uint64_t from) {
		Line2 L;
		L.push_back(pos[from]);
		uint64_t cur = from;
		size_t s = s0;
		for (;;)
		{
			used[s] = 1;
			uint64_t nxt = (segs[s].first == cur) ? segs[s].second : segs[s].first;
			L.push_back(pos[nxt]);
			cur = nxt;
			size_t ns = SIZE_MAX;
			for (size_t c : at[cur])
				if (!used[c])
				{
					ns = c;
					break;
				}
			if (ns == SIZE_MAX)
				break;
			s = ns;
		}
		return L;
	};
	// open chains first (start at an end point)
	for (auto& kv : at)
		if (kv.second.size() == 1 && !used[kv.second[0]])
			lines.push_back(walk(kv.second[0], kv.first));
	for (size_t s = 0; s < segs.size(); ++s)
		if (!used[s])
			lines.push_back(walk(s, segs[s].first));
	return lines;
}

double dist2(const P2& a, const P2& b) { return (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]); }

Line2 simplify2(const Line2& in, double tol)
{
	if (in.size() <= 3)
		return in;
	std::vector<char> keep(in.size(), 0);
	keep.front() = keep.back() = 1;
	std::vector<std::pair<size_t, size_t>> st{{0, in.size() - 1}};
	// closed ring: split at the farthest point from the start
	bool closed = dist2(in.front(), in.back()) < 1e-12;
	if (closed)
	{
		size_t far = 0;
		double fd = -1;
		for (size_t i = 1; i + 1 < in.size(); ++i)
			if (dist2(in[i], in[0]) > fd)
			{
				fd = dist2(in[i], in[0]);
				far = i;
			}
		keep[far] = 1;
		st = {{0, far}, {far, in.size() - 1}};
	}
	while (!st.empty())
	{
		auto ab = st.back();
		st.pop_back();
		size_t a = ab.first, b = ab.second;
		double ux = in[b][0] - in[a][0], uy = in[b][1] - in[a][1], L2 = ux * ux + uy * uy;
		double best = -1;
		size_t bi = a;
		for (size_t i = a + 1; i < b; ++i)
		{
			double vx = in[i][0] - in[a][0], vy = in[i][1] - in[a][1];
			double t = L2 > 0 ? std::max(0.0, std::min(1.0, (vx * ux + vy * uy) / L2)) : 0.0;
			double dx = vx - t * ux, dy = vy - t * uy, d = dx * dx + dy * dy;
			if (d > best)
			{
				best = d;
				bi = i;
			}
		}
		if (best > tol * tol)
		{
			keep[bi] = 1;
			st.push_back({a, bi});
			st.push_back({bi, b});
		}
	}
	Line2 out;
	for (size_t i = 0; i < in.size(); ++i)
		if (keep[i])
			out.push_back(in[i]);
	return out;
}

// Chaikin corner cutting for closed rings (first == last)
Line2 chaikinClosed(const Line2& ring, int iters)
{
	Line2 r(ring.begin(), ring.end() - 1);
	for (int it = 0; it < iters && r.size() >= 3; ++it)
	{
		Line2 o;
		for (size_t i = 0; i < r.size(); ++i)
		{
			const P2& a = r[i];
			const P2& b = r[(i + 1) % r.size()];
			o.push_back({0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]});
			o.push_back({0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]});
		}
		r.swap(o);
	}
	r.push_back(r.front());
	return r;
}

float rasterHeight(const Raster& R, double x, double y)
{
	double fx = (x - R.x0) / R.cell - 0.5, fy = (y - R.y0) / R.cell - 0.5;
	fx = std::min(std::max(fx, 0.0), double(R.nx - 1) - 1e-6);
	fy = std::min(std::max(fy, 0.0), double(R.ny - 1) - 1e-6);
	int i = int(fx), j = int(fy);
	int i1 = std::min(i + 1, R.nx - 1), j1 = std::min(j + 1, R.ny - 1);
	double ax = fx - i, ay = fy - j;
	auto at = [&](int a, int b) { return R.z[size_t(b) * R.nx + a]; };
	return float(at(i, j) * (1 - ax) * (1 - ay) + at(i1, j) * ax * (1 - ay) + at(i, j1) * (1 - ax) * ay + at(i1, j1) * ax * ay);
}

// ------------------------------------------------------------- DXF R12 writer
class Dxf
{
public:
	explicit Dxf(const CoordTransform& T) : m_T(T)
	{
		m_s.imbue(std::locale::classic());
		m_s << std::fixed;
	}

	P3 tr(double x, double y, double z) const
	{
		if (m_T)
			m_T(x, y, z);
		return {x, y, z};
	}
	void g(int code, const std::string& v) { m_s << code << "\n" << v << "\n"; }
	void g(int code, int v) { m_s << code << "\n" << v << "\n"; }
	void gd(int code, double v, int prec = 4) { m_s << code << "\n" << std::setprecision(prec) << v << "\n"; }
	void xyz(const P3& p, int base = 10)
	{
		gd(base, p[0]);
		gd(base + 10, p[1]);
		gd(base + 20, p[2]);
		ext(p);
	}
	void ext(const P3& p)
	{
		for (int d = 0; d < 3; ++d)
		{
			m_min[d] = std::min(m_min[d], p[d]);
			m_max[d] = std::max(m_max[d], p[d]);
		}
	}

	// entities, input coordinates
	void point(const std::string& layer, double x, double y, double z)
	{
		g(0, "POINT");
		g(8, layer);
		xyz(tr(x, y, z));
	}
	void circle(const std::string& layer, double x, double y, double z, double r)
	{
		g(0, "CIRCLE");
		g(8, layer);
		xyz(tr(x, y, z));
		gd(40, r * scale());
	}
	// circle as a CIRCLE entity or as a closed 3D polyline (for CloudCompare)
	void circleOrRing(const std::string& layer, double x, double y, double z, double r, bool asPoly)
	{
		if (!asPoly)
		{
			circle(layer, x, y, z, r);
			return;
		}
		int seg = std::max(16, std::min(72, int(std::ceil(2 * 3.14159265358979 * r / 0.05))));
		std::vector<P3> ring;
		for (int k = 0; k < seg; ++k)
		{
			double a = 2 * 3.14159265358979 * k / seg;
			ring.push_back({x + r * std::cos(a), y + r * std::sin(a), z});
		}
		poly3(layer, ring, true);
	}
	void text(const std::string& layer, double x, double y, double z, double h, const std::string& s)
	{
		g(0, "TEXT");
		g(8, layer);
		xyz(tr(x, y, z));
		gd(40, h, 3);
		g(1, s);
	}
	void poly3(const std::string& layer, const std::vector<P3>& pts, bool closed)
	{
		if (pts.size() < 2)
			return;
		g(0, "POLYLINE");
		g(8, layer);
		g(66, 1);
		gd(10, 0.0);
		gd(20, 0.0);
		gd(30, 0.0);
		g(70, 8 | (closed ? 1 : 0));
		size_t n = pts.size();
		if (closed && n > 2 && pts.front() == pts.back())
			--n;
		for (size_t i = 0; i < n; ++i)
		{
			g(0, "VERTEX");
			g(8, layer);
			xyz(tr(pts[i][0], pts[i][1], pts[i][2]));
			g(70, 32);
		}
		g(0, "SEQEND");
		g(8, layer);
	}
	void insertTree(const std::string& layer, double x, double y, double z, const std::vector<std::pair<std::string, std::string>>& attrs, double th)
	{
		g(0, "INSERT");
		g(8, layer);
		g(66, 1);
		g(2, "STROM");
		P3 p = tr(x, y, z);
		xyz(p);
		int k = 0;
		for (auto& a : attrs)
		{
			g(0, "ATTRIB");
			g(8, layer);
			gd(10, p[0] + 0.4);
			gd(20, p[1] - 0.4 - k * th * 1.4);
			gd(30, p[2]);
			gd(40, th, 3);
			g(1, a.second);
			g(2, a.first);
			g(70, 1); // invisible (the visible description is on layer POPIS)
			++k;
		}
		g(0, "SEQEND");
		g(8, layer);
	}

	double scale() const
	{
		if (!m_T)
			return 1.0;
		P3 a = tr(0, 0, 0), b = tr(1, 0, 0);
		return std::hypot(b[0] - a[0], b[1] - a[1]);
	}

	std::string body() const { return m_s.str(); }
	const double* emin() const { return m_min; }
	const double* emax() const { return m_max; }

private:
	CoordTransform m_T;
	std::ostringstream m_s;
	double m_min[3] = {1e300, 1e300, 1e300}, m_max[3] = {-1e300, -1e300, -1e300};
};

std::string fmt(double v, int prec)
{
	std::ostringstream o;
	o.imbue(std::locale::classic());
	o << std::fixed << std::setprecision(prec) << v;
	return o.str();
}

struct LayerDef
{
	const char* name;
	int color;
};

} // namespace

bool writeDXF(const std::string& path, const Analysis& a, const DxfOptions& o, const CoordTransform& T, std::string& error)
{
	Dxf E(T);
	const double th = o.textHeight;

	// ---------------- trees
	for (const auto& G : a.trees)
	{
		const TreeInfo& I = G.info;
		double crownR = std::sqrt(std::max(0.0, I.crownArea) / 3.14159265358979);
		double crownZ = I.z + (o.crownAtWidestHeight ? I.crownWidestH : 0.0);
		if (o.crowns)
		{
			if (o.crownAsCircle)
				E.circleOrRing("KORUNY", I.x, I.y, crownZ, crownR, o.circlesAsPolylines);
			else if (I.crown.size() >= 3)
			{
				std::vector<P3> ring;
				for (auto& q : I.crown)
					ring.push_back({q[0], q[1], o.crownAtWidestHeight ? crownZ : double(rasterHeight(a.dtm, q[0], q[1]))});
				E.poly3("KORUNY", ring, true);
			}
		}
		if (o.stemPoints)
			E.point("KMENE", I.x, I.y, I.z);
		if (o.dbhCircles && I.dbh > 0)
			E.circleOrRing("KMENE_DBH", I.dbhX, I.dbhY, I.dbhZ, I.dbh / 2, o.circlesAsPolylines);
		if (o.stemAxis && G.axis.size() >= 2)
		{
			if (o.axisMode == 2)
				E.poly3("KMENE_OS", {G.axis.front(), G.axis.back()}, false);
			else if (o.axisMode == 1)
			{
				// Douglas-Peucker, 10 cm
				std::vector<char> keep(G.axis.size(), 0);
				keep.front() = keep.back() = 1;
				std::vector<std::pair<size_t, size_t>> st{{0, G.axis.size() - 1}};
				while (!st.empty())
				{
					auto ab = st.back();
					st.pop_back();
					const P3 &A = G.axis[ab.first], &B = G.axis[ab.second];
					double ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2], L2 = ux * ux + uy * uy + uz * uz;
					double best = -1;
					size_t bi = ab.first;
					for (size_t i = ab.first + 1; i < ab.second; ++i)
					{
						const P3& Q = G.axis[i];
						double vx = Q[0] - A[0], vy = Q[1] - A[1], vz = Q[2] - A[2];
						double t = L2 > 0 ? std::max(0.0, std::min(1.0, (vx * ux + vy * uy + vz * uz) / L2)) : 0.0;
						double dx = vx - t * ux, dy = vy - t * uy, dz = vz - t * uz, d = dx * dx + dy * dy + dz * dz;
						if (d > best)
						{
							best = d;
							bi = i;
						}
					}
					if (best > 0.01)
					{
						keep[bi] = 1;
						st.push_back({ab.first, bi});
						st.push_back({bi, ab.second});
					}
				}
				std::vector<P3> simp;
				for (size_t i = 0; i < G.axis.size(); ++i)
					if (keep[i])
						simp.push_back(G.axis[i]);
				E.poly3("KMENE_OS", simp, false);
			}
			else
				E.poly3("KMENE_OS", G.axis, false);
		}
		if (o.stemSections)
			for (auto& s : G.sections)
				E.circleOrRing("KMENE_REZY", s.x, s.y, s.z, s.r, o.circlesAsPolylines);
		if (o.crownLayers)
			for (auto& L : G.layers)
			{
				std::vector<P3> ring;
				for (auto& q : L.ring)
					ring.push_back({q[0], q[1], L.z});
				E.poly3("KORUNY_REZY", ring, true);
			}
		if (o.skeleton)
			for (auto& line : G.skeleton)
				E.poly3("KOSTRA", line, false);
		if (o.protectionZone)
		{
			if (o.crownAsCircle || I.crown.size() < 3)
				E.circleOrRing("OCHRANNE_PASMO", I.x, I.y, I.z, crownR + o.protectionDist, o.circlesAsPolylines);
			else
			{
				// buffered convex hull = convex hull of circles around the hull vertices
				std::vector<P2> pts;
				for (auto& q : I.crown)
					for (int k = 0; k < 24; ++k)
					{
						double a = 2 * 3.14159265358979 * k / 24;
						pts.push_back({q[0] + o.protectionDist * std::cos(a), q[1] + o.protectionDist * std::sin(a)});
					}
				std::sort(pts.begin(), pts.end());
				auto cross = [](const P2& O, const P2& A, const P2& B) { return (A[0] - O[0]) * (B[1] - O[1]) - (A[1] - O[1]) * (B[0] - O[0]); };
				std::vector<P2> H(2 * pts.size());
				size_t k = 0;
				for (size_t i = 0; i < pts.size(); ++i)
				{
					while (k >= 2 && cross(H[k - 2], H[k - 1], pts[i]) <= 0)
						--k;
					H[k++] = pts[i];
				}
				for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i)
				{
					while (k >= t && cross(H[k - 2], H[k - 1], pts[i - 1]) <= 0)
						--k;
					H[k++] = pts[i - 1];
				}
				H.resize(k - 1);
				std::vector<P3> ring;
				for (auto& q : H)
					ring.push_back({q[0], q[1], double(rasterHeight(a.dtm, q[0], q[1]))});
				E.poly3("OCHRANNE_PASMO", ring, true);
			}
		}
		if (o.qcMarkers && qcNeedsReview(I.qc))
		{
			E.circleOrRing("QC_KONTROLA", I.x, I.y, I.z, 1.0, o.circlesAsPolylines);
			E.text("QC_KONTROLA", I.x + 1.1, I.y - 1.1, I.z, th * 0.7, std::to_string(I.id) + ": " + qcCodes(I.qc));
		}
		if (o.labels)
		{
			E.text("POPIS", I.x + 0.4, I.y + 0.4, I.z, th, std::to_string(I.id));
			std::string l2 = "h=" + fmt(I.height, 1);
			if (I.dbh > 0)
				l2 += " d=" + fmt(I.dbh * 100, 0);
			if (I.type)
				l2 += I.type == 1 ? " IHL" : " LIST";
			E.text("POPIS", I.x + 0.4, I.y + 0.4 - th * 1.5, I.z, th * 0.7, l2);
		}
		if (o.blocks)
		{
			E.insertTree("STROMY", I.x, I.y, I.z,
			             {{"CISLO", std::to_string(I.id)},
			              {"VYSKA", fmt(I.height, 2)},
			              {"DBH_CM", I.dbh > 0 ? fmt(I.dbh * 100, 1) : std::string("-")},
			              {"KORUNA_PRIEMER", fmt(2 * crownR, 2)},
			              {"KORUNA_PLOCHA", fmt(I.crownArea, 2)},
			              {"KMEN_NAJDENY", I.stemDetected ? "1" : "0"},
			              {"TYP", I.type == 1 ? "IHL" : (I.type == 2 ? "LIST" : "-")},
			              {"NASADENIE_KORUNY", I.crownBaseHeight >= 0 ? fmt(I.crownBaseHeight, 1) : std::string("-")},
			              {"OBJEM_M3", I.volume > 0 ? fmt(I.volume, 3) : std::string("-")}},
			             th);
		}
	}

	// ---------------- terrain
	const Raster& D = a.dtm;
	if (D.valid())
	{
		auto val = [&](int i, int j) { return D.z[size_t(j) * D.nx + i]; };
		auto inFoot = [&](int i, int j) { return D.mask[size_t(j) * D.nx + i] >= 1; };
		if (o.contours && o.contourStep > 0)
		{
			float zmin = 1e30f, zmax = -1e30f;
			for (int j = 0; j < D.ny; ++j)
				for (int i = 0; i < D.nx; ++i)
					if (inFoot(i, j))
					{
						zmin = std::min(zmin, val(i, j));
						zmax = std::max(zmax, val(i, j));
					}
			if (zmin <= zmax)
			{
				// round levels in the output (global) height system
				const double zOff = E.tr(0, 0, 0)[2];
				long k0 = long(std::ceil((zmin + zOff) / o.contourStep)), k1 = long(std::floor((zmax + zOff) / o.contourStep));
				for (long k = k0; k <= k1 && k - k0 < 2000; ++k)
				{
					double lev = k * o.contourStep - zOff;
					bool major = o.majorEvery > 0 && (k % o.majorEvery) == 0;
					for (auto& L : isolines(D.nx, D.ny, D.x0, D.y0, D.cell, val, inFoot, lev + 1e-5))
					{
						Line2 s = simplify2(L, 0.03);
						std::vector<P3> p3;
						for (auto& q : s)
							p3.push_back({q[0], q[1], lev});
						bool closed = p3.size() > 2 && dist2(L.front(), L.back()) < 1e-12;
						E.poly3(major ? "VRSTEVNICE_HLAVNE" : "VRSTEVNICE", p3, closed);
					}
				}
			}
		}
		if (o.spotHeights && o.spotSpacing > 0)
		{
			double xs = std::ceil((D.x0) / o.spotSpacing) * o.spotSpacing;
			double ys = std::ceil((D.y0) / o.spotSpacing) * o.spotSpacing;
			for (double y = ys; y < D.y0 + D.ny * D.cell; y += o.spotSpacing)
				for (double x = xs; x < D.x0 + D.nx * D.cell; x += o.spotSpacing)
				{
					int i = int((x - D.x0) / D.cell), j = int((y - D.y0) / D.cell);
					if (i < 0 || j < 0 || i >= D.nx || j >= D.ny || D.mask[size_t(j) * D.nx + i] != 2)
						continue;
					double z = rasterHeight(D, x, y);
					E.point("TEREN_BODY", x, y, z);
					E.text("TEREN_KOTY", x + 0.15, y + 0.15, z, th * 0.6, fmt(E.tr(x, y, z)[2], 2));
				}
		}
	}

	// ---------------- understory
	const Raster& U = a.understory;
	if (o.understory && o.understoryMode == 1)
	{
		// shrub / dense understory areas: convex hulls on the terrain
		for (const ShrubArea& sa : a.shrubs)
		{
			if (sa.area < o.understoryMinArea || sa.hull.size() < 3)
				continue;
			std::vector<P3> p3;
			for (auto& q : sa.hull)
				p3.push_back({q[0], q[1], q[2]});
			E.poly3("PODRAST", p3, true);
			if (o.understoryLabels)
				E.text("PODRAST_POPIS", sa.cx, sa.cy, sa.cz, o.textHeight * 0.8, "h=" + fmt(sa.maxHeight, 1) + " m, " + fmt(sa.area, 0) + " m2");
		}
	}
	else if (o.understory && U.valid() && D.valid())
	{
		const int nx = U.nx + 2, ny = U.ny + 2;
		std::vector<uint8_t> m(size_t(nx) * ny, 0);
		for (int j = 0; j < U.ny; ++j)
			for (int i = 0; i < U.nx; ++i)
				m[size_t(j + 1) * nx + i + 1] = U.mask[size_t(j) * U.nx + i];
		auto morph = [&](bool dilate) {
			std::vector<uint8_t> r(m.size(), 0);
			for (int j = 1; j + 1 < ny; ++j)
				for (int i = 1; i + 1 < nx; ++i)
				{
					bool any = false, all = true;
					for (int dj = -1; dj <= 1; ++dj)
						for (int di = -1; di <= 1; ++di)
						{
							bool v = m[size_t(j + dj) * nx + i + di] != 0;
							any |= v;
							all &= v;
						}
					r[size_t(j) * nx + i] = dilate ? any : all;
				}
			m.swap(r);
		};
		morph(true);
		morph(false);
		// remove small regions
		{
			std::vector<int> comp(m.size(), -1);
			const double cellA = U.cell * U.cell;
			for (size_t s = 0; s < m.size(); ++s)
			{
				if (!m[s] || comp[s] >= 0)
					continue;
				std::vector<size_t> q{s};
				comp[s] = int(s);
				for (size_t h = 0; h < q.size(); ++h)
				{
					size_t c = q[h];
					int ci = int(c % nx), cj = int(c / nx);
					const int d4[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
					for (auto& d : d4)
					{
						int ii = ci + d[0], jj = cj + d[1];
						if (ii < 0 || jj < 0 || ii >= nx || jj >= ny)
							continue;
						size_t k = size_t(jj) * nx + ii;
						if (m[k] && comp[k] < 0)
						{
							comp[k] = int(s);
							q.push_back(k);
						}
					}
				}
				if (q.size() * cellA < o.understoryMinArea)
					for (auto c : q)
						m[c] = 0;
			}
		}
		auto val = [&](int i, int j) { return float(m[size_t(j) * nx + i]); };
		auto ok = [](int, int) { return true; };
		for (auto& L : isolines(nx, ny, U.x0 - U.cell, U.y0 - U.cell, U.cell, val, ok, 0.5))
		{
			if (L.size() < 4)
				continue;
			Line2 s = simplify2(chaikinClosed(L, 2), 0.05);
			std::vector<P3> p3;
			for (auto& q : s)
				p3.push_back({q[0], q[1], double(rasterHeight(D, q[0], q[1]))});
			E.poly3("PODRAST", p3, true);
		}
	}

	// ---------------- file
	std::ofstream f(path, std::ios::binary);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	std::ostringstream h;
	h.imbue(std::locale::classic());
	h << std::fixed;
	auto G = [&](int c, const std::string& v) { h << c << "\n" << v << "\n"; };
	auto GD = [&](int c, double v) { h << c << "\n" << std::setprecision(4) << v << "\n"; };
	const double* mn = E.emin();
	const double* mx = E.emax();
	bool hasExt = mn[0] <= mx[0];
	G(0, "SECTION");
	G(2, "HEADER");
	G(9, "$ACADVER");
	G(1, "AC1009");
	G(9, "$INSBASE");
	GD(10, 0);
	GD(20, 0);
	GD(30, 0);
	G(9, "$EXTMIN");
	GD(10, hasExt ? mn[0] : 0);
	GD(20, hasExt ? mn[1] : 0);
	GD(30, hasExt ? mn[2] : 0);
	G(9, "$EXTMAX");
	GD(10, hasExt ? mx[0] : 0);
	GD(20, hasExt ? mx[1] : 0);
	GD(30, hasExt ? mx[2] : 0);
	G(0, "ENDSEC");

	const LayerDef layers[] = {{"0", 7},          {"KORUNY", 3},     {"KORUNY_REZY", 82}, {"KMENE", 1},
	                           {"KMENE_DBH", 1},  {"KMENE_OS", 14},  {"KMENE_REZY", 15},  {"KOSTRA", 34},
	                           {"POPIS", 7},      {"STROMY", 2},     {"VRSTEVNICE", 9},   {"VRSTEVNICE_HLAVNE", 32},
	                           {"TEREN_BODY", 7}, {"TEREN_KOTY", 8}, {"PODRAST", 96}, {"PODRAST_POPIS", 96}, {"QC_KONTROLA", 1}, {"OCHRANNE_PASMO", 30}};
	G(0, "SECTION");
	G(2, "TABLES");
	G(0, "TABLE");
	G(2, "LTYPE");
	G(70, "1");
	G(0, "LTYPE");
	G(2, "CONTINUOUS");
	G(70, "64");
	G(3, "Solid line");
	G(72, "65");
	G(73, "0");
	GD(40, 0);
	G(0, "ENDTAB");
	G(0, "TABLE");
	G(2, "LAYER");
	G(70, std::to_string(sizeof(layers) / sizeof(layers[0])));
	for (auto& L : layers)
	{
		G(0, "LAYER");
		G(2, L.name);
		G(70, "0");
		G(62, std::to_string(L.color));
		G(6, "CONTINUOUS");
	}
	G(0, "ENDTAB");
	G(0, "TABLE");
	G(2, "STYLE");
	G(70, "1");
	G(0, "STYLE");
	G(2, "STANDARD");
	G(70, "0");
	GD(40, 0);
	GD(41, 1);
	GD(50, 0);
	G(71, "0");
	GD(42, 0.2);
	G(3, "txt");
	G(4, "");
	G(0, "ENDTAB");
	G(0, "ENDSEC");

	// block STROM: small circle + cross, attribute definitions
	G(0, "SECTION");
	G(2, "BLOCKS");
	G(0, "BLOCK");
	G(8, "0");
	G(2, "STROM");
	G(70, "2");
	GD(10, 0);
	GD(20, 0);
	GD(30, 0);
	G(3, "STROM");
	G(0, "CIRCLE");
	G(8, "0");
	GD(10, 0);
	GD(20, 0);
	GD(30, 0);
	GD(40, 0.15);
	// only a circle (no lines / points): CloudCompare ignores circles but imports the other
	// block geometry at the drawing origin, which would break the extent of the scene
	G(0, "CIRCLE");
	G(8, "0");
	GD(10, 0);
	GD(20, 0);
	GD(30, 0);
	GD(40, 0.3);
	const char* tags[] = {"CISLO", "VYSKA", "DBH_CM", "KORUNA_PRIEMER", "KORUNA_PLOCHA", "KMEN_NAJDENY", "TYP", "NASADENIE_KORUNY", "OBJEM_M3"};
	const char* prompts[] = {"Cislo stromu", "Vyska [m]", "DBH [cm]", "Priemer koruny [m]", "Plocha koruny [m2]", "Kmen najdeny (1/0)",
	                         "Typ (IHL/LIST)", "Nasadenie koruny [m]", "Objem kmena [m3]"};
	for (int k = 0; k < 9; ++k)
	{
		G(0, "ATTDEF");
		G(8, "0");
		GD(10, 0.4);
		GD(20, -0.4 - k * th * 1.4);
		GD(30, 0);
		GD(40, th);
		G(1, "");
		G(3, prompts[k]);
		G(2, tags[k]);
		G(70, "1");
	}
	G(0, "ENDBLK");
	G(8, "0");
	G(0, "ENDSEC");

	G(0, "SECTION");
	G(2, "ENTITIES");
	f << h.str() << E.body();
	f << "0\nENDSEC\n0\nEOF\n";
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

} // namespace treeseg
