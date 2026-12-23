#include "EdgeDxf.h"
#include "EdgeCore.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace edgedxf
{

size_t snapEnds(std::vector<Polyline>& lines, double tol)
{
	if (tol <= 0)
		return 0;
	struct End
	{
		size_t line;
		bool last;
	};
	std::vector<End> ends;
	for (size_t i = 0; i < lines.size(); ++i)
		if (lines[i].pts.size() >= 2 && !lines[i].closed)
			ends.push_back({i, false}), ends.push_back({i, true});
	auto P = [&](const End& e) -> std::array<double, 3>& { return e.last ? lines[e.line].pts.back() : lines[e.line].pts.front(); };
	size_t moved = 0;
	// 1. ends close to each other: one point (union-find on the ends)
	std::vector<size_t> par(ends.size());
	for (size_t i = 0; i < par.size(); ++i)
		par[i] = i;
	std::function<size_t(size_t)> find = [&](size_t a) { return par[a] == a ? a : par[a] = find(par[a]); };
	for (size_t i = 0; i < ends.size(); ++i)
		for (size_t j = i + 1; j < ends.size(); ++j)
		{
			if (ends[i].line == ends[j].line && lines[ends[i].line].pts.size() < 3)
				continue; // both ends of one short segment
			const auto &a = P(ends[i]), &b = P(ends[j]);
			if (std::fabs(a[0] - b[0]) <= tol && std::fabs(a[1] - b[1]) <= tol && std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]) <= tol)
				par[find(i)] = find(j);
		}
	std::vector<std::array<double, 4>> acc(ends.size(), {0, 0, 0, 0});
	for (size_t i = 0; i < ends.size(); ++i)
	{
		const auto& a = P(ends[i]);
		auto& s = acc[find(i)];
		s[0] += a[0], s[1] += a[1], s[2] += a[2], s[3] += 1;
	}
	std::vector<bool> joined(ends.size(), false);
	for (size_t i = 0; i < ends.size(); ++i)
	{
		const auto& s = acc[find(i)];
		if (s[3] < 2)
			continue;
		P(ends[i]) = {s[0] / s[3], s[1] / s[3], s[2] / s[3]};
		joined[i] = true;
		++moved;
	}
	// 2. a free end close to another polyline: onto that polyline (T-junction)
	for (size_t i = 0; i < ends.size(); ++i)
	{
		if (joined[i])
			continue;
		auto& a = P(ends[i]);
		double best = tol;
		std::array<double, 3> to = a;
		for (size_t l = 0; l < lines.size(); ++l)
		{
			if (l == ends[i].line)
				continue;
			const auto& L = lines[l].pts;
			const size_t ns = lines[l].closed ? L.size() : L.size() - 1;
			for (size_t k = 0; k < ns; ++k)
			{
				const auto& p = L[k];
				const auto& q = L[(k + 1) % L.size()];
				const double d[3] = {q[0] - p[0], q[1] - p[1], q[2] - p[2]};
				const double l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
				double t = l2 > 0 ? ((a[0] - p[0]) * d[0] + (a[1] - p[1]) * d[1] + (a[2] - p[2]) * d[2]) / l2 : 0;
				t = std::max(0.0, std::min(1.0, t));
				const std::array<double, 3> x = {p[0] + d[0] * t, p[1] + d[1] * t, p[2] + d[2] * t};
				const double dd = std::sqrt((a[0] - x[0]) * (a[0] - x[0]) + (a[1] - x[1]) * (a[1] - x[1]) + (a[2] - x[2]) * (a[2] - x[2]));
				if (dd < best)
					best = dd, to = x;
			}
		}
		if (best < tol)
		{
			a = to;
			++moved;
		}
	}
	return moved;
}

std::string build(const std::vector<Polyline>& linesIn, const std::vector<Layer>& layersIn, const Options& opt, const std::vector<Point>& points,
                  const std::vector<Face>& facesIn)
{
	// solids only in 3D (a 2D plan has their axes / outlines)
	const std::vector<Face> noFaces;
	const std::vector<Face>& faces = opt.flat ? noFaces : facesIn;
	// 2D plan: flatten, drop elements that collapse (vertical edges), drop repeated vertices
	std::vector<Polyline> lines;
	for (const Polyline& L : linesIn)
	{
		Polyline P = L;
		const bool arcs = P.bulge.size() == P.pts.size() && std::any_of(P.bulge.begin(), P.bulge.end(), [](double b) { return b != 0.0; });
		if (!arcs)
			P.bulge.clear();
		if (arcs && !opt.flat)
		{
			// a 3D polyline has no arcs: densified (chord error 2 mm)
			std::vector<edgecore::ArcVertex> av(P.pts.size());
			for (size_t k = 0; k < P.pts.size(); ++k)
				av[k] = {P.pts[k], P.bulge[k]};
			P.pts = edgecore::densifyArcs(av, P.closed, 0.002);
			P.bulge.clear();
		}
		if (opt.flat)
		{
			for (auto& p : P.pts)
				p[2] = opt.flatZ;
			std::vector<std::array<double, 3>> q;
			std::vector<double> qb;
			for (size_t k = 0; k < P.pts.size(); ++k)
			{
				const auto& p = P.pts[k];
				if (q.empty() || std::hypot(p[0] - q.back()[0], p[1] - q.back()[1]) > 1e-4)
				{
					q.push_back(p);
					qb.push_back(P.bulge.empty() ? 0.0 : P.bulge[k]);
				}
			}
			if (P.closed && q.size() > 1 && std::hypot(q.front()[0] - q.back()[0], q.front()[1] - q.back()[1]) <= 1e-4)
				q.pop_back(), qb.pop_back();
			P.pts = std::move(q);
			if (!P.bulge.empty())
				P.bulge = std::move(qb);
		}
		if (P.pts.size() >= 2)
			lines.push_back(std::move(P));
	}

	if (opt.snap > 0)
		snapEnds(lines, opt.snap);

	std::vector<Layer> layers = layersIn;
	auto hasLayer = [&](const std::string& n) {
		return std::any_of(layers.begin(), layers.end(), [&](const Layer& l) { return l.name == n; });
	};
	if (!hasLayer("0"))
		layers.insert(layers.begin(), Layer{"0", 7});
	for (const Polyline& L : lines)
		if (!hasLayer(L.layer))
			layers.push_back(Layer{L.layer, 7});
	for (const Point& p : points)
		if (!hasLayer(p.layer))
			layers.push_back(Layer{p.layer, 7});
	for (const Face& f : faces)
		if (!hasLayer(f.layer))
			layers.push_back(Layer{f.layer, 7});

	double mn[3] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
	double mx[3] = {-mn[0], -mn[1], -mn[2]};
	for (const Polyline& L : lines)
		for (const auto& p : L.pts)
			for (int d = 0; d < 3; ++d)
				mn[d] = std::min(mn[d], p[d]), mx[d] = std::max(mx[d], p[d]);
	for (const Point& p : points)
		for (int d = 0; d < 3; ++d)
			mn[d] = std::min(mn[d], p.p[d]), mx[d] = std::max(mx[d], p.p[d]);
	for (const Face& f : faces)
		for (const auto& p : f.p)
			for (int d = 0; d < 3; ++d)
				mn[d] = std::min(mn[d], p[d]), mx[d] = std::max(mx[d], p[d]);
	if (lines.empty() && points.empty() && faces.empty())
		for (int d = 0; d < 3; ++d)
			mn[d] = mx[d] = 0;

	std::ostringstream o;
	o.imbue(std::locale::classic());
	o << std::fixed;
	auto G = [&](int c, const std::string& v) { o << c << "\n" << v << "\n"; };
	auto GI = [&](int c, int v) { o << c << "\n" << v << "\n"; };
	auto GD = [&](int c, double v) { o << c << "\n" << std::setprecision(opt.decimals) << v << "\n"; };

	G(0, "SECTION");
	G(2, "HEADER");
	G(9, "$ACADVER");
	G(1, "AC1009");
	G(9, "$INSBASE");
	GD(10, 0), GD(20, 0), GD(30, 0);
	G(9, "$EXTMIN");
	GD(10, mn[0]), GD(20, mn[1]), GD(30, mn[2]);
	G(9, "$EXTMAX");
	GD(10, mx[0]), GD(20, mx[1]), GD(30, mx[2]);
	G(0, "ENDSEC");

	G(0, "SECTION");
	G(2, "TABLES");
	G(0, "TABLE");
	G(2, "LTYPE");
	GI(70, 2);
	G(0, "LTYPE");
	G(2, "CONTINUOUS");
	GI(70, 64);
	G(3, "Solid line");
	GI(72, 65);
	GI(73, 0);
	GD(40, 0);
	G(0, "LTYPE");
	G(2, "DASHED");
	GI(70, 64);
	G(3, "Dashed __ __ __");
	GI(72, 65);
	GI(73, 2);
	GD(40, 0.3); // (m) 20 cm dash, 10 cm gap
	GD(49, 0.2), GD(49, -0.1);
	G(0, "ENDTAB");
	G(0, "TABLE");
	G(2, "LAYER");
	GI(70, int(layers.size()));
	for (const Layer& L : layers)
	{
		G(0, "LAYER");
		G(2, L.name);
		GI(70, 0);
		GI(62, L.color);
		G(6, L.dashed ? "DASHED" : "CONTINUOUS");
	}
	G(0, "ENDTAB");
	G(0, "ENDSEC");

	G(0, "SECTION");
	G(2, "ENTITIES");
	for (const Polyline& L : lines)
	{
		if (std::any_of(layers.begin(), layers.end(), [&](const Layer& l) { return l.dashed && l.name == L.layer; }))
		{
			for (size_t k = 0; k + (L.closed ? 0 : 1) < L.pts.size(); ++k)
			{
				const auto &a = L.pts[k], &b = L.pts[(k + 1) % L.pts.size()];
				G(0, "LINE");
				G(8, L.layer);
				GD(10, a[0]), GD(20, a[1]), GD(30, a[2]);
				GD(11, b[0]), GD(21, b[1]), GD(31, b[2]);
			}
			continue;
		}
		G(0, "POLYLINE");
		G(8, L.layer);
		GI(66, 1);
		GD(10, 0), GD(20, 0), GD(30, opt.flat ? opt.flatZ : 0.0);
		// 3D polyline (8) unless flat; 1 = closed
		GI(70, (opt.flat ? 0 : 8) | (L.closed ? 1 : 0));
		for (size_t k = 0; k < L.pts.size(); ++k)
		{
			const auto& p = L.pts[k];
			G(0, "VERTEX");
			G(8, L.layer);
			GD(10, p[0]), GD(20, p[1]), GD(30, p[2]);
			if (opt.flat && k < L.bulge.size() && L.bulge[k] != 0.0)
			{
				o << 42 << "\n" << std::setprecision(10) << L.bulge[k] << "\n";
			}
			GI(70, opt.flat ? 0 : 32);
		}
		G(0, "SEQEND");
		G(8, L.layer);
	}
	for (const Point& p : points)
	{
		const double z = opt.flat ? opt.flatZ : p.p[2];
		G(0, "POINT");
		G(8, p.layer);
		GD(10, p.p[0]), GD(20, p.p[1]), GD(30, z);
		if (!p.text.empty())
		{
			G(0, "TEXT");
			G(8, p.layer);
			GD(10, p.p[0] + 0.3 * p.textHeight), GD(20, p.p[1] + 0.3 * p.textHeight), GD(30, z);
			GD(40, p.textHeight);
			G(1, p.text);
		}
	}
	for (const Face& f : faces)
	{
		G(0, "3DFACE");
		G(8, f.layer);
		for (int k = 0; k < 4; ++k)
			GD(10 + k, f.p[size_t(k)][0]), GD(20 + k, f.p[size_t(k)][1]), GD(30 + k, f.p[size_t(k)][2]);
	}
	G(0, "ENDSEC");
	G(0, "EOF");
	return o.str();
}

bool write(const std::string& path, const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt, std::string& error,
           const std::vector<Point>& points)
{
	std::ofstream f(path, std::ios::binary);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	f << build(lines, layers, opt, points);
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

} // namespace edgedxf
