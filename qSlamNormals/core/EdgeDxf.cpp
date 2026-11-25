#include "EdgeDxf.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace edgedxf
{

std::string build(const std::vector<Polyline>& linesIn, const std::vector<Layer>& layersIn, const Options& opt)
{
	// 2D plan: flatten, drop elements that collapse (vertical edges), drop repeated vertices
	std::vector<Polyline> lines;
	for (const Polyline& L : linesIn)
	{
		Polyline P = L;
		if (opt.flat)
		{
			for (auto& p : P.pts)
				p[2] = opt.flatZ;
			std::vector<std::array<double, 3>> q;
			for (const auto& p : P.pts)
				if (q.empty() || std::hypot(p[0] - q.back()[0], p[1] - q.back()[1]) > 1e-4)
					q.push_back(p);
			if (P.closed && q.size() > 1 && std::hypot(q.front()[0] - q.back()[0], q.front()[1] - q.back()[1]) <= 1e-4)
				q.pop_back();
			P.pts = std::move(q);
		}
		if (P.pts.size() >= 2)
			lines.push_back(std::move(P));
	}

	std::vector<Layer> layers = layersIn;
	auto hasLayer = [&](const std::string& n) {
		return std::any_of(layers.begin(), layers.end(), [&](const Layer& l) { return l.name == n; });
	};
	if (!hasLayer("0"))
		layers.insert(layers.begin(), Layer{"0", 7});
	for (const Polyline& L : lines)
		if (!hasLayer(L.layer))
			layers.push_back(Layer{L.layer, 7});

	double mn[3] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
	double mx[3] = {-mn[0], -mn[1], -mn[2]};
	for (const Polyline& L : lines)
		for (const auto& p : L.pts)
			for (int d = 0; d < 3; ++d)
				mn[d] = std::min(mn[d], p[d]), mx[d] = std::max(mx[d], p[d]);
	if (lines.empty())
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
	GI(70, 1);
	G(0, "LTYPE");
	G(2, "CONTINUOUS");
	GI(70, 64);
	G(3, "Solid line");
	GI(72, 65);
	GI(73, 0);
	GD(40, 0);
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
		G(6, "CONTINUOUS");
	}
	G(0, "ENDTAB");
	G(0, "ENDSEC");

	G(0, "SECTION");
	G(2, "ENTITIES");
	for (const Polyline& L : lines)
	{
		G(0, "POLYLINE");
		G(8, L.layer);
		GI(66, 1);
		GD(10, 0), GD(20, 0), GD(30, opt.flat ? opt.flatZ : 0.0);
		// 3D polyline (8) unless flat; 1 = closed
		GI(70, (opt.flat ? 0 : 8) | (L.closed ? 1 : 0));
		for (const auto& p : L.pts)
		{
			G(0, "VERTEX");
			G(8, L.layer);
			GD(10, p[0]), GD(20, p[1]), GD(30, p[2]);
			GI(70, opt.flat ? 0 : 32);
		}
		G(0, "SEQEND");
		G(8, L.layer);
	}
	G(0, "ENDSEC");
	G(0, "EOF");
	return o.str();
}

bool write(const std::string& path, const std::vector<Polyline>& lines, const std::vector<Layer>& layers, const Options& opt, std::string& error)
{
	std::ofstream f(path, std::ios::binary);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	f << build(lines, layers, opt);
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

} // namespace edgedxf
