// The highlighter on a made-up street: every kind of line is drawn over by a shaky stroke, seen from a
// camera, and has to be recognised as what it is, within a centimetre and with few vertices. Places without
// any line have to stay empty.

#include "camera.h"

#include <cstdio>
#include <functional>
#include <string>

using brush::Vertex;

namespace
{
struct Scene
{
	std::vector<float> xyz, in;
	std::mt19937 rng{7};
	std::normal_distribution<double> noise{0, 0.003};
	double u() { return std::uniform_real_distribution<double>(0, 1)(rng); }
	void add(double x, double y, double z, double i)
	{
		xyz.insert(xyz.end(), {float(x + noise(rng)), float(y + noise(rng)), float(z + noise(rng))});
		in.push_back(float(i + 3 * noise(rng) / 0.003));
	}
	size_t size() const { return in.size(); }
};

//! density (points per m2)
Scene street(double D)
{
	Scene S;
	auto face = [&](double area, const std::function<void(double, double)>& f) {
		for (size_t k = 0; k < size_t(area * D); ++k)
			f(S.u(), S.u());
	};
	// the road y -4..0 with a solid line at y = -1.5 (12 cm) and a broken one at y = -3 (3 m / 3 m, 15 cm)
	face(20 * 4, [&](double a, double b) {
		const double x = 20 * a, y = -4 * b;
		const bool paint = std::fabs(y + 1.5) < 0.06 || (std::fabs(y + 3) < 0.075 && std::fmod(x, 6.0) < 3);
		S.add(x, y, 0, paint ? 95 : 30);
	});
	// a new kerb 12 cm at y = 0, the pavement behind it
	face(20 * 0.12, [&](double a, double b) { S.add(20 * a, 0, 0.12 * b, 45); });
	face(20 * 2, [&](double a, double b) { S.add(20 * a, 2 * b, 0.12, 45); });
	// an old low border at y = 2: 4 cm, rounded over 7 cm; the lawn behind it lies lower and is rough
	face(20 * 0.07, [&](double a, double b) { S.add(20 * a, 2 + 0.07 * b, 0.12 - 0.02 * (1 - std::cos(3.14159 * b)), 45); });
	face(20 * 1.93, [&](double a, double b) { S.add(20 * a, 2.07 + 1.93 * b, 0.08 + 0.01 * (S.u() - 0.5), 60); });
	// a house: walls y = 4 (x 0..12) and x = 12 (y 4..10), 5 m
	face(12 * 5, [&](double a, double b) { S.add(12 * a, 4, 0.08 + 5 * b, 70); });
	face(6 * 5, [&](double a, double b) { S.add(12, 4 + 6 * a, 0.08 + 5 * b, 70); });
	// a pole d 16 cm, a pipe d 10 cm along the wall, a wire over the street
	face(0.503 * 5, [&](double a, double b) { S.add(16 + 0.08 * std::cos(6.2832 * a), 1 + 0.08 * std::sin(6.2832 * a), 0.12 + 5 * b, 70); });
	face(0.314 * 8, [&](double a, double b) { S.add(2 + 8 * b, 3.85 + 0.05 * std::cos(6.2832 * a), 3 + 0.05 * std::sin(6.2832 * a), 70); });
	for (size_t k = 0; k < size_t(20 * std::min(400.0, 0.1 * D)); ++k)
	{
		const double x = 20 * S.u();
		S.add(x, -2, 6 + 0.5 * std::pow((x - 10) / 10, 2), 50);
	}
	// bushes
	for (size_t k = 0; k < size_t(6 * D); ++k)
		S.add(14 + 4 * S.u(), 6 + 2 * S.u(), 0.1 + 1.5 * S.u(), 40);
	return S;
}

int fails = 0;
void check(bool ok, const std::string& what)
{
	if (!ok)
		++fails, printf("  FAIL %s\n", what.c_str());
}
} // namespace

int main()
{
	for (double D : {900.0, 4000.0})
	{
		const Scene S = street(D);
		edgecore::TileSource::Access A;
		A.xyz = S.xyz.data(), A.n = S.size();
		A.intensity = [&](size_t i) { return S.in[i]; };
		edgecore::TileSource src(A, 0.01, 6.0, 60);
		printf("== %.0f points / m2 (%zu)\n", D, S.size());

		//! truth: distance of a drawn vertex from the real line (of its role)
		auto expect = [&](const char* name, const std::vector<Vertex>& path, int kind, double length, size_t maxVerts, const std::function<double(const Vertex&, int)>& off, double tol, double radius = 14,
		                  unsigned kinds = ~0u) {
			brush::Params P;
			P.kinds = kinds;
			// the viewer stands on the road side, a few metres away and a little to the right
			const Vertex m = {0.5 * (path.front()[0] + path.back()[0]), 0.5 * (path.front()[1] + path.back()[1]), 0.5 * (path.front()[2] + path.back()[2])};
			testcam::Camera cam({m[0] + 2, m[1] - 9, std::max(1.7, m[2] > 5 ? 1.7 : m[2] + 4)}, m, 70);
			cam.draw(S.xyz.data(), S.size(), D < 2000 ? 5 : 3);
			const brush::Result R = brush::recognise(src, cam.stroke(path, S.xyz.data(), radius, 4, 3), P);
			if (R.options.empty())
			{
				printf("%-22s nothing\n", name);
				check(kind == brush::K_NONE, std::string(name) + ": not recognised");
				return R;
			}
			const brush::Found& F = R.options.front();
			double worst = 0;
			size_t verts = 0;
			for (const auto& l : F.lines)
				for (const auto& p : l.pieces)
				{
					verts = std::max(verts, p.size());
					for (const Vertex& v : p)
						worst = std::max(worst, off ? off(v, l.role) : 0.0);
				}
			printf("%-22s %-16s %-24s len %.2f off %.1f mm size %.3f verts %zu\n", name, brush::kindName(F.kind), F.what.c_str(), F.length, 1000 * worst, F.size, verts);
			check(kind != brush::K_NONE, std::string(name) + ": a line where there is none");
			if (kind == brush::K_NONE)
				return R;
			check(F.kind == kind, std::string(name) + ": something else");
			check(std::fabs(F.length - length) < (D < 2000 ? 0.30 : 0.12) + 0.02 * length, std::string(name) + ": length");
			check(worst < tol, std::string(name) + ": beside the line");
			check(verts <= maxVerts, std::string(name) + ": too many vertices");
			return R;
		};
		using P = std::vector<Vertex>;
		auto kerb = [](const Vertex& v, int role) { return std::hypot(v[1], v[2] - (role == brush::R_TOP ? 0.12 : 0.0)); };
		const brush::Result k1 = expect("kerb", P{{4, 0, 0.06}, {9, 0, 0.06}}, brush::K_KERB, 5, 3, kerb, D < 2000 ? 0.035 : 0.012);
		if (!k1.options.empty())
			check(std::fabs(k1.options.front().size - 0.12) < 0.01, "kerb: height");
		const brush::Result k2 = expect("kerb goes on", P{{9.05, 0, 0.06}, {13, 0, 0.06}}, brush::K_KERB, 4, 3, kerb, D < 2000 ? 0.035 : 0.012);
		if (!k1.options.empty() && !k2.options.empty() && k1.options.front().lines.size() == 2 && k2.options.front().lines.size() == 2)
			for (size_t l = 0; l < 2; ++l)
			{
				std::vector<Vertex> one;
				check(brush::joinPieces(k1.options.front().lines[l].pieces.front(), k2.options.front().lines[l].pieces.front(), one), "kerb: strokes not joined");
			}
		if (D > 2000)
			expect("low rounded border", P{{4, 2.03, 0.1}, {9, 2.03, 0.1}}, brush::K_KERB, 5, 4, [](const Vertex& v, int role) { return std::hypot(v[1] - (role == brush::R_TOP ? 2.005 : 2.065), v[2] - (role == brush::R_TOP ? 0.12 : 0.08)); }, 0.025);
		expect("wall corner", P{{12, 4, 0.8}, {12, 4, 4.5}}, brush::K_EDGE, 3.7, 3, [](const Vertex& v, int) { return std::hypot(v[0] - 12, v[1] - 4); }, 0.010);
		expect("foot of the wall", P{{1, 4, 0.08}, {8, 4, 0.08}}, brush::K_EDGE, 7, 3, [](const Vertex& v, int) { return std::hypot(v[1] - 4, v[2] - 0.08); }, 0.015);
		expect("pole", P{{16, 0.92, 0.6}, {16, 0.92, 4.6}}, brush::K_PIPE, 4, 5, [](const Vertex& v, int) { return std::hypot(v[0] - 16, v[1] - 1); }, 0.012);
		expect("pipe on the wall", P{{3, 3.8, 3}, {9, 3.8, 3}}, brush::K_PIPE, 6, 6, [](const Vertex& v, int) { return std::hypot(v[1] - 3.85, v[2] - 3); }, 0.015, 12);
		expect("wire", P{{3, -2, 6.245}, {6, -2, 6.08}, {9, -2, 6.005}, {12, -2, 6.02}, {15, -2, 6.125}}, brush::K_WIRE, 12, 9, [](const Vertex& v, int) { return std::hypot(v[1] + 2, v[2] - 6 - 0.5 * std::pow((v[0] - 10) / 10, 2)); }, 0.020);
		expect("solid line", P{{5, -1.5, 0}, {13, -1.5, 0}}, brush::K_MARKING, 8, 3, [](const Vertex& v, int) { return std::hypot(v[1] + 1.5, v[2]); }, 0.012);
		const brush::Result d = expect("broken line", P{{4.5, -3, 0}, {15.5, -3, 0}}, brush::K_MARKING, 6, 3, [](const Vertex& v, int) { return std::hypot(v[1] + 3, v[2]); }, 0.012);
		check(!d.options.empty() && !d.options.front().lines.empty() && d.options.front().lines.front().pieces.size() == 2, "broken line: dashes");
		// nothing there
		expect("asphalt", P{{5, -2.3, 0}, {11, -2.2, 0}}, brush::K_NONE, 0, 0, {}, 0);
		expect("across the wall", P{{3, 4, 1}, {8, 4, 2}}, brush::K_NONE, 0, 0, {}, 0);
		expect("lawn", P{{5, 2.8, 0.08}, {10, 3.2, 0.08}}, brush::K_NONE, 0, 0, {}, 0);
		expect("bushes", P{{14.3, 6, 1}, {17.5, 6, 1.1}}, brush::K_NONE, 0, 0, {}, 0);
		// only what was asked for (in the sparse cloud the edges alone are not seen on enough of the stroke)
		if (D > 2000)
			expect("kerb, only edges", P{{4, 0, 0.06}, {9, 0, 0.06}}, brush::K_EDGE, 5, 4, {}, 1, 14, 1u << brush::K_EDGE);
	}
	printf(fails ? "%d checks FAILED\n" : "highlighter: all checks passed\n", fails);
	return fails ? 1 : 0;
}
