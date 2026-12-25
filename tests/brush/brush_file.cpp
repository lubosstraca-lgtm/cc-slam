// The highlighter on a real cloud: brush_file <base> <scenes.txt> [out.txt]
// <base>_xyz.f32 (n x 3), <base>_int.u16; a scene = "view name ex ey ez tx ty tz [fov]", then its strokes
// "stroke name radius(px) x y z x y z ..." (points in space, drawn by an unsteady hand).
// Writes what was recognised, and with BRUSH_IMG=<dir> the views (raw: <dir>/<view>.bin) for pictures.

#include "camera.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>

template <class T> std::vector<T> load(const std::string& f)
{
	std::ifstream i(f, std::ios::binary | std::ios::ate);
	std::vector<T> v(i ? size_t(i.tellg()) / sizeof(T) : 0);
	i.seekg(0);
	i.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * sizeof(T)));
	return v;
}

int main(int argc, char** argv)
{
	if (argc < 3)
		return 1;
	const std::string base = argv[1];
	const std::vector<float> xyz = load<float>(base + "_xyz.f32");
	const std::vector<uint16_t> in = load<uint16_t>(base + "_int.u16");
	const size_t n = xyz.size() / 3;
	edgecore::TileSource::Access A;
	A.xyz = xyz.data(), A.n = n;
	if (in.size() == n)
		A.intensity = [&](size_t i) { return float(in[i]); };
	edgecore::TileSource src(A, 0.01, 6.0, 60);
	std::ifstream f(argv[2]);
	FILE* out = argc > 3 ? fopen(argv[3], "w") : nullptr;
	const char* img = std::getenv("BRUSH_IMG");
	const unsigned kinds = std::getenv("BRUSH_KINDS") ? unsigned(atoi(std::getenv("BRUSH_KINDS"))) : ~0u;
	const double shake = std::getenv("BRUSH_SHAKE") ? atof(std::getenv("BRUSH_SHAKE")) : 4;
	std::unique_ptr<testcam::Camera> cam;
	std::string line, view;
	unsigned seed = 1;
	while (std::getline(f, line))
	{
		std::istringstream s(line);
		std::string w, name;
		s >> w >> name;
		if (w == "view")
		{
			brush::Vertex e, t;
			double fov = 50;
			s >> e[0] >> e[1] >> e[2] >> t[0] >> t[1] >> t[2];
			s >> fov;
			cam.reset(new testcam::Camera(e, t, s ? fov : 50));
			cam->draw(xyz.data(), n);
			view = name;
			printf("== %s\n", name.c_str());
			if (out)
				fprintf(out, "view %s\n", name.c_str());
			if (img)
			{
				std::ofstream o(std::string(img) + "/" + name + ".bin", std::ios::binary);
				o.write(reinterpret_cast<const char*>(cam->who.data()), std::streamsize(4 * cam->who.size()));
			}
		}
		else if ((w == "stroke" || w == "px") && cam)
		{
			double r = 12;
			s >> r;
			brush::Stroke S;
			if (w == "stroke")
			{
				std::vector<brush::Vertex> path;
				brush::Vertex p;
				while (s >> p[0] >> p[1] >> p[2])
					path.push_back(p);
				S = cam->stroke(path, xyz.data(), r, shake, ++seed);
			}
			else
			{
				std::vector<std::array<double, 2>> path;
				std::array<double, 2> p;
				while (s >> p[0] >> p[1])
					path.push_back(p);
				S = cam->strokePx(path, xyz.data(), r, shake, ++seed);
			}
			brush::Params P;
			P.kinds = kinds;
			const auto t0 = std::chrono::steady_clock::now();
			const brush::Result R = brush::recognise(src, S, P);
			const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
			printf("%-14s %6.2f m  %5zu hits  %4.2f s  %s\n", name.c_str(), R.strokeLength, S.hits.size(), sec, R.error.c_str());
			for (const auto& o : R.options)
			{
				size_t v = 0, pc = 0;
				for (const auto& l : o.lines)
					for (const auto& q : l.pieces)
						v += q.size(), ++pc;
				printf("    %-18s %-22s score %.2f cov %.2f  len %.2f  noise %.1f mm  size %.3f  pieces %zu  verts %zu\n", brush::kindName(o.kind), o.what.c_str(), o.score, o.coverage, o.length,
				       1000 * o.noise, o.size, pc, v);
			}
			if (out)
			{
				fprintf(out, "stroke %s %g", name.c_str(), S.radiusPx);
				for (const auto& q : S.px)
					fprintf(out, " %.0f %.0f", q[0], q[1]);
				fprintf(out, "\n");
				int k = 0;
				for (const auto& o : R.options)
				{
					for (const auto& l : o.lines)
						for (const auto& q : l.pieces)
						{
							fprintf(out, "line %d %d %d", k, o.kind, l.role);
							for (const auto& p : q)
							{
								double x = 0, y = 0;
								cam->project(p, x, y);
								fprintf(out, " %.4f %.4f %.4f %.1f %.1f", p[0], p[1], p[2], x, y);
							}
							fprintf(out, "\n");
						}
					++k;
				}
			}
		}
	}
	if (out)
		fclose(out);
	return 0;
}
