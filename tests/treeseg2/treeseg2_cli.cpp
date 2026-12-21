// TreeSeg V2 test harness: treeseg2_cli in.f32 out_prefix [key=value ...]
// in.f32: uint64 n, 3 double origin, n*3 float (x,y,z relative to the origin)
// writes out_prefix.csv (trees), out_prefix.ppm (top view: CHM, crowns, stems, tops), out_prefix.lab (int32 TreeID + uint8 class per point)
#include "TreeSeg2Core.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
	if (argc < 3)
	{
		std::cerr << "usage: treeseg2_cli in.f32 out_prefix [minDbh=0.1 chmCell=0.25 ...]\n";
		return 1;
	}
	std::ifstream fin(argv[1], std::ios::binary);
	uint64_t n = 0;
	double o[3];
	fin.read(reinterpret_cast<char*>(&n), 8);
	fin.read(reinterpret_cast<char*>(o), 24);
	std::vector<float> f(n * 3);
	fin.read(reinterpret_cast<char*>(f.data()), std::streamsize(n * 12));
	treeseg2::Params p;
	for (int i = 3; i < argc; ++i)
	{
		std::string a = argv[i];
		auto e = a.find('=');
		std::string k = a.substr(0, e);
		double v = std::stod(a.substr(e + 1));
		if (k == "minDbh") p.minDbh = v;
		else if (k == "chmCell") p.chmCell = v;
		else if (k == "minTreeHeight") p.minTreeHeight = v;
		else if (k == "crownSaddle") p.crownSaddle = v;
		else if (k == "structureMax") p.structureMax = v;
		else if (k == "threads") p.threads = int(v);
		else if (k == "sliceTo") p.sliceTo = v;
		else if (k == "hiddenMinHeight") p.hiddenMinHeight = v;
		else if (k == "sliceFrom") p.sliceFrom = v;
		else { std::cerr << "unknown " << k << "\n"; return 1; }
	}
	auto t0 = std::chrono::steady_clock::now();
	treeseg2::Result r = treeseg2::detect(f.data(), size_t(n), p);
	double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	if (!r.ok)
	{
		std::cerr << "error: " << r.error << "\n";
		return 1;
	}
	std::cout << r.log << "time " << sec << " s\n";
	const std::string out = argv[2];
	{
		std::ofstream c(out + ".csv");
		c << treeseg2::treesToCsv(r, o);
	}
	{
		std::ofstream st(out + "_stems.csv");
		st << "tree;x;y;dbh_cm;tilt;hFrom;hTo;slices;cov;rmsRel;pole;irr\n";
		for (const auto& s : r.stems)
			st << (s.tree >= 0 ? r.trees[size_t(s.tree)].id : 0) << ';' << s.x << ';' << s.y << ';' << s.dbh * 100 << ';' << s.tiltDeg << ';' << s.hFrom << ';' << s.hTo << ';'
			   << s.slices << ';' << s.coverage << ';' << s.rmsRel << ';' << s.poleLike << ';' << s.irregular << '\n';
	}
	{
		std::ofstream l(out + ".lab", std::ios::binary);
		l.write(reinterpret_cast<const char*>(r.treeId.data()), std::streamsize(n * 4));
		l.write(reinterpret_cast<const char*>(r.cls.data()), std::streamsize(n));
		l.write(reinterpret_cast<const char*>(r.hag.data()), std::streamsize(n * 4));
	}
	// top view, 4 px per CHM cell, north up
	const int S = 4, W = r.nx * S, H = r.ny * S;
	std::vector<unsigned char> img(size_t(W) * H * 3);
	auto put = [&](int x, int y, int R_, int G_, int B_) {
		if (x < 0 || y < 0 || x >= W || y >= H) return;
		unsigned char* q = &img[(size_t(H - 1 - y) * W + x) * 3];
		q[0] = (unsigned char)R_; q[1] = (unsigned char)G_; q[2] = (unsigned char)B_;
	};
	auto hue = [](int k, int& R_, int& G_, int& B_) {
		double h = std::fmod(k * 0.618034, 1.0) * 6; int i = int(h); double fr = h - i;
		double v = 1, s = 0.55, pp = v * (1 - s), q = v * (1 - s * fr), t = v * (1 - s * (1 - fr)); double rr, gg, bb;
		switch (i) { case 0: rr = v; gg = t; bb = pp; break; case 1: rr = q; gg = v; bb = pp; break; case 2: rr = pp; gg = v; bb = t; break;
		case 3: rr = pp; gg = q; bb = v; break; case 4: rr = t; gg = pp; bb = v; break; default: rr = v; gg = pp; bb = q; }
		R_ = int(rr * 255); G_ = int(gg * 255); B_ = int(bb * 255);
	};
	for (int j = 0; j < r.ny; ++j)
		for (int i = 0; i < r.nx; ++i)
		{
			const size_t c = size_t(j) * r.nx + i;
			const double g = std::min(1.0, r.chm[c] / 20.0);
			int R_ = int(40 + 120 * g), G_ = R_, B_ = R_;
			const int L = r.region[c];
			if (L >= 0 && r.regionTree[size_t(L)] >= 0)
			{
				hue(r.regionTree[size_t(L)], R_, G_, B_);
				R_ = int(R_ * (0.45 + 0.55 * g)); G_ = int(G_ * (0.45 + 0.55 * g)); B_ = int(B_ * (0.45 + 0.55 * g));
			}
			else if (L >= 0)
			{
				R_ = int(R_ * 0.6); G_ = int(G_ * 0.6); B_ = int(B_ * 0.9);
			}
			bool border = false;
			if (i + 1 < r.nx && r.region[c + 1] != L) border = true;
			if (j + 1 < r.ny && r.region[c + size_t(r.nx)] != L) border = true;
			for (int dy = 0; dy < S; ++dy)
				for (int dx = 0; dx < S; ++dx)
					put(i * S + dx, j * S + dy, border && (dx == S - 1 || dy == S - 1) ? 0 : R_, border && (dx == S - 1 || dy == S - 1) ? 0 : G_, border && (dx == S - 1 || dy == S - 1) ? 0 : B_);
		}
	auto toPx = [&](double x, double y, int& px, int& py) { px = int((x - r.x0) / r.cell * S); py = int((y - r.y0) / r.cell * S); };
	auto circle = [&](double x, double y, double rad, int R_, int G_, int B_) {
		int px, py; toPx(x, y, px, py);
		const double rp = std::max(2.0, rad / r.cell * S);
		for (int a = 0; a < 64; ++a) { double t = a * 2 * M_PI / 64; put(int(px + rp * std::cos(t)), int(py + rp * std::sin(t)), R_, G_, B_); }
	};
	for (const auto& s : r.stems)
		circle(s.x, s.y, std::max(0.15, s.dbh / 2), s.tree >= 0 ? 255 : 120, s.tree >= 0 ? 255 : 120, s.tree >= 0 ? 255 : 120);
	for (const auto& t : r.trees)
	{
		int px, py; toPx(t.x, t.y, px, py);
		const bool chk = (t.flags & treeseg2::F_CHECK) != 0;
		for (int d = -4; d <= 4; ++d) { put(px + d, py, chk ? 255 : 0, chk ? 40 : 230, 0); put(px, py + d, chk ? 255 : 0, chk ? 40 : 230, 0); }
		toPx(t.topX, t.topY, px, py);
		if (t.height > 0) for (int d = -2; d <= 2; ++d) for (int e = -2; e <= 2; ++e) put(px + d, py + e, 255, 255, 0);
	}
	FILE* w = std::fopen((out + ".ppm").c_str(), "wb");
	std::fprintf(w, "P6\n%d %d\n255\n", W, H);
	std::fwrite(img.data(), 1, img.size(), w);
	std::fclose(w);
	return 0;
}
