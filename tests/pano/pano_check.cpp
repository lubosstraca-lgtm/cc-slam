// Kontrola jadra SLAM panorám na reálnych dátach (len sa zostaví v run_all.sh, spúšťa sa ručne):
//   pano_check camera.csv index pano.ppm points.bin yaw_deg pitch_deg fov_deg out.ppm [lines.txt]
// points.bin: záznamy float x, y, z (relatívne k stanovisku) + uint8 r, g, b
// lines.txt: riadky "x y z" (globálne), prázdny riadok = nová čiara
// Výstup: perspektívny pohľad z panorámy, body mračna (každý druhý stĺpec bunky) a čiary so zákrytom.
#include "PanoCore.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace panocore;

static bool readPPM(const char* path, std::vector<uint32_t>& px, int& W, int& H)
{
	std::ifstream f(path, std::ios::binary);
	std::string magic;
	int maxv = 0;
	f >> magic >> W >> H >> maxv;
	f.get();
	if (magic != "P6" || W <= 0 || H <= 0)
		return false;
	std::vector<unsigned char> raw(size_t(W) * H * 3);
	f.read(reinterpret_cast<char*>(raw.data()), std::streamsize(raw.size()));
	px.resize(size_t(W) * H);
	for (size_t i = 0; i < px.size(); ++i)
		px[i] = 0xFF000000u | (uint32_t(raw[3 * i]) << 16) | (uint32_t(raw[3 * i + 1]) << 8) | raw[3 * i + 2];
	return bool(f);
}

static void writePPM(const char* path, const std::vector<uint32_t>& px, int W, int H)
{
	std::ofstream f(path, std::ios::binary);
	f << "P6\n" << W << " " << H << "\n255\n";
	for (uint32_t p : px)
	{
		const unsigned char c[3] = {static_cast<unsigned char>(p >> 16), static_cast<unsigned char>(p >> 8), static_cast<unsigned char>(p)};
		f.write(reinterpret_cast<const char*>(c), 3);
	}
}

static void line(std::vector<uint32_t>& img, int W, int H, double x0, double y0, double x1, double y1, uint32_t col, bool dashed)
{
	const double len = std::hypot(x1 - x0, y1 - y0);
	const int n = std::max(1, int(len));
	for (int i = 0; i <= n; ++i)
	{
		if (dashed && (i / 6) % 2)
			continue;
		const double t = double(i) / n;
		const int x = int(x0 + (x1 - x0) * t), y = int(y0 + (y1 - y0) * t);
		for (int oy = -1; oy <= 1; ++oy)
			for (int ox = -1; ox <= 1; ++ox)
				if (x + ox >= 0 && y + oy >= 0 && x + ox < W && y + oy < H)
					img[size_t(y + oy) * W + size_t(x + ox)] = col;
	}
}

int main(int argc, char** argv)
{
	if (argc < 9)
	{
		std::printf("usage: pano_check camera.csv index pano.ppm points.bin yaw pitch fov out.ppm [lines.txt]\n");
		return 2;
	}
	std::ifstream cf(argv[1]);
	std::stringstream ss;
	ss << cf.rdbuf();
	std::vector<Station> st;
	std::string err;
	if (!parseCameraCsv(ss.str(), st, err))
	{
		std::printf("csv: %s\n", err.c_str());
		return 1;
	}
	const int want = std::atoi(argv[2]);
	const Station* S = nullptr;
	for (const Station& s : st)
		if (s.index == want)
			S = &s;
	if (!S)
		return 1;
	std::vector<uint32_t> pano;
	int W = 0, H = 0;
	if (!readPPM(argv[3], pano, W, H))
		return 1;

	// body: lokálne = relatívne k stanovisku, shift = -C  ->  globálne = lokálne + C
	std::ifstream pf(argv[4], std::ios::binary);
	std::vector<float> xyz;
	std::vector<uint32_t> rgb;
	for (;;)
	{
		float p[3];
		unsigned char c[3];
		if (!pf.read(reinterpret_cast<char*>(p), 12) || !pf.read(reinterpret_cast<char*>(c), 3))
			break;
		xyz.insert(xyz.end(), p, p + 3);
		rgb.push_back((uint32_t(c[0]) << 16) | (uint32_t(c[1]) << 8) | c[2]);
	}
	CloudRef cr;
	cr.xyz = xyz.data();
	cr.n = rgb.size();
	cr.shift = {-S->C[0], -S->C[1], -S->C[2]};
	GridIndex grid;
	grid.build(cr, 60000000);
	LocalCloud lc;
	lc.build(grid, S->C, 60, 0);
	DepthMap dm;
	dm.build(lc, 1800);

	View v;
	v.yaw = std::atof(argv[5]) * kPi / 180;
	v.pitch = std::atof(argv[6]) * kPi / 180;
	v.fov = std::atof(argv[7]) * kPi / 180;
	v.w = 1600;
	v.h = 900;
	std::vector<uint32_t> out(size_t(v.w) * v.h);
	PanoImage pi{pano.data(), W, H, W};
	renderView(pi, *S, v, out.data(), v.w, 4);

	// obraz mračna (RGB) cez polovicu obrazu vľavo
	std::vector<uint32_t> cols(lc.size());
	for (size_t i = 0; i < lc.size(); ++i)
		cols[i] = rgb[lc.id(i)];
	CloudImage ci;
	ci.build(lc, *S, 3600, cols, 1.0);
	std::vector<uint32_t> cl(out.size());
	renderView(ci.image(), *S, v, cl.data(), v.w, 4, Sample::Nearest);
	for (int y = 0; y < v.h; ++y)
		for (int x = 0; x < v.w / 2; ++x)
			if (cl[size_t(y) * v.w + size_t(x)] & 0xFF000000u)
				out[size_t(y) * v.w + size_t(x)] = cl[size_t(y) * v.w + size_t(x)];

	// čiary
	if (argc > 9)
	{
		std::ifstream lf(argv[9]);
		std::vector<std::vector<Vec3>> lines(1);
		std::string ln;
		while (std::getline(lf, ln))
		{
			std::istringstream ls(ln);
			Vec3 p;
			if (ls >> p[0] >> p[1] >> p[2])
				lines.back().push_back(p);
			else if (!lines.back().empty())
				lines.emplace_back();
		}
		std::vector<VisPiece> pieces;
		splitByVisibility(lines, std::vector<char>(lines.size(), 0), S->C, 60, &dm, pieces);
		size_t hidden = 0;
		for (const VisPiece& p : pieces)
		{
			Vec3 a = sub(p.a, S->C), b = sub(p.b, S->C);
			if (!clipToView(v, a, b))
				continue;
			double ax, ay, bx, by;
			if (!v.project(a, ax, ay, 0) || !v.project(b, bx, by, 0))
				continue;
			line(out, v.w, v.h, ax, ay, bx, by, p.hidden ? 0xFFFF40FFu : 0xFFFF7800u, p.hidden);
			hidden += p.hidden;
		}
		std::printf("lines: %zu pieces, %zu hidden\n", pieces.size(), hidden);
	}
	writePPM(argv[8], out, v.w, v.h);
	std::printf("station %d: %zu points, %zu local\n", S->index, cr.n, lc.size());
	return 0;
}
