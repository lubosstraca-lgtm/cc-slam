// Testy jadra SLAM panorám (bez CloudCompare): konvencia OmniSLAM, pohľad, hĺbková mapa, zákryt čiar
#include "PanoCore.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace panocore;

static int g_fail = 0;
#define CHECK(c)                                                                                                                          \
	do                                                                                                                                    \
	{                                                                                                                                     \
		if (!(c))                                                                                                                         \
		{                                                                                                                                 \
			std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c);                                                                      \
			++g_fail;                                                                                                                     \
		}                                                                                                                                 \
	} while (0)

static bool near(double a, double b, double tol)
{
	return std::abs(a - b) <= tol;
}

int main()
{
	std::mt19937 rng(7);
	std::uniform_real_distribution<double> U(-1, 1);

	// --- CSV z OmniSLAM Mapper
	{
		const std::string csv = "index,time(hh:mm:ss.ss),timestamp,file,x,y,z,rot_x,rot_y,rot_z,\n"
		                        "33,,271587488.164475,camera/33_pano.jpg,-403992.196980,-1188080.672231,570.489300,0.053714,-0.022945,1.662668,\n"
		                        "20,,258574571.026760,camera/20_pano.jpg,-403994.177030,-1188080.873321,570.528661,0.055964,-0.019689,1.652497,\n"
		                        "\n";
		std::vector<Station> st;
		std::string err;
		CHECK(parseCameraCsv(csv, st, err));
		CHECK(st.size() == 2);
		if (st.size() == 2)
		{
			CHECK(st[0].index == 20); // zoradené podľa času
			CHECK(st[0].file == "camera/20_pano.jpg");
			CHECK(near(st[0].C[0], -403994.177030, 1e-6));
			CHECK(near(st[1].rot[2], 1.662668, 1e-9));
		}
		CHECK(!parseCameraCsv("a,b,c\n1,2,3\n", st, err));
	}

	// --- rotácia: ortonormálna, Rz*Ry*Rx
	{
		double R[9];
		rotationZYX(0.1, -0.2, 2.5, R);
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
			{
				double s = 0;
				for (int k = 0; k < 3; ++k)
					s += R[3 * k + i] * R[3 * k + j];
				CHECK(near(s, i == j ? 1 : 0, 1e-12));
			}
		// čistý yaw: os x kamery ide na azimut rz
		rotationZYX(0, 0, 0.7, R);
		const Vec3 x = toWorld(R, {1, 0, 0});
		CHECK(near(std::atan2(x[1], x[0]), 0.7, 1e-12));
	}

	// --- ekvirektangulárne mapovanie: obojsmerne, stred obrázka = -x kamery
	{
		for (int k = 0; k < 1000; ++k)
		{
			Vec3 d{U(rng), U(rng), U(rng)};
			const double n = norm(d);
			if (n < 1e-3)
				continue;
			d = mul(d, 1 / n);
			double u, v;
			dirToPano(d, 5760, 2880, u, v);
			const Vec3 e = panoToDir(u, v, 5760, 2880);
			CHECK(near(dot(d, e), 1.0, 1e-9));
		}
		double u, v;
		dirToPano({-1, 0, 0}, 5760, 2880, u, v);
		CHECK(near(u, 2880, 1e-9) && near(v, 1440, 1e-9));
		dirToPano({0, 0, 1}, 5760, 2880, u, v);
		CHECK(near(v, 0, 1e-9));
	}

	// --- pohľad: ray / project sú inverzné, stred obrazu = forward
	{
		View vw;
		vw.yaw = 1.1;
		vw.pitch = -0.3;
		vw.fov = 1.2;
		vw.w = 900;
		vw.h = 500;
		const Vec3 c = vw.ray(450, 250);
		CHECK(near(dot(mul(c, 1 / norm(c)), vw.forward()), 1.0, 1e-12));
		for (int k = 0; k < 200; ++k)
		{
			const double px = 900 * (U(rng) + 1) / 2, py = 500 * (U(rng) + 1) / 2;
			double qx, qy;
			CHECK(vw.project(mul(vw.ray(px, py), 7.0), qx, qy));
			CHECK(near(px, qx, 1e-7) && near(py, qy, 1e-7));
		}
		double qx, qy;
		CHECK(!vw.project(mul(vw.forward(), -1.0), qx, qy));
	}

	// --- render: syntetická panoráma, farba pod bodom P sa zobrazí v strede pohľadu na P
	{
		const int W = 720, H = 360;
		std::vector<uint32_t> pano(size_t(W) * H);
		for (int y = 0; y < H; ++y)
			for (int x = 0; x < W; ++x)
				pano[size_t(y) * W + x] = 0xFF000000u | (uint32_t(x * 255 / W) << 16) | (uint32_t(y * 255 / H) << 8) | 77u;
		Station st;
		st.C = {100, 200, 50};
		st.rot = {0.05, -0.03, 2.2};
		rotationZYX(st.rot[0], st.rot[1], st.rot[2], st.R);
		const Vec3 P{108, 195, 51};
		const Vec3 d = sub(P, st.C);
		View vw;
		vw.yaw = std::atan2(d[1], d[0]);
		vw.pitch = std::atan2(d[2], std::hypot(d[0], d[1]));
		vw.fov = 0.8;
		vw.w = 101;
		vw.h = 101;
		std::vector<uint32_t> out(size_t(vw.w) * vw.h);
		PanoImage img{pano.data(), W, H, W};
		renderView(img, st, vw, out.data(), vw.w, 3);
		double u, v;
		dirToPano(toCamera(st.R, d), W, H, u, v);
		const uint32_t want = pano[size_t(int(v)) * W + size_t(int(u))];
		const uint32_t got = out[50 * 101 + 50];
		CHECK(std::abs(int((got >> 16) & 255) - int((want >> 16) & 255)) <= 2);
		CHECK(std::abs(int((got >> 8) & 255) - int((want >> 8) & 255)) <= 2);

		std::vector<uint32_t> half;
		int W2, H2;
		halve(img, half, W2, H2);
		CHECK(W2 == 360 && H2 == 180);
	}

	// --- mriežka + hĺbková mapa: stena x = 10 (y -20..20, z -2..6), stanovisko v počiatku
	{
		std::vector<float> xyz;
		for (double y = -20; y <= 20; y += 0.05)
			for (double z = -2; z <= 6; z += 0.05)
			{
				xyz.push_back(float(10 + 1000));
				xyz.push_back(float(y + 2000));
				xyz.push_back(float(z));
			}
		CloudRef cr;
		cr.xyz = xyz.data();
		cr.n = xyz.size() / 3;
		cr.shift = {1000, 2000, 0}; // lokálne = globálne + shift  ->  globálne = lokálne - shift
		GridIndex grid;
		CHECK(grid.build(cr, 50000000));
		CHECK(grid.indexedPoints() == cr.n);
		LocalCloud lc;
		lc.build(grid, {0, 0, 0}, 60, 0);
		CHECK(lc.size() == cr.n && !lc.thinned());
		DepthMap dm;
		dm.build(lc, 1440);
		CHECK(!dm.empty());
		CHECK(near(dm.depthAt({1, 0, 0}), 10.0, 0.05));
		CHECK(dm.occluded({15, 1, 1}));
		CHECK(!dm.occluded({5, 1, 1}));
		CHECK(!dm.occluded({10.02, 3, 1})); // čiara na stene
		CHECK(!dm.occluded({-15, 1, 1}));   // za chrbtom nič nie je
		CHECK(dm.occluded({15, 1, 5.9}));   // aj o 30 cm vyššie lúč ešte zasiahne stenu

		uint32_t id;
		Vec3 P;
		CHECK(dm.pick({1, 0.2, 0.1}, id, P));
		CHECK(near(P[0], 10, 1e-3) && near(P[1], 2, 0.06) && near(P[2], 1, 0.06));

		// čiara cez stenu: časť pred stenou viditeľná, za stenou zakrytá
		std::vector<std::vector<Vec3>> lines{{{5, 0, 1}, {15, 0, 1}}};
		std::vector<VisPiece> pieces;
		splitByVisibility(lines, {0}, {0, 0, 0}, 80, &dm, pieces);
		CHECK(pieces.size() == 2);
		if (pieces.size() == 2)
		{
			CHECK(!pieces[0].hidden && pieces[1].hidden);
			CHECK(near(pieces[0].a[0], 5, 1e-9) && near(pieces[1].b[0], 15, 1e-9));
			CHECK(pieces[1].a[0] > 10.0 && pieces[1].a[0] < 11.0);
		}
		// bez hĺbky všetko viditeľné, mimo polomeru nič
		splitByVisibility(lines, {0}, {0, 0, 0}, 80, nullptr, pieces);
		CHECK(pieces.size() == 1 && !pieces[0].hidden);
		splitByVisibility(lines, {0}, {100, 0, 0}, 30, &dm, pieces);
		CHECK(pieces.empty());
		// riedenie veľkého mračna
		GridIndex g2;
		CHECK(g2.build(cr, cr.n / 4));
		CHECK(g2.stride() == 4 || g2.stride() == 5);

		// najbližší bod (odchýlky čiar)
		lc.buildVoxels(0.2);
		CHECK(near(lc.nearest({10.03, 1.0, 1.0}, 0.5), 0.03, 0.02));
		CHECK(lc.nearest({11.0, 1.0, 1.0}, 0.5) < 0);
		std::vector<VisPiece> dev;
		splitByVisibility({{{10.0, -3, 1}, {10.0, 3, 1}}, {{10.4, -3, 1}, {10.4, 3, 1}}}, {0, 0}, {0, 0, 0}, 80, nullptr, pieces);
		deviationPieces(pieces, lc, 0.5, 0.3, dev);
		CHECK(dev.size() >= 24);
		bool okOn = true, okOff = true;
		for (const VisPiece& p : dev)
		{
			if (p.line == 0)
				okOn = okOn && p.dev >= 0 && p.dev < 0.03;
			else
				okOff = okOff && p.dev < 0; // 40 cm od steny, dosah 30 cm
		}
		CHECK(okOn && okOff);
		// zriedenie lokálneho mračna
		LocalCloud lc2;
		lc2.build(grid, {0, 0, 0}, 60, cr.n / 3);
		CHECK(lc2.thinned() && lc2.size() <= cr.n / 3 + 1);

		// obraz mračna: stena je v smere +x, za chrbtom nič
		Station st0;
		std::vector<uint32_t> cols(lc.size(), 0x00FF00u);
		CloudImage ci;
		ci.build(lc, st0, 1440, cols, 1.0);
		CHECK(near(ci.depthAt(st0, {1, 0, 0.1}), 10.0, 0.1));
		CHECK(ci.depthAt(st0, {-1, 0, 0}) < 0);
		double u, v;
		dirToPano({1, 0, 0}, ci.W, ci.H, u, v);
		CHECK((ci.argb[size_t(v) * ci.W + size_t(u)] & 0xFFFFFFu) == 0x00FF00u);
		dirToPano({-1, 0, 0}, ci.W, ci.H, u, v);
		CHECK(ci.argb[size_t(v) * ci.W + size_t(u)] == 0u);
	}

	// --- maska nosiča a vzorkovanie bez interpolácie
	{
		std::vector<uint32_t> pano(720 * 360, 0xFF123456u);
		Station st;
		View vw;
		vw.pitch = -kPi / 2 + 0.01; // pohľad dolu
		vw.w = vw.h = 21;
		std::vector<uint32_t> out(21 * 21, 7u);
		renderView({pano.data(), 720, 360, 720}, st, vw, out.data(), 21, 2, Sample::Bilinear, -0.5);
		CHECK(out[10 * 21 + 10] == 0u);
		vw.pitch = 0;
		renderView({pano.data(), 720, 360, 720}, st, vw, out.data(), 21, 2, Sample::Nearest, -0.5);
		CHECK(out[10 * 21 + 10] == 0xFF123456u);
	}

	// --- ŠPZ: zvislý obdĺžnik 0.52 x 0.11 m v 0.5 m nad terénom (z = 0); značka 2.5 m vysoko
	{
		std::vector<Vec3> bright;
		for (double a = -0.26; a <= 0.26; a += 0.01)
			for (double b = -0.055; b <= 0.055; b += 0.01)
				bright.push_back({5 + a * 0.6, 3 + a * 0.8, 0.5 + b}); // tabuľa v smere (0.6, 0.8)
		for (double a = -0.3; a <= 0.3; a += 0.02)
			for (double b = -0.3; b <= 0.3; b += 0.02)
				bright.push_back({-4, 1 + a, 2.5 + b}); // dopravná značka
		for (double a = -0.3; a <= 0.3; a += 0.01)
			for (double b = -0.06; b <= 0.06; b += 0.01)
				bright.push_back({-8 + a, 6 + b, 0.0}); // vodorovné značenie
		const auto q = detectPlates(bright, [](double, double) { return 0.0; });
		CHECK(q.size() == 1);
		if (q.size() == 1)
		{
			Vec3 c{0, 0, 0};
			for (const Vec3& p : q[0].c)
				c = add(c, mul(p, 0.25));
			CHECK(near(c[0], 5, 0.02) && near(c[1], 3, 0.02) && near(c[2], 0.5, 0.02));
			CHECK(norm(sub(q[0].c[1], q[0].c[0])) > 0.6);
		}
	}

	// --- mozaika v polygóne
	{
		std::vector<uint32_t> img(40 * 40);
		for (int i = 0; i < 1600; ++i)
			img[size_t(i)] = 0xFF000000u | uint32_t((i * 37) & 255);
		const std::vector<uint32_t> orig = img;
		pixelatePolygon(img.data(), 40, 40, 40, {{10, 10}, {30, 10}, {30, 30}, {10, 30}}, 8);
		CHECK(img[15 * 40 + 15] == img[15 * 40 + 16]);
		CHECK(img[2 * 40 + 2] == orig[2 * 40 + 2]);
	}

	// --- body zo súboru (GCP), priradenie osí, DXF
	{
		auto pts = parseNamedPoints("# cislo Y X Z\nGCP1;403994.18;1188080.87;570.5\nGCP2 403863.38 1188073.47 567.6\n\n");
		CHECK(pts.size() == 2 && pts[0].name == "GCP1");
		std::vector<Station> st(1);
		st[0].C = {-403900, -1188075, 568};
		std::string how;
		mapToStations(pts, st, how);
		CHECK(near(pts[0].a, -403994.18, 1e-6) && near(pts[0].b, -1188080.87, 1e-6));
		DxfWriter dx;
		dx.layer("PASPORT", 3);
		dx.point("PASPORT", {1, 2, 3});
		dx.text("PASPORT", {1, 2, 3}, 0.3, "Šachta 1");
		dx.polyline("KRESBA", {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}}, true);
		const std::string d = dx.str();
		CHECK(d.find("POLYLINE") != std::string::npos && d.find("EOF") != std::string::npos && d.find("Šachta 1") != std::string::npos);
	}

	// --- farby
	CHECK(classColor(2) == 0xA0703C);
	CHECK(rampColor(0) == 0x0000FFu && rampColor(1) == 0xFF0000u);

	// --- orez úsečky rovinou pred kamerou
	{
		View vw;
		vw.yaw = 0;
		Vec3 a{-5, 0, 0}, b{5, 1, 0};
		CHECK(clipToView(vw, a, b, 0.1));
		CHECK(near(a[0], 0.1, 1e-12));
		Vec3 c{-5, 0, 0}, d{-1, 1, 0};
		CHECK(!clipToView(vw, c, d, 0.1));
	}

	// --- navigácia
	{
		std::vector<Station> st(5);
		for (int i = 0; i < 5; ++i)
			st[size_t(i)].C = {double(i) * 3.0, 0, 0};
		st[4].C = {0, 5, 0};
		CHECK(stationToward(st, 1, 0.0) == 2);
		CHECK(stationToward(st, 1, kPi) == 0);
		CHECK(stationToward(st, 0, kPi / 2) == 4);
		CHECK(stationToward(st, 3, 0.0) == -1);
		CHECK(nearestStation(st, {6.4, 0.5, 0}) == 2);
	}

	if (g_fail)
	{
		std::printf("%d checks failed\n", g_fail);
		return 1;
	}
	std::printf("pano: all checks passed\n");
	return 0;
}
