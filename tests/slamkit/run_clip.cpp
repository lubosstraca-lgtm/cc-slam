// clip by an outline (slamkit/core/ClipRegion.h): shifted clouds, a view in perspective, boundary + mask, nesting
#include "ClipRegion.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

#define CHECK(c)                                                    \
	do                                                              \
	{                                                               \
		if (!(c))                                                   \
		{                                                           \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); \
			return 1;                                               \
		}                                                           \
	} while (0)

using namespace slamkit;

static ClipPrism box(double x0, double y0, double x1, double y1, double margin = 0)
{
	ClipPrism p;
	p.poly = {{{x0, y0}}, {{x1, y0}}, {{x1, y1}}, {{x0, y1}}};
	p.margin = margin;
	p.prepare();
	return p;
}

int main()
{
	// an L-shaped outline on the map, S-JTSK coordinates; the cloud is shifted (and scaled)
	const double gx = -573000, gy = -1280000;
	ClipPrism L;
	L.poly = {{{gx, gy}}, {{gx + 10, gy}}, {{gx + 10, gy + 4}}, {{gx + 4, gy + 4}}, {{gx + 4, gy + 10}}, {{gx, gy + 10}}};
	L.prepare();
	for (double scale : {1.0, 0.001})
	{
		// global = local * scale + shift
		const double shift[3] = {gx - 5, gy - 5, 200};
		const ClipPrism q = L.forLocal(scale, shift);
		CHECK(q.contains((5 + 1) / scale, (5 + 9) / scale, -1e5));
		CHECK(q.contains((5 + 9) / scale, (5 + 1) / scale, 1e5));
		CHECK(!q.contains((5 + 9) / scale, (5 + 9) / scale, 0));
		CHECK(!q.contains((5 - 1) / scale, (5 + 1) / scale, 0));
	}
	// margin: round the outline, not at the corner of the box around it
	const ClipPrism m = box(0, 0, 10, 10, 0.5);
	CHECK(m.contains(-0.4, 5, 0) && !m.contains(-0.6, 5, 0) && !m.contains(-0.45, -0.45, 0) && m.contains(-0.3, -0.3, 0));
	// perspective: eye at the origin, looking along +y, u = x / y, v = z / y
	ClipPrism e;
	e.m = {{1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0}};
	e.poly = {{{-0.1, -0.1}}, {{0.1, -0.1}}, {{0.1, 0.1}}, {{-0.1, 0.1}}};
	e.prepare();
	CHECK(e.contains(0.9, 10, 0.9) && !e.contains(1.1, 10, 0) && !e.contains(0, -10, 0));

	// house A and B, a tree in front of A; only a part of A (outline drawn while A was on)
	ClipSet s;
	s.keep.push_back({box(0, 0, 10, 10), {}});
	CHECK(s.visible(5, 5, 1) && !s.visible(25, 5, 1));
	s.keep.push_back({box(20, 0, 30, 10), {}});
	CHECK(s.visible(5, 5, 1) && s.visible(25, 5, 1) && !s.visible(15, 5, 1));
	s.hide.push_back({box(4, 4, 6, 6), {}});
	CHECK(!s.visible(5, 5, 1) && s.visible(2, 2, 1));
	ClipSet part;
	part.keep.push_back({box(5, -100, 100, 100), {{box(0, 0, 10, 10), {}}, {box(40, 0, 50, 10), {}}}});
	CHECK(part.visible(7, 5, 1) && !part.visible(3, 5, 1) && !part.visible(15, 5, 1) && part.visible(45, 5, 1));
	// a mask drawn inside the boundary of a tree: weeds under it, not those next to it, also with the boundary off
	ClipSet weeds;
	weeds.hide.push_back({box(-100, 0, 100, 1), {{box(0, 0, 10, 10), {}}}});
	CHECK(!weeds.visible(5, 0.5, 0) && weeds.visible(5, 5, 0) && weeds.visible(15, 0.5, 0));
	weeds.bottom = 1, weeds.top = 3;
	CHECK(weeds.visible(5, 5, 2) && !weeds.visible(5, 5, 0) && !weeds.visible(5, 5, 4));
	ClipSet only;
	only.hide.push_back({box(0, 0, 10, 10), {}});
	CHECK(!only.visible(5, 5, 0) && only.visible(15, 5, 0));

	// flags: other bits stay, the box is that of what is left
	std::mt19937 g(3);
	std::uniform_real_distribution<float> u(-50, 50);
	const size_t n = 3000000;
	std::vector<float> xyz(3 * n);
	for (float& v : xyz)
		v = u(g);
	std::vector<uint8_t> f(n);
	for (size_t i = 0; i < n; ++i)
		f[i] = i % 7 ? 0 : 1;
	const auto t0 = std::chrono::steady_clock::now();
	const ClipCount c = markClipped(xyz.data(), n, s, 0x40, f.data(), 4);
	const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
	size_t left = 0;
	for (size_t i = 0; i < n; ++i)
	{
		const bool in = s.visible(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
		CHECK(((f[i] & 0x40) == 0) == in && (f[i] & 1) == (i % 7 ? 0 : 1));
		left += in && i % 7;
	}
	CHECK(c.visible == left && c.lo[0] >= 0 && c.lo[0] < 0.1 && c.hi[0] <= 30 && c.hi[0] > 29.9 && c.lo[1] >= 0 && c.hi[1] <= 10);
	markClipped(xyz.data(), n, ClipSet(), 0x40, f.data(), 4);
	for (size_t i = 0; i < n; ++i)
		CHECK(f[i] == (i % 7 ? 0 : 1));

	const auto h = convexHull({{{0, 0}}, {{4, 0}}, {{4, 3}}, {{0, 3}}, {{2, 1}}, {{2, 0}}, {{0, 0}}});
	CHECK(h.size() == 4 && std::fabs(polygonArea(h) - 12) < 1e-9);
	CHECK(convexHull({{{0, 0}}, {{1, 1}}, {{2, 2}}}).size() < 3);
	std::printf("clip: ok (3M points, 3 clips: %.0f ms)\n", sec * 1000);
	return 0;
}
