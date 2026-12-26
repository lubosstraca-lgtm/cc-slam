// openings marked by a click into the wall seen from the front: size and position against the truth, for a dense and
// a sparse cloud, with stray points, a glazing bar and a shrub in front of one window
#include "WallHoles.h"

#include <cmath>
#include <cstdio>
#include <random>

using namespace edgecore;

int main()
{
	struct R
	{
		double u0, v0, u1, v1;
	};
	// x, z of the openings: door, window, window with a glazing bar, small window, window partly behind a shrub
	const R truth[] = {{1.0, 0.0, 1.9, 2.05}, {3.0, 0.9, 4.2, 2.2}, {5.2, 0.9, 7.0, 2.2}, {8.0, 1.6, 8.45, 2.05}, {9.4, 0.9, 10.6, 2.2}};
	int fails = 0;
	for (double pitch : {0.007, 0.02})
	{
		std::mt19937 rng(7);
		std::normal_distribution<double> N(0, 0.003);
		std::uniform_real_distribution<double> U(0, 1);
		std::vector<float> xyz, nrm;
		auto add = [&](double x, double y, double z) {
			// the wall runs at 30 degrees, normal toward -y of its own frame
			const double c = std::cos(0.5236), s = std::sin(0.5236);
			xyz.insert(xyz.end(), {float(x * c - y * s), float(x * s + y * c), float(z)});
			nrm.insert(nrm.end(), {float(s), float(-c), 0.f});
		};
		for (double x = 0; x < 12; x += pitch)
			for (double z = 0; z < 3; z += pitch)
			{
				const double px = x + 0.5 * pitch * (U(rng) - 0.5), pz = z + 0.5 * pitch * (U(rng) - 0.5);
				bool hole = false;
				for (const R& r : truth)
					hole = hole || (px > r.u0 && px < r.u1 && pz > r.v0 && pz < r.v1);
				if (px > 6.07 && px < 6.13)
					hole = false; // glazing bar in the plane of the wall
				if (px > 9.0 && px < 9.9 && pz < 1.3)
					hole = true; // no wall behind the shrub
				if (px > 11.3 && pz < 1.2)
					hole = true; // the wall ends on a slope: not an opening
				if (hole && U(rng) > 0.004)
					continue; // a few stray points in the holes
				add(px, N(rng), pz);
			}
		Index idx;
		idx.build(xyz.data(), nrm.data(), xyz.size() / 3, float(pitch));
		Plane W;
		W.ok = true;
		W.n[0] = nrm[0], W.n[1] = nrm[1], W.n[2] = 0;
		W.rms = 0.003;
		for (uint32_t i = 0; i < idx.size(); ++i)
			W.members.push_back(i);
		for (int d = 0; d < 3; ++d)
			W.c[d] = xyz[size_t(d)];
		WallImage I;
		if (!I.setFrame(idx, W))
			return 1;
		std::vector<std::array<float, 2>> uv;
		for (size_t i = 0; i < idx.size(); ++i)
		{
			double a, b, d;
			I.toWall(&xyz[3 * i], a, b, d);
			if (std::fabs(d) <= I.tolerance())
				uv.push_back({float(a), float(b)});
		}
		I.setPoints(uv);
		const double off = I.u0();
		for (size_t k = 0; k < 5; ++k)
		{
			const R& r = truth[k];
			Opening o;
			// a click off the centre
			const bool ok = I.holeAt(off + r.u0 + 0.7 * (r.u1 - r.u0), I.v0() + r.v0 + 0.6 * (r.v1 - r.v0), 0.2, o);
			const double e[4] = {o.u0 - off - r.u0, o.u1 - off - r.u1, o.v0 - I.v0() - r.v0, o.v1 - I.v0() - r.v1};
			double worst = 0;
			for (int s = 0; s < 4; ++s)
				if (!(k == 4 && (s == 0 || s == 2))) // sides hidden by the shrub
					worst = std::max(worst, std::fabs(e[s]));
			printf("pitch %.3f opening %zu: found %d %s %.3f x %.3f (true %.3f x %.3f), sides off by %.1f %.1f %.1f %.1f mm\n", pitch, k + 1, ok, o.door ? "door" : "window", o.width, o.height, r.u1 - r.u0, r.v1 - r.v0,
			       1000 * e[0], 1000 * e[1], 1000 * e[2], 1000 * e[3]);
			if (!ok || worst > 0.6 * pitch + 0.004 || o.door != (k == 0))
				++fails;
			const Vertex c = o.corners[2];
			if (ok && std::fabs(c[2] - (I.toCloud(o.u1, o.v1)[2])) > 1e-9)
				++fails;
			// a side pulled 5 cm away comes back
			if (ok && k == 1 && std::fabs(I.snap(WallImage::S_RIGHT, o.u1 + 0.05, o.v0, o.v1, 0.08) - o.u1) > 0.004)
				++fails, printf("  the side did not come back\n");
		}
		Opening o;
		if (I.holeAt(off + 2.5, I.v0() + 1.0, 0.2, o))
			++fails, printf("an opening in the solid wall\n");
		if (I.holeAt(off + 11.6, I.v0() + 0.6, 0.2, o))
			++fails, printf("an opening past the end of the wall\n");
	}
	printf(fails ? "FAILED (%d)\n" : "OK\n", fails);
	return fails ? 1 : 0;
}
