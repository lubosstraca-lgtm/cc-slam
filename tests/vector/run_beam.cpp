// beams (Vektorizácia, tool "Hranol / nosník"): a timber beam oblique in plan, a sloping rafter scanned from below
// (top hidden, its height given) with a purlin under it, a truss girder of a portal between its legs with a hanger
#include "EdgeCore.h"
#include "TraceCore.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace
{
std::mt19937 rng(7);
std::normal_distribution<float> noise(0.f, 0.003f);
struct Cloud
{
	std::vector<float> xyz, nrm;
	void add(double x, double y, double z)
	{
		xyz.insert(xyz.end(), {float(x) + noise(rng), float(y) + noise(rng), float(z) + noise(rng)});
		nrm.insert(nrm.end(), {0.f, 0.f, 1.f});
	}
	size_t size() const { return xyz.size() / 3; }
};
using V3 = std::array<double, 3>;
V3 at(const V3& o, const V3& a, const V3& s, const V3& u, double t, double x, double y)
{
	return {o[0] + a[0] * t + s[0] * x + u[0] * y, o[1] + a[1] * t + s[1] * x + u[1] * y, o[2] + a[2] * t + s[2] * x + u[2] * y};
}
//! a box beam: axis a, side s, up u (unit, orthogonal), from t0 to t1, sides w (along s) and h (along u). faces:
//! bit 0 bottom, 1 top, 2 -s, 3 +s; `sideTo` = part of the side faces seen from the bottom (1 = all)
void box(Cloud& C, const V3& o, const V3& a, const V3& s, const V3& u, double t0, double t1, double w, double h, int faces, double sideTo = 1.0)
{
	const double d = 0.012;
	for (double t = t0; t <= t1; t += d)
	{
		for (double x = -0.5 * w; x <= 0.5 * w; x += d)
		{
			if (faces & 1)
			{
				const V3 P = at(o, a, s, u, t, x, -0.5 * h);
				C.add(P[0], P[1], P[2]);
			}
			if (faces & 2)
			{
				const V3 P = at(o, a, s, u, t, x, 0.5 * h);
				C.add(P[0], P[1], P[2]);
			}
		}
		for (double y = -0.5 * h; y <= -0.5 * h + sideTo * h; y += d)
		{
			if (faces & 4)
			{
				const V3 P = at(o, a, s, u, t, -0.5 * w, y);
				C.add(P[0], P[1], P[2]);
			}
			if (faces & 8)
			{
				const V3 P = at(o, a, s, u, t, 0.5 * w, y);
				C.add(P[0], P[1], P[2]);
			}
		}
	}
}
//! a truss: 4 chords (angles 5 cm) and diagonals on its 4 faces (every 0.8 m)
void truss(Cloud& C, const V3& o, const V3& a, const V3& s, const V3& u, double t0, double t1, double w, double h)
{
	const double d = 0.012;
	for (double t = t0; t <= t1; t += d)
	{
		for (int sx : {-1, 1})
			for (int sy : {-1, 1})
				for (double f = 0; f <= 0.05; f += d)
				{
					V3 P = at(o, a, s, u, t, sx * (0.5 * w - f), sy * 0.5 * h);
					C.add(P[0], P[1], P[2]);
					P = at(o, a, s, u, t, sx * 0.5 * w, sy * (0.5 * h - f));
					C.add(P[0], P[1], P[2]);
				}
		const double q = std::fmod(t - t0, 0.8) / 0.8, z = q < 0.5 ? 2 * q : 2 - 2 * q;
		for (int sy : {-1, 1})
		{
			V3 P = at(o, a, s, u, t, (z - 0.5) * w, sy * 0.5 * h);
			C.add(P[0], P[1], P[2]);
		}
		for (int sx : {-1, 1})
		{
			V3 P = at(o, a, s, u, t, sx * 0.5 * w, (z - 0.5) * h);
			C.add(P[0], P[1], P[2]);
		}
	}
}
} // namespace

int main()
{
	const double PI_ = 3.14159265358979;
	int fails = 0;
	for (int kind = 0; kind < 3; ++kind)
	{
		Cloud C;
		edgecore::BeamParams bp;
		float click[3];
		double expL = 0, expA = 0, expB = 0, expSlope = 0;
		bool expLattice = false;
		const char* name = "";
		V3 a, s, u, o;
		if (kind == 0)
		{
			name = "timber beam 14 x 20 cm, 6 m, 30 deg in plan, all faces";
			const double c = std::cos(PI_ / 6), sn = std::sin(PI_ / 6);
			a = {c, sn, 0}, s = {-sn, c, 0}, u = {0, 0, 1}, o = {2, 1, 3};
			box(C, o, a, s, u, -3, 3, 0.14, 0.20, 15);
			const V3 P = at(o, a, s, u, 0.7, 0.07, 0.02);
			click[0] = float(P[0]), click[1] = float(P[1]), click[2] = float(P[2]);
			expL = 6, expA = 0.14, expB = 0.20;
		}
		else if (kind == 1)
		{
			name = "rafter 14 x 18 cm sloping 35 deg, 5 m, seen from below (sides to 60 %), purlin under it, height given";
			const double c = std::cos(35 * PI_ / 180), sn = std::sin(35 * PI_ / 180);
			a = {c, 0, sn}, s = {0, 1, 0}, u = {-sn, 0, c}, o = {0, 0, 4};
			box(C, o, a, s, u, -2.5, 2.5, 0.14, 0.18, 1 | 4 | 8, 0.6);
			// purlin (16 x 16, along y) under the rafter at t = 0.8: its top touches the rafter's bottom
			const V3 Pp = at(o, a, s, u, 0.8, 0, -0.09);
			box(C, {Pp[0], Pp[1], Pp[2] - 0.08}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, -2, 2, 0.16, 0.16, 1 | 4 | 8);
			const V3 P = at(o, a, s, u, -0.6, 0.0, -0.09);
			click[0] = float(P[0]), click[1] = float(P[1]), click[2] = float(P[2]);
			bp.fixedB = 0.18f;
			expL = 5, expA = 0.14, expB = 0.18, expSlope = 35;
		}
		else
		{
			name = "truss girder 0.6 x 0.8 m, 10 m along y on two lattice legs, a hanger at mid";
			a = {0, 1, 0}, s = {1, 0, 0}, u = {0, 0, 1}, o = {0, 0, 7.6};
			truss(C, o, a, s, u, -5, 5, 0.6, 0.8);
			for (double yl : {-4.7, 4.7})
				truss(C, {0, yl, 3.6}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, -3.6, 3.6, 0.6, 0.6);
			// a hanger (tube 6 cm, 1.5 m) under the girder at y = 0.6 and a bracket box beside it
			for (double z = 6.0; z <= 7.2; z += 0.012)
				for (double t = 0; t < 2 * PI_; t += 0.4)
					C.add(0.03 * std::cos(t), 0.6 + 0.03 * std::sin(t), z);
			box(C, {0.45, -1.5, 7.6}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, -0.2, 0.2, 0.3, 0.3, 15);
			click[0] = 0.3f, click[1] = 1.1f, click[2] = 7.2f;
			expL = 10, expA = 0.6, expB = 0.8, expLattice = true;
		}
		edgecore::Index idx;
		idx.build(C.xyz.data(), C.nrm.data(), C.size(), 0.02f);
		const edgecore::BeamFit B = edgecore::traceBeam(idx, click, bp);
		printf("%s: ok %d (%s)%s, %zu pieces, length %.2f, slope %.1f deg\n", name, int(B.ok), B.error.c_str(), B.lattice ? " lattice" : "", B.pieces.size(), B.length,
		       B.slopeDeg);
		for (const auto& q : B.pieces)
			printf("    %.2f – %.2f: a %.3f → %.3f, b %.3f → %.3f, c0 %.3f %.3f %.3f, c1 %.3f %.3f %.3f\n", q.t0, q.t1, q.a0, q.a1, q.b0, q.b1, q.c0[0], q.c0[1], q.c0[2],
			       q.c1[0], q.c1[1], q.c1[2]);
		bool ok = B.ok && B.pieces.size() == 1 && std::fabs(B.length - expL) < (kind == 2 ? 0.7 : 0.15) && std::fabs(B.slopeDeg - expSlope) < 1.0 &&
		          B.lattice == expLattice;
		if (ok)
		{
			const auto& q = B.pieces[0];
			// a / b may come swapped (side / up): compare as a set
			const double m1 = std::min(q.a0, q.b0), m2 = std::max(q.a0, q.b0), e1 = std::min(expA, expB), e2 = std::max(expA, expB);
			ok = std::fabs(m1 - e1) < (kind == 2 ? 0.05 : 0.015) && std::fabs(m2 - e2) < (kind == 2 ? 0.05 : 0.015);
			// the centre line: on the beam's axis (o + a t)
			for (const auto& c : {q.c0, q.c1})
			{
				const double t = (c[0] - o[0]) * a[0] + (c[1] - o[1]) * a[1] + (c[2] - o[2]) * a[2];
				const V3 F = at(o, a, s, u, t, 0, 0);
				ok = ok && std::hypot(c[0] - F[0], c[1] - F[1], c[2] - F[2]) < (kind == 2 ? 0.05 : 0.015);
			}
		}
		if (!ok)
			++fails;
	}
	printf(fails ? "FAILED\n" : "OK\n");
	return fails ? 1 : 0;
}
