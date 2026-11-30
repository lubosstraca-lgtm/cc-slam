#include "TraceCore.h"
#include "SymEigen3.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace edgecore
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

inline double dot(const Vertex& a, const Vertex& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Vertex sub(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vertex add(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vertex mul(const Vertex& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
inline Vertex cross(const Vertex& a, const Vertex& b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double norm(const Vertex& a)
{
	return std::sqrt(dot(a, a));
}
inline Vertex unit(const Vertex& a)
{
	const double l = norm(a);
	return l > 0 ? mul(a, 1.0 / l) : Vertex{1, 0, 0};
}
inline double dist(const Vertex& a, const Vertex& b)
{
	return norm(sub(a, b));
}
//! rotates unit vector `from` toward unit vector `to` by at most maxAngle (radians)
Vertex limitTurn(const Vertex& from, const Vertex& to, double maxAngle)
{
	const double c = std::max(-1.0, std::min(1.0, dot(from, to)));
	const double ang = std::acos(c);
	if (ang <= maxAngle || ang < 1e-9)
		return to;
	// slerp
	const double t = maxAngle / ang, s = std::sin(ang);
	return unit(add(mul(from, std::sin((1 - t) * ang) / s), mul(to, std::sin(t * ang) / s)));
}

} // namespace

// =====================================================================================
// pipes

namespace
{

struct Circle
{
	double cx = 0, cy = 0, r = 0, rms = 0;
	bool ok = false;
};

Circle fitCircle(const std::vector<std::array<double, 2>>& q)
{
	Circle C;
	if (q.size() < 6)
		return C;
	// algebraic (Kasa): x^2 + y^2 + D x + E y + F = 0
	double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, b[3] = {0, 0, 0};
	for (const auto& p : q)
	{
		const double z = p[0] * p[0] + p[1] * p[1];
		const double row[3] = {p[0], p[1], 1};
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
				A[i][j] += row[i] * row[j];
			b[i] -= row[i] * z;
		}
	}
	const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
	                   A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
	if (std::fabs(det) < 1e-18)
		return C;
	auto solve = [&](int col) {
		double B[3][3];
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
				B[i][j] = j == col ? b[i] : A[i][j];
		return (B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
		        B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0])) /
		       det;
	};
	const double D = solve(0), E = solve(1), Fc = solve(2);
	C.cx = -D / 2, C.cy = -E / 2;
	const double r2 = C.cx * C.cx + C.cy * C.cy - Fc;
	if (r2 <= 0)
		return C;
	C.r = std::sqrt(r2);
	// geometric refinement (Gauss-Newton)
	for (int it = 0; it < 15; ++it)
	{
		double JtJ[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, Jtr[3] = {0, 0, 0};
		for (const auto& p : q)
		{
			const double dx = p[0] - C.cx, dy = p[1] - C.cy, d = std::max(1e-12, std::hypot(dx, dy));
			const double res = d - C.r;
			const double J[3] = {-dx / d, -dy / d, -1};
			for (int i = 0; i < 3; ++i)
			{
				for (int j = 0; j < 3; ++j)
					JtJ[i][j] += J[i] * J[j];
				Jtr[i] += J[i] * res;
			}
		}
		// solve JtJ delta = -Jtr
		const double dt = JtJ[0][0] * (JtJ[1][1] * JtJ[2][2] - JtJ[1][2] * JtJ[2][1]) - JtJ[0][1] * (JtJ[1][0] * JtJ[2][2] - JtJ[1][2] * JtJ[2][0]) +
		                  JtJ[0][2] * (JtJ[1][0] * JtJ[2][1] - JtJ[1][1] * JtJ[2][0]);
		if (std::fabs(dt) < 1e-18)
			break;
		double delta[3];
		for (int col = 0; col < 3; ++col)
		{
			double B[3][3];
			for (int i = 0; i < 3; ++i)
				for (int j = 0; j < 3; ++j)
					B[i][j] = j == col ? -Jtr[i] : JtJ[i][j];
			delta[col] = (B[0][0] * (B[1][1] * B[2][2] - B[1][2] * B[2][1]) - B[0][1] * (B[1][0] * B[2][2] - B[1][2] * B[2][0]) +
			              B[0][2] * (B[1][0] * B[2][1] - B[1][1] * B[2][0])) /
			             dt;
		}
		C.cx += delta[0], C.cy += delta[1], C.r += delta[2];
		if (std::fabs(delta[0]) + std::fabs(delta[1]) + std::fabs(delta[2]) < 1e-7)
			break;
	}
	if (!(C.r > 0))
		return C;
	double s2 = 0;
	for (const auto& p : q)
	{
		const double res = std::hypot(p[0] - C.cx, p[1] - C.cy) - C.r;
		s2 += res * res;
	}
	C.rms = std::sqrt(s2 / double(q.size()));
	C.ok = true;
	return C;
}

struct CylFit
{
	bool ok = false;
	Vertex c{0, 0, 0}, a{0, 0, 1};
	double r = 0, rms = 0;
	size_t count = 0;
	std::string why;
	std::vector<uint32_t> inliers;
};

//! axis direction from the normals of points (smallest eigenvector of sum n n^T); spread = how
//! much the normals turn around the axis (0 = a plane)
bool axisFromNormals(const Index& idx, const std::vector<uint32_t>& ids, Vertex& a, double& spread)
{
	const float* N = idx.normals();
	if (!N || ids.size() < 6)
		return false;
	double M[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
	for (uint32_t i : ids)
	{
		const float* n = N + 3 * size_t(i);
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c)
				M[r][c] += double(n[r]) * n[c];
	}
	double w[3], V[3][3];
	slamnrm::eigenSym3(M, w, V);
	const double s = w[0] + w[1] + w[2];
	if (!(s > 0))
		return false;
	a = unit(Vertex{V[0][0], V[1][0], V[2][0]});
	spread = w[1] / s;
	return true;
}

//! cylinder fit of the points around c (|along| <= halfLen) with axis `a`; gate = keep only points
//! within `gate` of the previous surface (radius r0 around c), 0 = no gate
CylFit fitAt(const Index& idx, const Vertex& c, const Vertex& a, double halfLen, double searchR, double r0, double gate, bool refineAxis)
{
	CylFit F;
	const float P[3] = {float(c[0]), float(c[1]), float(c[2])};
	std::vector<uint32_t> ids, sel;
	idx.radius(P, float(std::sqrt(halfLen * halfLen + searchR * searchR)), ids);
	const float* X = idx.xyz();
	Vertex ax = unit(a);
	for (int pass = 0; pass < (refineAxis ? 2 : 1); ++pass)
	{
		sel.clear();
		for (uint32_t i : ids)
		{
			const Vertex q = {X[3 * size_t(i)] - c[0], X[3 * size_t(i) + 1] - c[1], X[3 * size_t(i) + 2] - c[2]};
			const double along = dot(q, ax);
			if (std::fabs(along) > halfLen)
				continue;
			const double rad = norm(sub(q, mul(ax, along)));
			if (rad > searchR)
				continue;
			if (gate > 0 && std::fabs(rad - r0) > gate)
				continue;
			sel.push_back(i);
		}
		if (refineAxis && pass == 0)
		{
			Vertex na;
			double spread = 0;
			if (axisFromNormals(idx, sel, na, spread) && spread > 0.03)
				ax = dot(na, ax) < 0 ? mul(na, -1.0) : na;
		}
	}
	if (sel.size() < 12)
	{
		F.why = "few points";
		return F;
	}
	// cross-section basis
	const Vertex ref = std::fabs(ax[2]) < 0.9 ? Vertex{0, 0, 1} : Vertex{1, 0, 0};
	const Vertex e1 = unit(cross(ax, ref)), e2 = cross(ax, e1);
	std::vector<std::array<double, 2>> q2;
	q2.reserve(sel.size());
	for (uint32_t i : sel)
	{
		const Vertex q = {X[3 * size_t(i)] - c[0], X[3 * size_t(i) + 1] - c[1], X[3 * size_t(i) + 2] - c[2]};
		q2.push_back({dot(q, e1), dot(q, e2)});
	}
	Circle C = fitCircle(q2);
	if (!C.ok)
	{
		F.why = "no circle";
		return F;
	}
	// one robust pass: drop points far from the circle
	{
		std::vector<double> res;
		for (const auto& p : q2)
			res.push_back(std::fabs(std::hypot(p[0] - C.cx, p[1] - C.cy) - C.r));
		std::vector<double> r = res;
		std::nth_element(r.begin(), r.begin() + long(r.size() / 2), r.end());
		const double lim = std::max(0.003, 3.0 * 1.4826 * r[r.size() / 2]);
		std::vector<std::array<double, 2>> k2;
		std::vector<uint32_t> kept;
		for (size_t i = 0; i < q2.size(); ++i)
			if (res[i] <= lim)
				k2.push_back(q2[i]), kept.push_back(sel[i]);
		if (k2.size() >= 12 && k2.size() < q2.size())
		{
			Circle C2 = fitCircle(k2);
			if (C2.ok)
				C = C2, sel.swap(kept);
		}
	}
	F.c = add(c, add(mul(e1, C.cx), mul(e2, C.cy)));
	F.a = ax;
	F.r = C.r;
	F.rms = C.rms;
	F.count = sel.size();
	F.inliers = std::move(sel);
	F.ok = true;
	return F;
}

bool acceptable(const CylFit& F, const PipeParams& p)
{
	return F.ok && F.r >= double(p.minRadius) && F.r <= double(p.maxRadius) && F.rms <= std::max(0.005, 0.12 * F.r);
}

struct Track
{
	std::vector<Vertex> c;
	std::vector<double> r;
	std::string stop;
	double endReach = 0; //!< how far beyond the last station (along the travel) the surface points reach
	Vertex endDir{1, 0, 0};
};

Track follow(const Index& idx, const CylFit& start, const Vertex& dir, double r0, const PipeParams& p, std::vector<uint8_t>& mark)
{
	Track T;
	const double step = std::max(0.03, std::min(0.3, r0));
	const double halfLen = std::max(0.06, 1.2 * r0);
	const double tol = p.tolerance > 0 ? double(p.tolerance) : std::max(0.01, 0.1 * r0);
	const double maxTurn = double(p.maxTurnDeg) * kPi / 180.0;
	Vertex c = start.c, a = dot(start.a, dir) < 0 ? mul(start.a, -1.0) : start.a;
	double gap = 0, len = 0;
	size_t lastGood = 0;
	std::string why;
	while (len < double(p.maxLength))
	{
		const Vertex pred = add(c, mul(a, step));
		CylFit F = fitAt(idx, pred, a, halfLen, r0 + 4 * tol, r0, 3 * tol, true);
		bool good = acceptable(F, p) && std::fabs(F.r - r0) <= double(p.radiusChange) * r0;
		if (good)
		{
			Vertex na = dot(F.a, a) < 0 ? mul(F.a, -1.0) : F.a;
			if (std::acos(std::max(-1.0, std::min(1.0, dot(na, a)))) > maxTurn)
			{
				good = false;
				why = "turn";
			}
			else
			{
				// keep the station on the travel line: the fit centre moves only across the axis
				const Vertex q = F.c;
				if (gap > 0)
				{
					const Vertex s = lastGood ? T.c[lastGood - 1] : start.c;
					const size_t k0 = lastGood, k1 = T.c.size();
					for (size_t k = k0; k < k1; ++k)
						T.c[k] = add(s, mul(sub(q, s), double(k - k0 + 1) / double(k1 - k0 + 1)));
					gap = 0;
				}
				len += dist(c, q);
				c = q;
				// constant-curvature prediction: the next direction turns as much again as the last one
				const Vertex turned = unit(add(na, sub(na, a)));
				a = limitTurn(na, turned, 0.5 * maxTurn);
				T.c.push_back(q);
				T.r.push_back(F.r);
				lastGood = T.c.size();
				const float* X = idx.xyz();
				double reach = -1e9;
				for (uint32_t i : F.inliers)
				{
					mark[i] = 1;
					reach = std::max(reach, (X[3 * size_t(i)] - q[0]) * na[0] + (X[3 * size_t(i) + 1] - q[1]) * na[1] + (X[3 * size_t(i) + 2] - q[2]) * na[2]);
				}
				T.endReach = reach;
				T.endDir = na;
				continue;
			}
		}
		else
			why = !F.ok ? "end" : (std::fabs(F.r - r0) > double(p.radiusChange) * r0 ? "radius" : "end");
		gap += step;
		if (gap > double(p.maxGap) + 1e-9)
		{
			T.c.resize(lastGood);
			T.r.resize(lastGood);
			T.stop = why;
			// the last fit covers half a slab beyond its station: end the axis where the surface ends
			if (!T.c.empty() && T.endReach < halfLen)
				T.c.back() = add(T.c.back(), mul(T.endDir, std::max(-halfLen, T.endReach)));
			return T;
		}
		len += step;
		c = pred;
		T.c.push_back(pred);
		T.r.push_back(r0);
	}
	T.c.resize(lastGood);
	T.r.resize(lastGood);
	T.stop = "max length";
	return T;
}

} // namespace

Pipe tracePipe(const Index& idx, const float click[3], const PipeParams& p)
{
	Pipe out;
	if (!idx.normals())
	{
		out.error = "no normals";
		return out;
	}
	const Vertex P = {click[0], click[1], click[2]};
	// unknown size: try growing neighbourhoods, the first consistent cylinder wins
	CylFit best;
	for (double r : {0.04, 0.07, 0.12, 0.2, 0.35, 0.6, 1.0})
	{
		if (r > 2.0 * double(p.maxRadius) + 0.05)
			break;
		std::vector<uint32_t> ids;
		idx.radius(click, float(r), ids);
		Vertex a;
		double spread = 0;
		if (!axisFromNormals(idx, ids, a, spread) || spread < 0.03)
			continue; // flat here (or too few points): look wider
		CylFit F = fitAt(idx, P, a, r, r, 0, 0, false);
		if (!acceptable(F, p) || F.r > 1.6 * r)
			continue; // the neighbourhood sees too little of the arc
		// refine around the found axis with a proper slab and gate
		const double tol = p.tolerance > 0 ? double(p.tolerance) : std::max(0.01, 0.1 * F.r);
		CylFit G = fitAt(idx, F.c, F.a, std::max(0.06, 1.2 * F.r), F.r + 4 * tol, F.r, 3 * tol, true);
		if (acceptable(G, p) && std::fabs(G.r - F.r) < 0.3 * F.r)
		{
			best = G;
			break;
		}
	}
	if (!best.ok)
	{
		out.error = "no cylinder";
		return out;
	}
	std::vector<uint8_t> mark(idx.size(), 0);
	for (uint32_t i : best.inliers)
		mark[i] = 1;
	const Track fw = follow(idx, best, best.a, best.r, p, mark);
	const Track bw = follow(idx, best, mul(best.a, -1.0), best.r, p, mark);
	for (size_t k = bw.c.size(); k-- > 0;)
		out.axis.push_back(bw.c[k]), out.radii.push_back(bw.r[k]);
	out.axis.push_back(best.c);
	out.radii.push_back(best.r);
	for (size_t k = 0; k < fw.c.size(); ++k)
		out.axis.push_back(fw.c[k]), out.radii.push_back(fw.r[k]);
	out.stopA = bw.stop;
	out.stopB = fw.stop;
	if (out.axis.size() < 2)
	{
		// a short piece: at least the slab of the first fit
		const double h = std::max(0.06, 1.2 * best.r);
		out.axis = {add(best.c, mul(best.a, -h)), add(best.c, mul(best.a, h))};
		out.radii = {best.r, best.r};
	}
	// ends: the axis runs half a slab beyond the last stations (the fit there covers that much)
	std::vector<double> rr = out.radii;
	std::nth_element(rr.begin(), rr.begin() + long(rr.size() / 2), rr.end());
	out.radius = rr[rr.size() / 2];
	out.rms = best.rms;
	for (size_t k = 1; k < out.axis.size(); ++k)
		out.length += dist(out.axis[k - 1], out.axis[k]);
	for (size_t i = 0; i < mark.size(); ++i)
		if (mark[i])
			out.members.push_back(uint32_t(i));
	out.ok = true;
	return out;
}

} // namespace edgecore
