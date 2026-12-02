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
	// reference radius follows the last stations: a slowly tapering column (cone) goes on, a sudden
	// change (reducer, branch, base of a column) stops the pipe
	double rref = r0;
	while (len < double(p.maxLength))
	{
		const Vertex pred = add(c, mul(a, step));
		CylFit F = fitAt(idx, pred, a, halfLen, rref + 4 * tol, rref, 3 * tol, true);
		bool good = acceptable(F, p) && std::fabs(F.r - rref) <= double(p.radiusChange) * rref;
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
				rref = 0.7 * rref + 0.3 * F.r;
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
			why = !F.ok ? "end" : (std::fabs(F.r - rref) > double(p.radiusChange) * rref ? "radius" : "end");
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
		T.r.push_back(rref);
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


// =====================================================================================
// prisms

namespace
{
//! rectangle of 2D points with sides along `ang` (robust extents: 1st / 99th percentile)
bool rectAt(const std::vector<std::array<double, 2>>& P, double ang, double& cx, double& cy, double& a, double& b)
{
	if (P.size() < 10)
		return false;
	const double ct = std::cos(ang), st = std::sin(ang);
	std::vector<double> U(P.size()), V(P.size());
	for (size_t k = 0; k < P.size(); ++k)
		U[k] = ct * P[k][0] + st * P[k][1], V[k] = -st * P[k][0] + ct * P[k][1];
	auto pct = [](std::vector<double>& x, double q) {
		const size_t i = size_t(q * double(x.size() - 1));
		std::nth_element(x.begin(), x.begin() + std::ptrdiff_t(i), x.end());
		return x[i];
	};
	const double u0 = pct(U, 0.01), u1 = pct(U, 0.99), v0 = pct(V, 0.01), v1 = pct(V, 0.99);
	const double uc = 0.5 * (u0 + u1), vc = 0.5 * (v0 + v1);
	cx = ct * uc - st * vc, cy = st * uc + ct * vc;
	a = u1 - u0, b = v1 - v0;
	return true;
}

//! direction of the faces from the horizontal normals (4-fold circular mean: perpendicular faces agree)
double faceAngle(const float* N, const std::vector<uint32_t>& ids)
{
	double c4 = 0, s4 = 0;
	for (uint32_t i : ids)
	{
		const double nx = N[3 * size_t(i)], ny = N[3 * size_t(i) + 1], w = nx * nx + ny * ny;
		if (w < 0.25)
			continue;
		const double ph = std::atan2(ny, nx);
		c4 += w * std::cos(4 * ph), s4 += w * std::sin(4 * ph);
	}
	return 0.25 * std::atan2(s4, c4);
}

//! distance of (x, y) from the boundary of the rectangle
double rectDist(double x, double y, double ang, double cx, double cy, double a, double b)
{
	const double ct = std::cos(ang), st = std::sin(ang), dx = x - cx, dy = y - cy;
	const double u = std::fabs(ct * dx + st * dy) - 0.5 * a, v = std::fabs(-st * dx + ct * dy) - 0.5 * b;
	if (u <= 0 && v <= 0)
		return std::min(-u, -v);
	return std::hypot(std::max(u, 0.0), std::max(v, 0.0));
}
} // namespace

Prism tracePrism(const Index& idx, const float click[3], const PrismParams& p)
{
	Prism R;
	const float* X = idx.xyz();
	const float* N = idx.normals();
	if (!N)
	{
		R.error = "no normals";
		return R;
	}
	const double sp = std::max(0.01, double(idx.spacing()));
	// ---- 1. vertical faces around the click (one slice), connected to the clicked one
	std::vector<uint32_t> near;
	idx.radius(click, p.maxSide, near);
	std::vector<uint32_t> slice;
	for (uint32_t i : near)
		if (std::fabs(X[3 * size_t(i) + 2] - click[2]) < p.slab * 2 && std::fabs(N[3 * size_t(i) + 2]) < 0.35f)
			slice.push_back(i);
	if (slice.size() < 15)
	{
		R.error = "no faces";
		return R;
	}
	// 2D connectivity (link 3 x spacing) from the point nearest to the click
	const double link = 3 * sp;
	size_t seed = 0;
	double bd = 1e300;
	for (size_t k = 0; k < slice.size(); ++k)
	{
		const double d = std::hypot(X[3 * size_t(slice[k])] - click[0], X[3 * size_t(slice[k]) + 1] - click[1]);
		if (d < bd)
			bd = d, seed = k;
	}
	std::vector<uint8_t> in(slice.size(), 0);
	std::vector<size_t> stack{seed};
	in[seed] = 1;
	while (!stack.empty())
	{
		const size_t k = stack.back();
		stack.pop_back();
		const float* A = X + 3 * size_t(slice[k]);
		for (size_t m = 0; m < slice.size(); ++m)
			if (!in[m])
			{
				const float* B = X + 3 * size_t(slice[m]);
				if (std::hypot(A[0] - B[0], A[1] - B[1]) <= link)
					in[m] = 1, stack.push_back(m);
			}
	}
	std::vector<std::array<double, 2>> P2;
	std::vector<uint32_t> faceIds;
	for (size_t k = 0; k < slice.size(); ++k)
		if (in[k])
			P2.push_back({X[3 * size_t(slice[k])], X[3 * size_t(slice[k]) + 1]}), faceIds.push_back(slice[k]);
	// the faces' normals give the orientation (a bounding rectangle alone is ambiguous when only two
	// faces are seen); the extents of the seen faces give the sides
	double ang = faceAngle(N, faceIds), cx = 0, cy = 0, a = 0, b = 0;
	if (!rectAt(P2, ang, cx, cy, a, b) || a > p.maxSide || b > p.maxSide || a < 0.05 || b < 0.05)
	{
		R.error = "not a prism";
		return R;
	}
	// ---- 2. up and down, slice by slice: points on the rectangle's faces
	auto sliceAt = [&](double z, std::vector<uint32_t>& members) {
		const float q[3] = {float(cx), float(cy), float(z)};
		std::vector<uint32_t> nb;
		idx.radius(q, float(0.5 * std::hypot(a, b) + 3 * p.tolerance + p.slab), nb);
		size_t onFace = 0;
		for (uint32_t i : nb)
		{
			const float* Q = X + 3 * size_t(i);
			if (std::fabs(Q[2] - z) > 0.5 * p.slab || std::fabs(N[3 * size_t(i) + 2]) > 0.35f)
				continue;
			if (rectDist(Q[0], Q[1], ang, cx, cy, a, b) < 2 * p.tolerance)
				members.push_back(i), ++onFace;
		}
		return onFace;
	};
	std::vector<uint32_t> members;
	const size_t ref = std::max<size_t>(8, sliceAt(click[2], members) / 3);
	double zTop = click[2], zBot = click[2];
	for (int dirz : {+1, -1})
	{
		double z = click[2], gap = 0;
		while (std::fabs(z - click[2]) < p.maxHeight)
		{
			z += dirz * p.slab;
			std::vector<uint32_t> m;
			if (sliceAt(z, m) >= ref)
			{
				members.insert(members.end(), m.begin(), m.end());
				(dirz > 0 ? zTop : zBot) = z + dirz * 0.5 * p.slab;
				gap = 0;
			}
			else if ((gap += p.slab) > p.maxGap)
				break;
		}
	}
	if (zTop - zBot < 0.2)
	{
		R.error = "too short";
		return R;
	}
	// ---- 3. the rectangle refitted on all the face points
	P2.clear();
	for (uint32_t i : members)
		P2.push_back({X[3 * size_t(i)], X[3 * size_t(i) + 1]});
	ang = faceAngle(N, members);
	rectAt(P2, ang, cx, cy, a, b);
	double s2 = 0;
	for (const auto& q : P2)
		s2 += std::pow(rectDist(q[0], q[1], ang, cx, cy, a, b), 2);
	R.rms = std::sqrt(s2 / double(std::max<size_t>(1, P2.size())));
	R.ok = true;
	R.cx = cx, R.cy = cy, R.angle = ang, R.a = a, R.b = b, R.z0 = zBot, R.z1 = zTop;
	const double ct = std::cos(ang), st = std::sin(ang);
	for (const auto& c : {std::array<double, 2>{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}})
	{
		const double u = c[0] * a, v = c[1] * b;
		R.base.push_back(Vertex{{cx + ct * u - st * v, cy + st * u + ct * v, zBot}});
	}
	R.members = std::move(members);
	return R;
}


// =====================================================================================
// arms of poles

std::vector<PoleArm> poleArms(const PointSource& src, const Vertex& base, const Vertex& top, double poleRadius, const ArmParams& p)
{
	std::vector<PoleArm> out;
	const double z0 = top[2] - p.below, z1 = top[2] + p.above;
	const double inner = poleRadius + 0.08;
	const double bin = 0.2;
	const int nAz = 72, nD = std::max(1, int(std::ceil(p.reach / bin)));
	// axis in plan at a height (the pole may lean a little)
	const double H = top[2] - base[2];
	auto axisAt = [&](double z, double& ax, double& ay) {
		const double t = std::fabs(H) > 1e-6 ? (z - base[2]) / H : 1.0;
		ax = base[0] + t * (top[0] - base[0]), ay = base[1] + t * (top[1] - base[1]);
	};
	std::vector<TracePt> pts;
	const Vertex c = {top[0], top[1], 0.5 * (z0 + z1)};
	src.query(c, std::sqrt(p.reach * p.reach + 0.25 * (z1 - z0) * (z1 - z0)) + 0.2, pts);
	struct Q
	{
		double d, az, x, y, z;
	};
	std::vector<Q> Pt;
	std::vector<int> occ(size_t(nAz) * size_t(nD), 0);
	for (const TracePt& t : pts)
	{
		if (t.z < z0 || t.z > z1)
			continue;
		double ax, ay;
		axisAt(t.z, ax, ay);
		const double dx = t.x - ax, dy = t.y - ay, d = std::hypot(dx, dy);
		if (d < inner || d > p.reach)
			continue;
		double az = std::atan2(dy, dx);
		if (az < 0)
			az += 2 * kPi;
		Pt.push_back({d, az, t.x, t.y, t.z});
		const int ia = std::min(nAz - 1, int(az / (2 * kPi) * nAz)), id = std::min(nD - 1, int((d - inner) / bin));
		++occ[size_t(id) * size_t(nAz) + size_t(ia)];
	}
	if (Pt.size() < 10)
		return out;
	// directions where something leaves the pole (first 0.6 m)
	std::vector<int> start(size_t(nAz), 0);
	for (int ia = 0; ia < nAz; ++ia)
		for (int id = 0; id < std::min(nD, 3); ++id)
			start[size_t(ia)] += occ[size_t(id) * size_t(nAz) + size_t(ia)];
	std::vector<bool> used(size_t(nAz), false);
	const double wedge = p.wedgeDeg * kPi / 180.0;
	for (int round = 0; round < 6; ++round)
	{
		int best = -1, bestN = 2;
		for (int ia = 0; ia < nAz; ++ia)
			if (!used[size_t(ia)] && start[size_t(ia)] > bestN)
				bestN = start[size_t(ia)], best = ia;
		if (best < 0)
			break;
		// refine the direction: mean azimuth of the points in the sector near the pole
		double sx = 0, sy = 0;
		const double az0 = (best + 0.5) * 2 * kPi / nAz;
		for (const Q& q : Pt)
			if (q.d < inner + 0.6 && std::fabs(std::remainder(q.az - az0, 2 * kPi)) < wedge)
				sx += std::cos(q.az), sy += std::sin(q.az);
		double az = std::atan2(sy, sx);
		// walk outward: bins of the sector with points (gaps up to 0.4 m), the direction follows
		std::vector<std::vector<const Q*>> rings(static_cast<size_t>(nD), std::vector<const Q*>());
		for (const Q& q : Pt)
		{
			const double da = std::fabs(std::remainder(q.az - az, 2 * kPi));
			// the sector narrows in angle with the distance (an arm is ~ 0.1 - 0.3 m wide)
			if (da < std::max(wedge * std::min(1.0, 0.6 / std::max(q.d, 0.3)), std::atan2(0.25, q.d)))
				rings[size_t(std::min(nD - 1, int((q.d - inner) / bin)))].push_back(&q);
		}
		int last = -1, gap = 0;
		for (int id = 0; id < nD; ++id)
		{
			if (rings[size_t(id)].size() >= 2)
				last = id, gap = 0;
			else if (++gap > 2)
				break;
		}
		// mark the sector as used (both for this arm and against picking it again)
		for (int k = -3; k <= 3; ++k)
			used[size_t(((best + k) % nAz + nAz) % nAz)] = true;
		if (last < 0)
			continue;
		const double len = inner + (last + 1) * bin;
		if (len - inner < p.minLength)
			continue;
		PoleArm A;
		for (int id = 0; id <= last; ++id)
		{
			auto& R = rings[size_t(id)];
			if (R.size() < 2)
				continue;
			std::vector<double> xs, ys, zs;
			for (const Q* q : R)
				xs.push_back(q->x), ys.push_back(q->y), zs.push_back(q->z);
			auto med = [](std::vector<double>& v) {
				std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
				return v[v.size() / 2];
			};
			A.path.push_back({med(xs), med(ys), med(zs)});
			A.points += R.size();
		}
		if (A.path.size() < 2)
			continue;
		double ax, ay;
		axisAt(A.path.front()[2], ax, ay);
		A.root = {ax, ay, A.path.front()[2]};
		A.path.insert(A.path.begin(), A.root);
		A.tip = A.path.back();
		// lowest point near the end
		double lowZ = 1e300;
		for (int id = std::max(0, last - 3); id <= last; ++id)
			for (const Q* q : rings[size_t(id)])
				if (q->z < lowZ)
					lowZ = q->z, A.tipLow = {q->x, q->y, q->z};
		A.length = std::hypot(A.tip[0] - A.root[0], A.tip[1] - A.root[1]);
		A.azimuthDeg = std::atan2(A.tip[1] - A.root[1], A.tip[0] - A.root[0]) * 180.0 / kPi;
		out.push_back(std::move(A));
	}
	std::sort(out.begin(), out.end(), [](const PoleArm& a, const PoleArm& b) { return a.length > b.length; });
	return out;
}

} // namespace edgecore
