#include "TraceCore.h"
#include "SymEigen3.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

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
// poles

namespace
{
struct P2
{
	double x, y;
};
struct CircleFit
{
	double cx = 0, cy = 0, r = 0, rms = 1e9, arc = 0;
	bool ok = false;
};
CircleFit circleOf(const std::vector<P2>& q)
{
	CircleFit C;
	if (q.size() < 6)
		return C;
	double mx = 0, my = 0;
	for (const P2& p : q)
		mx += p.x, my += p.y;
	mx /= double(q.size()), my /= double(q.size());
	double S[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, Y[3] = {0, 0, 0};
	for (const P2& p : q)
	{
		const double x = p.x - mx, y = p.y - my, w = -(x * x + y * y);
		const double v[3] = {x, y, 1};
		for (int i = 0; i < 3; ++i)
		{
			for (int j = 0; j < 3; ++j)
				S[i][j] += v[i] * v[j];
			Y[i] += v[i] * w;
		}
	}
	auto det3 = [](const double M[3][3]) {
		return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
	};
	const double D = det3(S);
	if (std::fabs(D) < 1e-18)
		return C;
	double sol[3];
	for (int k = 0; k < 3; ++k)
	{
		double M[3][3];
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
				M[i][j] = j == k ? Y[i] : S[i][j];
		sol[k] = det3(M) / D;
	}
	const double cx = -sol[0] / 2, cy = -sol[1] / 2, r2 = cx * cx + cy * cy - sol[2];
	if (r2 <= 0)
		return C;
	C.cx = cx + mx, C.cy = cy + my, C.r = std::sqrt(r2);
	double ss = 0;
	std::vector<double> ang;
	for (const P2& p : q)
	{
		const double d = std::hypot(p.x - C.cx, p.y - C.cy) - C.r;
		ss += d * d;
		ang.push_back(std::atan2(p.y - C.cy, p.x - C.cx));
	}
	C.rms = std::sqrt(ss / double(q.size()));
	std::sort(ang.begin(), ang.end());
	double gap = ang.front() + 2 * kPi - ang.back();
	for (size_t i = 1; i < ang.size(); ++i)
		gap = std::max(gap, ang[i] - ang[i - 1]);
	C.arc = (2 * kPi - gap) * 180.0 / kPi;
	C.ok = true;
	return C;
}
bool goodCircle(const CircleFit& C, double maxR)
{
	return C.ok && C.r >= 0.02 && C.r <= maxR && C.rms <= std::max(0.008, 0.05 * C.r) && C.arc >= 70;
}
struct BoxFit
{
	double cx = 0, cy = 0, a = 0, b = 0, angle = 0;
	bool hollow = false;
};
//! the rectangle around the points with sides along `angle` (2 % / 98 % quantiles: a stray point does not widen it)
BoxFit boxAt(const std::vector<P2>& q, double angle)
{
	BoxFit B;
	B.angle = angle;
	if (q.size() < 4)
		return B;
	const double c = std::cos(angle), s = std::sin(angle);
	std::vector<double> u, v;
	for (const P2& p : q)
		u.push_back(c * p.x + s * p.y), v.push_back(-s * p.x + c * p.y);
	auto qt = [](std::vector<double> w, double f) {
		const size_t k = std::min(w.size() - 1, size_t(f * double(w.size() - 1) + 0.5));
		std::nth_element(w.begin(), w.begin() + std::ptrdiff_t(k), w.end());
		return w[k];
	};
	const double u0 = qt(u, 0.02), u1 = qt(u, 0.98), v0 = qt(v, 0.02), v1 = qt(v, 0.98);
	B.a = u1 - u0, B.b = v1 - v0;
	const double uc = 0.5 * (u0 + u1), vc = 0.5 * (v0 + v1);
	B.cx = c * uc - s * vc, B.cy = s * uc + c * vc;
	size_t inside = 0;
	for (size_t i = 0; i < u.size(); ++i)
		if (std::fabs(u[i] - uc) < 0.3 * B.a && std::fabs(v[i] - vc) < 0.3 * B.b)
			++inside;
	B.hollow = inside < 0.1 * double(u.size());
	return B;
}
//! the smallest rectangle around the points (its direction, 0..90 deg)
double boxAngle(const std::vector<P2>& q)
{
	double best = 0, area = 1e300;
	for (int k = 0; k < 90; ++k)
	{
		const double a = k * kPi / 180;
		const BoxFit B = boxAt(q, a);
		if (B.a * B.b < area)
			area = B.a * B.b, best = a;
	}
	// refine
	for (double d = -0.9; d <= 0.9; d += 0.1)
	{
		const double a = best + d * kPi / 180;
		const BoxFit B = boxAt(q, a);
		if (B.a * B.b < area)
			area = B.a * B.b, best = a;
	}
	return best;
}

//! the points of `ids` connected (in 3D, steps up to `link`) to the one nearest to `seed`: grid of `link` cells
std::vector<uint32_t> component3D(const float* X, const std::vector<uint32_t>& ids, const float seed[3], double link)
{
	std::vector<uint32_t> out;
	if (ids.empty())
		return out;
	auto key = [link](double x, double y, double z) {
		return std::array<long long, 3>{(long long)std::floor(x / link), (long long)std::floor(y / link), (long long)std::floor(z / link)};
	};
	std::map<std::array<long long, 3>, std::vector<size_t>> grid;
	size_t s0 = 0;
	double bd = 1e300;
	for (size_t k = 0; k < ids.size(); ++k)
	{
		const float* P = X + 3 * size_t(ids[k]);
		grid[key(P[0], P[1], P[2])].push_back(k);
		const double d = std::hypot(P[0] - seed[0], P[1] - seed[1], P[2] - seed[2]);
		if (d < bd)
			bd = d, s0 = k;
	}
	std::vector<char> done(ids.size(), 0);
	std::vector<size_t> st{s0};
	done[s0] = 1;
	const double l2 = link * link;
	while (!st.empty())
	{
		const size_t u = st.back();
		st.pop_back();
		out.push_back(ids[u]);
		const float* P = X + 3 * size_t(ids[u]);
		const auto c = key(P[0], P[1], P[2]);
		for (long long dx = -1; dx <= 1; ++dx)
			for (long long dy = -1; dy <= 1; ++dy)
				for (long long dz = -1; dz <= 1; ++dz)
				{
					auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
					if (it == grid.end())
						continue;
					for (size_t k : it->second)
					{
						if (done[k])
							continue;
						const float* Q = X + 3 * size_t(ids[k]);
						if ((P[0] - Q[0]) * (P[0] - Q[0]) + (P[1] - Q[1]) * (P[1] - Q[1]) + (P[2] - Q[2]) * (P[2] - Q[2]) <= l2)
							done[k] = 1, st.push_back(k);
					}
				}
	}
	return out;
}

//! the points of a slice near (cx, cy): connected to the cell nearest the centre (link `link`)
std::vector<uint32_t> sliceAt(const Index& idx, double cx, double cy, double z, double R, double slab, double link)
{
	const float* X = idx.xyz();
	std::vector<uint32_t> near, out;
	const float P[3] = {float(cx), float(cy), float(z)};
	idx.radius(P, float(std::hypot(R, 0.5 * slab)), near);
	std::vector<uint32_t> in;
	for (uint32_t i : near)
		if (std::fabs(X[3 * size_t(i) + 2] - z) <= 0.5 * slab && std::hypot(X[3 * size_t(i)] - cx, X[3 * size_t(i) + 1] - cy) <= R)
			in.push_back(i);
	if (in.empty())
		return out;
	// connected (in plan) to the point nearest the centre
	std::vector<char> done(in.size(), 0);
	size_t seed = 0;
	double bd = 1e300;
	for (size_t k = 0; k < in.size(); ++k)
	{
		const double d = std::hypot(X[3 * size_t(in[k])] - cx, X[3 * size_t(in[k]) + 1] - cy);
		if (d < bd)
			bd = d, seed = k;
	}
	std::vector<size_t> stack{seed};
	done[seed] = 1;
	while (!stack.empty())
	{
		const size_t u = stack.back();
		stack.pop_back();
		out.push_back(in[u]);
		for (size_t k = 0; k < in.size(); ++k)
			if (!done[k] && std::hypot(X[3 * size_t(in[k])] - X[3 * size_t(in[u])], X[3 * size_t(in[k]) + 1] - X[3 * size_t(in[u]) + 1]) <= link)
				done[k] = 1, stack.push_back(k);
	}
	return out;
}

//! a straight line f = q + k z over [a, b) that ignores what sticks out (truncated quadratic: a residual counts at
//! most T^2 - a bracket, a sign or a cantilever fixed to a mast is left out); thresholds 4T, 2T, T in turn
struct RobLine
{
	double k = 0, q = 0, cost = 0;
};
RobLine robustLine(const std::vector<double>& z, const std::vector<double>& f, size_t a, size_t b, double T)
{
	RobLine L;
	std::vector<char> in(b - a, 1);
	auto fitIn = [&]() {
		double m = 0, sz = 0, szz = 0, sf = 0, szf = 0;
		for (size_t i = a; i < b; ++i)
			if (in[i - a])
				m += 1, sz += z[i], szz += z[i] * z[i], sf += f[i], szf += z[i] * f[i];
		if (m < 2)
			return false;
		const double den = m * szz - sz * sz;
		L.k = den > 1e-12 ? (m * szf - sz * sf) / den : 0.0;
		L.q = (sf - L.k * sz) / m;
		return true;
	};
	fitIn();
	for (double t : {4 * T, 2 * T, T, T})
	{
		size_t nIn = 0;
		for (size_t i = a; i < b; ++i)
			nIn += (in[i - a] = std::fabs(f[i] - L.q - L.k * z[i]) <= t) ? 1 : 0;
		if (nIn < 2 || !fitIn())
			break;
	}
	L.cost = 0;
	for (size_t i = a; i < b; ++i)
	{
		const double r = f[i] - L.q - L.k * z[i];
		L.cost += std::min(r * r, T * T);
	}
	return L;
}
//! four sides (outward distances o[k] against position z) as straight lines per piece, pieces only where a side
//! changes its slope (dynamic programming, at least minLen slices each)
struct SideSeg
{
	size_t a, b;
	RobLine side[4];
};
std::vector<SideSeg> robustSides(const std::vector<double>& z, const std::vector<double> (&o)[4], size_t minLen)
{
	const size_t n = z.size();
	const double T = 0.03;
	auto cost = [&](size_t a, size_t b) {
		double cc = 0;
		for (int k = 0; k < 4; ++k)
			cc += robustLine(z, o[k], a, b, T).cost;
		return cc;
	};
	// noise of the sides along one line
	double sig2 = 0;
	{
		std::vector<double> r2;
		for (int k = 0; k < 4; ++k)
		{
			const RobLine L = robustLine(z, o[k], 0, n, T);
			for (size_t i = 0; i < n; ++i)
				r2.push_back((o[k][i] - L.q - L.k * z[i]) * (o[k][i] - L.q - L.k * z[i]));
		}
		std::nth_element(r2.begin(), r2.begin() + std::ptrdiff_t(r2.size() / 2), r2.end());
		sig2 = r2[r2.size() / 2] / 0.455; // median of chi2(1)
	}
	const double penalty = std::max(0.012, 100.0 * sig2);
	minLen = std::max<size_t>(2, std::min(minLen, n));
	std::vector<double> best(n + 1, 1e300);
	std::vector<size_t> from(n + 1, 0);
	best[0] = 0;
	for (size_t b = minLen; b <= n; ++b)
		for (size_t a = 0; a + minLen <= b; ++a)
		{
			if (best[a] >= 1e299 || (a > 0 && a < minLen))
				continue;
			const double cc = best[a] + cost(a, b) + penalty;
			if (cc < best[b])
				best[b] = cc, from[b] = a;
		}
	std::vector<std::pair<size_t, size_t>> segs;
	if (best[n] >= 1e299)
		segs.push_back({0, n});
	else
		for (size_t b = n; b > 0; b = from[b])
			segs.push_back({from[b], b});
	std::reverse(segs.begin(), segs.end());
	std::vector<SideSeg> out;
	for (const auto& [a, b] : segs)
	{
		SideSeg L{a, b, {}};
		for (int k = 0; k < 4; ++k)
			L.side[k] = robustLine(z, o[k], a, b, T);
		out.push_back(L);
	}
	return out;
}
} // namespace

PoleFit tracePole(const Index& idx, const float click[3], const PoleParams& p)
{
	PoleFit R;
	const float* X = idx.xyz();
	const double slab = std::max(0.03, double(p.slab));
	// links of a slice: a round pole's surface is continuous (two poles side by side stay apart); a lattice is open
	const double link = std::max(0.2, 6.0 * double(idx.spacing()));
	const double roundLink = std::max(0.05, 3.0 * double(idx.spacing()));
	auto pts2 = [&](const std::vector<uint32_t>& ids) {
		std::vector<P2> q;
		q.reserve(ids.size());
		for (uint32_t i : ids)
			q.push_back({X[3 * size_t(i)], X[3 * size_t(i) + 1]});
		return q;
	};
	//! only the points inside a rectangle (+ margin): a mast standing next to it stays out
	auto inRect = [&](std::vector<uint32_t> ids, double cx, double cy, double ang, double a, double b, double margin) {
		const double c = std::cos(ang), sn = std::sin(ang);
		const double uc = c * cx + sn * cy, vc = -sn * cx + c * cy;
		ids.erase(std::remove_if(ids.begin(), ids.end(),
		                         [&](uint32_t i) {
			                         const double x = X[3 * size_t(i)], y = X[3 * size_t(i) + 1];
			                         return std::fabs(c * x + sn * y - uc) > 0.5 * a + margin || std::fabs(-sn * x + c * y - vc) > 0.5 * b + margin;
		                         }),
		          ids.end());
		return ids;
	};
	// ---- 1. the clicked slice: what it is (a circle, or a box) and where its centre is
	std::vector<uint32_t> s0 = sliceAt(idx, click[0], click[1], click[2], 0.75 * p.maxWidth, slab, roundLink);
	if (s0.size() < 8)
	{
		R.error = "no points";
		return R;
	}
	std::vector<P2> q0 = pts2(s0);
	const CircleFit C0 = circleOf(q0);
	const bool circleOk = p.shape == 1 ? (C0.ok && C0.r <= 0.5 * p.maxWidth && C0.rms <= std::max(0.015, 0.1 * C0.r) && C0.arc >= 45)
	                                   : goodCircle(C0, 0.5 * p.maxWidth);
	bool partOfMore = false;
	if (p.shape == 0 && circleOk)
	{
		// a small arc that is a part of something larger (a lattice's corner angle) is not a round pole
		const std::vector<uint32_t> big = sliceAt(idx, click[0], click[1], click[2], 0.75 * p.maxWidth, slab, link);
		const std::vector<P2> qb = pts2(big);
		const BoxFit Bb = boxAt(qb, boxAngle(qb));
		partOfMore = C0.r < 0.05 || std::max(Bb.a, Bb.b) > 5.0 * C0.r + 0.1;
		if (partOfMore)
		{
			// ... unless it is a round pole with a neighbour: the neighbour is round too
			partOfMore = std::max(Bb.a, Bb.b) > 2.0 * p.maxWidth || C0.r < 0.05;
			if (!partOfMore)
			{
				std::vector<uint32_t> rest;
				for (uint32_t i : big)
					if (std::find(s0.begin(), s0.end(), i) == s0.end())
						rest.push_back(i);
				const CircleFit Cr = circleOf(pts2(rest));
				partOfMore = !(goodCircle(Cr, 0.5 * p.maxWidth) && Cr.r > 0.04);
			}
		}
	}
	R.round = p.shape == 1 || (p.shape == 0 && circleOk && !partOfMore);
	if (p.shape == 1 && !circleOk)
	{
		R.error = "not round";
		return R;
	}
	if (!R.round)
	{
		s0 = sliceAt(idx, click[0], click[1], click[2], 0.75 * p.maxWidth, slab, link);
		q0 = pts2(s0);
	}
	double angle = 0;
	double boxLink = link;
	if (!R.round)
	{
		// a lattice: its corners are apart in a thin slice, but its bracing joins them within a metre of height:
		// the structure connected to the click in a 1 m thick slab, its points in the slice (a mast standing next to
		// it is not joined to it)
		std::vector<uint32_t> thick;
		{
			std::vector<uint32_t> near;
			const double Rt = 0.75 * p.maxWidth;
			idx.radius(click, float(std::hypot(Rt, 0.5)), near);
			for (uint32_t i : near)
				if (std::fabs(X[3 * size_t(i) + 2] - click[2]) <= 0.5 && std::hypot(X[3 * size_t(i)] - click[0], X[3 * size_t(i) + 1] - click[1]) <= Rt)
					thick.push_back(i);
		}
		const std::vector<uint32_t> comp = component3D(X, thick, click, std::max(0.06, 3.0 * double(idx.spacing())));
		std::vector<uint32_t> box;
		for (uint32_t i : comp)
			if (std::fabs(X[3 * size_t(i) + 2] - click[2]) <= 0.5 * slab)
				box.push_back(i);
		if (box.size() < s0.size())
			box = s0;
		if (box.size() > s0.size())
		{
			boxLink = 1e9; // a lattice: every point near its outline belongs to it
			q0 = pts2(box);
		}
		angle = boxAngle(q0);
		angle = boxAngle(q0);
		const BoxFit B = boxAt(q0, angle);
		if (std::max(B.a, B.b) > p.maxWidth || std::max(B.a, B.b) < 0.05)
		{
			R.error = "not a pole";
			return R;
		}
	}
	struct Slice
	{
		double z, cx, cy, s1, s2, res; // round: s1 = r; box: s1 = a, s2 = b
		size_t n;
	};
	std::vector<Slice> sl;
	auto fit = [&](const std::vector<uint32_t>& ids, double z, Slice& S) {
		const std::vector<P2> q = pts2(ids);
		if (q.size() < 6)
			return false;
		S.z = z, S.n = q.size();
		if (R.round)
		{
			const CircleFit C = circleOf(q);
			if (!goodCircle(C, 0.5 * p.maxWidth))
				return false;
			S.cx = C.cx, S.cy = C.cy, S.s1 = C.r, S.s2 = 0, S.res = C.rms;
			return true;
		}
		const BoxFit B = boxAt(q, angle);
		if (std::max(B.a, B.b) > p.maxWidth)
			return false;
		S.cx = B.cx, S.cy = B.cy, S.s1 = B.a, S.s2 = B.b, S.res = 0;
		return true;
	};
	{
		Slice S{};
		std::vector<uint32_t> first = s0;
		if (!R.round && boxLink > 1e8)
		{
			const BoxFit B = boxAt(q0, angle);
			first = inRect(sliceAt(idx, B.cx, B.cy, click[2], 0.5 * std::hypot(B.a, B.b) + 0.05, slab, boxLink), B.cx, B.cy, angle, B.a, B.b, 0.05);
		}
		if (!fit(first, click[2], S))
		{
			R.error = "not a pole";
			return R;
		}
		sl.push_back(S);
	}
	// ---- 2. up and down, slice by slice: near the last centre, about its size; stop where nothing fits
	//      (the ground / a plinth below, the top and its arms above) for longer than maxGap
	for (int dir : {+1, -1})
	{
		Slice last = sl.front();
		double z = last.z;
		double missed = 0;
		std::vector<Slice> got;
		// a lattice: the window follows the median of the last slices - something fixed to the mast (a bracket, a
		// sign, a cantilever) widens a few slices only, the window does not grow with it
		auto ref = [&]() {
			if (R.round || got.size() < 3)
				return last;
			const size_t m = std::min<size_t>(10, got.size());
			std::vector<double> w[4];
			for (size_t i = got.size() - m; i < got.size(); ++i)
				w[0].push_back(got[i].cx), w[1].push_back(got[i].cy), w[2].push_back(got[i].s1), w[3].push_back(got[i].s2);
			Slice M = last;
			double* dst[4] = {&M.cx, &M.cy, &M.s1, &M.s2};
			for (int k = 0; k < 4; ++k)
			{
				std::nth_element(w[k].begin(), w[k].begin() + std::ptrdiff_t(m / 2), w[k].end());
				*dst[k] = w[k][m / 2];
			}
			return M;
		};
		while (std::fabs(z - click[2]) < p.maxHeight)
		{
			z += dir * slab;
			const Slice W = ref();
			const double half = R.round ? W.s1 : 0.5 * std::hypot(W.s1, W.s2);
			std::vector<uint32_t> ids = sliceAt(idx, W.cx, W.cy, z, half + 0.12, slab, R.round ? roundLink : boxLink);
			if (!R.round)
				ids = inRect(ids, W.cx, W.cy, angle, W.s1, W.s2, 0.06);
			Slice S{};
			bool ok = fit(ids, z, S);
			if (ok)
			{
				// it continues the pole: the centre near, the size not jumping more than a step would (a lattice:
				// the window already limits it)
				const double moved = std::hypot(S.cx - W.cx, S.cy - W.cy);
				const double grow = R.round ? S.s1 - W.s1 : 0.0;
				ok = moved <= 0.05 + 0.5 * missed + 0.3 * half && grow <= 0.06 + 0.1 * half;
			}
			if (!ok)
			{
				missed += slab;
				if (missed > p.maxGap)
					break;
				continue;
			}
			missed = 0;
			got.push_back(S);
			last = S;
		}
		for (const Slice& S : got)
			sl.push_back(S);
	}
	std::sort(sl.begin(), sl.end(), [](const Slice& a, const Slice& b) { return a.z < b.z; });
	if (sl.size() < 5)
	{
		R.error = "too short";
		return R;
	}
	if (!R.round)
	{
		// the direction of the box from all slices, the slices again in it
		std::vector<P2> all;
		const double zc = click[2];
		(void)zc;
		double sa = 0, ca = 0;
		for (const Slice& S : sl)
		{
			const std::vector<uint32_t> ids = inRect(sliceAt(idx, S.cx, S.cy, S.z, 0.5 * std::hypot(S.s1, S.s2) + 0.05, slab, boxLink), S.cx, S.cy, angle, S.s1, S.s2, 0.05);
			const double a = boxAngle(pts2(ids));
			sa += std::sin(4 * a) * double(ids.size()), ca += std::cos(4 * a) * double(ids.size());
		}
		angle = std::atan2(sa, ca) / 4;
		size_t hollow = 0;
		for (Slice& S : sl)
		{
			const std::vector<uint32_t> ids = inRect(sliceAt(idx, S.cx, S.cy, S.z, 0.5 * std::hypot(S.s1, S.s2) + 0.05, slab, boxLink), S.cx, S.cy, angle, S.s1, S.s2, 0.05);
			const BoxFit B = boxAt(pts2(ids), angle);
			S.cx = B.cx, S.cy = B.cy, S.s1 = B.a, S.s2 = B.b;
			hollow += B.hollow;
		}
		R.lattice = hollow > sl.size() / 2;
		R.angle = angle;
	}
	// ---- 2b. box / lattice: its four sides each a straight line per piece, what sticks out of a side (a bracket,
	//      a sign, a cantilever, an insulator) left out; pieces only where the taper changes (dynamic programming),
	//      joined without a step. The slices then take the sizes and centres of these lines.
	using LatSeg = SideSeg;
	std::vector<LatSeg> latSegs;
	std::vector<double> latZ;
	if (!R.round && sl.size() >= 5)
	{
		const size_t n = sl.size();
		const double c = std::cos(angle), sn = std::sin(angle);
		std::vector<double> o[4];
		latZ.resize(n);
		for (size_t i = 0; i < n; ++i)
		{
			const double uc = c * sl[i].cx + sn * sl[i].cy, vc = -sn * sl[i].cx + c * sl[i].cy;
			latZ[i] = sl[i].z;
			o[0].push_back(-(uc - 0.5 * sl[i].s1)), o[1].push_back(uc + 0.5 * sl[i].s1);
			o[2].push_back(-(vc - 0.5 * sl[i].s2)), o[3].push_back(vc + 0.5 * sl[i].s2);
		}
		latSegs = robustSides(latZ, o, std::max<size_t>(5, size_t(std::lround(std::max(1.5, double(p.minPiece)) / slab))));
		// the slices from the lines (centres for the axis, sizes)
		for (size_t s = 0; s < latSegs.size(); ++s)
			for (size_t i = latSegs[s].a; i < latSegs[s].b; ++i)
			{
				double v[4];
				for (int k = 0; k < 4; ++k)
					v[k] = latSegs[s].side[k].q + latSegs[s].side[k].k * sl[i].z;
				const double uc = 0.5 * (v[1] - v[0]), vc = 0.5 * (v[3] - v[2]);
				sl[i].cx = c * uc - sn * vc, sl[i].cy = sn * uc + c * vc;
				sl[i].s1 = v[0] + v[1], sl[i].s2 = v[2] + v[3];
			}
	}
	// ---- 3. the axis: a straight line through the centres (a bad centre left out)
	double bx = 0, by = 0, ax = 0, ay = 0;
	std::vector<char> use(sl.size(), 1);
	for (int it = 0; it < 3; ++it)
	{
		double sz = 0, sx = 0, sy = 0, szz = 0, szx = 0, szy = 0, n = 0;
		for (size_t i = 0; i < sl.size(); ++i)
			if (use[i])
				sz += sl[i].z, sx += sl[i].cx, sy += sl[i].cy, szz += sl[i].z * sl[i].z, szx += sl[i].z * sl[i].cx, szy += sl[i].z * sl[i].cy, n += 1;
		const double den = n * szz - sz * sz;
		if (n < 3 || den <= 1e-12)
			break;
		bx = (n * szx - sz * sx) / den, by = (n * szy - sz * sy) / den;
		ax = (sx - bx * sz) / n, ay = (sy - by * sz) / n;
		std::vector<double> res;
		for (size_t i = 0; i < sl.size(); ++i)
			res.push_back(std::hypot(sl[i].cx - ax - bx * sl[i].z, sl[i].cy - ay - by * sl[i].z));
		std::vector<double> sorted = res;
		std::nth_element(sorted.begin(), sorted.begin() + std::ptrdiff_t(sorted.size() / 2), sorted.end());
		const double lim = 3.0 * sorted[sorted.size() / 2] + 0.01;
		for (size_t i = 0; i < sl.size(); ++i)
			use[i] = res[i] <= lim;
	}
	if (std::atan(std::hypot(bx, by)) * 180.0 / kPi > p.maxTiltDeg)
	{
		R.error = "tilted";
		return R;
	}
	// ---- 4. the size along the height: median of 5, then split into pieces (a straight line each: constant =
	//      cylinder / prism, sloping = cone / frustum), the fewest pieces that fit (dynamic programming)
	const size_t n = sl.size();
	std::vector<double> z(n), f1(n), f2(n);
	for (size_t i = 0; i < n; ++i)
	{
		z[i] = sl[i].z;
		std::vector<double> w1, w2;
		for (size_t j = i >= 2 ? i - 2 : 0; j <= std::min(n - 1, i + 2); ++j)
			w1.push_back(sl[j].s1), w2.push_back(sl[j].s2);
		std::nth_element(w1.begin(), w1.begin() + std::ptrdiff_t(w1.size() / 2), w1.end());
		std::nth_element(w2.begin(), w2.begin() + std::ptrdiff_t(w2.size() / 2), w2.end());
		f1[i] = w1[w1.size() / 2], f2[i] = w2[w2.size() / 2];
	}
	// prefix sums for line fits of f1, f2 against z
	std::vector<double> Sz(n + 1, 0), Szz(n + 1, 0), S1(n + 1, 0), S11(n + 1, 0), Sz1(n + 1, 0), S2(n + 1, 0), S22(n + 1, 0), Sz2(n + 1, 0);
	for (size_t i = 0; i < n; ++i)
	{
		Sz[i + 1] = Sz[i] + z[i], Szz[i + 1] = Szz[i] + z[i] * z[i];
		S1[i + 1] = S1[i] + f1[i], S11[i + 1] = S11[i] + f1[i] * f1[i], Sz1[i + 1] = Sz1[i] + z[i] * f1[i];
		S2[i + 1] = S2[i] + f2[i], S22[i + 1] = S22[i] + f2[i] * f2[i], Sz2[i + 1] = Sz2[i] + z[i] * f2[i];
	}
	auto lineSse = [&](size_t a, size_t b, const std::vector<double>& Sf, const std::vector<double>& Sff, const std::vector<double>& Szf, double& k, double& q) {
		const double m = double(b - a);
		const double sz = Sz[b] - Sz[a], szz = Szz[b] - Szz[a], sf = Sf[b] - Sf[a], sff = Sff[b] - Sff[a], szf = Szf[b] - Szf[a];
		const double den = m * szz - sz * sz;
		k = den > 1e-12 ? (m * szf - sz * sf) / den : 0.0;
		q = (sf - k * sz) / m;
		// sum of (f - q - k z)^2
		return std::max(0.0, sff - 2 * q * sf - 2 * k * szf + m * q * q + 2 * q * k * sz + k * k * szz);
	};
	auto segCost = [&](size_t a, size_t b) {
		double k, q;
		double c = lineSse(a, b, S1, S11, Sz1, k, q);
		if (!R.round)
			c += lineSse(a, b, S2, S22, Sz2, k, q);
		return c;
	};
	// noise: of the raw sizes around the medians
	double noise = 0;
	for (size_t i = 0; i < n; ++i)
		noise += (sl[i].s1 - f1[i]) * (sl[i].s1 - f1[i]) + (R.round ? 0.0 : (sl[i].s2 - f2[i]) * (sl[i].s2 - f2[i]));
	noise = noise / double(n);
	const double penalty = std::max(4e-4, 40.0 * noise);
	const size_t minLen = std::max<size_t>(4, size_t(std::lround(p.minPiece / slab)));
	std::vector<double> best(n + 1, 1e300);
	std::vector<size_t> from(n + 1, 0);
	best[0] = 0;
	for (size_t b = minLen; b <= n; ++b)
		for (size_t a = 0; a + minLen <= b; ++a)
		{
			if (best[a] >= 1e299 || (a > 0 && a < minLen))
				continue;
			const double c = best[a] + segCost(a, b) + penalty;
			if (c < best[b])
				best[b] = c, from[b] = a;
		}
	std::vector<std::pair<size_t, size_t>> segs;
	if (!latSegs.empty())
		for (const LatSeg& L : latSegs)
			segs.push_back({L.a, L.b});
	else if (best[n] >= 1e299)
		segs.push_back({0, n});
	else
		for (size_t b = n; b > 0; b = from[b])
			segs.push_back({from[b], b});
	if (latSegs.empty())
		std::reverse(segs.begin(), segs.end());
	// ---- 5. the pieces: their ends meet halfway between the slices; the foot down to the lowest points under it
	double zFoot = z.front() - 0.5 * slab, zTop = z.back() + 0.5 * slab;
	{
		// the foot: the lowest points within the pole's outline just below the last slice (to the ground)
		const double half = R.round ? sl.front().s1 : 0.5 * std::hypot(sl.front().s1, sl.front().s2);
		std::vector<uint32_t> near;
		const float P[3] = {float(sl.front().cx), float(sl.front().cy), float(zFoot - 0.5)};
		idx.radius(P, float(std::hypot(half + 0.05, 0.5)), near);
		double lo = zFoot;
		for (uint32_t i : near)
			if (std::hypot(X[3 * size_t(i)] - sl.front().cx, X[3 * size_t(i) + 1] - sl.front().cy) <= half + 0.05)
				lo = std::min(lo, double(X[3 * size_t(i) + 2]));
		zFoot = lo;
	}
	auto axisAt = [&](double zz) { return Vertex{ax + bx * zz, ay + by * zz, zz}; };
	auto sizeAt = [&](size_t a, size_t b, double zz, bool second) {
		double k, q;
		if (second)
			lineSse(a, b, S2, S22, Sz2, k, q);
		else
			lineSse(a, b, S1, S11, Sz1, k, q);
		// a slope within 1 cm over the piece: constant
		const double span = z[b - 1] - z[a];
		if (std::fabs(k) * span < 0.01)
		{
			const double m = double(b - a);
			return ((second ? S2[b] - S2[a] : S1[b] - S1[a]) / m);
		}
		return q + k * zz;
	};
	for (size_t s = 0; s < segs.size(); ++s)
	{
		const auto [a, b] = segs[s];
		PolePiece P;
		P.z0 = s == 0 ? zFoot : 0.5 * (z[a - 1] + z[a]);
		P.z1 = s + 1 == segs.size() ? zTop : 0.5 * (z[b - 1] + z[b]);
		P.c0 = axisAt(P.z0), P.c1 = axisAt(P.z1);
		if (R.round)
			P.r0 = sizeAt(a, b, P.z0, false), P.r1 = sizeAt(a, b, P.z1, false);
		else if (!latSegs.empty())
		{
			// the sides of this piece; at a joint the mean of both pieces (no step)
			auto sideAt = [&](size_t ss, int k, double zz) { return latSegs[ss].side[k].q + latSegs[ss].side[k].k * zz; };
			double v0[4], v1[4];
			for (int k = 0; k < 4; ++k)
			{
				v0[k] = s == 0 ? sideAt(s, k, P.z0) : 0.5 * (sideAt(s - 1, k, P.z0) + sideAt(s, k, P.z0));
				v1[k] = s + 1 == segs.size() ? sideAt(s, k, P.z1) : 0.5 * (sideAt(s, k, P.z1) + sideAt(s + 1, k, P.z1));
			}
			P.a0 = v0[0] + v0[1], P.a1 = v1[0] + v1[1];
			P.b0 = v0[2] + v0[3], P.b1 = v1[2] + v1[3];
			// a slope within 1 cm over the piece: constant
			if (std::fabs(P.a1 - P.a0) < 0.01)
				P.a0 = P.a1 = 0.5 * (P.a0 + P.a1);
			if (std::fabs(P.b1 - P.b0) < 0.01)
				P.b0 = P.b1 = 0.5 * (P.b0 + P.b1);
		}
		else
		{
			P.a0 = sizeAt(a, b, P.z0, false), P.a1 = sizeAt(a, b, P.z1, false);
			P.b0 = sizeAt(a, b, P.z0, true), P.b1 = sizeAt(a, b, P.z1, true);
		}
		R.pieces.push_back(P);
	}
	R.base = axisAt(zFoot), R.top = axisAt(zTop);
	R.tilt = std::hypot(bx, by) * (zTop - zFoot);
	R.slices = n;
	double rr = 0;
	for (const Slice& S : sl)
		rr += S.res * S.res;
	R.rms = std::sqrt(rr / double(n));
	// members for the preview: points within the outline at every slice
	for (const Slice& S : sl)
	{
		const std::vector<uint32_t> ids = sliceAt(idx, S.cx, S.cy, S.z, (R.round ? S.s1 : 0.5 * std::hypot(S.s1, S.s2)) + 0.04, slab, R.round ? roundLink : boxLink);
		R.members.insert(R.members.end(), ids.begin(), ids.end());
	}
	R.ok = true;
	return R;
}

// =====================================================================================
// beams

BeamFit traceBeam(const Index& idx, const float click[3], const BeamParams& p, const float* click2)
{
	BeamFit R;
	const float* X = idx.xyz();
	const double slab = std::max(0.03, double(p.slab));
	const double link = std::max(0.06, 4.0 * double(idx.spacing()));
	const Vertex C{click[0], click[1], click[2]};
	auto P3 = [&](uint32_t i) { return Vertex{X[3 * size_t(i)], X[3 * size_t(i) + 1], X[3 * size_t(i) + 2]}; };
	// ---- 1. the structure around the click (connected to it) and the direction of the beam
	std::vector<uint32_t> comp;
	const double r0 = std::max(0.8, 0.8 * double(p.maxWidth));
	auto structure = [&](double r) {
		std::vector<uint32_t> near;
		idx.radius(click, float(r), near);
		return component3D(X, near, click, link);
	};
	comp = structure(r0);
	if (comp.size() < 20)
	{
		R.error = "no points";
		return R;
	}
	Vertex e1;
	if (click2)
	{
		e1 = sub(Vertex{click2[0], click2[1], click2[2]}, C);
		if (norm(e1) < 0.2)
		{
			R.error = "clicks too close";
			return R;
		}
		e1 = unit(e1);
	}
	else
	{
		// the longest direction of the structure around the click; a wide one (a truss girder) needs a larger ball
		bool found = false;
		for (double r : {r0, 2 * r0, 3 * r0})
		{
			const std::vector<uint32_t> cm = r == r0 ? comp : structure(r);
			if (cm.size() < 20)
				break;
			Vertex m{0, 0, 0};
			for (uint32_t i : cm)
				m = add(m, P3(i));
			m = mul(m, 1.0 / double(cm.size()));
			double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
			for (uint32_t i : cm)
			{
				const Vertex d = sub(P3(i), m);
				for (int r2 = 0; r2 < 3; ++r2)
					for (int c = 0; c < 3; ++c)
						A[r2][c] += d[r2] * d[c];
			}
			double w[3], V[3][3];
			slamnrm::eigenSym3(A, w, V);
			if (w[2] >= 2.5 * w[1])
			{
				e1 = unit(Vertex{V[0][2], V[1][2], V[2][2]});
				found = true;
				break;
			}
		}
		if (!found)
		{
			R.error = "no direction"; // a joint / a plate: the second click gives it
			return R;
		}
	}
	auto frame = [](const Vertex& a, Vertex& e2, Vertex& e3) {
		const Vertex ref = std::fabs(a[2]) > 0.9 ? Vertex{1, 0, 0} : Vertex{0, 0, 1};
		e3 = unit(sub(ref, mul(a, dot(ref, a))));
		e2 = cross(e3, a);
	};
	Vertex O = C, e2, e3;
	frame(e1, e2, e3);
	struct Slice
	{
		double t, cu, cv, a, b; // centre and sides in the rolled section frame
		size_t n, nS[4];        // points; points on each side (-a, +a, -b, +b)
		double cover;           // the most covered face (0..1)
		double tMin, tMax;      // along the axis: the slice's points
	};
	double roll = 0;
	auto toSec = [&](uint32_t i, double& t, double& u, double& v) {
		const Vertex d = sub(P3(i), O);
		t = dot(d, e1), u = dot(d, e2), v = dot(d, e3);
	};
	//! the points of a slice at t within a rectangle (rolled frame, centre cu cv, sides a b, + margin)
	double qtMin = 0, qtMax = 0; // along the axis: the points of the last sliceRect
	auto sliceRect = [&](double t, double cu, double cv, double a, double b, double margin, std::vector<P2>& q, std::vector<uint32_t>* ids) {
		q.clear();
		qtMin = 1e300, qtMax = -1e300;
		const double cr = std::cos(roll), sr = std::sin(roll);
		// back to the unrolled frame for the search centre
		const double u0 = cr * cu - sr * cv, v0 = sr * cu + cr * cv;
		const Vertex c = add(add(add(O, mul(e1, t)), mul(e2, u0)), mul(e3, v0));
		const double Rr = 0.5 * std::hypot(a, b) + margin + 0.02;
		std::vector<uint32_t> near;
		const float cf[3] = {float(c[0]), float(c[1]), float(c[2])};
		idx.radius(cf, float(std::hypot(Rr, 0.5 * slab)), near);
		for (uint32_t i : near)
		{
			double ti, ui, vi;
			toSec(i, ti, ui, vi);
			if (std::fabs(ti - t) > 0.5 * slab)
				continue;
			const double su = cr * ui + sr * vi, sv = -sr * ui + cr * vi; // rolled
			if (std::fabs(su - cu) > 0.5 * a + margin || std::fabs(sv - cv) > 0.5 * b + margin)
				continue;
			q.push_back({su, sv});
			qtMin = std::min(qtMin, ti), qtMax = std::max(qtMax, ti);
			if (ids)
				ids->push_back(i);
		}
	};
	auto fitSlice = [&](const std::vector<P2>& q, double t, Slice& S) {
		if (q.size() < 6)
			return false;
		const BoxFit B = boxAt(q, 0.0);
		if (std::max(B.a, B.b) > p.maxWidth || std::max(B.a, B.b) < 0.02)
			return false;
		// each side at its face: the median of the points within 3 cm inside the extreme (noise does not widen it)
		double e[4] = {B.cx - 0.5 * B.a, B.cx + 0.5 * B.a, B.cy - 0.5 * B.b, B.cy + 0.5 * B.b};
		double f[4];
		for (int k = 0; k < 4; ++k)
		{
			std::vector<double> w;
			for (const P2& g : q)
			{
				const double c = k < 2 ? g.x : g.y;
				if (std::fabs(c - e[k]) <= 0.03 && ((k & 1) ? c <= e[k] + 0.01 : c >= e[k] - 0.01))
					w.push_back(c);
			}
			if (w.size() < 3)
			{
				f[k] = e[k];
				continue;
			}
			std::nth_element(w.begin(), w.begin() + std::ptrdiff_t(w.size() / 2), w.end());
			f[k] = w[w.size() / 2];
		}
		S.t = t, S.cu = 0.5 * (f[0] + f[1]), S.cv = 0.5 * (f[2] + f[3]), S.a = f[1] - f[0], S.b = f[3] - f[2], S.n = q.size();
		if (S.a < 0.01 || S.b < 0.01)
			return false;
		// points on each face and how much of the face is covered (2 cm bins): a timber's face is full, a truss's
		// face has its two chords and a diagonal
		S.cover = 0;
		for (int k = 0; k < 4; ++k)
		{
			S.nS[k] = 0;
			const double len = k < 2 ? S.b : S.a, from = k < 2 ? f[2] : f[0];
			const size_t nb = std::max<size_t>(1, size_t(len / 0.02));
			std::vector<char> bin(nb, 0);
			for (const P2& g : q)
			{
				const double c = k < 2 ? g.x : g.y, along = k < 2 ? g.y : g.x;
				if (std::fabs(c - f[k]) < 0.02)
				{
					++S.nS[k];
					const long bi = long((along - from) / 0.02);
					if (bi >= 0 && size_t(bi) < nb)
						bin[size_t(bi)] = 1;
				}
			}
			size_t full = 0;
			for (char c : bin)
				full += c;
			S.cover = std::max(S.cover, double(full) / double(nb));
		}
		return true;
	};
	std::vector<Slice> sl;
	for (int pass = 0; pass < 3; ++pass)
	{
		// ---- 2. the first slice: the structure's points in it (a lattice's chords are joined by its bracing)
		std::vector<P2> q0;
		for (uint32_t i : comp)
		{
			double t, u, v;
			toSec(i, t, u, v);
			if (std::fabs(t) <= 0.5 * slab && std::hypot(u, v) <= 0.75 * p.maxWidth)
				q0.push_back({u, v});
		}
		if (q0.size() < 6)
		{
			R.error = "no points";
			return R;
		}
		roll = boxAngle(q0);
		{
			const double cr = std::cos(roll), sr = std::sin(roll);
			for (P2& w : q0)
				w = {cr * w.x + sr * w.y, -sr * w.x + cr * w.y};
		}
		Slice S0{};
		if (!fitSlice(q0, 0.0, S0))
		{
			R.error = "not a beam";
			return R;
		}
		S0.tMin = -0.5 * slab, S0.tMax = 0.5 * slab;
		sl.assign(1, S0);
		// ---- 3. both ways: the window follows the median of the last slices (what crosses the beam or is fixed
		//      to it widens a few slices only)
		for (int dir : {+1, -1})
		{
			std::vector<Slice> got;
			Slice last = S0;
			double t = 0, missed = 0;
			auto ref = [&]() {
				if (got.size() < 3)
					return last;
				const size_t m = std::min<size_t>(10, got.size());
				std::vector<double> w[4];
				for (size_t i = got.size() - m; i < got.size(); ++i)
					w[0].push_back(got[i].cu), w[1].push_back(got[i].cv), w[2].push_back(got[i].a), w[3].push_back(got[i].b);
				Slice M = last;
				double* dst[4] = {&M.cu, &M.cv, &M.a, &M.b};
				for (int k = 0; k < 4; ++k)
				{
					std::nth_element(w[k].begin(), w[k].begin() + std::ptrdiff_t(m / 2), w[k].end());
					*dst[k] = w[k][m / 2];
				}
				return M;
			};
			std::vector<P2> q;
			while (std::fabs(t) < p.maxLength)
			{
				t += dir * slab;
				const Slice W = ref();
				sliceRect(t, W.cu, W.cv, W.a, W.b, 0.06, q, nullptr);
				Slice S{};
				bool ok = fitSlice(q, t, S);
				S.tMin = qtMin, S.tMax = qtMax;
				if (ok)
					ok = std::hypot(S.cu - W.cu, S.cv - W.cv) <= 0.05 + 0.5 * missed + 0.3 * 0.5 * std::hypot(W.a, W.b);
				if (!ok)
				{
					missed += slab;
					if (missed > p.maxGap)
						break;
					continue;
				}
				missed = 0;
				got.push_back(S);
				last = S;
			}
			sl.insert(sl.end(), got.begin(), got.end());
		}
		std::sort(sl.begin(), sl.end(), [](const Slice& a, const Slice& b) { return a.t < b.t; });
		if (sl.size() < 5)
		{
			R.error = "too short";
			return R;
		}
		if (pass == 2)
			break;
		// ---- 4. the axis again: a straight line through the slice centres (bad ones left out), the walk again
		const double cr = std::cos(roll), sr = std::sin(roll);
		std::vector<Vertex> cs;
		for (const Slice& S : sl)
		{
			const double u0 = cr * S.cu - sr * S.cv, v0 = sr * S.cu + cr * S.cv;
			cs.push_back(add(add(add(O, mul(e1, S.t)), mul(e2, u0)), mul(e3, v0)));
		}
		std::vector<char> use(cs.size(), 1);
		Vertex m{0, 0, 0}, d = e1;
		for (int it = 0; it < 3; ++it)
		{
			double n = 0;
			m = {0, 0, 0};
			for (size_t i = 0; i < cs.size(); ++i)
				if (use[i])
					m = add(m, cs[i]), n += 1;
			if (n < 3)
				break;
			m = mul(m, 1.0 / n);
			double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
			for (size_t i = 0; i < cs.size(); ++i)
				if (use[i])
				{
					const Vertex q2 = sub(cs[i], m);
					for (int r = 0; r < 3; ++r)
						for (int c = 0; c < 3; ++c)
							A[r][c] += q2[r] * q2[c];
				}
			double w[3], V[3][3];
			slamnrm::eigenSym3(A, w, V);
			d = unit(Vertex{V[0][2], V[1][2], V[2][2]});
			if (dot(d, e1) < 0)
				d = mul(d, -1);
			std::vector<double> res;
			for (const Vertex& c : cs)
			{
				const Vertex q2 = sub(c, m);
				res.push_back(norm(sub(q2, mul(d, dot(q2, d)))));
			}
			std::vector<double> sorted = res;
			std::nth_element(sorted.begin(), sorted.begin() + std::ptrdiff_t(sorted.size() / 2), sorted.end());
			const double lim = 3.0 * sorted[sorted.size() / 2] + 0.01;
			for (size_t i = 0; i < cs.size(); ++i)
				use[i] = res[i] <= lim;
		}
		const double turn = std::acos(std::min(1.0, dot(d, e1)));
		// the new origin: the click's foot on the new axis
		O = add(m, mul(d, dot(sub(C, m), d)));
		e1 = d;
		frame(e1, e2, e3);
		if (turn < 0.2 * kPi / 180 && pass >= 1)
			break;
	}
	// ---- 5. the four sides along the beam, what sticks out left out, pieces where the taper changes
	const size_t n = sl.size();
	std::vector<double> tt(n), o[4];
	for (size_t i = 0; i < n; ++i)
	{
		tt[i] = sl[i].t;
		o[0].push_back(-(sl[i].cu - 0.5 * sl[i].a)), o[1].push_back(sl[i].cu + 0.5 * sl[i].a);
		o[2].push_back(-(sl[i].cv - 0.5 * sl[i].b)), o[3].push_back(sl[i].cv + 0.5 * sl[i].b);
	}
	const std::vector<SideSeg> segs = robustSides(tt, o, std::max<size_t>(5, size_t(std::lround(double(p.minPiece) / slab))));
	// a side seen from its face (points on it) and the opposite one: a given size keeps the face seen
	size_t nS[4] = {0, 0, 0, 0};
	size_t hollow = 0;
	for (const Slice& S : sl)
		for (int k = 0; k < 4; ++k)
			nS[k] += S.nS[k];
	const double cr = std::cos(roll), sr = std::sin(roll);
	R.side = add(mul(e2, cr), mul(e3, sr));
	R.up = add(mul(e2, -sr), mul(e3, cr));
	R.axis = e1;
	auto centre = [&](double t, double cu, double cv) { return add(add(add(O, mul(e1, t)), mul(R.side, cu)), mul(R.up, cv)); };
	// the ends: where the points of the end slices end
	const double tA = std::max(sl.front().t - 0.5 * slab, std::min(sl.front().tMin, sl.front().t)),
	             tB = std::min(sl.back().t + 0.5 * slab, std::max(sl.back().tMax, sl.back().t));
	for (size_t s = 0; s < segs.size(); ++s)
	{
		BeamPiece P;
		const size_t a = segs[s].a, b = segs[s].b;
		P.t0 = s == 0 ? tA : 0.5 * (tt[a - 1] + tt[a]);
		P.t1 = s + 1 == segs.size() ? tB : 0.5 * (tt[b - 1] + tt[b]);
		auto sideAt = [&](size_t ss, int k, double t) { return segs[ss].side[k].q + segs[ss].side[k].k * t; };
		double v0[4], v1[4];
		for (int k = 0; k < 4; ++k)
		{
			v0[k] = s == 0 ? sideAt(s, k, P.t0) : 0.5 * (sideAt(s - 1, k, P.t0) + sideAt(s, k, P.t0));
			v1[k] = s + 1 == segs.size() ? sideAt(s, k, P.t1) : 0.5 * (sideAt(s, k, P.t1) + sideAt(s + 1, k, P.t1));
		}
		// a given size: from the face seen more (its points) away from it
		auto given = [&](double (&v)[4], int lo, int hi, double size) {
			if (size <= 0)
				return;
			if (nS[lo] >= nS[hi])
				v[hi] = size - v[lo];
			else
				v[lo] = size - v[hi];
		};
		given(v0, 0, 1, p.fixedA), given(v1, 0, 1, p.fixedA);
		given(v0, 2, 3, p.fixedB), given(v1, 2, 3, p.fixedB);
		P.a0 = v0[0] + v0[1], P.a1 = v1[0] + v1[1], P.b0 = v0[2] + v0[3], P.b1 = v1[2] + v1[3];
		if (std::fabs(P.a1 - P.a0) < 0.01)
			P.a0 = P.a1 = 0.5 * (P.a0 + P.a1);
		if (std::fabs(P.b1 - P.b0) < 0.01)
			P.b0 = P.b1 = 0.5 * (P.b0 + P.b1);
		P.c0 = centre(P.t0, 0.5 * (v0[1] - v0[0]), 0.5 * (v0[3] - v0[2]));
		P.c1 = centre(P.t1, 0.5 * (v1[1] - v1[0]), 0.5 * (v1[3] - v1[2]));
		R.pieces.push_back(P);
	}
	R.p0 = R.pieces.front().c0, R.p1 = R.pieces.back().c1;
	R.length = norm(sub(R.p1, R.p0));
	R.slopeDeg = std::asin(std::min(1.0, std::fabs(e1[2]))) * 180.0 / kPi;
	R.slices = n;
	// members (preview) and open / full
	std::vector<P2> q;
	std::vector<double> cover;
	for (const Slice& S : sl)
	{
		std::vector<uint32_t> ids;
		sliceRect(S.t, S.cu, S.cv, S.a, S.b, 0.02, q, &ids);
		R.members.insert(R.members.end(), ids.begin(), ids.end());
		cover.push_back(S.cover);
	}
	(void)hollow;
	std::nth_element(cover.begin(), cover.begin() + std::ptrdiff_t(cover.size() / 2), cover.end());
	R.lattice = cover[cover.size() / 2] < 0.5; // no face covered: chords and diagonals only
	R.ok = true;
	return R;
}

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
