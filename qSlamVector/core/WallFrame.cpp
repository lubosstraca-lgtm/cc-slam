#include "WallFrame.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <random>
#include <set>
#include <unordered_set>
#include <utility>

namespace wallframe
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double dot(const double* a, const double* b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
template <class T> T median(std::vector<T>& v)
{
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
	return v[v.size() / 2];
}
double dist(const V3& a, const V3& b)
{
	return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}
double lengthOf(const std::vector<V3>& p)
{
	double l = 0;
	for (size_t i = 1; i < p.size(); ++i)
		l += dist(p[i - 1], p[i]);
	return l;
}

//! plane d = a + b s + c v
struct Fit
{
	double a = 0, b = 0, c = 0, rms = 0;
};
//! robust plane through the medians of 10 cm cells: every piece of the wall counts by its area, not by its
//! density, and other layers (shutters, plinth, frames) lose their weight
bool robustPlane(const std::vector<WallPoint>& P, Fit& f, double lo = -1e9, double hi = 1e9)
{
	const double cell = 0.1;
	std::map<std::pair<int, int>, std::vector<float>> G;
	for (const WallPoint& p : P)
		if (p.s >= lo && p.s <= hi)
			G[{int(std::floor(p.s / cell)), int(std::floor(p.v / cell))}].push_back(p.d);
	std::vector<std::array<double, 3>> q;
	for (auto& g : G)
		if (g.second.size() >= 4)
			q.push_back({(g.first.first + 0.5) * cell, (g.first.second + 0.5) * cell, double(median(g.second))});
	if (q.size() < 12)
		return false;
	std::vector<double> d;
	for (const auto& k : q)
		d.push_back(k[2]);
	f = Fit{};
	f.a = median(d);
	for (int it = 0; it < 12; ++it)
	{
		std::vector<double> r;
		for (const auto& k : q)
			r.push_back(std::fabs(k[2] - f.a - f.b * k[0] - f.c * k[1]));
		std::vector<double> t = r;
		const double lim = 4.0 * std::max(0.0015, 1.4826 * median(t));
		double M[3][4] = {};
		double sr = 0, sw = 0;
		for (size_t i = 0; i < q.size(); ++i)
		{
			if (r[i] >= lim)
				continue;
			const double k = 1 - (r[i] / lim) * (r[i] / lim), w = k * k, x[3] = {1, q[i][0], q[i][1]};
			for (int m = 0; m < 3; ++m)
			{
				for (int j = 0; j < 3; ++j)
					M[m][j] += w * x[m] * x[j];
				M[m][3] += w * x[m] * q[i][2];
			}
			sr += w * r[i] * r[i], sw += w;
		}
		for (int i = 0; i < 3; ++i)
			M[i][i] += 1e-9;
		for (int i = 0; i < 3; ++i)
		{
			if (std::fabs(M[i][i]) < 1e-12)
				return false;
			for (int j = 0; j < 3; ++j)
				if (j != i)
				{
					const double k = M[j][i] / M[i][i];
					for (int m = 0; m < 4; ++m)
						M[j][m] -= k * M[i][m];
				}
		}
		f.a = M[0][3] / M[0][0], f.b = M[1][3] / M[1][1], f.c = M[2][3] / M[2][2];
		f.rms = std::sqrt(sr / std::max(sw, 1e-9));
	}
	return true;
}

void setAxes(Wall& W)
{
	const double h = std::hypot(W.n[0], W.n[1]);
	W.u[0] = -W.n[1] / h, W.u[1] = W.n[0] / h, W.u[2] = 0;
	W.w[0] = W.n[1] * W.u[2] - W.n[2] * W.u[1], W.w[1] = W.n[2] * W.u[0] - W.n[0] * W.u[2], W.w[2] = W.n[0] * W.u[1] - W.n[1] * W.u[0];
	if (W.w[2] < 0)
		for (double& k : W.w)
			k = -k;
}

void collect(const Scene& S, Wall& W, const Params& p, double slab, const std::unordered_set<int32_t>& own)
{
	const float *X = S.idx->xyz(), *N = S.idx->normals();
	const double wide = std::max(slab, p.regionSlab);
	W.pts.clear();
	for (size_t j = 0, m = S.idx->size(); j < m; ++j)
	{
		const double q[3] = {X[3 * j] - W.c[0], X[3 * j + 1] - W.c[1], X[3 * j + 2] - W.c[2]};
		const double d = dot(q, W.n);
		if (std::fabs(d) > wide)
			continue;
		if (std::fabs(d) > slab && !own.count(S.seg->label[j]))
			continue;
		const double s = dot(q, W.u);
		if (s < W.s0 - 0.5 || s > W.s1 + 0.5)
			continue;
		const double v = dot(q, W.w);
		if (v < W.v0 - 0.5 || v > W.v1 + 0.5)
			continue;
		if (N[3 * j] * W.n[0] + N[3 * j + 1] * W.n[1] + N[3 * j + 2] * W.n[2] < p.cosN)
			continue;
		W.pts.push_back({float(s), float(v), float(d), uint32_t(j)});
	}
	std::sort(W.pts.begin(), W.pts.end(), [](const WallPoint& a, const WallPoint& b) { return a.s < b.s; });
}

//! a wall as it is near a corner
struct Side
{
	const Wall* W;
	double n[3], c[3];
};
bool lineOf(const Side& A, const Side& B, double x0[3], double u[3])
{
	const double *a = A.n, *b = B.n;
	u[0] = a[1] * b[2] - a[2] * b[1], u[1] = a[2] * b[0] - a[0] * b[2], u[2] = a[0] * b[1] - a[1] * b[0];
	const double l = std::sqrt(dot(u, u));
	if (l < 0.17) // closer to parallel than 10 deg
		return false;
	const double sg = u[2] < 0 ? -1 : 1;
	for (int i = 0; i < 3; ++i)
		u[i] *= sg / l;
	const double k = dot(a, b), m[3] = {(A.c[0] + B.c[0]) / 2, (A.c[1] + B.c[1]) / 2, (A.c[2] + B.c[2]) / 2};
	const double rA = dot(a, A.c) - dot(a, m), rB = dot(b, B.c) - dot(b, m), al = (rA - k * rB) / (1 - k * k), be = (rB - k * rA) / (1 - k * k);
	for (int i = 0; i < 3; ++i)
		x0[i] = m[i] + al * a[i] + be * b[i];
	return true;
}
//! position s of the corner line in the wall's frame at height z
double sAt(const Wall& W, const double x0[3], const double u[3], double z)
{
	const double t = (z - x0[2]) / u[2];
	const double q[3] = {x0[0] + t * u[0] - W.c[0], x0[1] + t * u[1] - W.c[1], x0[2] + t * u[2] - W.c[2]};
	return dot(q, W.u);
}
double zMin(const Wall& W) { return W.v0 + W.c[2]; }
double zMax(const Wall& W) { return W.v1 + W.c[2]; }

//! point of a corner line at height z
V3 onCorner(const Line& C, double z)
{
	const double t = (z - C.p[0][2]) / (C.p[1][2] - C.p[0][2]);
	return {C.p[0][0] + t * (C.p[1][0] - C.p[0][0]), C.p[0][1] + t * (C.p[1][1] - C.p[0][1]), z};
}
} // namespace

edgecore::Plane Wall::plane() const
{
	edgecore::Plane P;
	P.ok = ok;
	for (int i = 0; i < 3; ++i)
		P.n[i] = n[i], P.c[i] = c[i];
	P.rms = rms;
	P.parts = int(regions.size());
	P.members.reserve(pts.size());
	for (const WallPoint& q : pts)
		P.members.push_back(q.id);
	return P;
}

// ---------------------------------------------------------------- the vertical surfaces
bool Scene::build(const edgecore::Index& I, const edgecore::Segmentation& G, const std::function<bool(double)>& progress)
{
	idx = &I, seg = &G;
	surf.clear();
	const float *X = I.xyz(), *N = I.normals();
	const size_t count = G.regionCount();
	byRegion.assign(count, -1);
	for (size_t r = 0; r < count; ++r)
	{
		if (progress && r % 256 == 0 && !progress(double(r) / double(count)))
			return false;
		const uint32_t b = G.offsets[r], e = G.offsets[r + 1];
		if (e - b < 60)
			continue;
		double n[3] = {0, 0, 0};
		for (uint32_t k = b; k < e; ++k)
			for (int d = 0; d < 3; ++d)
				n[d] += N[3 * size_t(G.members[k]) + size_t(d)];
		const double l = std::sqrt(dot(n, n));
		if (!(l > 0.5 * (e - b)) || std::fabs(n[2] / l) > 0.25)
			continue;
		const edgecore::Plane P = edgecore::planeFromRegion(I, G, int32_t(r), X + 3 * size_t(G.members[b]), 0);
		if (!P.ok || std::fabs(P.n[2]) > 0.25)
			continue;
		Surface F;
		F.id = int32_t(r);
		const double h = std::hypot(P.n[0], P.n[1]);
		std::vector<double> s, z;
		std::set<std::pair<int, int>> occ;
		for (uint32_t j : P.members)
		{
			const float* Q = X + 3 * size_t(j);
			const double t = (-(Q[0] - P.c[0]) * P.n[1] + (Q[1] - P.c[1]) * P.n[0]) / h;
			s.push_back(t), z.push_back(Q[2]), occ.insert({int(std::floor(t * 10)), int(std::floor(Q[2] * 10))});
		}
		std::sort(s.begin(), s.end()), std::sort(z.begin(), z.end());
		const size_t k = s.size() / 400; // a few stray points do not lengthen the surface
		F.s0 = s[k], F.s1 = s[s.size() - 1 - k], F.z0 = z[k], F.z1 = z[z.size() - 1 - k], F.area = double(occ.size()) * 0.01;
		for (int d = 0; d < 3; ++d)
			F.n[d] = P.n[d], F.c[d] = P.c[d];
		byRegion[r] = int(surf.size());
		surf.push_back(F);
	}
	return true;
}

// ---------------------------------------------------------------- one wall
Wall makeWall(const Scene& S, const std::vector<int32_t>& marked, const Params& p)
{
	Wall W;
	std::vector<const Surface*> seeds;
	for (int32_t r : marked)
		if (S.isWall(r))
			seeds.push_back(&S.surf[size_t(S.byRegion[size_t(r)])]);
	if (seeds.empty())
		return W;
	// the largest marked surface gives the first plane
	std::stable_sort(seeds.begin(), seeds.end(), [](const Surface* a, const Surface* b) { return a->area > b->area; });
	const Surface& F = *seeds.front();
	for (int d = 0; d < 3; ++d)
		W.c[d] = F.c[d], W.n[d] = F.n[d];
	setAxes(W);
	W.s0 = F.s0, W.s1 = F.s1, W.v0 = F.z0 - F.c[2], W.v1 = F.z1 - F.c[2];
	std::unordered_set<int32_t> used;
	auto extent = [&W](const Surface& G, double g[4]) {
		const double q[3] = {G.c[0] - W.c[0], G.c[1] - W.c[1], G.c[2] - W.c[2]};
		const double sc = dot(q, W.u);
		// s runs along the wall: a surface of the same wall has the same direction
		g[0] = sc + G.s0, g[1] = sc + G.s1, g[2] = G.z0 - W.c[2], g[3] = G.z1 - W.c[2];
	};
	auto take = [&](const Surface& G) {
		double g[4];
		extent(G, g);
		used.insert(G.id), W.regions.push_back(G.id);
		W.s0 = std::min(W.s0, g[0]), W.s1 = std::max(W.s1, g[1]), W.v0 = std::min(W.v0, g[2]), W.v1 = std::max(W.v1, g[3]);
	};
	for (const Surface* s : seeds)
		if (!used.count(s->id))
			take(*s);
	// the other pieces of the same wall; the offset is compared where the pieces meet (not at their centres,
	// where a tiny angle of a long wall makes centimetres)
	const double ca = std::cos(p.mergeAngleDeg * kPi / 180), caSmall = std::cos(3 * p.mergeAngleDeg * kPi / 180);
	for (bool more = p.merge; more;)
	{
		more = false;
		for (const Surface& G : S.surf)
		{
			if (used.count(G.id) || G.area < 0.15 || dot(G.n, W.n) < (G.area > 1 ? ca : caSmall))
				continue;
			double g[4];
			extent(G, g);
			const double gap = std::max(0.0, std::max(g[0] - W.s1, W.s0 - g[1]));
			if (gap > p.mergeDist || g[2] > W.v1 + 1 || g[3] < W.v0 - 1)
				continue;
			const double sm = gap > 0 ? (g[0] > W.s1 ? 0.5 * (g[0] + W.s1) : 0.5 * (g[1] + W.s0)) : 0.5 * (std::max(g[0], W.s0) + std::min(g[1], W.s1));
			const double vm = 0.5 * (std::max(g[2], W.v0) + std::min(g[3], W.v1));
			const V3 M = W.at(sm, vm);
			const double r[3] = {M[0] - G.c[0], M[1] - G.c[1], M[2] - G.c[2]};
			if (std::fabs(dot(r, G.n)) > p.mergeOffset)
				continue;
			take(G);
			more = true;
		}
	}
	for (int it = 0; it < 2; ++it)
	{
		collect(S, W, p, it ? p.slab : p.slab * 1.5, used);
		Fit f;
		if (!robustPlane(W.pts, f))
			return W;
		W.rms = f.rms;
		if (it)
			for (WallPoint& q : W.pts)
				q.d -= float(f.a + f.b * q.s + f.c * q.v);
		const double n0[3] = {W.n[0], W.n[1], W.n[2]};
		for (int d = 0; d < 3; ++d)
			W.c[d] += f.a * n0[d], W.n[d] = n0[d] - f.b * W.u[d] - f.c * W.w[d];
		const double l = std::sqrt(dot(W.n, W.n));
		for (double& k : W.n)
			k /= l;
		setAxes(W);
	}
	if (W.pts.empty())
		return W;
	std::set<std::pair<int, int>> occ;
	double v0 = 1e9, v1 = -1e9;
	for (const WallPoint& q : W.pts)
		occ.insert({int(std::floor(q.s * 10)), int(std::floor(q.v * 10))}), v0 = std::min(v0, double(q.v)), v1 = std::max(v1, double(q.v));
	W.area = double(occ.size()) * 0.01, W.s0 = W.pts.front().s, W.s1 = W.pts.back().s, W.v0 = v0, W.v1 = v1;
	W.ok = true;
	return W;
}

// ---------------------------------------------------------------- corner of two walls
bool corner(const Wall& A, const Wall& B, const Params& p, std::vector<Line>& out)
{
	if (!A.ok || !B.ok)
		return false;
	Side S[2] = {{&A, {A.n[0], A.n[1], A.n[2]}, {A.c[0], A.c[1], A.c[2]}}, {&B, {B.n[0], B.n[1], B.n[2]}, {B.c[0], B.c[1], B.c[2]}}};
	double x0[3], u[3];
	if (!lineOf(S[0], S[1], x0, u) || std::fabs(u[2]) < 0.8)
		return false;
	const double zm = 0.5 * (std::max(zMin(A), zMin(B)) + std::min(zMax(A), zMax(B)));
	int dir[2]; // on which side of the corner the wall lies
	for (int k = 0; k < 2; ++k)
	{
		const Wall& W = *S[k].W;
		const double s = sAt(W, x0, u, zm);
		if (s < W.s0 - p.maxExtrap || s > W.s1 + p.maxExtrap)
			return false;
		dir[k] = (W.s1 - s) > (s - W.s0) ? 1 : -1;
	}
	// the walls as they are within 1.2 m of the corner, without the last 3 cm (rounded, mixed points)
	for (int k = 0; k < 2; ++k)
	{
		const Wall& W = *S[k].W;
		const double s = sAt(W, x0, u, zm), L = 1.2;
		const double lo = dir[k] > 0 ? s + 0.03 : s - L, hi = dir[k] > 0 ? s + L : s - 0.03;
		Fit f;
		if (!robustPlane(W.pts, f, lo, hi))
			continue;
		double smin = 1e9, smax = -1e9, vmin = 1e9, vmax = -1e9;
		for (const WallPoint& q : W.pts)
			if (q.s >= lo && q.s <= hi)
				smin = std::min(smin, double(q.s)), smax = std::max(smax, double(q.s)), vmin = std::min(vmin, double(q.v)), vmax = std::max(vmax, double(q.v));
		if (smax - smin < 0.5 || vmax - vmin < 0.6 || std::fabs(f.b) > 0.035 || std::fabs(f.c) > 0.035 || std::fabs(f.a + f.b * s) > std::max(p.slab, 0.8 * p.regionSlab))
			continue;
		for (int d = 0; d < 3; ++d)
			S[k].c[d] = W.c[d] + f.a * W.n[d], S[k].n[d] = W.n[d] - f.b * W.u[d] - f.c * W.w[d];
		const double l = std::sqrt(dot(S[k].n, S[k].n));
		for (double& q : S[k].n)
			q /= l;
	}
	if (!lineOf(S[0], S[1], x0, u) || std::fabs(u[2]) < 0.8)
		return false;
	// along the corner line: is wall k there (points in the strip beside the line), does it run on past the line
	struct Bin
	{
		int n = 0, past = 0;
		float close = 9;
		double zlo = 1e9, zhi = -1e9;
	};
	const double bin = 0.05, z0 = std::min(zMin(A), zMin(B)) - 0.1, z1 = std::max(zMax(A), zMax(B)) + 0.1;
	const size_t nb = size_t((z1 - z0) / bin) + 1;
	std::vector<Bin> H[2] = {std::vector<Bin>(nb), std::vector<Bin>(nb)};
	for (int k = 0; k < 2; ++k)
	{
		const Wall& W = *S[k].W;
		const double sm = sAt(W, x0, u, zm), slack = p.maxExtrap + 0.4;
		auto it = std::lower_bound(W.pts.begin(), W.pts.end(), sm - slack, [](const WallPoint& q, double s) { return q.s < s; });
		for (; it != W.pts.end() && it->s < sm + slack; ++it)
		{
			const double z = W.c[2] + it->v * W.w[2], r = dir[k] * (it->s - sAt(W, x0, u, z));
			if (z < z0 || z >= z1)
				continue;
			Bin& b = H[k][size_t((z - z0) / bin)];
			if (r < -0.05 && r > -p.reach)
				++b.past;
			if (r < -0.02)
				continue;
			b.close = std::min(b.close, float(r));
			if (r < p.reach)
				++b.n, b.zlo = std::min(b.zlo, z), b.zhi = std::max(b.zhi, z);
		}
	}
	// 2 = both walls, 1 = one wall that ends right here, 0 = nothing
	std::vector<int> st(nb, 0);
	bool both = false;
	for (size_t b = 0; b < nb; ++b)
	{
		const bool a = H[0][b].n >= 2, c = H[1][b].n >= 2;
		if (a && c)
			st[b] = 2, both = true;
		else if (a || c)
		{
			const Bin& q = H[a ? 0 : 1][b];
			if (q.close < 0.06f && q.past * 4 < q.n)
				st[b] = 1;
		}
	}
	auto P = [&](double z) {
		const double t = (z - x0[2]) / u[2];
		return V3{x0[0] + t * u[0], x0[1] + t * u[1], z};
	};
	const size_t gap = size_t(p.maxGap / bin + 0.5);
	bool any = false;
	for (size_t b = 0; b < nb;)
	{
		if (!st[b])
		{
			++b;
			continue;
		}
		size_t last = b;
		int n2 = 0;
		for (size_t e = b; e < nb && e - last <= gap; ++e)
			if (st[e])
				last = e, n2 += st[e] == 2;
		double lo = 1e9, hi = -1e9;
		for (size_t q = b; q <= last; ++q)
			for (int k = 0; k < 2; ++k)
				if (st[q] && H[k][q].n >= 2)
					lo = std::min(lo, H[k][q].zlo), hi = std::max(hi, H[k][q].zhi);
		// a stretch seen on one wall only counts when it is long enough to be sure it is a straight end
		if (hi - lo >= 0.15 && (n2 >= 3 || hi - lo > 0.5))
		{
			Line L;
			L.kind = Kind::Corner;
			L.p = {P(lo), P(hi)};
			L.sure = double(n2) / double(last + 1 - b);
			for (size_t q = b; q <= last;)
			{
				size_t e = q;
				while (e <= last && st[e] == 2)
					++e;
				if (e > q)
					L.seen.push_back({P(std::max(lo, z0 + double(q) * bin)), P(std::min(hi, z0 + double(e) * bin))});
				q = e + 1;
			}
			out.push_back(std::move(L));
			any = true;
		}
		b = last + 1;
	}
	if (!any && !both)
	{
		// both walls stop short of the corner (pipe, shrub): their common height, an estimate
		const double lo = std::max(zMin(A), zMin(B)), hi = std::min(zMax(A), zMax(B));
		if (hi - lo > 0.5)
		{
			Line L;
			L.kind = Kind::Corner;
			L.p = {P(lo), P(hi)};
			L.sure = 0;
			out.push_back(std::move(L));
			any = true;
		}
	}
	return any;
}

// ---------------------------------------------------------------- top / bottom edge of one wall
std::vector<Line> outline(const Wall& W, const Params& p, bool top)
{
	std::vector<Line> out;
	if (!W.ok)
		return out;
	const double cw = p.cell, sg = top ? 1 : -1;
	const size_t nc = size_t((W.s1 - W.s0) / cw) + 1;
	// the outermost height per column that belongs to a filled piece of the wall (not to a lone point)
	std::vector<std::vector<float>> col(nc);
	for (const WallPoint& q : W.pts)
		col[std::min(nc - 1, size_t(std::max(0.0, (q.s - W.s0) / cw)))].push_back(float(sg * q.v));
	struct Column
	{
		double s, v;
	};
	std::vector<Column> c;
	for (size_t i = 0; i < nc; ++i)
	{
		std::vector<float>& z = col[i];
		if (z.size() < 6)
			continue;
		std::sort(z.rbegin(), z.rend());
		for (size_t k = 0; k + 5 < z.size(); ++k)
			if (z[k] - z[k + 5] < 0.10f)
			{
				c.push_back({W.s0 + (double(i) + 0.5) * cw, double(z[k])});
				break;
			}
	}
	struct Seg
	{
		double a = 0, b = 0, s0 = 0, s1 = 0;
		size_t n = 0;
		std::vector<double> at; // columns on the line
	};
	std::vector<Seg> G;
	std::vector<char> used(c.size(), 0);
	std::minstd_rand rg(5);
	for (int round = 0; round < 10; ++round)
	{
		std::vector<size_t> f;
		for (size_t i = 0; i < c.size(); ++i)
			if (!used[i])
				f.push_back(i);
		if (double(f.size()) * cw < p.minEdge)
			break;
		std::vector<size_t> best;
		for (int t = 0; t < 400; ++t)
		{
			// two columns up to 1.5 m apart, sloped or level (most eaves)
			const long fi = long(rg() % f.size()), fj = std::clamp(fi + long(rg() % 61) - 30, 0L, long(f.size()) - 1);
			const Column &x = c[f[size_t(fi)]], &y = c[f[size_t(fj)]];
			if (std::fabs(x.s - y.s) < 0.25)
				continue;
			const double b = (t & 1) ? 0 : (y.v - x.v) / (y.s - x.s), a = x.v - b * x.s;
			if (std::fabs(b) > 2)
				continue;
			// the longest run of columns on the line, gaps up to 1 m
			std::vector<size_t> run, longest;
			double lastS = -1e9;
			for (size_t k : f)
			{
				if (std::fabs(c[k].v - a - b * c[k].s) > p.tolTop)
					continue;
				if (c[k].s - lastS > 1.0)
				{
					if (run.size() > longest.size())
						longest = run;
					run.clear();
				}
				run.push_back(k), lastS = c[k].s;
			}
			if (run.size() > longest.size())
				longest = run;
			if (longest.size() > best.size())
				best = longest;
		}
		if (double(best.size()) * cw < p.minEdge)
			break;
		double m = 0, x = 0, y = 0, xx = 0, xy = 0;
		for (size_t k : best)
			m += 1, x += c[k].s, y += c[k].v, xx += c[k].s * c[k].s, xy += c[k].s * c[k].v;
		Seg g;
		g.b = (m * xy - x * y) / (m * xx - x * x), g.a = (y - g.b * x) / m, g.n = best.size();
		g.s0 = c[best.front()].s - cw / 2, g.s1 = c[best.back()].s + cw / 2;
		for (size_t k : best)
			used[k] = 1, g.at.push_back(c[k].s);
		size_t inside = 0;
		for (size_t k = 0; k < c.size(); ++k)
			if (c[k].s > g.s0 && c[k].s < g.s1)
			{
				++inside;
				if (std::fabs(c[k].v - g.a - g.b * c[k].s) < 2 * p.tolTop)
					used[k] = 1;
			}
		if (2 * g.n < inside)
			continue; // the columns between go elsewhere: not one edge
		G.push_back(std::move(g));
	}
	std::sort(G.begin(), G.end(), [](const Seg& a, const Seg& b) { return a.s0 < b.s0; });
	for (size_t i = 0; i + 1 < G.size(); ++i)
	{
		// two pieces that lead to the same point (gable) end there
		Seg &a = G[i], &b = G[i + 1];
		if (std::fabs(a.b - b.b) < 0.05)
			continue;
		const double s = (b.a - a.a) / (a.b - b.b);
		if (std::fabs(s - a.s1) < 0.3 && std::fabs(s - b.s0) < 0.3)
			a.s1 = b.s0 = s;
	}
	for (const Seg& g : G)
	{
		Line L;
		L.kind = top ? Kind::Top : Kind::Bottom;
		// the outermost point of a 2 cm voxel lies on average half a centimetre inside the edge
		auto at = [&](double s) { return W.at(s, sg * (g.a + g.b * s + 0.005)); };
		L.p = {at(g.s0), at(g.s1)};
		L.sure = std::min(1.0, double(g.n) * cw / std::max(cw, g.s1 - g.s0));
		for (size_t k = 0; k < g.at.size();)
		{
			size_t e = k + 1;
			while (e < g.at.size() && g.at[e] - g.at[e - 1] < 1.5 * cw)
				++e;
			L.seen.push_back({at(g.at[k] - cw / 2), at(g.at[e - 1] + cw / 2)});
			k = e;
		}
		out.push_back(std::move(L));
	}
	return out;
}

// ---------------------------------------------------------------- around the building
std::vector<int32_t> chain(const Scene& S, int32_t region, const Params& p, bool* closed)
{
	if (closed)
		*closed = false;
	std::vector<int32_t> out;
	if (!S.isWall(region))
		return out;
	out.push_back(region);
	std::map<int32_t, Wall> cache;
	auto wall = [&](int32_t r) -> const Wall& {
		auto it = cache.find(r);
		if (it == cache.end())
			it = cache.emplace(r, makeWall(S, {r}, p)).first;
		return it->second;
	};
	bool round = false;
	for (int way = 0; way < 2 && !round; ++way)
	{
		const int end = way ? 1 : -1; // which end of the walls we walk to
		int32_t cur = region;
		std::unordered_set<int32_t> seen;
		for (int32_t r : out)
			for (int32_t q : wall(r).regions)
				seen.insert(q);
		for (int step = 0; step < 40; ++step)
		{
			const Wall& W = wall(cur);
			if (!W.ok)
				break;
			const V3 E = W.at(end > 0 ? W.s1 : W.s0, 0);
			int32_t best = -1;
			double score = 0;
			for (const Surface& G : S.surf)
			{
				if (G.area < 0.5 || G.z1 - G.z0 < 1.2 || std::fabs(dot(G.n, W.n)) > 0.87)
					continue;
				const double zz = std::min(G.z1, zMax(W)) - std::max(G.z0, zMin(W));
				if (zz < 1)
					continue;
				const double q[2] = {E[0] - G.c[0], E[1] - G.c[1]}, h = std::hypot(G.n[0], G.n[1]);
				const double t = (-q[0] * G.n[1] + q[1] * G.n[0]) / h, o = (q[0] * G.n[0] + q[1] * G.n[1]) / h;
				const double d0 = std::fabs(t - G.s0), d1 = std::fabs(t - G.s1);
				if (std::fabs(o) > 0.35 || std::min(d0, d1) >= 0.35)
					continue;
				// walking on with the outside on the same hand: the end of one wall meets the start of the next
				if ((d0 < d1 ? -1 : 1) != -end)
					continue;
				const double sc = zz * std::min(2.0, G.s1 - G.s0);
				if (sc > score)
					score = sc, best = G.id;
			}
			if (best < 0)
				break;
			if (seen.count(best))
			{
				const std::vector<int32_t>& first = wall(way ? out.front() : out.back()).regions;
				round = out.size() > 2 && std::find(first.begin(), first.end(), best) != first.end();
				break;
			}
			const Wall& N = wall(best);
			if (!N.ok)
				break;
			seen.insert(N.regions.begin(), N.regions.end());
			if (way)
				out.push_back(best);
			else
				out.insert(out.begin(), best);
			cur = best;
		}
	}
	if (closed)
		*closed = round;
	return out;
}

// ---------------------------------------------------------------- everything together
std::vector<Piece> split(const Line& L)
{
	std::vector<Piece> out;
	auto add = [&](std::vector<V3> p, bool est) {
		if (lengthOf(p) < 0.02)
			return;
		Piece P;
		P.kind = L.kind, P.estimated = est, P.p = std::move(p), P.a = L.a, P.b = L.b;
		out.push_back(std::move(P));
	};
	if (L.p.size() < 2)
		return out;
	const double len = dist(L.p.front(), L.p.back());
	if (L.kind == Kind::Foot || L.p.size() > 2 || !(len > 0)) // the foot is measured station by station
	{
		add(L.p, L.sure < 0.5);
		return out;
	}
	// the backed parts on the final line, short gaps closed, short islands dropped
	std::vector<std::array<double, 2>> r;
	auto along = [&](const V3& q) {
		double t = 0;
		for (size_t i = 0; i < 3; ++i)
			t += (q[i] - L.p[0][i]) * (L.p[1][i] - L.p[0][i]);
		return t / len;
	};
	for (const auto& s : L.seen)
	{
		const double a = std::clamp(along(s[0]), 0.0, len), b = std::clamp(along(s[1]), 0.0, len);
		if (b <= a)
			continue;
		if (!r.empty() && a - r.back()[1] < 0.30)
			r.back()[1] = std::max(r.back()[1], b);
		else
			r.push_back({a, b});
	}
	r.erase(std::remove_if(r.begin(), r.end(), [](const std::array<double, 2>& k) { return k[1] - k[0] < 0.15; }), r.end());
	auto at = [&](double t) {
		V3 q;
		for (size_t i = 0; i < 3; ++i)
			q[i] = L.p[0][i] + t / len * (L.p[1][i] - L.p[0][i]);
		return q;
	};
	double t = 0;
	for (auto& k : r)
	{
		if (k[0] < 0.10)
			k[0] = 0;
		if (len - k[1] < 0.10)
			k[1] = len;
		if (k[0] > t)
			add({at(t), at(k[0])}, true);
		add({at(k[0]), at(k[1])}, false);
		t = k[1];
	}
	if (t < len)
		add({at(t), at(len)}, true);
	return out;
}

Frame frame(const Scene& S, const std::vector<Wall>& W, const Params& p, BottomMode bottom)
{
	Frame F;
	std::vector<Line>& all = F.lines;
	for (size_t i = 0; i < W.size(); ++i)
		for (size_t j = i + 1; j < W.size(); ++j)
		{
			const size_t k = all.size();
			corner(W[i], W[j], p, all);
			for (size_t q = k; q < all.size(); ++q)
				all[q].a = int(i), all[q].b = int(j);
		}
	// an estimated corner is dropped when one of its walls already has a seen corner at that end
	{
		auto sOf = [&](const Line& C, int w) {
			const Wall& Q = W[size_t(w)];
			const V3 m = onCorner(C, 0.5 * (C.p[0][2] + C.p[1][2]));
			const double q[3] = {m[0] - Q.c[0], m[1] - Q.c[1], m[2] - Q.c[2]};
			return dot(q, Q.u);
		};
		std::vector<char> drop(all.size(), 0);
		for (size_t i = 0; i < all.size(); ++i)
			if (all[i].sure < 0.1)
				for (size_t j = 0; j < all.size() && !drop[i]; ++j)
				{
					if (i == j || all[j].sure < 0.3 || (all[j].a == all[i].a && all[j].b == all[i].b))
						continue;
					const double zz = std::min(all[i].p[1][2], all[j].p[1][2]) - std::max(all[i].p[0][2], all[j].p[0][2]);
					if (zz < 0.3 * (all[i].p[1][2] - all[i].p[0][2]))
						continue;
					for (int w : {all[i].a, all[i].b})
						if ((w == all[j].a || w == all[j].b) && std::fabs(sOf(all[i], w) - sOf(all[j], w)) < 1.2)
							drop[i] = 1;
				}
		size_t n = 0;
		for (size_t i = 0; i < all.size(); ++i)
			if (!drop[i])
			{
				if (n != i)
					all[n] = std::move(all[i]);
				++n;
			}
		all.resize(n);
	}
	F.corners = all.size();
	for (size_t i = 0; i < W.size(); ++i)
	{
		for (Line& L : outline(W[i], p, true))
			L.a = int(i), all.push_back(std::move(L)), ++F.tops;
		if (bottom == BottomMode::Points)
			for (Line& L : outline(W[i], p, false))
				L.a = int(i), all.push_back(std::move(L)), ++F.feet;
		if (bottom == BottomMode::Terrain && S.idx->hasGround() && W[i].ok)
		{
			// the normals face the scanner, so the terrain in front of the wall is on their side
			edgecore::Plane T;
			T.ok = T.terrain = true;
			for (int d = 0; d < 3; ++d)
				T.c[d] = W[i].c[d] + W[i].n[d];
			edgecore::EdgeParams ep;
			ep.minLength = float(p.minEdge);
			edgecore::TraceParams tp;
			tp.enabled = true, tp.tolerance = 0.03f;
			const edgecore::Edge E = edgecore::terrainEdge(*S.idx, W[i].plane(), T, ep, tp);
			for (const std::vector<V3>& l : E.lines)
			{
				Line L;
				L.kind = Kind::Foot, L.p = l, L.a = int(i);
				all.push_back(std::move(L)), ++F.feet;
			}
		}
	}
	std::vector<Piece> bridges; // estimated links: foot to its corner, corner down to the foot
	auto bridge = [&](const V3& a, const V3& b, Kind k, int wa, int wb) {
		Piece P;
		P.kind = k, P.estimated = true, P.p = {a, b}, P.a = wa, P.b = wb;
		bridges.push_back(std::move(P));
	};
	// tops and bottoms run to the corner next to them
	for (Line& L : all)
		if (L.kind != Kind::Corner)
			for (int e = 0; e < 2; ++e)
			{
				V3& P = e ? L.p.back() : L.p.front();
				const V3 O = e ? L.p.front() : L.p.back();
				const double slack = L.kind == Kind::Foot ? 1.5 : 0.3; // a corner may end above the terrain (shrub)
				double bd = L.kind == Kind::Foot ? 1.5 : 0.5;
				V3 best = P;
				const Line* C = nullptr;
				for (const Line& K : all)
				{
					if (K.kind != Kind::Corner || (K.a != L.a && K.b != L.a) || P[2] < K.p[0][2] - slack || P[2] > K.p[1][2] + 0.3)
						continue;
					const V3 q = onCorner(K, P[2]);
					const double d = std::hypot(q[0] - P[0], q[1] - P[1]);
					// only the end that leads to the corner, not the other end of a short piece
					if (d > 0.1 && (q[0] - P[0]) * (O[0] - P[0]) + (q[1] - P[1]) * (O[1] - P[1]) > 0)
						continue;
					if (d < bd)
						bd = d, best = q, C = &K;
				}
				if (!C)
					continue;
				if (L.kind == Kind::Foot && bd > 0.35)
					bridge(P, best, Kind::Foot, L.a, -1);
				else
					P = best;
			}
	// a corner and the tops that end in it share one vertex; so do a corner and the feet
	for (Line& C : all)
	{
		if (C.kind != Kind::Corner)
			continue;
		for (int e = 0; e < 2; ++e)
		{
			V3& P = C.p[size_t(e)];
			double sum = 0;
			std::vector<V3*> ends;
			for (Line& L : all)
			{
				if (L.kind == Kind::Corner || (L.a != C.a && L.a != C.b) || (L.kind == Kind::Top) != (e == 1))
					continue;
				for (V3* q : {&L.p.front(), &L.p.back()})
					if (std::hypot((*q)[0] - P[0], (*q)[1] - P[1]) < 0.03 && std::fabs((*q)[2] - P[2]) < (L.kind == Kind::Foot ? 1.5 : 0.10))
						ends.push_back(q), sum += (*q)[2];
			}
			if (ends.empty())
				continue;
			const V3 v = onCorner(C, sum / double(ends.size()));
			bool together = true;
			for (const V3* q : ends)
				together = together && std::fabs((*q)[2] - v[2]) < 0.10;
			if (!together || (e ? v[2] - C.p[0][2] : C.p[1][2] - v[2]) < 0.1)
				continue;
			for (V3* q : ends)
				*q = v;
			P = v; // a part of the corner without points stays marked as estimated (Line::seen)
		}
	}
	for (Line& L : all)
		for (Piece& P : split(L))
			F.pieces.push_back(std::move(P));
	for (Piece& P : bridges)
		if (lengthOf(P.p) >= 0.02)
			F.pieces.push_back(std::move(P));
	for (const Piece& P : F.pieces)
		(P.estimated ? F.estimated : F.measured) += lengthOf(P.p);
	return F;
}
} // namespace wallframe
