#include "WireCore.h"

#include "SymEigen3.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <unordered_map>

namespace edgecore
{
namespace
{
Vertex vsub(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vertex vadd(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vertex vmul(const Vertex& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
double vdot(const Vertex& a, const Vertex& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
double vlen(const Vertex& a)
{
	return std::sqrt(vdot(a, a));
}
Vertex vunit(const Vertex& a)
{
	const double l = vlen(a);
	return l > 1e-12 ? vmul(a, 1.0 / l) : Vertex{0, 0, 0};
}
Vertex vcross(const Vertex& a, const Vertex& b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

//! least squares polynomial (degree 1 or 2) y(x)
bool polyFit(const std::vector<double>& x, const std::vector<double>& y, int deg, double* c)
{
	const int n = deg + 1;
	double A[3][3] = {{0}}, b[3] = {0};
	for (size_t k = 0; k < x.size(); ++k)
	{
		const double f[3] = {1, x[k], x[k] * x[k]};
		for (int i = 0; i < n; ++i)
		{
			b[i] += f[i] * y[k];
			for (int j = 0; j < n; ++j)
				A[i][j] += f[i] * f[j];
		}
	}
	for (int i = 0; i < n; ++i)
	{
		int piv = i;
		for (int r = i + 1; r < n; ++r)
			if (std::fabs(A[r][i]) > std::fabs(A[piv][i]))
				piv = r;
		std::swap(A[i], A[piv]);
		std::swap(b[i], b[piv]);
		if (std::fabs(A[i][i]) < 1e-12)
			return false;
		for (int r = i + 1; r < n; ++r)
		{
			const double f = A[r][i] / A[i][i];
			for (int c2 = i; c2 < n; ++c2)
				A[r][c2] -= f * A[i][c2];
			b[r] -= f * b[i];
		}
	}
	for (int i = 0; i < 3; ++i)
		c[i] = 0;
	for (int i = n; i-- > 0;)
	{
		double v = b[i];
		for (int c2 = i + 1; c2 < n; ++c2)
			v -= A[i][c2] * c[c2];
		c[i] = v / A[i][i];
	}
	return true;
}

struct WireModel
{
	Vertex o, d, n; // origin, horizontal direction, horizontal normal
	double e[2] = {0, 0}, z[3] = {0, 0, 0};
	double s(const Vertex& p) const { return vdot(vsub(p, o), d); }
	double eAt(double s) const { return e[0] + e[1] * s; }
	double zAt(double s) const { return z[0] + z[1] * s + z[2] * s * s; }
	void resid(const Vertex& p, double& sp, double& de, double& dz) const
	{
		const Vertex q = vsub(p, o);
		sp = vdot(q, d);
		de = vdot(q, n) - eAt(sp);
		dz = q[2] - zAt(sp);
	}
	Vertex at(double s) const { return {o[0] + d[0] * s + n[0] * eAt(s), o[1] + d[1] * s + n[1] * eAt(s), o[2] + zAt(s)}; }
};

bool refit(WireModel& M, std::vector<Vertex>& pts, double radius)
{
	for (int it = 0; it < 3; ++it)
	{
		std::vector<double> s, e, z;
		double smin = 1e300, smax = -1e300;
		for (const Vertex& p : pts)
		{
			const Vertex q = vsub(p, M.o);
			const double sp = vdot(q, M.d);
			s.push_back(sp), e.push_back(vdot(q, M.n)), z.push_back(q[2]);
			smin = std::min(smin, sp), smax = std::max(smax, sp);
		}
		if (pts.size() < 4)
			return false;
		double ce[3], cz[3];
		if (!polyFit(s, e, 1, ce))
			return false;
		// the sag is measurable over a longer stretch only
		if (!polyFit(s, z, smax - smin > 8.0 ? 2 : 1, cz))
			return false;
		M.e[0] = ce[0], M.e[1] = ce[1];
		M.z[0] = cz[0], M.z[1] = cz[1], M.z[2] = cz[2];
		// robust: drop the points far from the model
		double ss = 0;
		for (const Vertex& p : pts)
		{
			double sp, de, dz;
			M.resid(p, sp, de, dz);
			ss += de * de + dz * dz;
		}
		const double rms = std::sqrt(ss / double(pts.size()));
		const double lim = std::max(0.03, std::min(radius, 3.0 * rms));
		std::vector<Vertex> keep;
		for (const Vertex& p : pts)
		{
			double sp, de, dz;
			M.resid(p, sp, de, dz);
			if (std::hypot(de, dz) <= lim)
				keep.push_back(p);
		}
		if (keep.size() == pts.size())
			break;
		pts.swap(keep);
	}
	return pts.size() >= 4;
}
} // namespace

Vertex WireResult::at(double s) const
{
	const Vertex n = {-dirH[1], dirH[0], 0};
	const double ee = e[0] + e[1] * s;
	return {origin[0] + dirH[0] * s + n[0] * ee, origin[1] + dirH[1] * s + n[1] * ee, origin[2] + z[0] + z[1] * s + z[2] * s * s};
}

WireResult traceWire(const PointSource& src, const Vertex& seed, const WireParams& p)
{
	WireResult R;
	// 1. the direction at the click: the line through it with the most points of the neighbourhood
	std::vector<TracePt> q;
	src.query(seed, 1.5, q);
	std::vector<Vertex> nb;
	for (const TracePt& t : q)
		nb.push_back({t.x, t.y, t.z});
	if (nb.size() < 6)
	{
		R.error = "pri kliknutom bode je príliš málo bodov";
		return R;
	}
	// the seed itself: the nearest point
	Vertex c = nb.front();
	for (const Vertex& v : nb)
		if (vlen(vsub(v, seed)) < vlen(vsub(c, seed)))
			c = v;
	std::mt19937 rng(7);
	Vertex bestDir{0, 0, 0};
	size_t bestN = 0;
	std::vector<size_t> farIdx;
	for (size_t k = 0; k < nb.size(); ++k)
	{
		const double d = vlen(vsub(nb[k], c));
		if (d > 0.4 && d < 1.5)
			farIdx.push_back(k);
	}
	if (farIdx.empty())
	{
		R.error = "pri kliknutom bode nie je línia (vodič)";
		return R;
	}
	const size_t tries = std::min<size_t>(farIdx.size(), 400);
	std::shuffle(farIdx.begin(), farIdx.end(), rng);
	for (size_t t = 0; t < tries; ++t)
	{
		const Vertex d = vunit(vsub(nb[farIdx[t]], c));
		if (std::fabs(d[2]) > 0.6) // not a wire: a pole, a tower member
			continue;
		size_t n = 0;
		for (const Vertex& v : nb)
		{
			const Vertex w = vsub(v, c);
			const double a = vdot(w, d);
			const Vertex perp = vsub(w, vmul(d, a));
			if (vlen(perp) < 0.04)
				++n;
		}
		if (n > bestN)
			bestN = n, bestDir = d;
	}
	if (bestN < 8)
	{
		R.error = "pri kliknutom bode nie je línia (vodič)";
		return R;
	}
	WireModel M;
	M.o = c;
	M.d = vunit(Vertex{bestDir[0], bestDir[1], 0});
	M.n = {-M.d[1], M.d[0], 0};
	M.z[1] = bestDir[2] / std::max(1e-6, std::hypot(bestDir[0], bestDir[1]));
	std::vector<Vertex> pts;
	for (const Vertex& v : nb)
	{
		double sp, de, dz;
		M.resid(v, sp, de, dz);
		if (std::hypot(de, dz) < 0.04)
			pts.push_back(v);
	}
	if (!refit(M, pts, p.radius))
	{
		R.error = "vodič sa nedá preložiť";
		return R;
	}
	// 2. growth both ways: points in the next stretch near the model (the tolerance grows with the
	//    distance from the measured part, the sag is extrapolated), refit, go on; gaps are crossed
	for (int dirSign : {+1, -1})
	{
		double edge = 0;
		for (const Vertex& v : pts)
			edge = dirSign > 0 ? std::max(edge, M.s(v)) : std::min(edge, M.s(v));
		double front = edge, gap = 0;
		std::string why = "gap";
		while (true)
		{
			if (std::fabs(front) > p.maxLength)
			{
				why = "max length";
				break;
			}
			const double sc = front + dirSign * p.step;
			const double ext = std::fabs(sc - edge);
			const double tolE = p.radius + 0.004 * ext, tolZ = std::min(1.0, p.radius + 0.004 * ext + 0.0004 * ext * ext);
			q.clear();
			src.query(M.at(sc), p.step * 1.05 + std::max(tolE, tolZ), q);
			std::vector<Vertex> got;
			for (const TracePt& t : q)
			{
				const Vertex v = {t.x, t.y, t.z};
				double sp, de, dz;
				M.resid(v, sp, de, dz);
				const double u = dirSign * (sp - front);
				if (u > 0 && u <= 2 * p.step && std::fabs(de) <= tolE && std::fabs(dz) <= tolZ)
					got.push_back(v);
			}
			if (got.size() >= 3)
			{
				std::vector<Vertex> trial = pts;
				trial.insert(trial.end(), got.begin(), got.end());
				WireModel T = M;
				if (refit(T, trial, p.radius) && trial.size() > pts.size())
				{
					M = T;
					pts.swap(trial);
					double e2 = edge;
					for (const Vertex& v : pts)
						e2 = dirSign > 0 ? std::max(e2, M.s(v)) : std::min(e2, M.s(v));
					edge = e2;
					front = edge;
					gap = 0;
					continue;
				}
			}
			front = sc;
			gap += p.step;
			if (gap > p.maxGap)
				break;
		}
		R.stop[dirSign > 0 ? 1 : 0] = why;
	}
	// 3. result
	double smin = 1e300, smax = -1e300, ss = 0;
	for (const Vertex& v : pts)
	{
		double sp, de, dz;
		M.resid(v, sp, de, dz);
		smin = std::min(smin, sp), smax = std::max(smax, sp);
		ss += de * de + dz * dz;
	}
	R.ok = true;
	R.origin = M.o, R.dirH = M.d;
	R.e[0] = M.e[0], R.e[1] = M.e[1];
	std::copy(M.z, M.z + 3, R.z);
	R.sMin = smin, R.sMax = smax;
	R.points = pts.size();
	R.rms = std::sqrt(ss / double(pts.size()));
	// stretches without points (> 2 m) are marked
	std::vector<double> sv;
	for (const Vertex& v : pts)
		sv.push_back(M.s(v));
	std::sort(sv.begin(), sv.end());
	const int ns = std::max(1, int(std::ceil((smax - smin) / p.sample)));
	double lowZ = 1e300;
	for (int k = 0; k <= ns; ++k)
	{
		const double s = smin + (smax - smin) * double(k) / double(ns);
		const Vertex v = M.at(s);
		R.curve.push_back(v);
		auto it = std::lower_bound(sv.begin(), sv.end(), s);
		const double dn = std::min(it == sv.end() ? 1e300 : *it - s, it == sv.begin() ? 1e300 : s - *(it - 1));
		if (dn > 2.0)
			R.sampleGap.push_back(R.curve.size() - 1);
		if (v[2] < lowZ)
			lowZ = v[2], R.lowest = v;
	}
	return R;
}

Clearance wireClearance(const PointSource& src, const WireResult& w, double r, double maxDrop)
{
	Clearance C;
	if (!w.ok)
		return C;
	std::vector<TracePt> q;
	double best = 1e300;
	for (size_t k = 0; k < w.curve.size(); k += 2)
	{
		const Vertex& v = w.curve[k];
		double low = 1e300;
		Vertex lowP = v;
		// the column under the wire in spheres (below the wire's own neighbourhood)
		for (double dz = 0.8 + r; dz < maxDrop; dz += 2 * r)
		{
			q.clear();
			src.query({v[0], v[1], v[2] - dz}, r * 1.5, q);
			for (const TracePt& t : q)
				if (std::hypot(t.x - v[0], t.y - v[1]) <= r && t.z < low)
					low = t.z, lowP = {t.x, t.y, t.z};
		}
		if (low > 1e299)
			continue;
		const double cl = v[2] - low;
		if (cl < best)
			best = cl, C.wire = v, C.ground = lowP;
	}
	if (best < 1e299)
		C.ok = true, C.minClear = best;
	return C;
}

namespace
{
//! plate from bright points: plane, rectangle in it
bool plateFrom(std::vector<Vertex> P, double planeTol, double maxSize, SignBoard& B)
{
	if (P.size() < 20)
		return false;
	for (int it = 0; it < 2; ++it)
	{
		Vertex m{0, 0, 0};
		for (const Vertex& v : P)
			m = vadd(m, v);
		m = vmul(m, 1.0 / double(P.size()));
		double C[6] = {0, 0, 0, 0, 0, 0};
		for (const Vertex& v : P)
		{
			const Vertex d = vsub(v, m);
			C[0] += d[0] * d[0], C[1] += d[0] * d[1], C[2] += d[0] * d[2], C[3] += d[1] * d[1], C[4] += d[1] * d[2], C[5] += d[2] * d[2];
		}
		const double A[3][3] = {{C[0], C[1], C[2]}, {C[1], C[3], C[4]}, {C[2], C[4], C[5]}};
		double ev[3], V[3][3];
		slamnrm::eigenSym3(A, ev, V); // ascending, vectors in columns
		Vertex nrm = {V[0][0], V[1][0], V[2][0]};
		B.centre = m, B.normal = vunit(nrm);
		std::vector<Vertex> keep;
		for (const Vertex& v : P)
			if (std::fabs(vdot(vsub(v, m), B.normal)) <= planeTol)
				keep.push_back(v);
		if (keep.size() == P.size() || keep.size() < 20)
			break;
		P.swap(keep);
	}
	if (std::fabs(B.normal[2]) > 0.5) // lying flat: road marking, not a sign
		return false;
	// in-plane axes: horizontal along the plate, and up
	Vertex u = vunit(vcross({0, 0, 1}, B.normal));
	Vertex v = vunit(vcross(B.normal, u));
	if (v[2] < 0)
		v = vmul(v, -1), u = vmul(u, -1);
	std::vector<double> a, b;
	for (const Vertex& p : P)
	{
		const Vertex d = vsub(p, B.centre);
		a.push_back(vdot(d, u)), b.push_back(vdot(d, v));
	}
	std::sort(a.begin(), a.end());
	std::sort(b.begin(), b.end());
	auto pct = [](const std::vector<double>& x, double f) { return x[std::min(x.size() - 1, size_t(f * double(x.size())))]; };
	const double a0 = pct(a, 0.005), a1 = pct(a, 0.995), b0 = pct(b, 0.005), b1 = pct(b, 0.995);
	B.width = a1 - a0, B.height = b1 - b0;
	if (B.width > maxSize || B.height > maxSize || B.width < 0.1 || B.height < 0.1)
		return false;
	auto pt = [&](double x, double y) { return vadd(B.centre, vadd(vmul(u, x), vmul(v, y))); };
	B.corners[0] = pt(a0, b0), B.corners[1] = pt(a1, b0), B.corners[2] = pt(a1, b1), B.corners[3] = pt(a0, b1);
	B.centre = pt(0.5 * (a0 + a1), 0.5 * (b0 + b1));
	B.bottom = std::min(B.corners[0][2], B.corners[1][2]);
	B.top = std::max(B.corners[2][2], B.corners[3][2]);
	B.points = P.size();
	B.ok = true;
	return true;
}

struct VKey
{
	int64_t k;
	bool operator==(const VKey& o) const { return k == o.k; }
};
struct VHash
{
	size_t operator()(const VKey& v) const { return std::hash<int64_t>()(v.k); }
};
int64_t vkey(int64_t x, int64_t y, int64_t z)
{
	return ((x + (1 << 20)) << 42) | ((y + (1 << 20)) << 21) | (z + (1 << 20));
}

//! connected groups of points (voxels of `link`, 26-neighbourhood)
std::vector<std::vector<size_t>> clusters(const std::vector<Vertex>& P, double link)
{
	std::unordered_map<VKey, std::vector<size_t>, VHash> grid;
	for (size_t k = 0; k < P.size(); ++k)
		grid[{vkey(int64_t(std::floor(P[k][0] / link)), int64_t(std::floor(P[k][1] / link)), int64_t(std::floor(P[k][2] / link)))}].push_back(k);
	std::unordered_map<VKey, int, VHash> label;
	std::vector<std::vector<size_t>> out;
	for (const auto& cell : grid)
	{
		if (label.count(cell.first))
			continue;
		const int id = int(out.size());
		out.emplace_back();
		std::vector<int64_t> stack{cell.first.k};
		label[cell.first] = id;
		while (!stack.empty())
		{
			const int64_t k = stack.back();
			stack.pop_back();
			const auto& here = grid[{k}];
			out[size_t(id)].insert(out[size_t(id)].end(), here.begin(), here.end());
			const int64_t x = (k >> 42) - (1 << 20), y = ((k >> 21) & ((1 << 21) - 1)) - (1 << 20), z = (k & ((1 << 21) - 1)) - (1 << 20);
			for (int dx = -1; dx <= 1; ++dx)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dz = -1; dz <= 1; ++dz)
					{
						const VKey nk{vkey(x + dx, y + dy, z + dz)};
						if (!grid.count(nk) || label.count(nk))
							continue;
						label[nk] = id;
						stack.push_back(nk.k);
					}
		}
	}
	return out;
}
} // namespace

SignBoard signAt(const PointSource& src, const Vertex& click, const SignParams& p)
{
	SignBoard B;
	std::vector<TracePt> q;
	src.query(click, 0.75 * p.maxSize, q);
	if (q.size() < 20)
	{
		B.error = "pri kliknutom bode je príliš málo bodov";
		return B;
	}
	float thr = p.minIntensity;
	if (thr <= 0)
	{
		// the plate's foil is the brightest thing around the click
		std::vector<float> nearI;
		for (const TracePt& t : q)
			if (std::hypot(std::hypot(t.x - click[0], t.y - click[1]), t.z - click[2]) < 1.0)
				nearI.push_back(t.i);
		if (nearI.size() < 5)
		{
			B.error = "pri kliknutom bode je príliš málo bodov";
			return B;
		}
		// (lettering on the plate is dark: the foil is the top of the neighbourhood)
		std::sort(nearI.begin(), nearI.end());
		thr = 0.6f * nearI[nearI.size() * 95 / 100];
		if (thr <= 0.3f * nearI.back())
			thr = 0.3f * nearI.back();
	}
	std::vector<Vertex> P;
	for (const TracePt& t : q)
		if (t.i >= thr)
			P.push_back({t.x, t.y, t.z});
	const std::vector<std::vector<size_t>> C = clusters(P, 0.12);
	// the group nearest to the click
	size_t best = C.size();
	double bd = 0.5;
	for (size_t c = 0; c < C.size(); ++c)
		for (size_t k : C[c])
		{
			const double d = vlen(vsub(P[k], click));
			if (d < bd)
				bd = d, best = c;
		}
	if (best == C.size())
	{
		B.error = "pri kliknutom bode nie je reflexná plocha značky";
		return B;
	}
	std::vector<Vertex> plate;
	for (size_t k : C[best])
		plate.push_back(P[k]);
	if (!plateFrom(plate, p.planeTol, p.maxSize, B))
	{
		B.error = "skupina jasných bodov nie je doska značky (nie je rovná / zvislá alebo je príliš veľká)";
		return B;
	}
	B.threshold = thr;
	return B;
}

std::vector<SignBoard> findSigns(const float* xyz, size_t n, const float* intensity, float minIntensity, double minArea, double link, double maxSize)
{
	std::vector<Vertex> P;
	for (size_t k = 0; k < n; ++k)
		if (intensity[k] >= minIntensity)
			P.push_back({xyz[3 * k], xyz[3 * k + 1], xyz[3 * k + 2]});
	std::vector<SignBoard> out;
	// thin the bright points (one per 2 cm) so large plates do not cost much
	{
		std::unordered_map<VKey, size_t, VHash> one;
		std::vector<Vertex> T;
		for (const Vertex& v : P)
		{
			const VKey k{vkey(int64_t(std::floor(v[0] / 0.02)), int64_t(std::floor(v[1] / 0.02)), int64_t(std::floor(v[2] / 0.02)))};
			if (one.emplace(k, T.size()).second)
				T.push_back(v);
		}
		P.swap(T);
	}
	for (const auto& c : clusters(P, link))
	{
		if (c.size() < 40)
			continue;
		std::vector<Vertex> plate;
		for (size_t k : c)
			plate.push_back(P[k]);
		SignBoard B;
		if (plateFrom(plate, 0.05, maxSize, B) && B.width * B.height >= minArea)
		{
			B.threshold = minIntensity;
			out.push_back(B);
		}
	}
	return out;
}

} // namespace edgecore
