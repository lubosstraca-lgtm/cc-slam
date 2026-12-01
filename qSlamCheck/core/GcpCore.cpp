#include "GcpCore.h"

#include "SymEigen3.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>

namespace gcp
{
namespace
{
const double kPi = 3.14159265358979323846;

double median(std::vector<double> v)
{
	if (v.empty())
		return 0;
	const size_t k = v.size() / 2;
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(k), v.end());
	return v[k];
}

struct Plane
{
	double c[3] = {0, 0, 0}, n[3] = {0, 0, 1};
	double dist(const double* p) const { return (p[0] - c[0]) * n[0] + (p[1] - c[1]) * n[1] + (p[2] - c[2]) * n[2]; }
};

//! least squares plane of the points idx
bool fitPlane(const double* X, const std::vector<size_t>& idx, Plane& P)
{
	if (idx.size() < 3)
		return false;
	double c[3] = {0, 0, 0};
	for (size_t i : idx)
		for (int d = 0; d < 3; ++d)
			c[d] += X[3 * i + d];
	for (double& v : c)
		v /= double(idx.size());
	double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
	for (size_t i : idx)
	{
		const double d[3] = {X[3 * i] - c[0], X[3 * i + 1] - c[1], X[3 * i + 2] - c[2]};
		for (int a = 0; a < 3; ++a)
			for (int b = 0; b < 3; ++b)
				A[a][b] += d[a] * d[b];
	}
	double w[3], V[3][3];
	slamnrm::eigenSym3(A, w, V);
	for (int d = 0; d < 3; ++d)
		P.c[d] = c[d], P.n[d] = V[d][0];
	if (P.n[2] < 0 || (std::fabs(P.n[2]) < 1e-9 && P.n[0] < 0))
		for (double& v : P.n)
			v = -v;
	return true;
}

//! robust plane through the surface at `seed`: RANSAC among the points within `r`, refined
bool robustPlane(const double* X, size_t n, const double seed[3], double r, Plane& P, double& rms, std::vector<size_t>& near)
{
	near.clear();
	for (size_t i = 0; i < n; ++i)
	{
		const double dx = X[3 * i] - seed[0], dy = X[3 * i + 1] - seed[1], dz = X[3 * i + 2] - seed[2];
		if (dx * dx + dy * dy + dz * dz <= r * r)
			near.push_back(i);
	}
	if (near.size() < 10)
		return false;
	std::mt19937 rng(12345);
	std::uniform_int_distribution<size_t> U(0, near.size() - 1);
	const double thr = 0.015;
	size_t best = 0;
	Plane bestP;
	for (int it = 0; it < 150; ++it)
	{
		const double* a = X + 3 * near[U(rng)];
		const double* b = X + 3 * near[U(rng)];
		const double* c = X + 3 * near[U(rng)];
		const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
		double nn[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
		const double L = std::sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
		if (L < 1e-9)
			continue;
		Plane Q;
		for (int d = 0; d < 3; ++d)
			Q.c[d] = a[d], Q.n[d] = nn[d] / L;
		// prefer the plane through the seed: count inliers, weighted by closeness of the seed
		if (std::fabs(Q.dist(seed)) > 0.05)
			continue;
		size_t cnt = 0;
		for (size_t i : near)
			cnt += std::fabs(Q.dist(X + 3 * i)) < thr;
		if (cnt > best)
			best = cnt, bestP = Q;
	}
	if (best < 10)
		return false;
	P = bestP;
	std::vector<size_t> in;
	for (int pass = 0; pass < 3; ++pass)
	{
		in.clear();
		std::vector<double> res;
		for (size_t i : near)
			res.push_back(std::fabs(P.dist(X + 3 * i)));
		const double s = std::max(0.004, 3.0 * 1.4826 * median(res));
		for (size_t k = 0; k < near.size(); ++k)
			if (res[k] < std::min(thr * 2, s))
				in.push_back(near[k]);
		if (!fitPlane(X, in, P))
			return false;
	}
	double s2 = 0;
	for (size_t i : in)
	{
		const double d = P.dist(X + 3 * i);
		s2 += d * d;
	}
	rms = std::sqrt(s2 / double(std::max<size_t>(1, in.size())));
	return true;
}

//! normalised intensity: (I - median) / MAD per pass
std::vector<double> normalise(const Points& pts, const std::vector<size_t>& idx, int& passes)
{
	std::vector<double> out(idx.size(), 0);
	std::vector<int> lab(idx.size(), 0);
	passes = 1;
	if (pts.time)
	{
		std::vector<double> t(idx.size());
		for (size_t k = 0; k < idx.size(); ++k)
			t[k] = pts.time[idx[k]];
		lab = splitPasses(t.data(), t.size(), passes);
	}
	std::vector<std::vector<size_t>> groups(size_t(std::max(1, passes)));
	for (size_t k = 0; k < idx.size(); ++k)
		groups[size_t(lab[k])].push_back(k);
	for (const auto& g : groups)
	{
		if (g.empty())
			continue;
		std::vector<double> v;
		for (size_t k : g)
			v.push_back(pts.intensity[idx[k]]);
		const double m = median(v);
		for (double& x : v)
			x = std::fabs(x - m);
		const double mad = median(v) + 1.0;
		for (size_t k : g)
			out[k] = (pts.intensity[idx[k]] - m) / mad;
	}
	return out;
}

//! Gaussian-smoothed raster (normalised convolution): img and weights over [-R, R]^2
void raster(const std::vector<double>& u, const std::vector<double>& v, const std::vector<double>& val, double R, double cell, double sigma,
            int& N, std::vector<double>& img, std::vector<double>& wsum)
{
	N = int(std::ceil(2 * R / cell));
	img.assign(size_t(N) * N, 0);
	wsum.assign(size_t(N) * N, 0);
	for (size_t k = 0; k < u.size(); ++k)
	{
		const int i = int((u[k] + R) / cell), j = int((v[k] + R) / cell);
		if (i < 0 || j < 0 || i >= N || j >= N)
			continue;
		img[size_t(j) * N + i] += val[k];
		wsum[size_t(j) * N + i] += 1;
	}
	// separable Gaussian
	const int h = std::max(1, int(std::ceil(3 * sigma / cell)));
	std::vector<double> g(size_t(2 * h + 1));
	for (int k = -h; k <= h; ++k)
		g[size_t(k + h)] = std::exp(-0.5 * (k * cell / sigma) * (k * cell / sigma));
	auto blur = [&](std::vector<double>& a) {
		std::vector<double> t(a.size(), 0);
		for (int j = 0; j < N; ++j)
			for (int i = 0; i < N; ++i)
			{
				double s = 0;
				for (int k = -h; k <= h; ++k)
					if (i + k >= 0 && i + k < N)
						s += g[size_t(k + h)] * a[size_t(j) * N + i + k];
				t[size_t(j) * N + i] = s;
			}
		for (int j = 0; j < N; ++j)
			for (int i = 0; i < N; ++i)
			{
				double s = 0;
				for (int k = -h; k <= h; ++k)
					if (j + k >= 0 && j + k < N)
						s += g[size_t(k + h)] * t[size_t(j + k) * N + i];
				a[size_t(j) * N + i] = s;
			}
	};
	blur(img);
	blur(wsum);
	for (size_t k = 0; k < img.size(); ++k)
		img[k] = wsum[k] > 1e-3 ? img[k] / wsum[k] : 0.0;
}

double smoothStep(double t, double s)
{
	return std::tanh(t / std::max(s, 1e-3));
}

//! model of a checkerboard: background c, board a + b * checker; params x0 y0 th s a b c sig
double checkerModel(const double* q, double u, double v)
{
	const double ct = std::cos(q[2]), st = std::sin(q[2]);
	const double du = u - q[0], dv = v - q[1];
	const double A = ct * du + st * dv, B = -st * du + ct * dv;
	const double sg = q[7];
	const double inside = 0.25 * (1 + smoothStep(q[3] - std::fabs(A), sg)) * (1 + smoothStep(q[3] - std::fabs(B), sg));
	return q[6] + (q[4] + q[5] * smoothStep(A, sg) * smoothStep(B, sg) - q[6]) * inside;
}

//! Levenberg-Marquardt with a robust (soft L1) weighting; numerical Jacobian. Returns the 1-sigma of q0, q1
template <int P, class Model>
bool lmFit(const Model& model, const std::vector<double>& u, const std::vector<double>& v, const std::vector<double>& y, double* q, const double* lo,
           const double* hi, double& sig)
{
	const size_t n = u.size();
	double lambda = 1e-2;
	std::vector<double> r(n), w(n);
	auto residuals = [&](const double* qq, std::vector<double>& rr) {
		double s = 0;
		for (size_t k = 0; k < n; ++k)
		{
			rr[k] = model(qq, u[k], v[k]) - y[k];
			s += std::sqrt(1 + rr[k] * rr[k]) - 1; // soft L1
		}
		return s;
	};
	double cost = residuals(q, r);
	std::vector<double> J(n * P);
	double JtJ[P][P];
	for (int it = 0; it < 60; ++it)
	{
		for (size_t k = 0; k < n; ++k)
			w[k] = 1.0 / std::sqrt(1 + r[k] * r[k]);
		for (int a = 0; a < P; ++a)
		{
			double qq[P];
			std::copy(q, q + P, qq);
			const double h = std::max(1e-6, 1e-4 * (hi[a] - lo[a]));
			qq[a] += h;
			for (size_t k = 0; k < n; ++k)
				J[k * P + a] = (model(qq, u[k], v[k]) - y[k] - r[k]) / h;
		}
		double g[P] = {0};
		for (int a = 0; a < P; ++a)
			for (int b = 0; b < P; ++b)
				JtJ[a][b] = 0;
		for (size_t k = 0; k < n; ++k)
			for (int a = 0; a < P; ++a)
			{
				g[a] += w[k] * J[k * P + a] * r[k];
				for (int b = a; b < P; ++b)
					JtJ[a][b] += w[k] * J[k * P + a] * J[k * P + b];
			}
		for (int a = 0; a < P; ++a)
			for (int b = 0; b < a; ++b)
				JtJ[a][b] = JtJ[b][a];
		bool improved = false;
		for (int tries = 0; tries < 8 && !improved; ++tries)
		{
			// solve (JtJ + lambda diag) d = -g (Gauss elimination)
			double M[P][P + 1];
			for (int a = 0; a < P; ++a)
			{
				for (int b = 0; b < P; ++b)
					M[a][b] = JtJ[a][b] + (a == b ? lambda * (JtJ[a][a] + 1e-9) : 0);
				M[a][P] = -g[a];
			}
			bool singular = false;
			for (int c = 0; c < P && !singular; ++c)
			{
				int piv = c;
				for (int rr = c + 1; rr < P; ++rr)
					if (std::fabs(M[rr][c]) > std::fabs(M[piv][c]))
						piv = rr;
				if (std::fabs(M[piv][c]) < 1e-18)
				{
					singular = true;
					break;
				}
				for (int k = 0; k <= P; ++k)
					std::swap(M[c][k], M[piv][k]);
				for (int rr = 0; rr < P; ++rr)
					if (rr != c)
					{
						const double f = M[rr][c] / M[c][c];
						for (int k = c; k <= P; ++k)
							M[rr][k] -= f * M[c][k];
					}
			}
			if (singular)
				return false;
			double qn[P];
			for (int a = 0; a < P; ++a)
				qn[a] = std::min(hi[a], std::max(lo[a], q[a] + M[a][P] / M[a][a]));
			std::vector<double> rn(n);
			const double cn = residuals(qn, rn);
			if (cn < cost)
			{
				std::copy(qn, qn + P, q);
				r.swap(rn);
				const double rel = (cost - cn) / std::max(cost, 1e-12);
				cost = cn;
				lambda = std::max(1e-7, lambda * 0.3);
				improved = true;
				if (rel < 1e-9)
					it = 1000;
			}
			else
				lambda *= 10;
		}
		if (!improved)
			break;
	}
	// covariance of x0, y0 from the (weighted) normal matrix
	double s2 = 0;
	for (size_t k = 0; k < n; ++k)
		s2 += r[k] * r[k];
	s2 /= double(std::max<size_t>(1, n - P));
	// invert the 2x2 block via the full inverse (Gauss-Jordan)
	double M[P][2 * P];
	for (int a = 0; a < P; ++a)
		for (int b = 0; b < 2 * P; ++b)
			M[a][b] = b < P ? JtJ[a][b] : (b - P == a ? 1.0 : 0.0);
	for (int c = 0; c < P; ++c)
	{
		int piv = c;
		for (int rr = c + 1; rr < P; ++rr)
			if (std::fabs(M[rr][c]) > std::fabs(M[piv][c]))
				piv = rr;
		if (std::fabs(M[piv][c]) < 1e-18)
		{
			sig = 0;
			return true;
		}
		for (int k = 0; k < 2 * P; ++k)
			std::swap(M[c][k], M[piv][k]);
		const double d = M[c][c];
		for (int k = 0; k < 2 * P; ++k)
			M[c][k] /= d;
		for (int rr = 0; rr < P; ++rr)
			if (rr != c)
			{
				const double f = M[rr][c];
				for (int k = 0; k < 2 * P; ++k)
					M[rr][k] -= f * M[c][k];
			}
	}
	sig = std::sqrt(std::max(0.0, s2 * 0.5 * (M[0][P] + M[1][P + 1])));
	return true;
}
bool refineChecker(const std::vector<double>& u, const std::vector<double>& v, const std::vector<double>& y, double q[8], double& sig)
{
	const double lo[8] = {-1, -1, -10, 0.03, -50, -50, -50, 0.002}, hi[8] = {1, 1, 10, 0.4, 50, 50, 50, 0.05};
	return lmFit<8>([](const double* qq, double uu, double vv) { return checkerModel(qq, uu, vv); }, u, v, y, q, lo, hi, sig);
}

//! bright disk of diameter d (fixed): params x0 y0 a(background) b(mark) sig
bool refineMark(const std::vector<double>& u, const std::vector<double>& v, const std::vector<double>& y, double d, double q[5], double& sig)
{
	const double lo[5] = {-1, -1, -50, -50, 0.002}, hi[5] = {1, 1, 50, 50, 0.03};
	const double r = 0.5 * d;
	return lmFit<5>(
	    [r](const double* qq, double uu, double vv) {
		    const double dd = std::hypot(uu - qq[0], vv - qq[1]);
		    return qq[2] + (qq[3] - qq[2]) * 0.5 * (1 + smoothStep(r - dd, qq[4]));
	    },
	    u, v, y, q, lo, hi, sig);
}

} // namespace

std::vector<int> splitPasses(const double* time, size_t n, int& passes, int minPts)
{
	std::vector<int> lab(n, 0);
	passes = n ? 1 : 0;
	if (!time || n < 2)
		return lab;
	std::vector<size_t> o(n);
	std::iota(o.begin(), o.end(), size_t(0));
	std::sort(o.begin(), o.end(), [&](size_t a, size_t b) { return time[a] < time[b]; });
	std::vector<double> d;
	for (size_t k = 1; k < n; ++k)
	{
		const double dt = time[o[k]] - time[o[k - 1]];
		if (dt > 0)
			d.push_back(dt);
	}
	if (d.empty())
		return lab;
	const double gap = 300.0 * median(d);
	int cur = 0, acc = 0;
	for (size_t k = 0; k < n; ++k)
	{
		if (k > 0 && time[o[k]] - time[o[k - 1]] > gap && acc >= minPts)
			++cur, acc = 0;
		lab[o[k]] = cur;
		++acc;
	}
	// the last pass too small: joins the previous one
	if (cur > 0 && acc < minPts)
	{
		for (size_t k = 0; k < n; ++k)
			if (lab[k] == cur)
				lab[k] = cur - 1;
		--cur;
	}
	passes = cur + 1;
	return lab;
}

bool surfaceHeight(const Points& pts, double x, double y, double radius, double& z, double& rms, int& count)
{
	std::vector<size_t> idx;
	std::vector<double> zs;
	for (size_t i = 0; i < pts.n; ++i)
	{
		const double dx = pts.xyz[3 * i] - x, dy = pts.xyz[3 * i + 1] - y;
		if (dx * dx + dy * dy <= radius * radius)
			idx.push_back(i), zs.push_back(pts.xyz[3 * i + 2]);
	}
	if (idx.size() < 10)
		return false;
	// the surface: points near the median height (no objects above / reflections below)
	const double zm = median(zs);
	std::vector<size_t> in;
	for (size_t k = 0; k < idx.size(); ++k)
		if (std::fabs(zs[k] - zm) < 0.05)
			in.push_back(idx[k]);
	Plane P;
	if (!fitPlane(pts.xyz, in, P) || std::fabs(P.n[2]) < 0.2)
		return false;
	for (int pass = 0; pass < 2; ++pass)
	{
		std::vector<double> res;
		for (size_t i : in)
			res.push_back(std::fabs(P.dist(pts.xyz + 3 * i)));
		const double s = std::max(0.004, 3.0 * 1.4826 * median(res));
		std::vector<size_t> keep;
		for (size_t k = 0; k < in.size(); ++k)
			if (res[k] < s)
				keep.push_back(in[k]);
		if (keep.size() < 10 || !fitPlane(pts.xyz, keep, P))
			break;
		in.swap(keep);
	}
	z = P.c[2] - (P.n[0] * (x - P.c[0]) + P.n[1] * (y - P.c[1])) / P.n[2];
	double s2 = 0;
	for (size_t i : in)
		s2 += P.dist(pts.xyz + 3 * i) * P.dist(pts.xyz + 3 * i);
	rms = std::sqrt(s2 / double(in.size()));
	count = int(in.size());
	return true;
}

Detection detect(const Points& pts, Target type, const double seed[3], const Params& p)
{
	Detection D;
	if (type == TARGET_SURFACE || type == TARGET_MANUAL)
	{
		double z = 0, rms = 0;
		int cnt = 0;
		if (!surfaceHeight(pts, seed[0], seed[1], p.surfaceRadius, z, rms, cnt))
		{
			D.message = "málo bodov povrchu";
			return D;
		}
		D.ok = true;
		D.c[0] = seed[0], D.c[1] = seed[1], D.c[2] = type == TARGET_SURFACE ? z : seed[2];
		D.planeRms = rms, D.points = cnt;
		return D;
	}
	if (!pts.intensity)
	{
		D.message = "mračno nemá intenzitu";
		return D;
	}
	// ---- 1. the plane of the target
	Plane P;
	std::vector<size_t> near;
	double rms = 0;
	const double R = p.searchRadius + 0.2;
	if (!robustPlane(pts.xyz, pts.n, seed, std::min(0.35, R), P, rms, near))
	{
		D.message = "nenašla sa rovina terča";
		return D;
	}
	// in-plane axes: horizontal target -> e1 along X; vertical -> e1 horizontal, e2 up
	double e1[3], e2[3];
	if (std::fabs(P.n[2]) > 0.7)
	{
		const double d = P.n[0];
		e1[0] = 1 - d * P.n[0], e1[1] = -d * P.n[1], e1[2] = -d * P.n[2];
	}
	else
		e1[0] = -P.n[1], e1[1] = P.n[0], e1[2] = 0;
	const double L1 = std::sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
	for (double& v : e1)
		v /= L1;
	e2[0] = P.n[1] * e1[2] - P.n[2] * e1[1], e2[1] = P.n[2] * e1[0] - P.n[0] * e1[2], e2[2] = P.n[0] * e1[1] - P.n[1] * e1[0];
	// origin: the seed projected on the plane
	const double sd = P.dist(seed);
	const double O[3] = {seed[0] - sd * P.n[0], seed[1] - sd * P.n[1], seed[2] - sd * P.n[2]};
	const double tol = std::max(0.012, 3 * rms);
	std::vector<size_t> idx;
	std::vector<double> u, v;
	for (size_t i = 0; i < pts.n; ++i)
	{
		const double* X = pts.xyz + 3 * i;
		if (std::fabs(P.dist(X)) > tol)
			continue;
		const double d[3] = {X[0] - O[0], X[1] - O[1], X[2] - O[2]};
		const double a = d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2], b = d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2];
		if (std::fabs(a) > R || std::fabs(b) > R)
			continue;
		idx.push_back(i), u.push_back(a), v.push_back(b);
	}
	D.points = int(idx.size());
	D.planeRms = rms;
	for (int d = 0; d < 3; ++d)
		D.normal[d] = P.n[d], D.origin[d] = O[d], D.e1[d] = e1[d], D.e2[d] = e2[d];
	if (int(idx.size()) < p.minPoints)
	{
		D.message = "málo bodov na terči";
		return D;
	}
	// ---- 2. intensity normalised per scanner pass, raster
	const std::vector<double> val = normalise(pts, idx, D.passes);
	int N = 0;
	std::vector<double> img, wsum;
	raster(u, v, val, R, p.cell, p.cell, N, img, wsum);
	D.imgN = N, D.imgCell = p.cell;
	D.img.assign(img.begin(), img.end());
	auto toPix = [&](double a, double b, double& i, double& j) { i = (a + R) / p.cell - 0.5, j = (b + R) / p.cell - 0.5; };
	const int searchPix = int(p.searchRadius / p.cell);
	const int c0 = N / 2;

	if (type == TARGET_CHECKER)
	{
		// ---- 3. rotated template: half sizes 4..20 cm, angles 0..85
		double best = -1, bu = 0, bv = 0, bs = 0, bth = 0, bsign = 1;
		// square side 4..30 cm; score = correlation x sqrt(template area) (evidence: a small template fits
		// noise easily), slightly lower farther from the given coordinate
		std::vector<double> sizes = {0.075, 0.1, 0.125, 0.15, 0.2, 0.25, 0.3};
		if (p.checkerSquare > 0)
			sizes = {p.checkerSquare};
		double bestNcc = 0;
		for (double s : sizes)
			for (int deg = 0; deg < 90; deg += 5)
			{
				const double th = deg * kPi / 180, ct = std::cos(th), st = std::sin(th);
				const int h = int(std::ceil(s * 1.42 / p.cell));
				std::vector<int> ki, kj;
				std::vector<double> kt;
				for (int j = -h; j <= h; ++j)
					for (int i = -h; i <= h; ++i)
					{
						const double x = i * p.cell, y = j * p.cell, A = ct * x + st * y, B = -st * x + ct * y;
						if (std::fabs(A) >= s || std::fabs(B) >= s)
							continue;
						const double t = (A > 0 ? 1 : -1) * (B > 0 ? 1 : -1);
						ki.push_back(i), kj.push_back(j), kt.push_back(t);
					}
				const double nk = double(kt.size());
				for (int cj = c0 - searchPix; cj <= c0 + searchPix; ++cj)
					for (int ci = c0 - searchPix; ci <= c0 + searchPix; ++ci)
					{
						double st_ = 0, s1 = 0, s2 = 0, cover = 0;
						for (size_t k = 0; k < kt.size(); ++k)
						{
							const int i = ci + ki[k], j = cj + kj[k];
							if (i < 0 || j < 0 || i >= N || j >= N)
								continue;
							const double x = img[size_t(j) * N + i];
							st_ += kt[k] * x, s1 += x, s2 += x * x;
							cover += wsum[size_t(j) * N + i] > 0.05;
						}
						if (cover < 0.7 * nk)
							continue;
						const double m = s1 / nk, var = s2 / nk - m * m;
						if (var <= 1e-9)
							continue;
						const double ncc = st_ / (nk * std::sqrt(var));
						const double dist = std::hypot(ci - c0, cj - c0) / std::max(1, searchPix);
						const double score = std::fabs(ncc) * (1.0 - 0.15 * dist);
						if (score > best)
							best = score, bestNcc = std::fabs(ncc), bu = (ci + 0.5) * p.cell - R, bv = (cj + 0.5) * p.cell - R, bs = s, bth = th,
							bsign = ncc > 0 ? 1 : -1;
					}
			}
		if (best < 0)
		{
			D.message = "šachovnica sa nenašla";
			return D;
		}
		// ---- 4. model fit on the points near the candidate
		std::vector<double> uu, vv, yy;
		const double rr = std::min(R, bs * 2.2 + 0.05);
		std::vector<double> bg;
		for (size_t k = 0; k < u.size(); ++k)
			if (std::fabs(u[k] - bu) < rr && std::fabs(v[k] - bv) < rr)
				uu.push_back(u[k]), vv.push_back(v[k]), yy.push_back(val[k]), bg.push_back(val[k]);
		double q[8] = {bu, bv, bth, bs, median(bg), 2.0 * bsign, median(bg), 0.01};
		double sig = 0;
		if (!refineChecker(uu, vv, yy, q, sig))
		{
			D.message = "fit modelu zlyhal";
			return D;
		}
		const double du = q[0], dv = q[1];
		if (std::hypot(du - bu, dv - bv) > 0.08 || q[3] < 0.035 || q[3] > 0.35 || std::fabs(q[5]) < 0.3)
		{
			D.message = "nejednoznačný terč (skontroluj ručne)";
		}
		else
			D.ok = true;
		for (int d = 0; d < 3; ++d)
			D.c[d] = O[d] + du * e1[d] + dv * e2[d];
		D.sigma = sig;
		D.score = bestNcc;
		D.size = q[3];
		double ang = std::fmod(q[2] * 180 / kPi, 90.0);
		if (ang < 0)
			ang += 90;
		D.angle = ang;
		toPix(du, dv, D.imgCentre[0], D.imgCentre[1]);
		return D;
	}

	// ---- TARGET_MARK: bright blob of the expected size
	std::vector<double> inside;
	for (int j = 0; j < N; ++j)
		for (int i = 0; i < N; ++i)
			if (std::hypot(i - c0, j - c0) <= searchPix && wsum[size_t(j) * N + i] > 0.05)
				inside.push_back(img[size_t(j) * N + i]);
	if (inside.size() < 20)
	{
		D.message = "málo bodov";
		return D;
	}
	// threshold: halfway between the median and the 99th percentile (bright mark on a darker surface)
	std::vector<double> sorted = inside;
	std::sort(sorted.begin(), sorted.end());
	const double med = sorted[sorted.size() / 2], hiv = sorted[size_t(0.99 * double(sorted.size() - 1))];
	const double thr = 0.5 * (med + hiv);
	// connected components above the threshold
	std::vector<int> comp(size_t(N) * N, -1);
	const double want = p.markSize * p.markSize / (p.cell * p.cell);
	double bestScore = -1, bx = 0, by = 0;
	int ncomp = 0;
	for (int j = 0; j < N; ++j)
		for (int i = 0; i < N; ++i)
		{
			const size_t k0 = size_t(j) * N + i;
			if (comp[k0] >= 0 || img[k0] < thr || wsum[k0] < 0.05)
				continue;
			std::vector<size_t> stack{k0}, members;
			comp[k0] = ncomp;
			while (!stack.empty())
			{
				const size_t k = stack.back();
				stack.pop_back();
				members.push_back(k);
				const int ki = int(k % size_t(N)), kj = int(k / size_t(N));
				const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
				for (const auto& o : nb)
				{
					const int ii = ki + o[0], jj = kj + o[1];
					if (ii < 0 || jj < 0 || ii >= N || jj >= N)
						continue;
					const size_t kk = size_t(jj) * N + ii;
					if (comp[kk] < 0 && img[kk] >= thr && wsum[kk] > 0.05)
						comp[kk] = ncomp, stack.push_back(kk);
				}
			}
			++ncomp;
			double sw = 0, sx = 0, sy = 0;
			for (size_t k : members)
			{
				const double w = img[k] - thr;
				sw += w, sx += w * double(k % size_t(N)), sy += w * double(k / size_t(N));
			}
			if (sw <= 0)
				continue;
			const double cx = sx / sw, cy = sy / sw;
			if (std::hypot(cx - c0, cy - c0) > searchPix)
				continue;
			const double area = double(members.size());
			const double ratio = area / want;
			if (ratio < 0.25 || ratio > 4)
				continue;
			// closer to the expected size and to the given coordinate = better
			const double score = -std::fabs(std::log(ratio)) - 0.5 * std::hypot(cx - c0, cy - c0) / std::max(1, searchPix);
			if (score > bestScore || bestScore == -1)
				bestScore = score, bx = cx, by = cy;
		}
	if (bestScore == -1)
	{
		D.message = "svetlá značka sa nenašla";
		return D;
	}
	// refine on the points: centroid of the bright points (above the threshold) near the blob,
	// re-centred twice (the window follows the mark)
	double du = (bx + 0.5) * p.cell - R, dv = (by + 0.5) * p.cell - R;
	int cnt = 0;
	for (int it = 0; it < 3; ++it)
	{
		double su = 0, sv = 0;
		cnt = 0;
		for (size_t k = 0; k < u.size(); ++k)
			if (std::hypot(u[k] - du, v[k] - dv) < 0.75 * p.markSize && val[k] > thr)
				su += u[k], sv += v[k], ++cnt;
		if (cnt < 3)
			break;
		du = su / cnt, dv = sv / cnt;
	}
	// model fit of a bright disk (a square foil is close enough to a disk of the same size)
	{
		std::vector<double> uu, vv, yy;
		for (size_t k = 0; k < u.size(); ++k)
			if (std::hypot(u[k] - du, v[k] - dv) < 1.5 * p.markSize)
				uu.push_back(u[k]), vv.push_back(v[k]), yy.push_back(val[k]);
		double q[5] = {du, dv, med, hiv, 0.005};
		double sig = 0;
		if (uu.size() > 20 && (refineMark(uu, vv, yy, p.markSize, q, sig)) && std::hypot(q[0] - du, q[1] - dv) < 0.5 * p.markSize && q[3] > q[2])
			du = q[0], dv = q[1], D.sigma = sig;
	}
	for (int d = 0; d < 3; ++d)
		D.c[d] = O[d] + du * e1[d] + dv * e2[d];
	D.ok = cnt >= 8;
	if (!D.ok)
		D.message = "málo bodov na značke";
	if (D.sigma <= 0)
		D.sigma = p.cell / std::sqrt(std::max(1, cnt));
	D.size = p.markSize;
	D.score = (hiv - med);
	toPix(du, dv, D.imgCentre[0], D.imgCentre[1]);
	return D;
}
} // namespace gcp
