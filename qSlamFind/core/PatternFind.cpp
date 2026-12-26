#include "PatternFind.h"

#include "Parallel.h"
#include "SymEigen3.h"

#include <set>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <condition_variable>
#include <mutex>
#include <unordered_map>

namespace patfind
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

//! the points by square cells (indices of the points sorted by cell, 4 bytes per point)
struct Cells
{
	double x0 = 0, y0 = 0, size = 1;
	int nx = 0, ny = 0;
	std::vector<size_t> start;
	std::vector<uint32_t> index;

	template <class F>
	void forBox(double ax, double ay, double bx, double by, F&& f) const
	{
		if (nx == 0)
			return;
		const int i0 = std::max(0, int(std::floor((ax - x0) / size))), i1 = std::min(nx - 1, int(std::floor((bx - x0) / size)));
		const int j0 = std::max(0, int(std::floor((ay - y0) / size))), j1 = std::min(ny - 1, int(std::floor((by - y0) / size)));
		for (int j = j0; j <= j1; ++j)
			for (int i = i0; i <= i1; ++i)
			{
				const size_t c = size_t(j) * size_t(nx) + size_t(i);
				f(&index[0] + start[c], start[c + 1] - start[c]);
			}
	}
};

//! filled / empty voxels: bits in blocks of 32^3, only blocks with points take memory
struct Bits
{
	static constexpr int B = 32;
	double o[3] = {0, 0, 0}, r = 0.05;
	int nx = 0, ny = 0, nz = 0; //!< blocks
	std::vector<int32_t> column; //!< nx * ny -> number of the column or -1
	std::vector<int32_t> block;  //!< column * nz -> number of the block or -1
	std::vector<uint32_t> bits;  //!< block * 1024

	const uint32_t* blockOf(int bx, int by, int bz) const
	{
		if (unsigned(bx) >= unsigned(nx) || unsigned(by) >= unsigned(ny) || unsigned(bz) >= unsigned(nz))
			return nullptr;
		const int32_t c = column[size_t(by) * size_t(nx) + size_t(bx)];
		if (c < 0)
			return nullptr;
		const int32_t b = block[size_t(c) * size_t(nz) + size_t(bz)];
		return b < 0 ? nullptr : &bits[size_t(b) * 1024];
	}
	bool get(int x, int y, int z) const
	{
		const uint32_t* b = blockOf(x >> 5, y >> 5, z >> 5);
		return b && (b[((z & 31) << 5) | (y & 31)] >> (x & 31)) & 1u;
	}
	int cx(double v) const { return int(std::floor((v - o[0]) / r)); }
	int cy(double v) const { return int(std::floor((v - o[1]) / r)); }
	int cz(double v) const { return int(std::floor((v - o[2]) / r)); }
};

template <class T>
void orBits(T& word, uint32_t v)
{
	// several threads write into the same words
	reinterpret_cast<std::atomic<uint32_t>&>(word).fetch_or(v, std::memory_order_relaxed);
}

struct P3
{
	float x, y, z;
};

//! nearest point among a few thousand: cells as large as the search distance over their box
struct Near
{
	double cell = 0.05;
	double o[3] = {0, 0, 0};
	int n[3] = {0, 0, 0};
	std::vector<uint32_t> start;
	std::vector<P3> pts;
	static int64_t key(int x, int y, int z) { return (int64_t(x & 0x1fffff) << 42) | (int64_t(y & 0x1fffff) << 21) | int64_t(z & 0x1fffff); }
	void build(const std::vector<P3>& p, double c)
	{
		cell = c;
		n[0] = n[1] = n[2] = 0;
		pts.resize(p.size());
		if (p.empty())
			return;
		float a[3] = {p[0].x, p[0].y, p[0].z}, b[3] = {p[0].x, p[0].y, p[0].z};
		for (const P3& q : p)
		{
			a[0] = std::min(a[0], q.x), a[1] = std::min(a[1], q.y), a[2] = std::min(a[2], q.z);
			b[0] = std::max(b[0], q.x), b[1] = std::max(b[1], q.y), b[2] = std::max(b[2], q.z);
		}
		for (int k = 0; k < 3; ++k)
			o[k] = a[k], n[k] = int((b[k] - a[k]) / c) + 1;
		start.assign(size_t(n[0]) * size_t(n[1]) * size_t(n[2]) + 1, 0);
		// never past the last cell: the size above and the place here may round differently
		auto along = [&](double v, int k) { return size_t(std::max(0, std::min(n[k] - 1, int((v - o[k]) / cell)))); };
		auto at = [&](const P3& q) { return (along(q.z, 2) * size_t(n[1]) + along(q.y, 1)) * size_t(n[0]) + along(q.x, 0); };
		for (const P3& q : p)
			++start[at(q) + 1];
		for (size_t k = 1; k < start.size(); ++k)
			start[k] += start[k - 1];
		for (const P3& q : p)
			pts[start[at(q)]++] = q;
		for (size_t k = start.size() - 1; k > 0; --k)
			start[k] = start[k - 1];
		start[0] = 0;
	}
	//! the points in the cells around a place
	std::vector<P3> around(const P3& q) const
	{
		std::vector<P3> r;
		const int c[3] = {int((q.x - o[0]) / cell), int((q.y - o[1]) / cell), int((q.z - o[2]) / cell)};
		for (int z = std::max(0, c[2] - 1); z <= std::min(n[2] - 1, c[2] + 1); ++z)
			for (int y = std::max(0, c[1] - 1); y <= std::min(n[1] - 1, c[1] + 1); ++y)
				for (int x = std::max(0, c[0] - 1); x <= std::min(n[0] - 1, c[0] + 1); ++x)
				{
					const size_t k = (size_t(z) * size_t(n[1]) + size_t(y)) * size_t(n[0]) + size_t(x);
					r.insert(r.end(), pts.begin() + std::ptrdiff_t(start[k]), pts.begin() + std::ptrdiff_t(start[k + 1]));
				}
		return r;
	}
	//! squared distance (cell^2 when nothing is closer)
	double nearest(double x, double y, double z, P3& out) const
	{
		const int cx = int(std::floor((x - o[0]) / cell)), cy = int(std::floor((y - o[1]) / cell)), cz = int(std::floor((z - o[2]) / cell));
		double best = cell * cell;
		const int x0 = std::max(0, cx - 1), x1 = std::min(n[0] - 1, cx + 1);
		if (x0 > x1)
			return best;
		for (int k = std::max(0, cz - 1); k <= std::min(n[2] - 1, cz + 1); ++k)
			for (int j = std::max(0, cy - 1); j <= std::min(n[1] - 1, cy + 1); ++j)
			{
				const size_t row = (size_t(k) * size_t(n[1]) + size_t(j)) * size_t(n[0]);
				for (uint32_t i = start[row + size_t(x0)]; i < start[row + size_t(x1) + 1]; ++i)
				{
					const P3& q = pts[i];
					const double dx = q.x - x, dy = q.y - y, dz = q.z - z, d2 = dx * dx + dy * dy + dz * dz;
					if (d2 < best)
						best = d2, out = q;
				}
			}
		return best;
	}
};

//! one point per small cube (its first one), in the order of the cubes
std::vector<P3> thin(const std::vector<P3>& p, double s)
{
	Near g;
	std::vector<P3> out;
	if (p.empty())
		return out;
	g.build(p, s);
	for (size_t k = 0; k + 1 < g.start.size(); ++k)
		if (g.start[k + 1] > g.start[k])
			out.push_back(g.pts[g.start[k]]);
	return out;
}

//! the order in which every next element is as far as possible from the previous ones
template <class D>
std::vector<int> spreadOrder(int n, int want, int first, D dist)
{
	std::vector<int> order;
	std::vector<double> d(size_t(n), 1e300);
	int cur = first;
	while (int(order.size()) < std::min(n, want))
	{
		order.push_back(cur);
		int next = -1;
		double far = -1;
		for (int i = 0; i < n; ++i)
		{
			d[size_t(i)] = std::min(d[size_t(i)], dist(i, cur));
			if (d[size_t(i)] > far)
				far = d[size_t(i)], next = i;
		}
		if (far <= 0)
			break;
		cur = next;
	}
	return order;
}

//! the densest vertical column of an object (its pole, if it has one)
void poleAxis(const std::vector<P3>& pts, double& ax, double& ay)
{
	std::unordered_map<int64_t, int> col;
	int cnt = 0;
	for (const P3& v : pts)
	{
		const int64_t k = Near::key(int(std::floor(v.x / 0.1)), int(std::floor(v.y / 0.1)), 0);
		if (++col[k] > cnt)
			cnt = col[k], ax = (std::floor(v.x / 0.1) + 0.5) * 0.1, ay = (std::floor(v.y / 0.1) + 0.5) * 0.1;
	}
	for (int it = 0; it < 5; ++it)
	{
		double sx = 0, sy = 0, w = 0;
		for (const P3& v : pts)
			if (std::hypot(v.x - ax, v.y - ay) < 0.2)
				sx += v.x, sy += v.y, w += 1;
		if (w > 0)
			ax = sx / w, ay = sy / w;
	}
}

using P2 = std::array<double, 2>;

//! the smallest rectangle around points (1 % of them may stay outside on every side)
struct Rect
{
	double x = 0, y = 0, dir = 0, length = 0, width = 0; //!< dir = direction of the length
	bool round = false;                                  //!< the size is the same in all directions
	double filled = 0;                                   //!< share of the rectangle covered
};
Rect rectangleOf(const std::vector<P2>& p)
{
	Rect R;
	if (p.empty())
		return R;
	const size_t step = std::max<size_t>(1, p.size() / 3000);
	double least = 1e300, most = 0;
	std::vector<double> u, v;
	double around = 0;
	for (int k = 0; k < 90 + 19; ++k)
	{
		// every degree, then tenths of a degree around the best one
		if (k == 90)
			around = R.dir;
		const double a = k < 90 ? k * kPi / 180 : around + (k - 99) * 0.1 * kPi / 180, c = std::cos(a), s = std::sin(a);
		u.clear(), v.clear();
		for (size_t i = 0; i < p.size(); i += step)
			u.push_back(c * p[i][0] + s * p[i][1]), v.push_back(-s * p[i][0] + c * p[i][1]);
		const size_t cut = u.size() / 100;
		auto span = [cut](std::vector<double>& w, double& lo, double& hi) {
			std::nth_element(w.begin(), w.begin() + std::ptrdiff_t(cut), w.end());
			lo = w[cut];
			std::nth_element(w.begin(), w.end() - 1 - std::ptrdiff_t(cut), w.end());
			hi = w[w.size() - 1 - cut];
		};
		double u0, u1, v0, v1;
		span(u, u0, u1), span(v, v0, v1);
		const double area = (u1 - u0) * (v1 - v0);
		most = std::max(most, area);
		if (area < least)
		{
			least = area;
			const double mu = 0.5 * (u0 + u1), mv = 0.5 * (v0 + v1);
			R.x = c * mu - s * mv, R.y = s * mu + c * mv, R.dir = a, R.length = u1 - u0, R.width = v1 - v0;
		}
	}
	if (R.width > R.length)
		std::swap(R.width, R.length), R.dir += kPi / 2;
	R.round = most < 1.3 * least && R.width > 0.8 * R.length;
	return R;
}

//! circle through points seen only from one side; false when they do not lie on one
bool circleOf(const std::vector<P2>& p, double& x, double& y, double& r)
{
	if (p.size() < 12)
		return false;
	double mx = 0, my = 0;
	for (const P2& q : p)
		mx += q[0], my += q[1];
	mx /= double(p.size()), my /= double(p.size());
	std::vector<char> use(p.size(), 1);
	for (int pass = 0; pass < 3; ++pass)
	{
		double uu = 0, vv = 0, uv = 0, uz = 0, vz = 0, z = 0, su = 0, sv = 0, n = 0;
		for (size_t i = 0; i < p.size(); ++i)
			if (use[i])
			{
				const double u = p[i][0] - mx, v = p[i][1] - my, q = u * u + v * v;
				uu += u * u, vv += v * v, uv += u * v, uz += u * q, vz += v * q, z += q, su += u, sv += v, n += 1;
			}
		if (n < 12)
			return false;
		// u, v centred again (points were left out)
		uz -= su * z / n, vz -= sv * z / n, uu -= su * su / n, vv -= sv * sv / n, uv -= su * sv / n;
		const double det = uu * vv - uv * uv;
		if (det < 1e-9 * (uu + vv) * (uu + vv))
			return false;
		const double a = 0.5 * (uz * vv - vz * uv) / det, b = 0.5 * (vz * uu - uz * uv) / det;
		const double r2 = z / n - 2 * (a * su + b * sv) / n + a * a + b * b;
		if (!(r2 > 0))
			return false;
		r = std::sqrt(r2), x = mx + a, y = my + b;
		double rms = 0;
		for (size_t i = 0; i < p.size(); ++i)
			if (use[i])
				rms += std::pow(std::hypot(p[i][0] - x, p[i][1] - y) - r, 2);
		rms = std::sqrt(rms / n);
		if (pass == 2)
			return rms < std::max(0.012, 0.12 * r);
		for (size_t i = 0; i < p.size(); ++i)
			use[i] = std::fabs(std::hypot(p[i][0] - x, p[i][1] - y) - r) < std::max(0.008, 2 * rms);
	}
	return false;
}

struct Plane
{
	double a = 0, b = 0, c = 0; //!< z = a (x - cx) + b (y - cy) + c
	bool ok = false;
};
} // namespace

void Region::setBox(double l, double w, double d)
{
	box = true, length = l, width = w, dir = d, radius = 0.5 * std::hypot(l, w);
}

double Region::beyond(double dx, double dy) const
{
	if (!box)
		return std::hypot(dx, dy) - radius;
	const double c = std::cos(dir), s = std::sin(dir);
	return std::max(std::fabs(c * dx + s * dy) - 0.5 * length, std::fabs(-s * dx + c * dy) - 0.5 * width);
}

namespace
{
//! width of the surroundings that belong to a pattern
double rimOf(const Region& R)
{
	return R.box ? std::max({0.05, std::min(0.3, 0.5 * std::min(R.length, R.width)), 0.15 * R.radius}) : 0.25 * R.radius;
}
} // namespace

namespace
{
//! corners of a plate in its own plane (to the side, up)
std::vector<P2> corners(const Plate& q)
{
	const double w = 0.5 * q.width, h = 0.5 * q.height, c = std::cos(q.turn), s = std::sin(q.turn);
	if (q.shape == PLATE_CIRCLE)
	{
		std::vector<P2> L;
		for (int k = 0; k < 48; ++k)
			L.push_back({w * std::cos(2 * kPi * k / 48), h * std::sin(2 * kPi * k / 48)});
		return L;
	}
	if (q.shape == PLATE_TRIANGLE_UP)
		return {{-w, -h}, {w, -h}, {0, h}};
	if (q.shape == PLATE_TRIANGLE_DOWN)
		return {{-w, h}, {w, h}, {0, -h}};
	return {{-w * c + h * s, -w * s - h * c}, {w * c + h * s, w * s - h * c}, {w * c - h * s, w * s + h * c}, {-w * c - h * s, -w * s + h * c}};
}

//! the vertical plates of an object (its points relative to its bottom), without the pole they are fixed to
std::vector<Plate> platesOf(std::vector<P3> pts, double height)
{
	std::vector<Plate> out;
	if (pts.size() < 60 || height < 0.1)
		return out;
	// pixels that the points fill
	double cell = 0.02;
	{
		Near f;
		f.build(pts, 0.1);
		std::vector<double> d;
		for (size_t k = 0; k < pts.size(); k += std::max<size_t>(1, pts.size() / 300))
		{
			double best = 0.01;
			for (const P3& q : f.around(pts[k]))
			{
				const double e = std::pow(q.x - pts[k].x, 2) + std::pow(q.y - pts[k].y, 2) + std::pow(q.z - pts[k].z, 2);
				if (e > 0 && e < best)
					best = e;
			}
			d.push_back(std::sqrt(best));
		}
		std::nth_element(d.begin(), d.begin() + std::ptrdiff_t(d.size() / 2), d.end());
		cell = std::max(0.02, std::min(0.06, 2 * d[d.size() / 2]));
	}
	for (int round = 0; round < 3 && pts.size() > 60; ++round)
	{
		// the vertical plane with the most points
		double best = 0, bestA = 0, bestD = 0;
		auto attempt = [&](double a) {
			const double c = std::cos(a), s = std::sin(a);
			std::unordered_map<int, int> bin;
			for (const P3& q : pts)
				++bin[int(std::floor((c * q.x + s * q.y) / 0.01))];
			for (const auto& b : bin)
			{
				int n = b.second;
				for (int k : {-1, 1})
				{
					const auto it = bin.find(b.first + k);
					n += it != bin.end() ? it->second : 0;
				}
				if (n > best)
					best = n, bestA = a, bestD = (b.first + 0.5) * 0.01;
			}
		};
		for (int k = 0; k < 60; ++k)
			attempt(k * kPi / 60);
		const double around = bestA;
		for (int k = -5; k <= 5; ++k)
			attempt(around + k * kPi / 600);
		const double c = std::cos(bestA), s = std::sin(bestA);
		std::vector<P2> on; // to the side (along (-s, c)), up
		std::vector<P3> rest;
		for (const P3& q : pts)
			if (std::fabs(c * q.x + s * q.y - bestD) < 0.025)
				on.push_back({-s * q.x + c * q.y, q.z});
			else
				rest.push_back(q);
		if (on.size() < 40)
			break;
		double lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9};
		for (const P2& q : on)
			for (size_t k = 0; k < 2; ++k)
				lo[k] = std::min(lo[k], q[k]), hi[k] = std::max(hi[k], q[k]);
		const int pad = 8, W = int((hi[0] - lo[0]) / cell) + 1 + 2 * pad, H = int((hi[1] - lo[1]) / cell) + 1 + 2 * pad;
		auto pixel = [&](const P2& q) { return size_t(int((q[1] - lo[1]) / cell) + pad) * size_t(W) + size_t(int((q[0] - lo[0]) / cell) + pad); };
		std::vector<uint8_t> f(size_t(W) * size_t(H), 0);
		for (const P2& q : on)
			f[pixel(q)] = 1;
		// k x k window: grown (any) or shrunk (all)
		auto window = [&](const std::vector<uint8_t>& a, int from, int to, bool any) {
			std::vector<uint8_t> t(a.size(), 0), b(a.size(), 0);
			for (int pass = 0; pass < 2; ++pass)
				for (int y = pad / 2; y < H - pad / 2; ++y)
					for (int x = pad / 2; x < W - pad / 2; ++x)
					{
						bool v = !any;
						for (int k = from; k <= to; ++k)
						{
							const int i = pass ? x : x + k, j = pass ? y + k : y;
							const bool o = i >= 0 && j >= 0 && i < W && j < H && (pass ? t : a)[size_t(j) * size_t(W) + size_t(i)];
							v = any ? v || o : v && o;
						}
						(pass ? b : t)[size_t(y) * size_t(W) + size_t(x)] = v;
					}
			return b;
		};
		f = window(window(f, -1, 1, true), -1, 1, false); // small gaps
		const int k = std::max(3, int(std::ceil(0.13 / cell))); // a pole is narrower
		f = window(window(f, 0, k - 1, false), -(k - 1), 0, true);
		bool any = false;
		std::vector<uint8_t> seen(f.size(), 0);
		for (size_t c0 = 0; c0 < f.size(); ++c0)
		{
			if (!f[c0] || seen[c0])
				continue;
			std::vector<size_t> stack{c0}, piece;
			seen[c0] = 1;
			while (!stack.empty())
			{
				const size_t q = stack.back();
				stack.pop_back();
				piece.push_back(q);
				for (const size_t o : {q - 1, q + 1, q - size_t(W), q + size_t(W)})
					if (o < f.size() && f[o] && !seen[o])
						seen[o] = 1, stack.push_back(o);
			}
			const double area = double(piece.size()) * cell * cell;
			if (area < 0.02)
				continue;
			std::vector<uint8_t> mine(f.size(), 0);
			for (size_t q : piece)
				mine[q] = 1;
			std::vector<P2> p;
			for (const P2& q : on)
				if (mine[pixel(q)])
					p.push_back(q);
			if (p.size() < 40)
				continue;
			Plate T;
			const Rect R = rectangleOf(p);
			double b0[2], b1[2];
			for (size_t i = 0; i < 2; ++i)
			{
				std::vector<double> v;
				for (const P2& q : p)
					v.push_back(q[i]);
				std::sort(v.begin(), v.end());
				b0[i] = v[v.size() / 200], b1[i] = v[v.size() - 1 - v.size() / 200];
			}
			const double w = b1[0] - b0[0], h = b1[1] - b0[1], fill = area / (w * h);
			double mu = 0.5 * (b0[0] + b1[0]), mv = 0.5 * (b0[1] + b1[1]);
			T.width = w, T.height = h;
			double top = 0, low = 0;
			for (size_t q : piece)
			{
				const double y = (double(q / size_t(W)) - pad + 0.5) * cell + lo[1];
				top += y > b1[1] - 0.25 * h, low += y < b0[1] + 0.25 * h;
			}
			if (R.round && std::fabs(w - h) < 0.12 * w && fill < 0.9)
				T.shape = PLATE_CIRCLE, T.width = T.height = 0.5 * (w + h);
			else if (fill < 0.68 && std::max(top, low) > 2.2 * std::min(top, low) && w > 0.75 * h && w < 1.6 * h)
				T.shape = low > top ? PLATE_TRIANGLE_UP : PLATE_TRIANGLE_DOWN;
			else
			{
				double turn = std::remainder(R.dir, kPi / 2);
				if (std::fabs(turn) > 0.1 && fill < 0.8)
				{
					// a diamond
					const bool side = std::fabs(std::remainder(R.dir - turn, kPi)) > 0.1;
					T.turn = turn, T.width = side ? R.width : R.length, T.height = side ? R.length : R.width, mu = R.x, mv = R.y;
				}
			}
			T.dir = bestA + kPi / 2;
			T.x = c * bestD - s * mu, T.y = s * bestD + c * mu, T.z = mv;
			if (T.width < 0.1 || T.height < 0.08)
				continue;
			out.push_back(T);
			any = true;
		}
		if (!any)
			break;
		pts.swap(rest);
	}
	std::sort(out.begin(), out.end(), [](const Plate& a, const Plate& b) { return a.width * a.height > b.width * b.height; });
	// the two faces of one plate
	std::vector<Plate> once;
	for (const Plate& q : out)
	{
		bool twice = false;
		for (const Plate& o : once)
			twice |= std::hypot(q.x - o.x, q.y - o.y) < 0.12 && std::fabs(q.z - o.z) < 0.4 * o.height && std::fabs(std::sin(q.dir - o.dir)) < 0.2;
		if (!twice && once.size() < 6)
			once.push_back(q);
	}
	return once;
}
} // namespace

//! walls laid out flat: x to the right, y up (both along the wall, seen from its front), z out of it
struct Sheet
{
	struct Strip
	{
		double o[3], u[3], v[3], n[3]; //!< o = the place of (x, y, 0)
		double x, y, w, h;
	};
	std::vector<Strip> strips;
	std::vector<float> xyz, in;
	std::unique_ptr<Finder> f;
	std::mutex busy;
	std::condition_variable next;
	int turn = 0; //!< number of strips laid out

	const Strip* at(double x, double y) const
	{
		for (const Strip& s : strips)
			if (x >= s.x - 0.3 && y >= s.y - 0.3 && x <= s.x + s.w + 0.3 && y <= s.y + s.h + 0.3)
				return &s;
		return nullptr;
	}
	//! the mark on the first strip
	Region region(const Region& R) const
	{
		const Strip& s = strips.front();
		const double q[3] = {R.x - s.o[0], R.y - s.o[1], R.ground - s.o[2]};
		Region F = R;
		F.kind = KIND_FLAT, F.x = s.x, F.y = s.y;
		for (int k = 0; k < 3; ++k)
			F.x += q[k] * s.u[k], F.y += q[k] * s.v[k];
		F.ground = F.z0 = F.z1 = 0;
		return F;
	}
	size_t count(const Region& R) const
	{
		size_t n = 0;
		for (size_t i = 0; i + 2 < xyz.size(); i += 3)
			n += R.beyond(xyz[i] - R.x, xyz[i + 1] - R.y) <= 0;
		return n;
	}
};

struct Finder::Impl
{
	const float* xyz;
	size_t n;
	std::function<float(size_t)> intensity;
	std::function<bool(size_t)> skip;
	Cells cells;
	bool ready = false;
	double lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0};
	int threads = 1;

	// data of the last search voxel size
	Bits raw, fat;

	const float* p(size_t i) const { return xyz + 3 * i; }

	void prepare(int nt, const slamkit::Progress& progress);
	Plane surface(double x, double y, double r, double top) const;
	void fillBits(double r, const slamkit::Progress& progress);
	std::vector<Hit> searchShape(const Example& e, const Params& P, const slamkit::Progress& progress);
	//! the figure measured at another place (x, y, yaw = of the example): moved to the middle of what is there
	bool measure(const Region& R, const Figure& F, double g, double& x, double& y, double& yaw) const;
	std::vector<Hit> searchFlat(const Example& e, const Figure& F, const Params& P, const slamkit::Progress& progress);

	//! the horizontal surface that is searched: its height in the middle of every cell (NaN = none);
	//! the lowest one, or the storey of the example
	std::vector<float> level;
	double levelOf = 1e300;
	void findLevel(double x, double y, double z);
	double levelAt(double x, double y) const;
	//! a pattern on the surface around the click
	Region flatRegion(double x, double y, double ground);

	// a sheet of walls: the level is 0, patterns stay upright, deeper relief
	bool sheet = false;
	double band = 0.12, widest = 6;

	//! the wall at the click laid out flat; the one of the last example is kept
	std::shared_ptr<Sheet> front;
	std::shared_ptr<Sheet> frontOf(const Region& R);
	bool wallAt(const double c[3], const double* view, double out[3], double at[3]) const;
	struct Wall
	{
		double o[3], n[3]; //!< a place on it, unit normal (its side is not known)
		double u0, u1, v0, v1;
	};
	std::vector<Wall> walls;
	bool wallsReady = false;
	void findWalls(const slamkit::Progress& progress);
	//! lays out a part of a wall (u to the right, v up, seen from the front), one point per s
	void layOut(Sheet& S, const double o[3], const double n[3], double u0, double u1, double v0, double v1, double s, int turn = -1) const;
	std::vector<Hit> searchWall(const Example& e, const Params& P, const slamkit::Progress& progress);
	//! what does not lie in the plane of the wall at this place of a sheet (niche, window, board): its rectangle
	bool offWall(double x, double y, Region& R) const;
	//! height of the points right at a place (z when there are none)
	double heightNear(double x, double y, double z) const;
	//! a plate (in the coordinates of the cloud) moved and turned to its points
	//! the plate of the example continues beyond the mark or in the points rubbed out
	bool goesOn(const Example& E, const Plate& q) const;
	bool fitPlate(Plate& q) const; //!< false = no such plate there

	//! picture of the surface: means of the intensity and of the height above the level per pixel
	struct Picture
	{
		int w = 0, h = 0;
		double x0 = 0, y0 = 0, g = 0.02;
		std::vector<float> v[2]; //!< intensity, relief
		std::vector<uint8_t> ok;
		//! value between the pixels; false where the surface is not seen
		bool at(double x, double y, float out[2]) const
		{
			const double fx = (x - x0) / g - 0.5, fy = (y - y0) / g - 0.5;
			const int i = int(std::floor(fx)), j = int(std::floor(fy));
			if (i < 0 || j < 0 || i + 1 >= w || j + 1 >= h)
				return false;
			const float ax = float(fx - i), ay = float(fy - j), k[4] = {(1 - ax) * (1 - ay), ax * (1 - ay), (1 - ax) * ay, ax * ay};
			const size_t c = size_t(j) * size_t(w) + size_t(i), q[4] = {c, c + 1, c + size_t(w), c + size_t(w) + 1};
			float s = 0;
			out[0] = out[1] = 0;
			for (int m = 0; m < 4; ++m)
				if (ok[q[m]])
					s += k[m], out[0] += k[m] * v[0][q[m]], out[1] += k[m] * v[1][q[m]];
			if (s < 0.4f)
				return false;
			out[0] /= s, out[1] /= s;
			return true;
		}
	};
	Picture picture(double ax, double ay, double bx, double by, double g, double flatten) const;

	//! the pattern of a FLAT example: pixels with their values
	struct Pattern
	{
		std::vector<std::array<float, 4>> px; //!< x, y, intensity, relief
		double weight[2] = {0, 0};            //!< of the intensity and of the relief (sum 1)
		double sd[2] = {0, 0};
		double across[2] = {0, 0}, dir = 0;   //!< half lengths and direction of what stands out
	};
	Pattern pattern(const Region& R, double g) const;
	//! what differs from the surroundings of the mark (length 0 = nothing), relative to its centre
	//! seed: only the connected piece nearest to this place
	//! channel: 0 = in the intensity, 1 = in the relief
	Rect standsOut(const Region& R, double g, int channel, const double* seed = nullptr) const;
	bool flatFrom(double x, double y, int channel, Region& T) const;
	double compare(const Picture& q, const std::vector<std::array<float, 4>>& px, const Pattern& P, double x, double y, double c, double s) const;
};

void Finder::Impl::prepare(int nt, const slamkit::Progress& progress)
{
	threads = nt > 0 ? nt : std::max(1, int(std::thread::hardware_concurrency()));
	if (ready)
		return;
	const int T = threads;
	const size_t part = (n + size_t(T) - 1) / size_t(T);
	std::vector<std::array<float, 6>> box(size_t(T), {1e30f, 1e30f, 1e30f, -1e30f, -1e30f, -1e30f});
	auto each = [&](auto&& f) {
		std::vector<std::thread> pool;
		for (int t = 0; t < T; ++t)
			pool.emplace_back([&, t]() { f(t, std::min(n, size_t(t) * part), std::min(n, size_t(t + 1) * part)); });
		for (auto& th : pool)
			th.join();
	};
	each([&](int t, size_t a, size_t b) {
		auto& B = box[size_t(t)];
		for (size_t i = a; i < b; ++i)
			for (int k = 0; k < 3; ++k)
				B[size_t(k)] = std::min(B[size_t(k)], p(i)[k]), B[size_t(k + 3)] = std::max(B[size_t(k + 3)], p(i)[k]);
	});
	for (int k = 0; k < 3; ++k)
	{
		lo[k] = 1e30, hi[k] = -1e30;
		for (auto& B : box)
			lo[k] = std::min(lo[k], double(B[size_t(k)])), hi[k] = std::max(hi[k], double(B[size_t(k + 3)]));
	}
	if (n == 0)
		return;
	if (progress && !progress("Pripravujem mračno", 0.2))
		throw slamkit::Cancelled{};
	cells.x0 = lo[0], cells.y0 = lo[1];
	cells.size = 0.5;
	while ((hi[0] - lo[0]) / cells.size * ((hi[1] - lo[1]) / cells.size) > 2e7)
		cells.size *= 2;
	cells.nx = int((hi[0] - lo[0]) / cells.size) + 1, cells.ny = int((hi[1] - lo[1]) / cells.size) + 1;
	const size_t nc = size_t(cells.nx) * size_t(cells.ny);
	auto cellOf = [&](size_t i) {
		const int cx = std::min(cells.nx - 1, int((p(i)[0] - cells.x0) / cells.size)), cy = std::min(cells.ny - 1, int((p(i)[1] - cells.y0) / cells.size));
		return size_t(cy) * size_t(cells.nx) + size_t(cx);
	};
	std::vector<std::atomic<uint32_t>> count(nc + 1);
	each([&](int, size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
			if (!skip || !skip(i))
				count[cellOf(i)].fetch_add(1, std::memory_order_relaxed);
	});
	cells.start.assign(nc + 1, 0);
	for (size_t c = 0; c < nc; ++c)
		cells.start[c + 1] = cells.start[c] + count[c].load();
	cells.index.resize(cells.start[nc]);
	if (progress && !progress("Pripravujem mračno", 0.6))
		throw slamkit::Cancelled{};
	for (auto& c : count)
		c = 0;
	each([&](int, size_t a, size_t b) {
		for (size_t i = a; i < b; ++i)
			if (!skip || !skip(i))
			{
				const size_t c = cellOf(i);
				cells.index[cells.start[c] + count[c].fetch_add(1, std::memory_order_relaxed)] = uint32_t(i);
			}
	});
	// in the order of the cloud: the same result every time
	std::atomic<size_t> cell{0};
	each([&](int, size_t, size_t) {
		for (size_t from; (from = cell.fetch_add(1024)) < nc;)
			for (size_t c = from; c < std::min(nc, from + 1024); ++c)
				std::sort(cells.index.begin() + std::ptrdiff_t(cells.start[c]), cells.index.begin() + std::ptrdiff_t(cells.start[c + 1]));
	});
	ready = true;
}

//! the surface under an object: lowest points of small cells, plane fitted without the outliers
Plane Finder::Impl::surface(double x, double y, double r, double top) const
{
	// the lowest dense height of cells of 12 cm (a few points below the surface are ignored)
	const double g = 0.12;
	const int m = 2 * int(std::ceil(r / g)) + 1;
	std::vector<std::vector<float>> z(size_t(m) * size_t(m));
	cells.forBox(x - r, y - r, x + r, y + r, [&](const uint32_t* idx, size_t k) {
		const size_t step = std::max<size_t>(1, k / 20000);
		for (size_t i = 0; i < k; i += step)
		{
			const float* q = p(idx[i]);
			const int cx = int(std::floor((q[0] - x) / g + 0.5 * m)), cy = int(std::floor((q[1] - y) / g + 0.5 * m));
			if (cx >= 0 && cy >= 0 && cx < m && cy < m && q[2] <= top)
				z[size_t(cy) * size_t(m) + size_t(cx)].push_back(q[2]);
		}
	});
	struct S
	{
		double x, y, z;
	};
	std::vector<S> s;
	for (int j = 0; j < m; ++j)
		for (int i = 0; i < m; ++i)
		{
			auto& v = z[size_t(j) * size_t(m) + size_t(i)];
			if (v.size() < 3)
				continue;
			const size_t q = v.size() / 20;
			std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(q), v.end());
			s.push_back({(i - 0.5 * (m - 1)) * g, (j - 0.5 * (m - 1)) * g, v[q]});
		}
	Plane P;
	if (s.size() < 6)
		return P;
	std::vector<double> zz;
	for (const S& q : s)
		zz.push_back(q.z);
	std::nth_element(zz.begin(), zz.begin() + std::ptrdiff_t(zz.size() / 4), zz.end());
	P.c = zz[zz.size() / 4];
	double band = 0.35;
	for (int it = 0; it < 8; ++it)
	{
		double A[3][3] = {{0}}, B[3] = {0};
		int cnt = 0;
		for (const S& q : s)
		{
			const double e = q.z - (P.a * q.x + P.b * q.y + P.c);
			if (std::fabs(e) > band)
				continue;
			const double v[3] = {q.x, q.y, 1};
			for (int i = 0; i < 3; ++i)
			{
				for (int j = 0; j < 3; ++j)
					A[i][j] += v[i] * v[j];
				B[i] += v[i] * q.z;
			}
			++cnt;
		}
		if (cnt < 5)
			break;
		A[0][0] += 0.05, A[1][1] += 0.05; // few cells: rather flat
		const double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
		if (std::fabs(det) < 1e-12)
			break;
		double R[3];
		for (int c = 0; c < 3; ++c)
		{
			double M[3][3];
			for (int i = 0; i < 3; ++i)
				for (int j = 0; j < 3; ++j)
					M[i][j] = j == c ? B[i] : A[i][j];
			R[c] = (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])) / det;
		}
		P.a = R[0], P.b = R[1], P.c = R[2], P.ok = true;
		band = std::max(0.05, band * 0.6);
	}
	return P;
}

Finder::Finder(const float* xyz, size_t n, std::function<float(size_t)> intensity, std::function<bool(size_t)> skip)
    : d(new Impl)
{
	d->xyz = xyz, d->n = n, d->intensity = std::move(intensity), d->skip = std::move(skip);
}
Finder::~Finder() = default;

void Finder::prepare(int threads, const slamkit::Progress& progress)
{
	d->prepare(threads, progress);
}

// ------------------------------------------------------------------------------------------- example

bool Finder::pointNear(double x, double y, double z, double r) const
{
	bool any = false;
	d->cells.forBox(x - r, y - r, x + r, y + r, [&](const uint32_t* idx, size_t k) {
		for (size_t i = 0; i < k && !any; ++i)
		{
			const float* q = d->p(idx[i]);
			any = std::pow(q[0] - x, 2) + std::pow(q[1] - y, 2) + std::pow(q[2] - z, 2) < r * r;
		}
	});
	return any;
}

Region Finder::Impl::flatRegion(double x, double y, double ground)
{
	Region R;
	ground = heightNear(x, y, ground); // the plane of the surroundings is a little lower on a kerb or a step
	R.x = x, R.y = y, R.ground = R.z0 = R.z1 = ground, R.kind = KIND_FLAT, R.radius = 0.45;
	findLevel(x, y, ground);
	for (int channel = 0; channel < 2; ++channel)
	{
		Region T = R;
		if (flatFrom(x, y, channel, T))
			return T;
	}
	return R;
}

bool Finder::Impl::flatFrom(double x, double y, int channel, Region& T) const
{
	// the circle grows and moves along until the whole thing that was clicked is in it
	for (T.radius = sheet ? 0.1 : 0.15; T.radius < widest;)
	{
		const double r = T.radius, seed[2] = {x - T.x, y - T.y};
		const Rect q = standsOut(T, std::max(0.01, std::min(0.05, r / 16)), channel, seed);
		const double u = std::cos(q.dir) * (seed[0] - q.x) + std::sin(q.dir) * (seed[1] - q.y), v = -std::sin(q.dir) * (seed[0] - q.x) + std::cos(q.dir) * (seed[1] - q.y);
		if (q.length < 0.35 * r || q.filled < 0.6 || std::fabs(u) > 0.5 * q.length + 0.05 || std::fabs(v) > 0.5 * q.width + 0.05)
			T.x = x, T.y = y; // nothing yet, or something beside the click
		else
		{
			const double half = q.round ? 0.5 * q.length : 0.5 * std::hypot(q.length, q.width), off = std::hypot(q.x, q.y);
			T.x += q.x, T.y += q.y;
			if (off + half < 0.93 * r)
			{
				if (off > 0.1 * r)
					continue; // once more around its middle
				T.radius = std::max(0.08, 1.1 * half);
				return true;
			}
		}
		T.radius *= 1.3;
	}
	return false;
}

Region Finder::suggest(const double c[3], const double* view)
{
	d->prepare(0, {});
	Region R;
	R.x = c[0], R.y = c[1];
	const Plane G = d->surface(c[0], c[1], 0.9, c[2] + 0.05);
	const double ground = G.ok ? G.c : c[2];
	R.ground = ground;
	if (c[2] - ground < 0.06)
	{
		return d->flatRegion(c[0], c[1], ground);
	}
	// everything joined with the clicked point, in cubes of 5 cm, not lower than just above the ground
	const double g = 0.05;
	double reach = 2.0;
	for (int attempt = 0;; ++attempt)
	{
		const int m = 2 * int(std::ceil(reach / g)) + 1, half = m / 2, up = int(15.0 / g), down = int(std::max(0.0, std::min(15.0, c[2] - ground) / g)) + 4;
		const int nz = up + down + 1;
		std::vector<uint8_t> full(size_t(m) * size_t(m) * size_t(nz), 0);
		d->cells.forBox(c[0] - reach, c[1] - reach, c[0] + reach, c[1] + reach, [&](const uint32_t* idx, size_t k) {
			for (size_t i = 0; i < k; ++i)
			{
				const float* q = d->p(idx[i]);
				const double x = q[0] - c[0], y = q[1] - c[1];
				if (q[2] < (G.ok ? G.a * x + G.b * y + G.c : ground) + 0.07)
					continue;
				const int cx = int(std::lround(x / g)) + half, cy = int(std::lround(y / g)) + half, cz = int(std::lround((q[2] - c[2]) / g)) + down;
				if (cx >= 0 && cy >= 0 && cz >= 0 && cx < m && cy < m && cz < nz)
					full[(size_t(cz) * size_t(m) + size_t(cy)) * size_t(m) + size_t(cx)] = 1;
			}
		});
		std::vector<std::array<int, 3>> stack{{half, half, down}};
		int lo[3] = {half, half, down}, hi[3] = {half, half, down};
		bool edge = false;
		size_t cnt = 0;
		while (!stack.empty())
		{
			const auto q = stack.back();
			stack.pop_back();
			for (int k = 0; k < 3; ++k)
				lo[k] = std::min(lo[k], q[size_t(k)]), hi[k] = std::max(hi[k], q[size_t(k)]);
			++cnt;
			edge |= q[0] <= 1 || q[1] <= 1 || q[0] >= m - 2 || q[1] >= m - 2;
			for (int dz = -2; dz <= 2; ++dz)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const int x = q[0] + dx, y = q[1] + dy, z = q[2] + dz;
						if (x < 0 || y < 0 || z < 0 || x >= m || y >= m || z >= nz)
							continue;
						uint8_t& f = full[(size_t(z) * size_t(m) + size_t(y)) * size_t(m) + size_t(x)];
						if (f)
							f = 0, stack.push_back({x, y, z});
					}
		}
		// joined with something long (wire, fence, wall): only the surroundings of the click
		if (edge && attempt == 0)
		{
			// a wall: the pattern on it was clicked
			const Region W = suggestWall(c, view);
			if (W.radius > 0)
			{
				// a board on a pole is not a wall: that one goes on around the click
				std::set<std::pair<int, int>> full;
				const std::shared_ptr<Sheet> S = d->frontOf(W);
				const Sheet::Strip& s = S->strips.front();
				double at[2] = {s.x, s.y};
				for (int k = 0; k < 3; ++k)
					at[0] += (c[k] - s.o[k]) * s.u[k], at[1] += (c[k] - s.o[k]) * s.v[k];
				S->f->d->cells.forBox(at[0] - 2, at[1] - 2, at[0] + 2, at[1] + 2, [&](const uint32_t* idx, size_t k) {
					for (size_t i = 0; i < k; ++i)
					{
						const float* q = S->f->d->p(idx[i]);
						if (std::fabs(q[2]) < 0.05 && std::fabs(q[0] - at[0]) < 2 && std::fabs(q[1] - at[1]) < 2)
							full.insert({int(std::floor(q[0] / 0.05)), int(std::floor(q[1] / 0.05))});
					}
				});
				if (double(full.size()) * 0.05 * 0.05 > 2.0)
					return W;
			}
		}
		if (edge && attempt < 2)
		{
			reach *= 0.5;
			continue;
		}
		R.x = c[0] + (0.5 * (lo[0] + hi[0]) - half) * g, R.y = c[1] + (0.5 * (lo[1] + hi[1]) - half) * g;
		R.radius = std::max(0.08, 0.5 * std::hypot(hi[0] - lo[0] + 1, hi[1] - lo[1] + 1) * g);
		R.radius = std::min(R.radius, 0.5 * std::max(hi[0] - lo[0], hi[1] - lo[1]) * g + 0.15);
		R.z0 = c[2] + (lo[2] - down - 0.5) * g, R.z1 = c[2] + (hi[2] - down + 0.5) * g;
		break;
	}
	R.onGround = R.z0 - ground < 0.25;
	if (R.onGround && R.z1 - ground < 0.15)
	{
		// a few points just above the surface (noise, dirt, grass): the surface was meant
		return d->flatRegion(c[0], c[1], ground);
	}
	R.kind = KIND_SHAPE;
	if (R.onGround)
		R.z0 = ground;
	return R;
}

Example Finder::makeExample(const Region& R0, const std::vector<uint32_t>& without)
{
	d->prepare(0, {});
	Example E;
	E.region = R0;
	Region& R = E.region;
	E.kind = R.kind == KIND_FLAT || R.kind == KIND_WALL ? R.kind : KIND_SHAPE;
	if (E.kind == KIND_WALL)
	{
		const std::shared_ptr<Sheet> S = d->frontOf(R);
		Example F = S->f->makeExample(S->region(R));
		F.region = R, F.kind = KIND_WALL, F.points.clear();
		return F;
	}
	if (E.kind == KIND_FLAT)
	{
		const double r = R.radius;
		std::vector<float> I;
		d->cells.forBox(R.x - r, R.y - r, R.x + r, R.y + r, [&](const uint32_t* idx, size_t k) {
			for (size_t i = 0; i < k; ++i)
			{
				const float* q = d->p(idx[i]);
				if (R.beyond(q[0] - R.x, q[1] - R.y) <= 0 && std::fabs(q[2] - R.ground) < 0.08 + 0.1 * r)
					E.points.push_back(idx[i]);
			}
		});
		E.voxel = std::max(0.01, std::min(0.05, r / 16));
		if (E.points.size() < 100)
		{
			E.error = "few";
			return E;
		}
		d->findLevel(R.x, R.y, R.ground);
		const Impl::Pattern P = d->pattern(R, E.voxel);
		E.usesIntensity = P.weight[0] > 0.15, E.usesRelief = P.weight[1] > 0.15;
		if (P.weight[0] + P.weight[1] <= 0)
			E.error = "plain";
		return E;
	}
	const Plane G = R.onGround ? d->surface(R.x, R.y, R.radius + 0.6, R.z0 + 0.5) : Plane();
	const double width = R.box ? std::max(R.width, 0.5 * R.length) : 2 * R.radius, height = std::max(0.05, R.z1 - R.z0);
	E.voxel = std::max(0.025, std::min(0.12, std::sqrt(width * height) / 18));
	const double above = std::max(0.05, 0.8 * E.voxel);
	d->cells.forBox(R.x - R.radius, R.y - R.radius, R.x + R.radius, R.y + R.radius, [&](const uint32_t* idx, size_t k) {
		for (size_t i = 0; i < k; ++i)
		{
			const float* q = d->p(idx[i]);
			const double x = q[0] - R.x, y = q[1] - R.y;
			if (R.beyond(x, y) > 0 || q[2] < R.z0 || q[2] > R.z1)
				continue;
			if (G.ok && q[2] < G.a * x + G.b * y + G.c + above)
				continue;
			(std::binary_search(without.begin(), without.end(), idx[i]) ? E.left : E.points).push_back(idx[i]);
		}
	});
	if (E.points.size() < 30)
		E.error = "few";
	return E;
}

std::vector<uint32_t> Finder::pointsIn(const double lo[3], const double hi[3], const std::function<bool(const float*)>& in) const
{
	std::vector<uint32_t> out;
	d->cells.forBox(lo[0], lo[1], hi[0], hi[1], [&](const uint32_t* idx, size_t k) {
		for (size_t i = 0; i < k; ++i)
		{
			const float* q = d->p(idx[i]);
			if (q[0] >= lo[0] && q[0] <= hi[0] && q[1] >= lo[1] && q[1] <= hi[1] && q[2] >= lo[2] && q[2] <= hi[2] && in(q))
				out.push_back(idx[i]);
		}
	});
	return out;
}

// ------------------------------------------------------------------------------------------- shapes

void Finder::Impl::fillBits(double r, const slamkit::Progress& progress)
{
	raw = Bits(), fat = Bits();
	raw.r = r;
	for (int k = 0; k < 3; ++k)
		raw.o[k] = lo[k] - 2 * r;
	raw.nx = (raw.cx(hi[0]) + 2) / Bits::B + 1, raw.ny = (raw.cy(hi[1]) + 2) / Bits::B + 1, raw.nz = (raw.cz(hi[2]) + 2) / Bits::B + 1;
	raw.column.assign(size_t(raw.nx) * size_t(raw.ny), -1);
	const size_t m = cells.index.size();
	auto cell = [&](size_t k, int c[3]) {
		const float* q = p(cells.index[k]);
		c[0] = raw.cx(q[0]), c[1] = raw.cy(q[1]), c[2] = raw.cz(q[2]);
	};
	slamkit::parallelFor(m, threads, "Rozdeľujem body", {}, [&](size_t a, size_t b) {
		int c[3];
		for (size_t k = a; k < b; ++k)
		{
			cell(k, c);
			// the neighbours too (the thickened copy uses the same blocks)
			for (int s = 0; s < 9; ++s)
			{
				const int bx = (c[0] + s % 3 - 1) >> 5, by = (c[1] + s / 3 - 1) >> 5;
				auto& f = reinterpret_cast<std::atomic<int32_t>&>(raw.column[size_t(by) * size_t(raw.nx) + size_t(bx)]);
				if (f.load(std::memory_order_relaxed) < 0)
					f.store(1, std::memory_order_relaxed);
			}
		}
	});
	int32_t nc = 0;
	for (int32_t& c : raw.column)
		if (c >= 0)
			c = nc++;
	raw.block.assign(size_t(nc) * size_t(raw.nz), -1);
	slamkit::parallelFor(m, threads, "Rozdeľujem body", progress, [&](size_t a, size_t b) {
		int c[3];
		for (size_t k = a; k < b; ++k)
		{
			cell(k, c);
			for (int s = 0; s < 27; ++s)
			{
				const int bx = (c[0] + s % 3 - 1) >> 5, by = (c[1] + s / 3 % 3 - 1) >> 5, bz = (c[2] + s / 9 - 1) >> 5;
				auto& f = reinterpret_cast<std::atomic<int32_t>&>(raw.block[size_t(raw.column[size_t(by) * size_t(raw.nx) + size_t(bx)]) * size_t(raw.nz) + size_t(bz)]);
				if (f.load(std::memory_order_relaxed) < 0)
					f.store(1, std::memory_order_relaxed);
				if (s == 0 && (c[0] & 31) > 0 && (c[0] & 31) < 31 && (c[1] & 31) > 0 && (c[1] & 31) < 31 && (c[2] & 31) > 0 && (c[2] & 31) < 31)
					break; // inside its block
			}
		}
	});
	int32_t nb = 0;
	for (int32_t& b : raw.block)
		if (b >= 0)
			b = nb++;
	raw.bits.assign(size_t(nb) * 1024, 0);
	slamkit::parallelFor(m, threads, "Rozdeľujem body", {}, [&](size_t a, size_t b) {
		int c[3];
		for (size_t k = a; k < b; ++k)
		{
			cell(k, c);
			uint32_t& w = const_cast<uint32_t*>(raw.blockOf(c[0] >> 5, c[1] >> 5, c[2] >> 5))[((c[2] & 31) << 5) | (c[1] & 31)];
			const uint32_t bit = 1u << (c[0] & 31);
			if (!(reinterpret_cast<std::atomic<uint32_t>&>(w).load(std::memory_order_relaxed) & bit))
				orBits(w, bit);
		}
	});
	// thickened by one voxel in the six directions
	fat = raw;
	for (int by = 0; by < raw.ny; ++by)
		for (int bx = 0; bx < raw.nx; ++bx)
		{
			if (raw.column[size_t(by) * size_t(raw.nx) + size_t(bx)] < 0)
				continue;
			for (int bz = 0; bz < raw.nz; ++bz)
			{
				uint32_t* f = const_cast<uint32_t*>(fat.blockOf(bx, by, bz));
				if (!f)
					continue;
				const uint32_t* c = raw.blockOf(bx, by, bz);
				const uint32_t *xm = raw.blockOf(bx - 1, by, bz), *xp = raw.blockOf(bx + 1, by, bz), *ym = raw.blockOf(bx, by - 1, bz), *yp = raw.blockOf(bx, by + 1, bz),
				               *zm = raw.blockOf(bx, by, bz - 1), *zp = raw.blockOf(bx, by, bz + 1);
				for (int z = 0; z < 32; ++z)
					for (int y = 0; y < 32; ++y)
					{
						const int w = (z << 5) | y;
						uint32_t v = c[w] | (c[w] << 1) | (c[w] >> 1);
						if (xm)
							v |= xm[w] >> 31;
						if (xp)
							v |= xp[w] << 31;
						v |= y > 0 ? c[w - 1] : ym ? ym[(z << 5) | 31] : 0;
						v |= y < 31 ? c[w + 1] : yp ? yp[z << 5] : 0;
						v |= z > 0 ? c[w - 32] : zm ? zm[(31 << 5) | y] : 0;
						v |= z < 31 ? c[w + 32] : zp ? zp[y] : 0;
						f[w] = v;
					}
			}
		}
}

namespace
{
//! correlation of the example (a) with a place (b), both without a slope: a tilted surface or a slow
//! change of the brightness is no pattern. Sums over the pixels seen at both.
struct Sums
{
	double n = 0, x = 0, y = 0, xx = 0, yy = 0;
	double a = 0, b = 0, aa = 0, bb = 0, ab = 0, xa = 0, ya = 0, xb = 0, yb = 0;
	//! false: nothing to compare; va, vb = variances
	bool solve(double& corr, double& va, double& vb) const
	{
		const double sx = xx - x * x / n, sy = yy - y * y / n;
		if (sx <= 1e-12 || sy <= 1e-12)
			return false;
		const double ax = xa - x * a / n, ay = ya - y * a / n, bx = xb - x * b / n, by = yb - y * b / n;
		const double A = aa - a * a / n, B = bb - b * b / n;
		va = A - ax * ax / sx - ay * ay / sy, vb = B - bx * bx / sx - by * by / sy;
		if (va <= 1e-3 * A || vb <= 1e-3 * B || va <= 0 || vb <= 0)
			return false;
		corr = std::max(-1.0, std::min(1.0, (ab - a * b / n - ax * bx / sx - ay * by / sy) / std::sqrt(va * vb)));
		va /= n, vb /= n;
		return true;
	}
};

struct Cand
{
	float x, y, z, yaw, score;
};

//! the best of the candidates that are close to each other
std::vector<Cand> strongest(std::vector<Cand>& c, double dxy, double dz, size_t most)
{
	// ties by the place: the threads deliver them in any order
	std::sort(c.begin(), c.end(), [](const Cand& a, const Cand& b) { return a.score != b.score ? a.score > b.score : a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z != b.z ? a.z < b.z : a.yaw < b.yaw; });
	std::unordered_map<int64_t, std::vector<Cand>> grid;
	std::vector<Cand> out;
	for (const Cand& q : c)
	{
		const int cx = int(std::floor(q.x / dxy)), cy = int(std::floor(q.y / dxy)), cz = int(std::floor(q.z / dz));
		bool taken = false;
		for (int s = 0; s < 27 && !taken; ++s)
		{
			auto it = grid.find(Near::key(cx + s % 3 - 1, cy + s / 3 % 3 - 1, cz + s / 9 - 1));
			if (it != grid.end())
				for (const Cand& o : it->second)
					if (std::hypot(o.x - q.x, o.y - q.y) < dxy && std::fabs(o.z - q.z) < dz)
					{
						taken = true;
						break;
					}
		}
		if (taken)
			continue;
		grid[Near::key(cx, cy, cz)].push_back(q);
		out.push_back(q);
		if (out.size() >= most)
			break;
	}
	return out;
}
} // namespace

std::vector<Hit> Finder::Impl::searchShape(const Example& E, const Params& P, const slamkit::Progress& progress)
{
	const Region& R = E.region;
	const double r = E.voxel;
	fillBits(r, [&](const char* s, double f) { return !progress || progress(s, 0.15 * f); });

	// ---- the example: its points relative to the centre and the bottom, one per r / 2.5
	std::vector<P3> obj;
	for (uint32_t i : E.points)
		obj.push_back({float(p(i)[0] - R.x), float(p(i)[1] - R.y), float(p(i)[2] - R.z0)});
	const std::vector<P3> fine = thin(obj, std::max(0.01, r / 2.5));
	std::vector<P3> T = fine;
	if (T.size() > 1500)
	{
		std::vector<P3> t;
		const double step = double(T.size()) / 1500;
		for (double k = 0; k < double(T.size()); k += step)
			t.push_back(T[size_t(k)]);
		T.swap(t);
	}
	// what was rubbed out of the mark is neither part of the object nor an empty place
	std::vector<P3> rubbed;
	for (uint32_t i : E.left)
		rubbed.push_back({float(p(i)[0] - R.x), float(p(i)[1] - R.y), float(p(i)[2] - R.z0)});
	Near inRubbed;
	inRubbed.build(thin(rubbed, std::max(0.01, r / 2.5)), 1.5 * r);
	auto unknown = [&](double x, double y, double z) {
		P3 o{};
		return !rubbed.empty() && inRubbed.nearest(x, y, z, o) < inRubbed.cell * inRubbed.cell;
	};
	// the points of the comparison: filled voxels and empty ones around them
	const std::vector<P3> filled = thin(obj, r);
	Near inFilled;
	inFilled.build(fine, 2.1 * r);
	const double height = R.z1 - R.z0;
	std::vector<P3> empty;
	const double margin = std::max(2.5 * r, 0.12 * std::min(2 * R.radius, height) + 2 * r);
	const int hx = int(std::ceil((R.radius + margin) / r));
	for (int k = R.onGround ? 3 : -int(margin / r); k * r < height + margin; ++k)
		for (int j = -hx; j <= hx; ++j)
			for (int i = -hx; i <= hx; ++i)
			{
				const double x = i * r, y = j * r, z = k * r;
				if (R.beyond(x, y) > margin || unknown(x, y, z))
					continue;
				P3 q{};
				if (inFilled.nearest(x, y, z, q) < 4.4 * r * r)
					continue; // the object or right beside it
				// empty in the example itself (else it stood close to something: says nothing)
				if (raw.get(raw.cx(R.x + x), raw.cy(R.y + y), raw.cz(R.z0 + z)))
					continue;
				empty.push_back({float(x), float(y), float(z)});
			}
	// the empty places near the object matter most
	{
		Near wide;
		wide.build(fine, 6 * r);
		std::vector<P3> nearEmpty;
		for (const P3& q : empty)
		{
			P3 o{};
			if (wide.nearest(q.x, q.y, q.z, o) < 25 * r * r)
				nearEmpty.push_back(q);
		}
		if (nearEmpty.size() > 30)
			empty.swap(nearEmpty);
		if (empty.size() > 6000)
		{
			std::vector<P3> t;
			for (size_t k = 0; k < 6000; ++k)
				t.push_back(empty[k * empty.size() / 6000]);
			empty.swap(t);
		}
	}
	auto dist = [](const P3& a, const P3& b) { return double((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)); };
	const std::vector<int> oF = spreadOrder(int(filled.size()), 160, 0, [&](int a, int b) { return dist(filled[size_t(a)], filled[size_t(b)]); });
	const std::vector<int> oE = empty.empty() ? std::vector<int>() : spreadOrder(int(empty.size()), 160, 0, [&](int a, int b) { return dist(empty[size_t(a)], empty[size_t(b)]); });

	// ---- the angles worth trying: those that change the object
	const double rim = [&]() {
		double m = 0;
		for (const P3& q : filled)
			m = std::max(m, double(std::hypot(q.x, q.y)));
		return m;
	}();
	const int turns = std::max(8, std::min(72, int(std::ceil(2 * kPi * rim / (1.6 * r)))));
	std::vector<double> yaws;
	{
		Near f;
		f.build(fine, 1.3 * r);
		std::vector<std::vector<P3>> kept;
		for (int k = 0; k < turns; ++k)
		{
			const double a = 2 * kPi * k / turns;
			bool same = false;
			for (double b : yaws)
			{
				const double cd = std::cos(a - b), sd = std::sin(a - b);
				int in = 0;
				for (const P3& q : filled)
				{
					P3 o{};
					in += f.nearest(cd * q.x - sd * q.y, sd * q.x + cd * q.y, q.z, o) < 1.2 * r * r;
				}
				if (in >= 0.93 * double(filled.size()))
				{
					same = true;
					break;
				}
			}
			if (!same)
				yaws.push_back(a);
		}
	}

	// ---- the anchors: filled voxels far from each other; one of them has to be seen in every hit
	const std::vector<int> anchors(oF.begin(), oF.begin() + std::min<size_t>(5, oF.size()));
	struct Offsets
	{
		std::vector<std::array<int16_t, 3>> f, e;
		double c, s;
	};
	std::vector<Offsets> tab(anchors.size() * yaws.size());
	for (size_t a = 0; a < anchors.size(); ++a)
		for (size_t w = 0; w < yaws.size(); ++w)
		{
			Offsets& t = tab[a * yaws.size() + w];
			t.c = std::cos(yaws[w]), t.s = std::sin(yaws[w]);
			const P3& A = filled[size_t(anchors[a])];
			auto put = [&](const P3& q) {
				const double x = q.x - A.x, y = q.y - A.y, z = q.z - A.z;
				return std::array<int16_t, 3>{int16_t(std::lround((t.c * x - t.s * y) / r)), int16_t(std::lround((t.s * x + t.c * y) / r)), int16_t(std::lround(z / r))};
			};
			for (int k : oF)
				t.f.push_back(put(filled[size_t(k)]));
			for (int k : oE)
				t.e.push_back(put(empty[size_t(k)]));
		}

	// ---- every filled voxel of the cloud as every anchor at every angle, given up at the first doubts
	std::vector<std::array<int, 3>> where;
	for (int by = 0; by < raw.ny; ++by)
		for (int bx = 0; bx < raw.nx; ++bx)
			if (raw.column[size_t(by) * size_t(raw.nx) + size_t(bx)] >= 0)
				for (int bz = 0; bz < raw.nz; ++bz)
					if (raw.blockOf(bx, by, bz))
						where.push_back({bx, by, bz});
	const int T1 = std::max(1, threads);
	std::vector<std::vector<Cand>> found{size_t(T1)};
	std::atomic<size_t> nextBlock{0};
	std::atomic<bool> stop{false};
	const double least = 0.36;
	auto work = [&](int t) {
		auto& out = found[size_t(t)];
		for (;;)
		{
			const size_t k = nextBlock++;
			if (k >= where.size() || stop)
				return;
			if (t == 0 && progress && !progress("Porovnávam so vzorom", 0.15 + 0.45 * double(k) / double(where.size())))
				stop = true;
			const auto& b = where[k];
			const uint32_t* w = raw.blockOf(b[0], b[1], b[2]);
			for (int i = 0; i < 1024; ++i)
				for (uint32_t bits = w[i]; bits;)
				{
					int bit = 0;
					while (!((bits >> bit) & 1u))
						++bit;
					bits &= bits - 1;
					const int x = b[0] * 32 + bit, y = b[1] * 32 + (i & 31), z = b[2] * 32 + (i >> 5);
					Cand best{0, 0, 0, 0, 0};
					for (size_t q = 0; q < tab.size(); ++q)
					{
						const Offsets& O = tab[q];
						const size_t nf = O.f.size(), ne = O.e.size();
						size_t f = 0, e = 0, kf = 0, ke = 0;
						auto go = [&](size_t upF, size_t upE) {
							for (; kf < std::min(upF, nf); ++kf)
								f += fat.get(x + O.f[kf][0], y + O.f[kf][1], z + O.f[kf][2]);
							for (; ke < std::min(upE, ne); ++ke)
								e += !raw.get(x + O.e[ke][0], y + O.e[ke][1], z + O.e[ke][2]);
						};
						go(6, 0);
						if (f < 3)
							continue;
						go(6, 6);
						if (e * 2 < ke)
							continue;
						go(24, 24);
						double sf = double(f) / double(kf), se = ke ? double(e) / double(ke) : 1.0;
						if (sf < 0.45 || se < 0.6 || sf * se < least - 0.06)
							continue;
						go(160, 160);
						sf = double(f) / double(kf), se = ke ? double(e) / double(ke) : 1.0;
						const double score = sf * se;
						if (score < least || score <= best.score)
							continue;
						const P3& A = filled[size_t(anchors[q / yaws.size()])];
						best.score = float(score), best.yaw = float(yaws[q % yaws.size()]);
						best.x = float(raw.o[0] + (x + 0.5) * r - (O.c * A.x - O.s * A.y));
						best.y = float(raw.o[1] + (y + 0.5) * r - (O.s * A.x + O.c * A.y));
						best.z = float(raw.o[2] + (z + 0.5) * r - A.z);
					}
					if (best.score > 0)
						out.push_back(best);
				}
		}
	};
	{
		std::vector<std::thread> pool;
		for (int t = 1; t < T1; ++t)
			pool.emplace_back(work, t);
		work(0);
		for (auto& th : pool)
			th.join();
	}
	if (stop)
		throw slamkit::Cancelled{};
	std::vector<Cand> all;
	for (auto& f : found)
		all.insert(all.end(), f.begin(), f.end());
	const double apart = std::max(2.5 * r, 0.5 * rim);
	std::vector<Cand> cand = strongest(all, apart, std::max(3 * r, 0.25 * height), 6000);

	// ---- aligned on the points and scored
	std::vector<Hit> hits(cand.size());
	Near inT;
	const double tol = std::max(0.02, std::min(0.05, 0.4 * r));
	inT.build(fine, 2 * tol);
	// a tall pole has most of the points, but what is fixed to it tells the objects apart
	double ax = 0, ay = 0, heavy = 1;
	{
		poleAxis(fine, ax, ay);
		size_t off = 0;
		for (const P3& v : fine)
			off += std::hypot(v.x - ax, v.y - ay) >= 0.25;
		const double part = double(off) / double(fine.size());
		if (part > 0.03 && part < 0.4 && height > 1.0)
			heavy = std::min(8.0, 0.4 / 0.6 * (1 - part) / part);
	}
	auto weight = [&](double x, double y) { return std::hypot(x - ax, y - ay) >= 0.25 ? heavy : 1.0; };
	std::vector<P3> rough;
	for (size_t k = 0; k < T.size(); k += std::max<size_t>(1, T.size() / 250))
		rough.push_back(T[k]);
	auto align = [&](const Cand& q, bool quick) {
		const std::vector<P3>& V = quick ? rough : T;
		Hit h;
		{
			const double ext = R.radius + 2.5 * r;
			std::vector<P3> C;
			cells.forBox(q.x - ext, q.y - ext, q.x + ext, q.y + ext, [&](const uint32_t* idx, size_t m) {
				const size_t step = std::max<size_t>(1, m / 8000);
				for (size_t i = 0; i < m; i += step)
				{
					const float* v = p(idx[i]);
					const double x = v[0] - q.x, y = v[1] - q.y, z = v[2] - q.z;
					if (x * x + y * y < ext * ext && z > -3 * r && z < height + 3 * r)
						C.push_back({float(x), float(y), float(z)});
				}
			});
			C = thin(C, std::max(0.01, r / 2.5));
			double yaw = q.yaw, tx = 0, ty = 0, tz = 0;
			double lx = 0, ly = 0; // leaning: shift per metre of height
			Near inC;
			for (int pass = 0; pass < 2; ++pass)
			{
				inC.build(C, pass == 0 ? 2 * r : r);
				for (int it = 0; it < (quick ? 6 : 12); ++it)
				{
					const double c = std::cos(yaw), s = std::sin(yaw);
					double mx = 0, my = 0, mz = 0, nx = 0, ny = 0, nz = 0, W = 0;
					std::vector<std::array<double, 6>> pairs;
					for (const P3& v : V)
					{
						const double x = c * v.x - s * v.y + tx + lx * v.z, y = s * v.x + c * v.y + ty + ly * v.z, z = v.z + tz;
						P3 o{};
						const double d2 = inC.nearest(x, y, z, o);
						if (d2 >= inC.cell * inC.cell)
							continue;
						const double w = 1 - d2 / (inC.cell * inC.cell);
						const double ox = o.x - lx * v.z, oy = o.y - ly * v.z;
						pairs.push_back({v.x, v.y, ox, oy, w, v.z});
						mx += w * v.x, my += w * v.y, mz += w * v.z, nx += w * ox, ny += w * oy, nz += w * o.z, W += w;
					}
					if (pairs.size() < 10)
						break;
					mx /= W, my /= W, mz /= W, nx /= W, ny /= W, nz /= W;
					double sc = 0, ss = 0;
					for (const auto& v : pairs)
					{
						const double ax = v[0] - mx, ay = v[1] - my, bx = v[2] - nx, by = v[3] - ny;
						sc += v[4] * (ax * bx + ay * by), ss += v[4] * (ax * by - ay * bx);
					}
					const double was = yaw, wx = tx, wy = ty, wz = tz;
					yaw = std::atan2(ss, sc);
					tx = nx - (std::cos(yaw) * mx - std::sin(yaw) * my), ty = ny - (std::sin(yaw) * mx + std::cos(yaw) * my), tz = nz - mz;
					// what is left, against the height
					double zz = 0, rx = 0, ry = 0;
					const double cn = std::cos(yaw), sn = std::sin(yaw);
					for (const auto& v : pairs)
					{
						const double z = v[5] - mz;
						zz += v[4] * z * z;
						rx += v[4] * z * (v[2] - (cn * v[0] - sn * v[1] + tx)), ry += v[4] * z * (v[3] - (sn * v[0] + cn * v[1] + ty));
					}
					zz += W * 0.04; // low objects: too little to tell the leaning
					const double ax = std::max(-0.08, std::min(0.08, lx + rx / zz)), ay = std::max(-0.08, std::min(0.08, ly + ry / zz));
					tx -= (ax - lx) * mz, ty -= (ay - ly) * mz;
					lx = ax, ly = ay;
					if (std::fabs(std::remainder(yaw - was, 2 * kPi)) < 1e-3 && std::fabs(tx - wx) + std::fabs(ty - wy) + std::fabs(tz - wz) < 5e-4)
						break;
				}
			}
			// how much of the example is here, how much of what is here belongs to it
			inC.build(C, 2 * tol);
			const double c = std::cos(yaw), s = std::sin(yaw);
			double seen = 0, all = 0, ok = 0, tot = 0, top = 0;
			for (const P3& v : V)
			{
				P3 o{};
				const double d2 = inC.nearest(c * v.x - s * v.y + tx + lx * v.z, s * v.x + c * v.y + ty + ly * v.z, v.z + tz, o);
				const double w = std::max(0.0, std::min(1.0, 2 - std::sqrt(d2) / tol)), g = weight(v.x, v.y);
				seen += g * w, all += g;
				if (w > 0.5)
					top = std::max(top, double(v.z));
			}
			for (const P3& v : C)
			{
				const double z = v.z - tz, x = v.x - tx - lx * z, y = v.y - ty - ly * z;
				const double u = c * x + s * y, w0 = -s * x + c * y;
				if (R.beyond(u, w0) > r || z < (R.onGround ? std::max(0.1, 2 * r) : -r) || z > height + r)
					continue;
				P3 o{};
				const double d2 = inT.nearest(u, w0, z, o);
				if (d2 >= inT.cell * inT.cell && unknown(u, w0, z))
					continue;
				const double g = weight(u, w0);
				ok += g * std::max(0.0, std::min(1.0, 2 - std::sqrt(d2) / tol)), tot += g;
			}
			h.x = q.x + tx, h.y = q.y + ty, h.z = q.z + tz, h.yaw = std::remainder(yaw, 2 * kPi);
			h.lean[0] = lx, h.lean[1] = ly;
			h.seen = all > 0 ? seen / all : 0, h.clean = tot > 0 ? ok / tot : 0;
			h.score = h.seen + h.clean > 0 ? 2 * h.seen * h.clean / (h.seen + h.clean) : 0;
			h.height = top;
		}
		return h;
	};
	auto parallel = [&](size_t count, double from, double to, auto&& f) {
		std::atomic<size_t> next{0};
		auto job = [&](int t) {
			for (;;)
			{
				const size_t k = next++;
				if (k >= count || stop)
					return;
				if (t == 0 && progress && !progress("Spresňujem nájdené", from + (to - from) * double(k) / double(count)))
					stop = true;
				f(k);
			}
		};
		std::vector<std::thread> pool;
		for (int t = 1; t < T1; ++t)
			pool.emplace_back(job, t);
		job(0);
		for (auto& th : pool)
			th.join();
		if (stop)
			throw slamkit::Cancelled{};
	};
	parallel(cand.size(), 0.6, 0.8, [&](size_t k) { hits[k] = align(cand[k], true); });
	// the promising ones once more with all points
	auto asCand = [](const Hit& h) { return Cand{float(h.x), float(h.y), float(h.z), float(h.yaw), 0}; };
	hits.erase(std::remove_if(hits.begin(), hits.end(), [&](const Hit& h) { return h.score < 0.7 * P.minScore; }), hits.end());
	std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.score > b.score; });
	if (hits.size() > 1200)
		hits.resize(1200);
	parallel(hits.size(), 0.8, 0.92, [&](size_t k) { hits[k] = align(asCand(hits[k]), false); });
	// the same object found twice (turned, shifted): most of its points already belong to a better hit
	std::vector<P3> few;
	for (size_t k = 0; k < T.size(); k += std::max<size_t>(1, T.size() / 200))
		few.push_back(T[k]);
	Near inSame;
	inSame.build(fine, std::max(2 * tol, 1.5 * r));
	auto once = [&](std::vector<Hit> hits, double least) {
		std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.score > b.score; });
		std::vector<Hit> out;
		for (const Hit& h : hits)
		{
			if (h.score < least || out.size() >= P.maxHits)
				break;
			bool twice = false;
			for (const Hit& o : out)
			{
				if (std::hypot(o.x - h.x, o.y - h.y) > 2.2 * R.radius || std::fabs(o.z - h.z) > height)
					continue;
				const double ch = std::cos(h.yaw), sh = std::sin(h.yaw), co = std::cos(o.yaw), so = std::sin(o.yaw);
				size_t in = 0;
				for (const P3& v : few)
				{
					const double x = ch * v.x - sh * v.y + h.x - o.x + (h.lean[0] - o.lean[0]) * v.z, y = sh * v.x + ch * v.y + h.y - o.y + (h.lean[1] - o.lean[1]) * v.z;
					P3 q{};
					in += inSame.nearest(co * x + so * y, -so * x + co * y, v.z + h.z - o.z, q) < inSame.cell * inSame.cell;
				}
				if (double(in) > 0.3 * double(few.size()))
				{
					twice = true;
					break;
				}
			}
			if (!twice)
				out.push_back(h);
		}
		return out;
	};
	// turned around the pole: a leaning pole alone fits at every angle, look for the best one
	std::vector<Hit> out = once(std::move(hits), P.minScore * (heavy > 1 ? 0.75 : 1.0));
	if (heavy > 1 && yaws.size() > 1)
		parallel(out.size(), 0.92, 1.0, [&](size_t k) {
			const Hit h = out[k];
			const double px = h.x + std::cos(h.yaw) * ax - std::sin(h.yaw) * ay, py = h.y + std::sin(h.yaw) * ax + std::cos(h.yaw) * ay;
			const int m = 16;
			for (int i = 1; i < m; ++i)
			{
				const double w = h.yaw + 2 * kPi * i / m;
				const Cand c{float(px - (std::cos(w) * ax - std::sin(w) * ay)), float(py - (std::sin(w) * ax + std::cos(w) * ay)), float(h.z), float(w), 0};
				const Hit g = align(c, false);
				if (g.score > out[k].score)
					out[k] = g;
			}
		});
	return once(std::move(out), P.minScore);
}

// ------------------------------------------------------------------------------------------- patterns

void Finder::Impl::findLevel(double x, double y, double z)
{
	if (sheet)
		return;
	// the lowest surface everywhere, unless the example lies on a higher one (a floor of a building)
	const int ci = std::max(0, std::min(cells.nx - 1, int((x - cells.x0) / cells.size))), cj = std::max(0, std::min(cells.ny - 1, int((y - cells.y0) / cells.size)));
	auto lowest = [&](size_t c, double from) {
		std::vector<float> v;
		const size_t m = cells.start[c + 1] - cells.start[c], step = std::max<size_t>(1, m / 3000);
		for (size_t k = 0; k < m; k += step)
		{
			const float h = p(cells.index[cells.start[c] + k])[2];
			if (h > from)
				v.push_back(h);
		}
		if (v.size() < 8)
			return std::numeric_limits<float>::quiet_NaN();
		const size_t q = v.size() / 20;
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(q), v.end());
		return v[q];
	};
	const size_t c0 = size_t(cj) * size_t(cells.nx) + size_t(ci);
	const float low = lowest(c0, -1e30);
	const bool storey = low < z - 0.7;
	const double want = storey ? z : -1e300;
	if (!level.empty() && levelOf == want)
		return;
	level.assign(size_t(cells.nx) * size_t(cells.ny), std::numeric_limits<float>::quiet_NaN());
	slamkit::parallelFor(level.size(), threads, "Povrch", {}, [&](size_t a, size_t b) {
		for (size_t c = a; c < b; ++c)
			if (cells.start[c + 1] > cells.start[c])
				level[c] = lowest(c, storey ? z - 0.7 : -1e30);
	});
	levelOf = want;
}

double Finder::Impl::levelAt(double x, double y) const
{
	if (sheet)
		return 0;
	const double fx = (x - cells.x0) / cells.size - 0.5, fy = (y - cells.y0) / cells.size - 0.5;
	const int i = int(std::floor(fx)), j = int(std::floor(fy));
	auto at = [&](int a, int b) { return a < 0 || b < 0 || a >= cells.nx || b >= cells.ny ? std::numeric_limits<float>::quiet_NaN() : level[size_t(b) * size_t(cells.nx) + size_t(a)]; };
	const double ax = fx - i, ay = fy - j;
	const float own = at(int(std::floor((x - cells.x0) / cells.size)), int(std::floor((y - cells.y0) / cells.size)));
	double s = 0, w = 0;
	for (int k = 0; k < 4; ++k)
	{
		const float v = at(i + (k & 1), j + (k >> 1));
		if (std::isnan(v) || std::fabs(v - own) > 0.3)
			continue; // a wall, a step, nothing
		const double q = ((k & 1) ? ax : 1 - ax) * ((k >> 1) ? ay : 1 - ay);
		s += q * v, w += q;
	}
	return w > 0 ? s / w : double(own);
}

Finder::Impl::Picture Finder::Impl::picture(double ax, double ay, double bx, double by, double g, double flatten) const
{
	Picture q;
	q.g = g, q.x0 = ax, q.y0 = ay;
	q.w = std::max(2, int(std::ceil((bx - ax) / g))), q.h = std::max(2, int(std::ceil((by - ay) / g)));
	const size_t m = size_t(q.w) * size_t(q.h);
	std::vector<float> cnt(m, 0);
	q.v[0].assign(m, 0), q.v[1].assign(m, 0), q.ok.assign(m, 0);
	cells.forBox(ax, ay, bx, by, [&](const uint32_t* idx, size_t k) {
		// dense places: enough points for the mean of every pixel
		const size_t step = std::max<size_t>(1, size_t(double(k) * g * g / (cells.size * cells.size) / 6));
		for (size_t i = 0; i < k; i += step)
		{
			const float* a = p(idx[i]);
			const int cx = int(std::floor((a[0] - ax) / g)), cy = int(std::floor((a[1] - ay) / g));
			if (cx < 0 || cy < 0 || cx >= q.w || cy >= q.h)
				continue;
			double dz = a[2] - levelAt(a[0], a[1]);
			if (!(std::fabs(dz) < band))
				continue;
			if (sheet)
				dz = std::max(-0.1, std::min(0.1, dz)); // a frame and the hole in it: both are simply "not the wall"
			const size_t c = size_t(cy) * size_t(q.w) + size_t(cx);
			q.v[0][c] += intensity ? intensity(idx[i]) : 0.f, q.v[1][c] += float(dz), cnt[c] += 1;
		}
	});
	for (size_t c = 0; c < m; ++c)
		if (cnt[c] > 0)
			q.v[0][c] /= cnt[c], q.v[1][c] /= cnt[c], q.ok[c] = 1;
	// the relief against the mean of the surroundings
	{
		const int r = std::max(2, int(flatten / g));
		std::vector<double> S((size_t(q.w) + 1) * (size_t(q.h) + 1), 0), N(S.size(), 0);
		const size_t W = size_t(q.w) + 1;
		for (int j = 0; j < q.h; ++j)
			for (int i = 0; i < q.w; ++i)
			{
				const size_t c = size_t(j) * size_t(q.w) + size_t(i), t = (size_t(j) + 1) * W + size_t(i) + 1;
				S[t] = S[t - 1] + S[t - W] - S[t - W - 1] + (q.ok[c] ? q.v[1][c] : 0.f);
				N[t] = N[t - 1] + N[t - W] - N[t - W - 1] + q.ok[c];
			}
		std::vector<float> z(m, 0);
		for (int j = 0; j < q.h; ++j)
			for (int i = 0; i < q.w; ++i)
			{
				const size_t c = size_t(j) * size_t(q.w) + size_t(i);
				if (!q.ok[c])
					continue;
				const size_t a = size_t(std::max(0, j - r)) * W, b = size_t(std::min(q.h, j + r + 1)) * W, l = size_t(std::max(0, i - r)), h = size_t(std::min(q.w, i + r + 1));
				const double n1 = N[b + h] - N[a + h] - N[b + l] + N[a + l];
				z[c] = float(q.v[1][c] - (S[b + h] - S[a + h] - S[b + l] + S[a + l]) / std::max(1.0, n1));
			}
		q.v[1].swap(z);
	}
	return q;
}

Finder::Impl::Pattern Finder::Impl::pattern(const Region& R, double g) const
{
	Pattern P;
	const double rim = rimOf(R), r = R.radius + rim; // a little of the surroundings belongs to the pattern
	const Picture q = picture(R.x - r - 2 * g, R.y - r - 2 * g, R.x + r + 2 * g, R.y + r + 2 * g, g, 2 * R.radius);
	double noise[2] = {0, 0}, mean[2] = {0, 0};
	size_t pairs = 0;
	for (int j = 1; j + 1 < q.h; ++j)
		for (int i = 1; i + 1 < q.w; ++i)
		{
			const double x = q.x0 + (i + 0.5) * g - R.x, y = q.y0 + (j + 0.5) * g - R.y;
			const size_t c = size_t(j) * size_t(q.w) + size_t(i);
			if (!q.ok[c] || R.beyond(x, y) > rim)
				continue;
			P.px.push_back({float(x), float(y), q.v[0][c], q.v[1][c]});
			if (q.ok[c + 1] && q.ok[c + size_t(q.w)])
			{
				for (int k = 0; k < 2; ++k)
					noise[k] += std::min(std::fabs(q.v[k][c + 1] - q.v[k][c]), std::fabs(q.v[k][c + size_t(q.w)] - q.v[k][c]));
				++pairs;
			}
		}
	if (P.px.size() < 60 || pairs < 30)
		return P;
	for (int k = 0; k < 2; ++k)
	{
		// a slope or a slow change of the brightness is not a pattern
		double xx = 0, yy = 0, xv = 0, yv = 0;
		for (const auto& a : P.px)
			mean[k] += a[size_t(2 + k)], xx += a[0] * a[0], yy += a[1] * a[1];
		mean[k] /= double(P.px.size());
		for (const auto& a : P.px)
			xv += a[0] * (a[size_t(2 + k)] - mean[k]), yv += a[1] * (a[size_t(2 + k)] - mean[k]);
		for (auto& a : P.px)
			a[size_t(2 + k)] -= float(xv / xx * a[0] + yv / yy * a[1]);
		for (const auto& a : P.px)
			P.sd[k] += (a[size_t(2 + k)] - mean[k]) * (a[size_t(2 + k)] - mean[k]);
		P.sd[k] = std::sqrt(P.sd[k] / double(P.px.size()));
		noise[k] /= double(pairs);
		// how much of the picture is a pattern and not noise
		P.weight[k] = P.sd[k] > 0 ? std::max(0.0, P.sd[k] / (noise[k] + 1e-9) - 1.5) : 0;
	}
	if (!intensity || P.sd[0] < 1e-6)
		P.weight[0] = 0;
	if (P.sd[1] < 0.002)
		P.weight[1] = 0; // under 2 mm: only roughness and noise
	const double w = P.weight[0] + P.weight[1];
	if (w <= 0)
		return P;
	P.weight[0] /= w, P.weight[1] /= w;
	// size of what stands out from the prevailing value
	const int k = P.weight[0] >= P.weight[1] ? 0 : 1;
	std::vector<float> v;
	for (const auto& a : P.px)
		v.push_back(a[size_t(2 + k)]);
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
	const double mid = v[v.size() / 2];
	double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, n1 = 0;
	for (const auto& a : P.px)
		if (std::fabs(a[size_t(2 + k)] - mid) > P.sd[k] && R.beyond(a[0], a[1]) <= 0)
			sx += a[0], sy += a[1], sxx += a[0] * a[0], syy += a[1] * a[1], sxy += a[0] * a[1], n1 += 1;
	P.across[0] = P.across[1] = R.radius;
	if (n1 > 10)
	{
		sx /= n1, sy /= n1;
		sxx = sxx / n1 - sx * sx, syy = syy / n1 - sy * sy, sxy = sxy / n1 - sx * sy;
		const double t = 0.5 * (sxx + syy), u = std::sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
		P.dir = 0.5 * std::atan2(2 * sxy, sxx - syy);
		P.across[0] = std::min(R.radius, 1.8 * std::sqrt(t + u)), P.across[1] = std::min(R.radius, 1.8 * std::sqrt(std::max(0.0, t - u)));
	}
	return P;
}

Rect Finder::Impl::standsOut(const Region& R, double g, int channel, const double* seed) const
{
	Pattern P = pattern(R, g);
	if (P.weight[channel] <= 0)
		return Rect();
	const size_t k = size_t(2 + channel);
	{
		// means of a few pixels: a cover only a little darker than the asphalt is lost in the noise otherwise
		const int h = std::max(1, std::min(int(std::lround(R.radius / (14 * g))), int(std::lround(0.03 / g))));
		const int m = int((R.radius + rimOf(R)) / g) + 4, w = 2 * m + 1;
		std::vector<float> v(size_t(w) * size_t(w), 0), n(v.size(), 0);
		auto cell = [&](const std::array<float, 4>& a, int dx, int dy) { return size_t(std::lround(a[1] / g) + m + dy) * size_t(w) + size_t(std::lround(a[0] / g) + m + dx); };
		for (const auto& a : P.px)
			v[cell(a, 0, 0)] = a[k], n[cell(a, 0, 0)] = 1;
		for (auto& a : P.px)
		{
			const int cx = int(std::lround(a[0] / g)) + m, cy = int(std::lround(a[1] / g)) + m;
			float t = 0, c = 0;
			for (int y = std::max(0, cy - h); y <= std::min(w - 1, cy + h); ++y)
				for (int x = std::max(0, cx - h); x <= std::min(w - 1, cx + h); ++x)
					t += v[size_t(y) * size_t(w) + size_t(x)], c += n[size_t(y) * size_t(w) + size_t(x)];
			a[k] = t / c;
		}
	}
	std::vector<float> outside, in;
	for (const auto& a : P.px)
		(R.beyond(a[0], a[1]) > 0 ? outside : in).push_back(a[k]);
	if (outside.size() <= 20 || in.size() <= 20)
		return Rect();
	auto quantile = [](std::vector<float>& v, double q) {
		const size_t i = size_t(q * double(v.size() - 1));
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(i), v.end());
		return double(v[i]);
	};
	const double mid = quantile(outside, 0.5);
	for (float& v : outside)
		v = float(std::fabs(v - mid));
	for (float& v : in)
		v = float(std::fabs(v - mid));
	const double noise = 2.5 * 1.48 * quantile(outside, 0.5);
	double least = std::max(noise, 0.4 * quantile(in, 0.95));
	// half way between the surroundings and the object: its edges stay where they are
	for (int it = 0; it < 3; ++it)
	{
		std::vector<float> on;
		for (float v : in)
			if (v > least)
				on.push_back(v);
		if (on.size() < 10)
			break;
		least = std::max(noise, 0.5 * quantile(on, 0.5));
	}
	std::vector<P2> p;
	for (const auto& a : P.px)
		if (std::fabs(a[k] - mid) > least && R.beyond(a[0], a[1]) <= 0)
			p.push_back({a[0], a[1]});
	if (seed && !p.empty())
	{
		// pieces joined over gaps of two pixels
		const int m = int(R.radius / g) + 4, w = 2 * m + 1;
		std::vector<int> at(size_t(w) * size_t(w), -1);
		auto cell = [&](const P2& a) { return std::array<int, 2>{int(std::lround(a[0] / g)) + m, int(std::lround(a[1] / g)) + m}; };
		size_t first = 0;
		for (size_t i = 0; i < p.size(); ++i)
		{
			const auto c = cell(p[i]);
			at[size_t(c[1]) * size_t(w) + size_t(c[0])] = int(i);
			if (std::hypot(p[i][0] - seed[0], p[i][1] - seed[1]) < std::hypot(p[first][0] - seed[0], p[first][1] - seed[1]))
				first = i;
		}
		std::vector<char> in2(p.size(), 0);
		std::vector<size_t> stack{first};
		in2[first] = 1;
		std::vector<P2> piece;
		while (!stack.empty())
		{
			const size_t i = stack.back();
			stack.pop_back();
			piece.push_back(p[i]);
			const auto c = cell(p[i]);
			for (int dy = -3; dy <= 3; ++dy)
				for (int dx = -3; dx <= 3; ++dx)
				{
					const int x = c[0] + dx, y = c[1] + dy;
					const int n = x < 0 || y < 0 || x >= w || y >= w ? -1 : at[size_t(y) * size_t(w) + size_t(x)];
					if (n >= 0 && !in2[size_t(n)])
						in2[size_t(n)] = 1, stack.push_back(size_t(n));
				}
		}
		p.swap(piece);
	}
	if (p.size() <= 15)
		return Rect();
	Rect q = rectangleOf(p);
	q.length += g, q.width += g; // from the middles of the pixels to their edges
	q.filled = double(p.size()) * g * g / (q.length * q.width);
	return q;
}

double Finder::Impl::compare(const Picture& q, const std::vector<std::array<float, 4>>& px, const Pattern& P, double x, double y, double c, double s) const
{
	double n1 = 0;
	Sums S[2];
	for (const auto& t : px)
	{
		float v[2];
		if (!q.at(x + c * t[0] - s * t[1], y + s * t[0] + c * t[1], v))
			continue;
		n1 += 1;
		for (size_t k = 0; k < 2; ++k)
		{
			if (P.weight[k] <= 0)
				continue;
			Sums& m = S[k];
			const double a = t[2 + k], b = v[k], u = t[0], w = t[1];
			m.x += u, m.y += w, m.xx += u * u, m.yy += w * w, m.a += a, m.b += b, m.aa += a * a, m.bb += b * b, m.ab += a * b;
			m.xa += u * a, m.ya += w * a, m.xb += u * b, m.yb += w * b;
		}
	}
	if (n1 < 0.55 * double(px.size()))
		return 0;
	double sum = 0;
	for (size_t k = 0; k < 2; ++k)
	{
		double e = 0, va = 0, vb = 0;
		S[k].n = n1;
		if (P.weight[k] <= 0 || !S[k].solve(e, va, vb))
			continue;
		// the same drawing, but much paler (or stronger) is something else
		const double ratio = std::sqrt(vb / va);
		sum += P.weight[k] * e * std::min(1.0, ratio / 0.4) * std::min(1.0, 3.5 / ratio);
	}
	return std::max(0.0, sum) * std::sqrt(n1 / double(px.size()));
}

std::vector<Hit> Finder::Impl::searchFlat(const Example& E, const Figure& F, const Params& P, const slamkit::Progress& progress)
{
	const Region& R = E.region;
	findLevel(R.x, R.y, R.ground);
	const double g = E.voxel;
	// coarse pixels: fine enough for the narrow side of the pattern
	const Pattern fine = pattern(R, g);
	if (fine.weight[0] + fine.weight[1] <= 0)
		return {};
	const double gc = std::max(g, std::min(0.12, std::min(R.radius / 5, std::max(fine.across[1] / 1.5, 0.02))));
	const Pattern coarse = pattern(R, gc);
	if (coarse.weight[0] + coarse.weight[1] <= 0)
		return {};
	const double reach = R.radius + rimOf(R);

	// ---- pixels in the order from which a difference is seen soonest, angles that change the picture
	std::vector<std::array<float, 4>> px = coarse.px;
	{
		uint32_t seed = 12345;
		for (size_t k = px.size() - 1; k > 0; --k)
			seed = seed * 1664525u + 1013904223u, std::swap(px[k], px[size_t(seed >> 8) % (k + 1)]);
		if (px.size() > 700)
			px.resize(700);
	}
	const int turns = std::max(8, std::min(90, int(std::ceil(2 * kPi * std::max(fine.across[0], 2 * gc) / (1.5 * gc)))));
	const Picture own = picture(R.x - 2 * reach, R.y - 2 * reach, R.x + 2 * reach, R.y + 2 * reach, gc, 2 * R.radius);
	std::vector<double> yaws;
	if (sheet)
		yaws.push_back(0);
	else
	{
		const double self = std::max(0.3, compare(own, px, coarse, R.x, R.y, 1, 0));
		for (int k = 0; k < turns; ++k)
		{
			const double a = 2 * kPi * k / turns;
			bool same = false;
			for (double b : yaws)
				same |= compare(own, px, coarse, R.x, R.y, std::cos(a - b), std::sin(a - b)) > 0.93 * self;
			if (!same)
				yaws.push_back(a);
		}
	}

	// ---- the whole cloud by windows: every pixel at every angle
	const double win = std::max(8.0, 16 * R.radius);
	std::vector<std::array<int, 2>> windows;
	for (int j = 0; lo[1] + j * win <= hi[1]; ++j)
		for (int i = 0; lo[0] + i * win <= hi[0]; ++i)
		{
			size_t m = 0;
			cells.forBox(lo[0] + i * win, lo[1] + j * win, lo[0] + (i + 1) * win, lo[1] + (j + 1) * win, [&](const uint32_t*, size_t k) { m += k; });
			if (m > 200)
				windows.push_back({i, j});
		}
	std::atomic<bool> stop{false};
	const int T1 = std::max(1, threads);
	std::vector<std::vector<Cand>> found{size_t(T1)};
	auto parallel = [&](size_t count, const char* what, double from, double to, auto&& f) {
		std::atomic<size_t> next{0};
		auto job = [&](int t) {
			for (;;)
			{
				const size_t k = next++;
				if (k >= count || stop)
					return;
				if (t == 0 && progress && !progress(what, from + (to - from) * double(k) / double(count)))
					stop = true;
				f(k, t);
			}
		};
		std::vector<std::thread> pool;
		for (int t = 1; t < T1; ++t)
			pool.emplace_back(job, t);
		job(0);
		for (auto& th : pool)
			th.join();
		if (stop)
			throw slamkit::Cancelled{};
	};
	const size_t n0 = std::min<size_t>(px.size(), 36), n1 = std::min<size_t>(px.size(), 150);
	parallel(windows.size(), "Porovnávam so vzorom", 0.05, 0.75, [&](size_t k, int t) {
		const double ax = lo[0] + windows[k][0] * win, ay = lo[1] + windows[k][1] * win;
		const Picture q = picture(ax - reach - gc, ay - reach - gc, ax + win + reach + gc, ay + win + reach + gc, gc, 2 * R.radius);
		const int mx = int(std::ceil(reach / gc)) + 1;
		const int m = std::min(q.w, q.h) > 2 * mx ? 1 : 0;
		if (!m)
			return;
		struct Off
		{
			int d;
			float v[2], x, y;
		};
		std::vector<std::vector<Off>> tab(yaws.size());
		for (size_t w = 0; w < yaws.size(); ++w)
		{
			const double c = std::cos(yaws[w]), s = std::sin(yaws[w]);
			for (const auto& u : px)
				tab[w].push_back({int(std::lround((s * u[0] + c * u[1]) / gc)) * q.w + int(std::lround((c * u[0] - s * u[1]) / gc)), {u[2], u[3]}, u[0] / float(reach), u[1] / float(reach)});
		}
		// only the channel(s) with a pattern
		const bool use[2] = {coarse.weight[0] > 0.05, coarse.weight[1] > 0.05};
		float base[2] = {0, 0};
		{
			double sum[2] = {0, 0}, cnt = 1;
			for (size_t c = 0; c < q.ok.size(); ++c)
				if (q.ok[c])
					sum[0] += q.v[0][c], sum[1] += q.v[1][c], cnt += 1;
			base[0] = float(sum[0] / cnt), base[1] = float(sum[1] / cnt);
		}
		auto ncc = [&](size_t at, const std::vector<Off>& o, size_t m0) {
			// floats: this is the loop where the time goes
			struct F
			{
				float a = 0, b = 0, aa = 0, bb = 0, ab = 0, xa = 0, ya = 0, xb = 0, yb = 0;
			} f[2];
			float n1 = 0, xx = 0, yy = 0, sx = 0, sy = 0;
			for (size_t i = 0; i < m0; ++i)
			{
				const Off& t = o[i];
				const size_t c = size_t(std::ptrdiff_t(at) + t.d);
				if (!q.ok[c])
					continue;
				n1 += 1, xx += t.x * t.x, yy += t.y * t.y, sx += t.x, sy += t.y;
				for (size_t h = 0; h < 2; ++h)
					if (use[h])
					{
						const float a = t.v[h], b = q.v[h][c] - base[h];
						F& m = f[h];
						m.a += a, m.b += b, m.aa += a * a, m.bb += b * b, m.ab += a * b, m.xa += t.x * a, m.ya += t.y * a, m.xb += t.x * b, m.yb += t.y * b;
					}
			}
			if (n1 < 0.55f * float(m0))
				return 0.0;
			double sum = 0;
			for (size_t h = 0; h < 2; ++h)
			{
				if (!use[h])
					continue;
				const F& m = f[h];
				Sums S;
				S.n = n1, S.x = sx, S.y = sy, S.xx = xx, S.yy = yy, S.a = m.a, S.b = m.b, S.aa = m.aa, S.bb = m.bb, S.ab = m.ab, S.xa = m.xa, S.ya = m.ya, S.xb = m.xb, S.yb = m.yb;
				double e = 0, va = 0, vb = 0;
				if (S.solve(e, va, vb) && vb > 0.03 * va)
					sum += coarse.weight[h] * e;
			}
			return sum;
		};
		// contrast of the surroundings of every pixel (sums over rectangles): plain places are left out
		const size_t W = size_t(q.w) + 1;
		std::vector<double> S1[2], S2[2], N(W * (size_t(q.h) + 1), 0);
		for (size_t h = 0; h < 2; ++h)
			if (use[h])
				S1[h].assign(N.size(), 0), S2[h].assign(N.size(), 0);
		for (int j = 0; j < q.h; ++j)
			for (int i = 0; i < q.w; ++i)
			{
				const size_t c = size_t(j) * size_t(q.w) + size_t(i), u = (size_t(j) + 1) * W + size_t(i) + 1;
				N[u] = N[u - 1] + N[u - W] - N[u - W - 1] + q.ok[c];
				for (size_t h = 0; h < 2; ++h)
					if (use[h])
					{
						const double v = q.ok[c] ? q.v[h][c] : 0;
						S1[h][u] = S1[h][u - 1] + S1[h][u - W] - S1[h][u - W - 1] + v;
						S2[h][u] = S2[h][u - 1] + S2[h][u - W] - S2[h][u - W - 1] + v * v;
					}
			}
		const int half = mx - 1;
		auto plain = [&](int i, int j) {
			const size_t a = size_t(j - half) * W, b = size_t(j + half + 1) * W, l = size_t(i - half), r = size_t(i + half + 1);
			auto box = [&](const std::vector<double>& S) { return S[b + r] - S[a + r] - S[b + l] + S[a + l]; };
			const double n1 = box(N);
			if (n1 < 0.4 * double((2 * half + 1) * (2 * half + 1)))
				return true;
			for (size_t h = 0; h < 2; ++h)
				if (use[h] && box(S2[h]) / n1 - box(S1[h]) * box(S1[h]) / n1 / n1 > 0.03 * coarse.sd[h] * coarse.sd[h])
					return false;
			return true;
		};
		std::vector<Cand> here;
		for (int j = mx; j < q.h - mx; ++j)
			for (int i = mx; i < q.w - mx; ++i)
			{
				const size_t at = size_t(j) * size_t(q.w) + size_t(i);
				Cand best{0, 0, 0, 0, 0};
				if (plain(i, j))
					continue;
				for (size_t w = 0; w < yaws.size(); ++w)
				{
					if (ncc(at, tab[w], n0) < 0.25 || ncc(at, tab[w], n1) < 0.3)
						continue;
					const double v = ncc(at, tab[w], px.size());
					if (v > best.score)
						best.score = float(v), best.yaw = float(yaws[w]);
				}
				if (best.score > 0.42)
				{
					best.x = float(q.x0 + (i + 0.5) * gc), best.y = float(q.y0 + (j + 0.5) * gc);
					here.push_back(best);
				}
			}
		here = strongest(here, std::max(2.5 * gc, 0.5 * fine.across[1]), 1e6, 100000);
		found[size_t(t)].insert(found[size_t(t)].end(), here.begin(), here.end());
	});
	std::vector<Cand> all;
	for (auto& f : found)
		all.insert(all.end(), f.begin(), f.end());
	const std::vector<Cand> cand = strongest(all, std::max(2.5 * gc, 0.5 * fine.across[1]), 1e6, 2500);

	// ---- the place and the angle on fine pixels
	std::vector<std::array<float, 4>> fp;
	const double step = std::max(1.0, double(fine.px.size()) / 1600); // not whole: no pixel columns left out
	for (double k = 0; k < double(fine.px.size()); k += step)
		fp.push_back(fine.px[size_t(k)]);
	std::vector<Hit> hits(cand.size());
	auto climb = [&](double* at, double first) {
		const double x0 = at[0], y0 = at[1], m = reach + 2.5 * gc;
		const Picture q = picture(x0 - m, y0 - m, x0 + m, y0 + m, g, 2 * R.radius);
		auto value = [&](const double* a) { return compare(q, fp, fine, a[0], a[1], std::cos(a[2]), std::sin(a[2])); };
		double best = value(at);
		double st[3] = {first * gc, first * gc, first * 0.7 * 2 * kPi / turns};
		for (int it = 0; it < 7; ++it)
		{
			for (bool moved = true; moved;)
			{
				moved = false;
				for (int d = 0; d < 6; ++d)
				{
					double b[3] = {at[0], at[1], at[2]};
					b[d / 2] += (d & 1 ? 1 : -1) * st[d / 2];
					if (std::fabs(b[0] - x0) > 2 * gc || std::fabs(b[1] - y0) > 2 * gc || (sheet && std::fabs(b[2]) > 0.12))
						continue;
					const double v = value(b);
					if (v > best + 1e-6)
						best = v, std::copy(b, b + 3, at), moved = true;
				}
			}
			for (double& s : st)
				s *= 0.5;
		}
		return best;
	};
	auto set = [&](Hit& h, const double* at, double score) {
		h.x = at[0], h.y = at[1], h.z = levelAt(at[0], at[1]), h.yaw = std::remainder(at[2], 2 * kPi);
		h.score = h.seen = h.clean = std::min(1.0, score);
	};
	parallel(cand.size(), "Spresňujem nájdené", 0.75, 0.95, [&](size_t k, int) {
		double at[3] = {cand[k].x, cand[k].y, cand[k].yaw};
		const double score = climb(at, 1);
		set(hits[k], at, score);
	});
	const double ea = std::max(fine.across[0], 0.35 * R.radius) + g, eb = std::max(fine.across[1], 0.15 * R.radius) + g;
	auto once = [&]() {
		std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.score > b.score; });
		std::vector<Hit> out;
		for (const Hit& h : hits)
		{
			if (h.score < P.minScore || out.size() >= P.maxHits)
				break;
			bool twice = false;
			for (const Hit& o : out)
			{
				const double dx = h.x - o.x, dy = h.y - o.y, a = o.yaw + fine.dir, u = std::cos(a) * dx + std::sin(a) * dy, v = -std::sin(a) * dx + std::cos(a) * dy;
				twice |= u * u / (ea * ea) + v * v / (eb * eb) < 1.44;
			}
			if (!twice)
				out.push_back(h);
		}
		hits.swap(out);
	};
	once();
	// a long narrow pattern found shifted along itself: from the middle of what is really there
	parallel(hits.size(), "Spresňujem nájdené", 0.95, 1.0, [&](size_t k, int) {
		Hit& h = hits[k];
		double to[3] = {h.x, h.y, h.yaw};
		if (!measure(R, F, std::max(0.01, 0.5 * g), to[0], to[1], to[2]) || std::hypot(to[0] - h.x, to[1] - h.y) < 0.5 * g)
			return;
		const double score = climb(to, 0.5);
		if (score > h.score)
			set(h, to, score);
	});
	once();
	return hits;
}

std::vector<Hit> Finder::search(const Example& e, const Params& P, const slamkit::Progress& progress)
{
	d->prepare(P.threads, progress);
	if (P.threads > 0)
		d->threads = P.threads;
	if (!e.error.empty())
		return {};
	if (e.kind == KIND_WALL)
		return d->searchWall(e, P, progress);
	return e.kind == KIND_FLAT ? d->searchFlat(e, figure(e), P, progress) : d->searchShape(e, P, progress);
}

// ------------------------------------------------------------------------------------------- drawing

Figure Finder::figure(const Example& E, int outline)
{
	d->prepare(0, {});
	Figure F;
	const Region& R = E.region;
	if (E.kind == KIND_WALL)
	{
		// measured on the wall laid out flat: length = horizontally, width = up
		const std::shared_ptr<Sheet> S = d->frontOf(R);
		Example W = E;
		W.region = S->region(R), W.kind = KIND_FLAT;
		W.points.resize(S->count(W.region)); // only their number counts
		F = S->f->figure(W, outline);
		F.dir = std::remainder(F.dir, kPi);
		if (std::fabs(F.dir) > kPi / 4)
			std::swap(F.length, F.width), F.dir -= std::copysign(kPi / 2, F.dir);
		if (std::fabs(F.dir) < 0.06)
			F.dir = 0; // upright, what is left is noise
		return F;
	}
	Rect Q;
	Q.length = Q.width = 2 * R.radius, Q.round = !R.box;
	if (R.box)
		Q.length = R.length, Q.width = R.width, Q.dir = R.dir;
	if (E.kind == KIND_FLAT)
	{
		// as fine as the points allow (about two in a pixel)
		const double g = std::max(0.01, std::min(E.voxel, std::sqrt(2 * kPi * R.radius * R.radius / double(std::max<size_t>(1, E.points.size())))));
		d->findLevel(R.x, R.y, R.ground);
		// in the intensity or in the relief: where it fills the mark better; a few specks are not the
		// object, then it is the marked circle itself
		double fits = 0.8;
		for (int channel = 0; channel < 2; ++channel)
		{
			const Rect q = d->standsOut(R, g, channel);
			const double fill = (std::hypot(q.x, q.y) + (q.round ? 0.5 * q.length : 0.5 * std::hypot(q.length, q.width))) / R.radius;
			const double how = 1 - std::fabs(fill - 0.9) - 0.5 * std::hypot(q.x, q.y) / R.radius;
			if (R.box)
			{
				// set by hand: drawn as it is, measured only when there really is something of this size
				const double l = std::max(R.length, R.width), w = std::min(R.length, R.width);
				if (F.channel < 0 && std::fabs(q.length - l) < std::max(0.04, 0.12 * l) && std::fabs(q.width - w) < std::max(0.04, 0.3 * w) && std::hypot(q.x, q.y) < 0.15 * w + 0.02)
					F.channel = channel;
			}
			else if (q.length > 0.8 * R.radius && how > (channel ? fits + 0.05 : 0.0))
				Q = q, fits = how, F.channel = channel;
		}
	}
	else
	{
		std::vector<P3> pts;
		for (uint32_t i : E.points)
			pts.push_back({float(d->p(i)[0] - R.x), float(d->p(i)[1] - R.y), float(d->p(i)[2] - R.z0)});
		pts = thin(pts, 0.01);
		const double height = R.z1 - R.z0;
		double ax = 0, ay = 0;
		poleAxis(pts, ax, ay);
		// a pole: the lower part of the object is one narrow column
		const double low = std::max(0.3, 0.4 * height);
		std::vector<P3> foot;
		size_t lower = 0;
		std::vector<char> slice(size_t(low / 0.05) + 2, 0);
		for (const P3& v : pts)
			if (v.z < low)
			{
				++lower;
				if (std::hypot(v.x - ax, v.y - ay) < 0.25)
					foot.push_back(v), slice[size_t(std::max(0.f, v.z) / 0.05)] = 1;
			}
		const double filled = double(std::count(slice.begin(), slice.end(), 1)) / (low / 0.05);
		F.plates = platesOf(pts, height);
		// a cut of something longer (guardrail, fence, wall behind it) is not a plate of this object
		F.plates.erase(std::remove_if(F.plates.begin(), F.plates.end(), [&](const Plate& q) { return d->goesOn(E, q); }), F.plates.end());
		double onPlates = 0;
		for (const Plate& q : F.plates)
			onPlates = std::max(onPlates, q.height / height);
		F.pole = height > 0.4 && !(onPlates > 0.8 && F.plates[0].width > 0.25) && filled > 0.6 && foot.size() > 30 && double(foot.size()) > 0.6 * double(lower);
		std::vector<P2> flat;
		if (F.pole)
		{
			// upright line of the pole, then its section
			double bx = 0, by = 0;
			for (int it = 0; it < 4; ++it)
			{
				double n = 0, sz = 0, szz = 0, sx = 0, sy = 0, sxz = 0, syz = 0;
				for (const P3& v : pts)
				{
					if (std::hypot(v.x - ax - bx * v.z, v.y - ay - by * v.z) > (it ? 0.15 : 0.2))
						continue;
					n += 1, sz += v.z, szz += v.z * v.z, sx += v.x, sy += v.y, sxz += v.x * v.z, syz += v.y * v.z;
				}
				const double det = n * szz - sz * sz;
				if (n < 20 || det < 1e-6 * n * n)
					break;
				bx = (n * sxz - sz * sx) / det, by = (n * syz - sz * sy) / det;
				bx = std::max(-0.1, std::min(0.1, bx)), by = std::max(-0.1, std::min(0.1, by));
				ax = (sx - bx * sz) / n, ay = (sy - by * sz) / n;
			}
			if (height < 1.5)
				bx = by = 0, poleAxis(foot, ax, ay); // too low to tell
			F.lean[0] = bx, F.lean[1] = by;
			for (const P3& v : foot)
				if (std::hypot(v.x - ax - bx * v.z, v.y - ay - by * v.z) < 0.2)
					flat.push_back({v.x - bx * v.z, v.y - by * v.z});
		}
		else
			for (const P3& v : pts)
				flat.push_back({v.x, v.y});
		double cx, cy, r;
		if (F.pole && circleOf(flat, cx, cy, r) && r > 0.01 && r < 0.25)
			Q.x = cx, Q.y = cy, Q.length = Q.width = 2 * r, Q.round = true;
		else if ((F.pole || !R.box) && flat.size() > 10)
			Q = rectangleOf(flat);
	}
	if (outline != OUTLINE_AUTO)
		Q.round = outline == OUTLINE_CIRCLE;
	F.x = Q.x, F.y = Q.y, F.dir = Q.dir, F.round = Q.round;
	F.length = Q.length, F.width = Q.width;
	if (F.round)
		F.length = F.width = 0.5 * (Q.length + Q.width);
	// a side of a thick pole looks like a narrow plate
	if (F.pole)
		F.plates.erase(std::remove_if(F.plates.begin(), F.plates.end(),
		                              [&](const Plate& q) {
			                              const double thick = std::min(0.5, std::max(F.length, F.width));
			                              return q.width < 1.15 * thick + 0.03 && std::hypot(q.x - F.x - F.lean[0] * q.z, q.y - F.y - F.lean[1] * q.z) < 0.5 * thick + 0.06;
		                              }),
		               F.plates.end());
	return F;
}

bool Finder::Impl::measure(const Region& R, const Figure& F, double g, double& x, double& y, double& yaw) const
{
	if (F.channel < 0)
		return false;
	Region T = R;
	T.x = x + std::cos(yaw) * F.x - std::sin(yaw) * F.y, T.y = y + std::sin(yaw) * F.x + std::cos(yaw) * F.y;
	T.dir += yaw;
	const double none[2] = {0, 0}, x0 = T.x, y0 = T.y;
	for (int it = 0; it < 5; ++it)
	{
		const Rect q = standsOut(T, g, F.channel, none);
		if (q.length <= 0)
			return false;
		const double off = std::hypot(q.x, q.y);
		T.x += q.x, T.y += q.y;
		if (std::hypot(T.x - x0, T.y - y0) > R.radius)
			return false;
		if (off > 0.05 * R.radius && it < 4)
			continue;
		const double fl = std::max(F.length, F.width), fw = std::min(F.length, F.width);
		if (std::fabs(q.length - fl) > std::max(0.04, 0.12 * fl) || std::fabs(q.width - fw) > std::max(0.04, 0.3 * fw))
			return false;
		if (!sheet && !F.round && fl > 1.5 * fw)
			yaw += std::remainder(q.dir - (F.length < F.width ? kPi / 2 : 0) - F.dir - yaw, kPi);
		x = T.x - std::cos(yaw) * F.x + std::sin(yaw) * F.y, y = T.y - std::sin(yaw) * F.x - std::cos(yaw) * F.y;
		return true;
	}
	return false;
}

std::vector<Placed> Finder::place(const Example& E, const Figure& F, const std::vector<Hit>& hits)
{
	d->prepare(0, {});
	std::vector<Placed> all(hits.size());
	slamkit::parallelFor(hits.size(), d->threads, "Meranie", {}, [&](size_t a, size_t b) {
		for (size_t k = a; k < b; ++k)
			all[k] = place(E, F, hits[k]);
	});
	return all;
}

bool Finder::Impl::goesOn(const Example& E, const Plate& q) const
{
	const Region& R = E.region;
	const double g = 0.05, c = std::cos(q.dir), s = std::sin(q.dir), a = 0.5 * q.width, b = 0.5 * q.height, r = std::hypot(a, b) + 0.2;
	std::set<std::pair<int, int>> side[4];
	cells.forBox(R.x + q.x - r, R.y + q.y - r, R.x + q.x + r, R.y + q.y + r, [&](const uint32_t* idx, size_t k) {
		for (size_t i = 0; i < k; ++i)
		{
			const float* p0 = p(idx[i]);
			const double x = p0[0] - R.x, y = p0[1] - R.y, u = c * (x - q.x) + s * (y - q.y), w = -s * (x - q.x) + c * (y - q.y), v = p0[2] - R.z0 - q.z;
			if (std::fabs(w) > 0.04 || std::fabs(u) > a + 0.12 || std::fabs(v) > b + 0.12 || (std::fabs(u) < a && std::fabs(v) < b) || (std::fabs(u) > a && std::fabs(v) > b))
				continue;
			if (R.beyond(x, y) <= 0 && p0[2] >= R.z0 && p0[2] <= R.z1 && !std::binary_search(E.left.begin(), E.left.end(), idx[i]))
				continue;
			if (std::fabs(u) > a)
				side[u > 0].insert({int(std::floor(v / g)), int(std::floor((std::fabs(u) - a) / g))});
			else
				side[2 + (v > 0)].insert({int(std::floor(u / g)), int(std::floor((std::fabs(v) - b) / g))});
		}
	});
	for (int k = 0; k < 4; ++k)
		if (double(side[k].size()) * g * g > 0.5 * 0.12 * (k < 2 ? q.height : q.width))
			return true;
	return false;
}

bool Finder::Impl::fitPlate(Plate& q) const
{
	const double half = 0.5 * std::hypot(q.width, q.height), r = half + 0.1;
	std::vector<P3> pts;
	cells.forBox(q.x - r, q.y - r, q.x + r, q.y + r, [&](const uint32_t* idx, size_t k) {
		const size_t step = std::max<size_t>(1, k / 20000);
		for (size_t i = 0; i < k; i += step)
		{
			const float* a = p(idx[i]);
			if (std::fabs(a[2] - q.z) < r && std::hypot(a[0] - q.x, a[1] - q.y) < r)
				pts.push_back({float(a[0] - q.x), float(a[1] - q.y), float(a[2] - q.z)});
		}
	});
	{
		// this piece may be without it (the example had something more)
		const double g = 0.05, c = std::cos(q.dir), s = std::sin(q.dir);
		std::set<std::pair<int, int>> full;
		for (const P3& a : pts)
		{
			const double u = c * a.x + s * a.y, w = -s * a.x + c * a.y;
			if (std::fabs(w) < 0.08 && std::fabs(u) < 0.5 * q.width && std::fabs(a.z) < 0.5 * q.height)
				full.insert({int(std::floor(u / g)), int(std::floor(a.z / g))});
		}
		const double part = q.shape == PLATE_RECTANGLE ? 1 : q.shape == PLATE_CIRCLE ? 0.78 : 0.5;
		if (double(full.size()) * g * g < 0.3 * part * q.width * q.height)
			return false;
	}
	double dir = q.dir, off = 0;
	for (int it = 0; it < 8; ++it)
	{
		const double c = std::cos(dir), s = std::sin(dir), band = it < 2 ? 0.08 : it < 4 ? 0.04 : 0.02;
		// a straight line through the plan of the plate
		double n = 0, u1 = 0, w1 = 0, uu = 0, uw = 0;
		for (const P3& a : pts)
		{
			const double u = c * a.x + s * a.y, w = -s * a.x + c * a.y;
			if (std::fabs(w - off) > band || std::fabs(u) > 0.5 * q.width + 0.02 || std::fabs(a.z) > 0.5 * q.height)
				continue;
			n += 1, u1 += u, w1 += w, uu += u * u, uw += u * w;
		}
		if (n < 40)
			return true;
		const double var = uu - u1 * u1 / n;
		if (var < 1e-4 * n)
			return true;
		const double k = std::max(-0.3, std::min(0.3, (uw - u1 * w1 / n) / var));
		off = (w1 - k * u1) / n;
		dir += std::atan(k);
	}
	if (std::fabs(std::remainder(dir - q.dir, 2 * kPi)) > 0.35 || std::fabs(off) > 0.1)
		return true;
	// its edges: as wide as in the example, else only a part of it is seen
	const double c = std::cos(dir), s = std::sin(dir);
	double shift[2] = {0, 0};
	for (int k = 0; k < 2; ++k)
	{
		const double size = k ? q.height : q.width, other = k ? q.width : q.height;
		if (q.turn != 0 || (k && q.shape != PLATE_RECTANGLE && q.shape != PLATE_CIRCLE))
			break;
		std::vector<double> v;
		for (const P3& a : pts)
		{
			const double u = c * a.x + s * a.y - shift[0], w = -s * a.x + c * a.y - off;
			if (std::fabs(w) < 0.02 && std::fabs(k ? u : a.z) < 0.4 * other && std::fabs(k ? a.z : u) < 0.5 * size + 0.07 && (!k || std::fabs(u) > 0.08))
				v.push_back(k ? a.z : u);
		}
		if (v.size() < 40)
			break;
		std::sort(v.begin(), v.end());
		const double lo2 = v[v.size() / 100], hi2 = v[v.size() - 1 - v.size() / 100];
		if (std::fabs(hi2 - lo2 - size) < 0.04 + 0.05 * size)
			shift[k] = 0.5 * (lo2 + hi2);
	}
	q.x += c * shift[0] - s * off, q.y += s * shift[0] + c * off, q.z += shift[1], q.dir = dir;
	return true;
}

Placed Finder::place(const Example& E, const Figure& F, const Hit& h0)
{
	Placed P;
	Hit h = h0;
	if (E.kind == KIND_WALL)
		return placeOnWall(E, F, h0);
	const bool flat = E.kind == KIND_FLAT;
	if (flat)
		d->measure(E.region, F, std::max(0.01, 0.5 * E.voxel), h.x, h.y, h.yaw);
	const double c = std::cos(h.yaw), s = std::sin(h.yaw);
	double fx = h.x + c * F.x - s * F.y, fy = h.y + s * F.x + c * F.y;
	if (F.pole && F.round)
	{
		// the circle of the known radius through the points of this very pole (it may be seen from one side only)
		const double lx = c * F.lean[0] - s * F.lean[1] + h.lean[0], ly = s * F.lean[0] + c * F.lean[1] + h.lean[1];
		const double r = 0.5 * F.length, reach = r + 0.06, low = std::max(0.3, 0.4 * h.height);
		std::vector<P2> p;
		d->cells.forBox(fx - 0.5, fy - 0.5, fx + 0.5, fy + 0.5, [&](const uint32_t* idx, size_t k) {
			for (size_t i = 0; i < k; ++i)
			{
				const float* q = d->p(idx[i]);
				const double z = q[2] - h.z, x = q[0] - fx - lx * z, y = q[1] - fy - ly * z;
				if (z > 0.1 && z < low && x * x + y * y < reach * reach)
					p.push_back({x, y});
			}
		});
		double x = 0, y = 0;
		for (int it = 0; it < 15 && p.size() > 20; ++it)
		{
			const double band = std::max(0.015, 0.05 - 0.01 * it);
			double a = 1e-3 * double(p.size()), b = 0, d2 = a, ex = 0, ey = 0;
			for (const P2& q : p)
			{
				const double ux = q[0] - x, uy = q[1] - y, n = std::hypot(ux, uy), e = n - r;
				if (n < 1e-6 || std::fabs(e) > band)
					continue;
				a += ux * ux / n / n, b += ux * uy / n / n, d2 += uy * uy / n / n, ex += e * ux / n, ey += e * uy / n;
			}
			const double det = a * d2 - b * b, sx = (ex * d2 - ey * b) / det, sy = (ey * a - ex * b) / det;
			x += sx, y += sy;
			if (std::hypot(sx, sy) < 1e-4)
				break;
		}
		if (std::hypot(x, y) < r + 0.03)
			fx += x, fy += y;
	}
	double z = h.z;
	if (flat)
		z = d->heightNear(fx, fy, h.z);
	else if (E.region.onGround)
	{
		const Plane G = d->surface(fx, fy, std::max(0.6, 0.5 * F.length + 0.4), h.z + 0.4);
		if (G.ok && std::fabs(G.c - h.z) < 0.35)
			z = G.c;
	}
	P.foot = {fx, fy, z};
	const double top = flat ? z : h.z + h.height;
	const double lx = c * F.lean[0] - s * F.lean[1] + h.lean[0], ly = s * F.lean[0] + c * F.lean[1] + h.lean[1];
	P.top = {fx + lx * (top - z), fy + ly * (top - z), top};
	P.round = F.round, P.radius = 0.5 * F.length;
	P.dir = std::remainder(h.yaw + F.dir, 2 * kPi);
	for (const Plate& q0 : F.plates)
	{
		// where the whole object says, then measured on the plate itself
		Plate q = q0;
		q.x = h.x + c * q0.x - s * q0.y + h.lean[0] * q0.z, q.y = h.y + s * q0.x + c * q0.y + h.lean[1] * q0.z, q.z = h.z + q0.z, q.dir = h.yaw + q0.dir;
		if (!d->fitPlate(q))
			continue;
		std::vector<std::array<double, 3>> L;
		for (const P2& v : corners(q))
			L.push_back({q.x + std::cos(q.dir) * v[0] + h.lean[0] * v[1], q.y + std::sin(q.dir) * v[0] + h.lean[1] * v[1], q.z + v[1]});
		P.plates.push_back(std::move(L));
	}
	auto add = [&](double x, double y) { P.outline.push_back({x, y, flat ? d->heightNear(x, y, z) : z}); };
	if (F.round)
		for (int k = 0; k < 48; ++k)
			P.outline.push_back({fx + P.radius * std::cos(2 * kPi * k / 48), fy + P.radius * std::sin(2 * kPi * k / 48), z});
	else
		for (int k = 0; k < 4; ++k)
		{
			const double u = (k == 0 || k == 3 ? -0.5 : 0.5) * F.length, v = (k < 2 ? -0.5 : 0.5) * F.width;
			add(fx + std::cos(P.dir) * u - std::sin(P.dir) * v, fy + std::sin(P.dir) * u + std::cos(P.dir) * v);
		}
	return P;
}

double Finder::Impl::heightNear(double x, double y, double z) const
{
	for (const double r : {0.05, 0.12, 0.3})
	{
		std::vector<float> v;
		cells.forBox(x - r, y - r, x + r, y + r, [&](const uint32_t* idx, size_t k) {
			for (size_t i = 0; i < k; ++i)
			{
				const float* q = p(idx[i]);
				if (std::fabs(q[0] - x) < r && std::fabs(q[1] - y) < r && std::fabs(q[2] - z) < 0.4)
					v.push_back(q[2]);
			}
		});
		if (v.size() >= 5)
		{
			std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
			return v[v.size() / 2];
		}
	}
	return z;
}

double Finder::groundAt(const double q[3]) const
{
	const Plane G = d->surface(q[0], q[1], 0.9, q[2] + 0.05);
	return G.ok ? G.c : q[2];
}

double Finder::heightAt(double x, double y, double z) const
{
	return d->heightNear(x, y, z);
}

std::vector<std::vector<uint32_t>> Finder::pointsOf(const Example& E, const std::vector<Hit>& hits, size_t most)
{
	d->prepare(0, {});
	std::vector<std::vector<uint32_t>> all(hits.size());
	if (E.kind != KIND_SHAPE || E.points.empty())
		return all;
	const Region& R = E.region;
	std::vector<P3> obj;
	for (uint32_t i : E.points)
		obj.push_back({float(d->p(i)[0] - R.x), float(d->p(i)[1] - R.y), float(d->p(i)[2] - R.z0)});
	Near in;
	in.build(thin(obj, std::max(0.01, E.voxel / 2.5)), std::max(0.03, E.voxel));
	Near rubbed;
	obj.clear();
	for (uint32_t i : E.left)
		obj.push_back({float(d->p(i)[0] - R.x), float(d->p(i)[1] - R.y), float(d->p(i)[2] - R.z0)});
	if (!E.left.empty())
		rubbed.build(thin(obj, std::max(0.01, E.voxel / 2.5)), std::max(0.03, E.voxel));
	const double ext = R.radius + 0.1 * (R.z1 - R.z0) + E.voxel;
	slamkit::parallelFor(hits.size(), d->threads, "Body", {}, [&](size_t from, size_t to) {
		for (size_t n = from; n < to; ++n)
		{
			const Hit& h = hits[n];
			std::vector<uint32_t>& out = all[n];
			const double c = std::cos(h.yaw), s = std::sin(h.yaw);
			d->cells.forBox(h.x - ext, h.y - ext, h.x + ext, h.y + ext, [&](const uint32_t* idx, size_t k) {
				for (size_t i = 0; i < k; ++i)
				{
					const float* q = d->p(idx[i]);
					const double z = q[2] - h.z, x = q[0] - h.x - h.lean[0] * z, y = q[1] - h.y - h.lean[1] * z;
					if (x * x + y * y > ext * ext || z < -E.voxel || z > R.z1 - R.z0 + E.voxel)
						continue;
					P3 o{};
					const double u = c * x + s * y, v = -s * x + c * y, e = in.nearest(u, v, z, o);
					if (e < in.cell * in.cell && (E.left.empty() || e <= rubbed.nearest(u, v, z, o)))
						out.push_back(idx[i]);
				}
			});
			if (out.size() > most)
			{
				const double step = double(out.size()) / double(most);
				for (size_t i = 0; i < most; ++i)
					out[i] = out[size_t(double(i) * step)];
				out.resize(most);
			}
		}
	});
	return all;
}

// ------------------------------------------------------------------------------------------- walls

bool Finder::Impl::wallAt(const double c[3], const double* view, double out[3], double at[3]) const
{
	double n[3] = {0, 0, 0}, o[3] = {c[0], c[1], c[2]};
	{
		// the vertical plane with the most points around the click (which may be in a niche or on a board)
		std::vector<P3> near2;
		const double r = 0.6;
		cells.forBox(c[0] - r, c[1] - r, c[0] + r, c[1] + r, [&](const uint32_t* idx, size_t k) {
			const size_t step = std::max<size_t>(1, k / 5000);
			for (size_t i = 0; i < k; i += step)
			{
				const float* q = p(idx[i]);
				const P3 v{float(q[0] - c[0]), float(q[1] - c[1]), float(q[2] - c[2])};
				if (v.x * v.x + v.y * v.y + v.z * v.z < r * r)
					near2.push_back(v);
			}
		});
		double best = 0;
		int most = 0;
		const double lv = view ? std::hypot(view[0], view[1]) : 0;
		for (int a = 0; a < 90; ++a)
		{
			const double ca = std::cos(a * kPi / 90), sa = std::sin(a * kPi / 90);
			// what is seen from the side (the reveal of a window) is not what was meant
			const double facing = lv > 0.2 ? std::max(0.25, std::fabs(ca * view[0] + sa * view[1]) / lv) : 1;
			int bins[62] = {0};
			for (const P3& q : near2)
				++bins[std::max(0, std::min(61, int((ca * q.x + sa * q.y) / 0.02 + 31)))];
			// not farther from the click than what belongs to a wall
			for (int b = 9; b < 54; ++b)
				if (facing * (bins[b] + bins[b - 1]) > best)
				{
					most = bins[b] + bins[b - 1], best = facing * most;
					n[0] = ca, n[1] = sa;
					for (int k = 0; k < 2; ++k)
						o[k] = c[k] + (b - 31) * 0.02 * n[k];
				}
		}
		if (most < 40 || size_t(most) * 8 < near2.size())
			return false;
	}
	for (int it = 0; it < 5; ++it)
	{
		const double r = it < 3 ? 0.6 : 1.2, band = it == 0 ? 0.05 : 0.04;
		double S[3][3] = {{0}}, m[3] = {0, 0, 0}, cnt = 0, thick = 0;
		for (int pass = 0; pass < 2; ++pass)
		{
			cells.forBox(c[0] - r, c[1] - r, c[0] + r, c[1] + r, [&](const uint32_t* idx, size_t k) {
				const size_t step = std::max<size_t>(1, k / 10000);
				for (size_t i = 0; i < k; i += step)
				{
					const float* q = p(idx[i]);
					const double v[3] = {q[0] - c[0], q[1] - c[1], q[2] - c[2]};
					if (v[0] * v[0] + v[1] * v[1] + v[2] * v[2] > r * r)
						continue;
					if (std::fabs((q[0] - o[0]) * n[0] + (q[1] - o[1]) * n[1] + (q[2] - o[2]) * n[2]) > band)
						continue;
					if (pass == 0)
						m[0] += q[0], m[1] += q[1], m[2] += q[2], cnt += 1;
					else
						for (int a = 0; a < 3; ++a)
							for (int b = 0; b < 3; ++b)
								S[a][b] += (q[a] - m[a]) * (q[b] - m[b]);
				}
			});
			if (cnt < 20)
				return false;
			if (pass == 0)
				for (double& v : m)
					v /= cnt;
		}
		double w[3], V[3][3];
		for (auto& row : S)
			for (double& v : row)
				v /= cnt;
		slamnrm::eigenSym3(S, w, V);
		thick = std::sqrt(std::max(0.0, w[0]));
		if (std::fabs(V[2][0]) > 0.35 || thick > 0.35 * std::sqrt(std::max(0.0, w[1])))
			return false; // not vertical, not a surface
		for (int k = 0; k < 3; ++k)
			n[k] = V[k][0], o[k] = m[k];
	}
	if (std::fabs(n[2]) > 0.12)
		return false;
	const double side = view ? n[0] * view[0] + n[1] * view[1] : 0;
	const double sign = side > 0 ? -1 : 1, len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
	for (int k = 0; k < 3; ++k)
		out[k] = sign * n[k] / len;
	// the click brought to the plane
	const double e = (c[0] - o[0]) * out[0] + (c[1] - o[1]) * out[1] + (c[2] - o[2]) * out[2];
	for (int k = 0; k < 3; ++k)
		at[k] = c[k] - e * out[k];
	return true;
}

void Finder::Impl::layOut(Sheet& S, const double o[3], const double n[3], double u0, double u1, double v0, double v1, double s, int turn) const
{
	Sheet::Strip T;
	const double l = std::hypot(n[0], n[1]);
	const double u[3] = {-n[1] / l, n[0] / l, 0};
	const double v[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};
	for (int k = 0; k < 3; ++k)
		T.n[k] = n[k], T.u[k] = u[k], T.v[k] = v[k], T.o[k] = o[k] + u0 * u[k] + v0 * v[k];
	const int W = std::max(1, int(std::ceil((u1 - u0) / s))), H = std::max(1, int(std::ceil((v1 - v0) / s)));
	T.w = W * s, T.h = H * s, T.x = T.y = 0;
	const size_t m = size_t(W) * size_t(H);
	constexpr double kFront = 0.25, kBack = -0.45;
	// the front surface: what is behind it belongs to the other side of the wall or to the room
	std::vector<float> top(m, -1e9f);
	std::vector<std::array<float, 5>> sum;
	auto each = [&](auto&& f) {
		const double part = 2.0;
		for (double a = 0; a < T.w; a += part)
		{
			// the plan of this part of the strip
			double lo2[2] = {1e30, 1e30}, hi2[2] = {-1e30, -1e30};
			for (int k = 0; k < 8; ++k)
			{
				const double x = k & 1 ? std::min(T.w, a + part) : a, y = k & 2 ? T.h : 0, z = k & 4 ? kFront : kBack;
				for (int d = 0; d < 2; ++d)
				{
					const double q = T.o[d] + x * u[d] + y * v[d] + z * n[d];
					lo2[d] = std::min(lo2[d], q), hi2[d] = std::max(hi2[d], q);
				}
			}
			cells.forBox(lo2[0], lo2[1], hi2[0], hi2[1], [&](const uint32_t* idx, size_t k) {
				for (size_t i = 0; i < k; ++i)
				{
					const float* q = p(idx[i]);
					const double e[3] = {q[0] - T.o[0], q[1] - T.o[1], q[2] - T.o[2]};
					const double x = e[0] * u[0] + e[1] * u[1], y = e[0] * v[0] + e[1] * v[1] + e[2] * v[2], z = e[0] * n[0] + e[1] * n[1] + e[2] * n[2];
					if (x < a || x >= a + part || x >= T.w || y < 0 || y >= T.h || z < kBack || z > kFront)
						continue;
					f(size_t(std::min(H - 1, int(y / s))) * size_t(W) + size_t(std::min(W - 1, int(x / s))), x, y, z, idx[i]);
				}
			});
		}
	};
	each([&](size_t c, double, double, double z, uint32_t) { top[c] = std::max(top[c], float(z)); });
	sum.assign(m, {0, 0, 0, 0, 0});
	each([&](size_t c, double x, double y, double z, uint32_t i) {
		if (z < top[c] - 0.03)
			return;
		auto& q = sum[c];
		q[0] += float(x - (double(c % size_t(W)) + 0.5) * s), q[1] += float(y - (double(c / size_t(W)) + 0.5) * s), q[2] += float(z), q[3] += intensity ? intensity(i) : 0.f, q[4] += 1;
	});
	double mean = 0, cnt = 0;
	for (const auto& q : sum)
		mean += q[3], cnt += q[4];
	mean = cnt > 0 ? mean / cnt : 0;

	// holes closed in by the wall (glass gives no points): filled deep behind it, so that they are a pattern too
	std::vector<uint8_t> hole(m, 0);
	{
		const int k = std::max(1, int(std::ceil(0.05 / s))), most = int(3.2 / s);
		auto runs = [&](int lines, int length, auto&& at, uint8_t bit) {
			for (int j = 0; j < lines; ++j)
				for (int i = 0, from = -1; i < length; ++i)
					if (sum[at(j, i)][4] > 0)
					{
						if (from >= 0 && i - from <= most)
							for (int q = from + 1; q < i; ++q)
								hole[at(j, q)] |= bit;
						from = i;
					}
		};
		runs(H, W, [&](int j, int i) { return size_t(j) * size_t(W) + size_t(i); }, 1);
		runs(W, H, [&](int j, int i) { return size_t(i) * size_t(W) + size_t(j); }, 2);
		// only where a window of 2 k + 1 pixels fits in: the gaps between sparse points are no holes
		const size_t Q = size_t(W) + 1;
		std::vector<int32_t> I(Q * (size_t(H) + 1), 0);
		auto table = [&](auto&& value) {
			for (int j = 0; j < H; ++j)
				for (int i = 0; i < W; ++i)
				{
					const size_t t = (size_t(j) + 1) * Q + size_t(i) + 1;
					I[t] = I[t - 1] + I[t - Q] - I[t - Q - 1] + value(size_t(j) * size_t(W) + size_t(i));
				}
		};
		auto box = [&](int i, int j) {
			const size_t a = size_t(std::max(0, j - k)) * Q, b = size_t(std::min(H, j + k + 1)) * Q, l = size_t(std::max(0, i - k)), r = size_t(std::min(W, i + k + 1));
			return I[b + r] - I[a + r] - I[b + l] + I[a + l];
		};
		table([&](size_t c) { return hole[c] == 3 ? 0 : 1; });
		std::vector<uint8_t> core(m, 0);
		for (int j = 0; j < H; ++j)
			for (int i = 0; i < W; ++i)
				core[size_t(j) * size_t(W) + size_t(i)] = box(i, j) == 0;
		table([&](size_t c) { return int(core[c]); });
		for (int j = 0; j < H; ++j)
			for (int i = 0; i < W; ++i)
			{
				uint8_t& h = hole[size_t(j) * size_t(W) + size_t(i)];
				h = h == 3 && box(i, j) > 0;
			}
	}
	std::unique_lock<std::mutex> lock(S.busy);
	S.next.wait(lock, [&] { return turn < 0 || S.turn == turn; }); // the same order every time
	// beside each other in rows of 300 m
	if (!S.strips.empty())
	{
		const Sheet::Strip& L = S.strips.back();
		T.x = L.x + L.w + 3, T.y = L.y;
		if (T.x + T.w > 300)
		{
			T.x = 0, T.y = 0;
			for (const Sheet::Strip& q : S.strips)
				T.y = std::max(T.y, q.y + q.h + 3);
		}
	}
	S.strips.push_back(T);
	for (size_t c = 0; c < m; ++c)
	{
		const auto& q = sum[c];
		if (q[4] <= 0 && !hole[c])
			continue;
		const float k = q[4] > 0 ? 1 / q[4] : 0;
		S.xyz.push_back(float(T.x + (double(c % size_t(W)) + 0.5) * s + k * q[0])), S.xyz.push_back(float(T.y + (double(c / size_t(W)) + 0.5) * s + k * q[1]));
		S.xyz.push_back(hole[c] ? -0.3f : k * q[2]);
		S.in.push_back(hole[c] ? float(mean) : k * q[3]);
	}
	++S.turn;
	S.next.notify_all();
}

namespace
{
void finish(Sheet& S, bool withIntensity, int threads)
{
	std::function<float(size_t)> in;
	const float* I = S.in.data();
	if (withIntensity)
		in = [I](size_t i) { return I[i]; };
	S.f = std::make_unique<Finder>(S.xyz.data(), S.in.size(), in);
	S.f->asSheet(threads);
}
} // namespace

void Finder::asSheet(int threads)
{
	d->sheet = true, d->band = 0.5, d->widest = 2.5;
	d->prepare(threads, {});
}

std::shared_ptr<Sheet> Finder::Impl::frontOf(const Region& R)
{
	if (front)
	{
		const Sheet::Strip& s = front->strips.front();
		const Region F = front->region(R);
		const double r = 1.4 * R.radius + 0.1, off = (R.x - s.o[0]) * s.n[0] + (R.y - s.o[1]) * s.n[1] + (R.ground - s.o[2]) * s.n[2];
		if (s.n[0] * R.out[0] + s.n[1] * R.out[1] + s.n[2] * R.out[2] > 0.99999 && std::fabs(off) < 0.02 && F.x - r > s.x && F.y - r > s.y && F.x + r < s.x + s.w && F.y + r < s.y + s.h)
			return front;
	}
	front = std::make_shared<Sheet>();
	const double o[3] = {R.x, R.y, R.ground}, half = std::max(4.0, 2.5 * R.radius);
	layOut(*front, o, R.out, -half, half, -half, half, 0.01);
	finish(*front, bool(intensity), threads);
	return front;
}

Region Finder::suggestWall(const double c[3], const double* view)
{
	d->prepare(0, {});
	Region R;
	R.kind = KIND_WALL, R.radius = 0;
	double at[3];
	if (!d->wallAt(c, view, R.out, at))
		return R;
	R.x = at[0], R.y = at[1], R.z0 = R.z1 = R.ground = at[2], R.radius = 0.3, R.onGround = false;
	d->front.reset();
	const std::shared_ptr<Sheet> S = d->frontOf(R);
	const Sheet::Strip& s = S->strips.front();
	Region F;
	if (!S->f->d->offWall(0.5 * s.w, 0.5 * s.h, F))
	{
		// flush with the wall: by the intensity
		F = S->f->d->flatRegion(0.5 * s.w, 0.5 * s.h, 0);
		Rect q;
		if (F.radius != 0.45)
			for (int channel = 0; channel < 2 && q.length <= 0; ++channel)
				q = S->f->d->standsOut(F, 0.01, channel);
		if (q.length <= 0.8 * F.radius)
			F.setCircle(0.2); // nothing by itself: to be set by hand
		else if (!q.round)
		{
			const bool up = std::fabs(std::cos(q.dir)) < 0.7;
			F.x += q.x, F.y += q.y;
			F.setBox(up ? q.width : q.length, up ? q.length : q.width, 0);
		}
	}
	for (double* q : {&R.x, &R.y, &R.ground})
	{
		const int k = q == &R.x ? 0 : q == &R.y ? 1 : 2;
		*q = s.o[k] + (F.x - s.x) * s.u[k] + (F.y - s.y) * s.v[k];
	}
	R.z0 = R.z1 = R.ground, R.radius = F.radius, R.box = F.box, R.length = F.length, R.width = F.width;
	return R;
}

bool Finder::Impl::offWall(double x, double y, Region& R) const
{
	const double g = 0.01, half = 2.2;
	const int m = int(half / g), w = 2 * m + 1;
	std::vector<float> sum(size_t(w) * size_t(w), 0), cnt(sum.size(), 0), own(sum.size(), 0), n1(sum.size(), 0);
	cells.forBox(x - half, y - half, x + half, y + half, [&](const uint32_t* idx, size_t k) {
		for (size_t i = 0; i < k; ++i)
		{
			const float* q = p(idx[i]);
			const int a = int(std::lround((q[0] - x) / g)) + m, b = int(std::lround((q[1] - y) / g)) + m;
			const float v = std::max(-0.1f, std::min(0.1f, q[2]));
			if (a >= 0 && b >= 0 && a < w && b < w)
				own[size_t(b) * size_t(w) + size_t(a)] += v, n1[size_t(b) * size_t(w) + size_t(a)] += 1;
			// means of 3 x 3
			for (int j = std::max(0, b - 1); j <= std::min(w - 1, b + 1); ++j)
				for (int l = std::max(0, a - 1); l <= std::min(w - 1, a + 1); ++l)
					sum[size_t(j) * size_t(w) + size_t(l)] += v, cnt[size_t(j) * size_t(w) + size_t(l)] += 1;
		}
	});
	std::vector<float> flat;
	for (size_t c = 0; c < sum.size(); ++c)
		if (cnt[c] > 0)
		{
			sum[c] /= cnt[c];
			if (std::fabs(sum[c]) < 0.03f && c % 7 == 0)
				flat.push_back(std::fabs(sum[c]));
		}
	if (flat.size() < 100)
		return false;
	std::nth_element(flat.begin(), flat.begin() + std::ptrdiff_t(flat.size() / 2), flat.end());
	const float least = float(std::max(0.01, std::min(0.03, 4.5 * flat[flat.size() / 2])));
	auto on = [&](size_t c) { return cnt[c] > 0 && std::fabs(sum[c]) > least; };
	int first = -1;
	double close = 0.06 / g;
	for (int j = m - 6; j <= m + 6; ++j)
		for (int i = m - 6; i <= m + 6; ++i)
			if (on(size_t(j) * size_t(w) + size_t(i)) && std::hypot(i - m, j - m) < close)
				close = std::hypot(i - m, j - m), first = j * w + i;
	if (first < 0)
		return false;
	// narrow strips without points (the shadow beside a frame) do not divide it, when the points are dense
	size_t known = 0;
	for (int j = m - 40; j <= m + 40; ++j)
		for (int i = m - 40; i <= m + 40; ++i)
			known += cnt[size_t(j) * size_t(w) + size_t(i)] > 0;
	const char gap = known > 0.7 * 81 * 81 ? 8 : 0;
	std::vector<int> stack{first};
	std::vector<char> in(sum.size(), 0); // 1 = reached, 2.. = after so many pixels without points
	in[size_t(first)] = 1;
	std::vector<int> px[2];
	while (!stack.empty())
	{
		const int c = stack.back(), a = c % w, b = c / w;
		stack.pop_back();
		if (a < 2 || b < 2 || a > w - 3 || b > w - 3)
			return false; // not a closed thing
		const char far2 = in[size_t(c)];
		if (far2 == 1)
			px[0].push_back(a), px[1].push_back(b);
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int o = c + dy * w + dx;
				char& v = in[size_t(o)];
				if (on(size_t(o)))
				{
					if (v != 1)
						v = 1, stack.push_back(o);
				}
				else if (cnt[size_t(o)] <= 0 && far2 <= gap && (v == 0 || v > far2 + 1))
					v = char(far2 + 1), stack.push_back(o);
			}
	}
	// its edges: half way between the wall and its relief, without the smoothing
	{
		std::vector<float> v;
		for (size_t k = 0; k < px[0].size(); ++k)
			v.push_back(std::fabs(sum[size_t(px[1][k]) * size_t(w) + size_t(px[0][k])]));
		if (v.size() < 25)
			return false;
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
		const float edge = std::max(0.7f * least, 0.5f * v[v.size() / 2]);
		std::vector<int> q[2];
		for (size_t k = 0; k < px[0].size(); ++k)
		{
			const size_t c = size_t(px[1][k]) * size_t(w) + size_t(px[0][k]);
			if (n1[c] > 0 && std::fabs(own[c] / n1[c]) > edge)
				q[0].push_back(px[0][k]), q[1].push_back(px[1][k]);
		}
		if (q[0].size() * 3 > px[0].size())
			px[0].swap(q[0]), px[1].swap(q[1]);
	}
	const double n = double(px[0].size());
	if (n < 20)
		return false;
	double lo2[2], hi2[2];
	for (int k = 0; k < 2; ++k)
	{
		std::sort(px[k].begin(), px[k].end());
		const size_t cut = px[k].size() / 200;
		lo2[k] = (px[k][cut] - m - 0.5) * g, hi2[k] = (px[k][px[k].size() - 1 - cut] - m + 0.5) * g;
	}
	const double l = hi2[0] - lo2[0], h = hi2[1] - lo2[1];
	if (n * g * g < 0.45 * l * h || std::min(l, h) < 0.025)
		return false;
	R.x = x + 0.5 * (lo2[0] + hi2[0]), R.y = y + 0.5 * (lo2[1] + hi2[1]);
	R.setBox(l, h, 0);
	return true;
}

void Finder::Impl::findWalls(const slamkit::Progress& progress)
{
	if (wallsReady)
		return;
	// ---- pieces of vertical planes in cubes of half a metre; a thin wall has two
	struct Piece
	{
		int i, j, k;
		double c[3], n[3];
		int count;
	};
	std::vector<Piece> all;
	std::mutex lock;
	const double cube = 0.5;
	const int sub = std::max(1, int(std::lround(cells.size / cube)));
	const size_t nc = size_t(cells.nx) * size_t(cells.ny);
	std::atomic<size_t> next{0};
	std::atomic<bool> stop{false};
	auto work = [&](int t) {
		std::vector<Piece> mine;
		std::vector<P3> pts;
		std::unordered_map<int, std::vector<P3>> by;
		std::vector<int> bins;
		for (;;)
		{
			const size_t from = next.fetch_add(64);
			if (from >= nc || stop)
				break;
			if (t == 0 && progress && !progress("Hľadám steny", double(from) / double(nc)))
				stop = true;
			for (size_t c = from; c < std::min(nc, from + 64); ++c)
			{
				const size_t m = cells.start[c + 1] - cells.start[c];
				if (m < 60)
					continue;
				by.clear();
				const size_t step = std::max<size_t>(1, m / (24000 * size_t(sub * sub)));
				for (size_t k = 0; k < m; k += step)
				{
					const float* q = p(cells.index[cells.start[c] + k]);
					const int a = std::min(sub - 1, int((q[0] - cells.x0 - double(c % size_t(cells.nx)) * cells.size) / cube)), b = std::min(sub - 1, int((q[1] - cells.y0 - double(c / size_t(cells.nx)) * cells.size) / cube));
					by[(int((q[2] - lo[2]) / cube) * sub + b) * sub + a].push_back({q[0], q[1], q[2]});
				}
				for (auto& e : by)
				{
					pts.swap(e.second);
					const size_t total = pts.size();
					double z0 = 1e30, z1 = -1e30;
					for (const P3& q : pts)
						z0 = std::min(z0, double(q.z)), z1 = std::max(z1, double(q.z));
					if (z1 - z0 < 0.2)
						continue;
					const P3 o = pts[0];
					for (int found = 0; found < 3 && pts.size() >= 40 && pts.size() * 4 >= total; ++found)
					{
						// the direction in which the most of them lie in one layer
						const size_t few = std::max<size_t>(1, pts.size() / 400);
						int best = 0;
						double A = 0, D = 0;
						size_t used = 0;
						for (size_t k = 0; k < pts.size(); k += few)
							++used;
						for (int a = 0; a < 45; ++a)
						{
							const double ca = std::cos(a * kPi / 45), sa = std::sin(a * kPi / 45);
							bins.assign(80, 0);
							for (size_t k = 0; k < pts.size(); k += few)
								++bins[size_t(std::max(0, std::min(79, int((ca * (pts[k].x - o.x) + sa * (pts[k].y - o.y)) / 0.02 + 40))))];
							for (size_t b = 1; b < 80; ++b)
								if (bins[b] + bins[b - 1] > best)
									best = bins[b] + bins[b - 1], A = a * kPi / 45, D = (double(b) - 40) * 0.02;
						}
						if (best * 4 < int(used) || best < 15)
							break;
						double n[3] = {std::cos(A), std::sin(A), 0}, m0[3] = {o.x + D * n[0], o.y + D * n[1], o.z};
						double w[3] = {0, 0, 0}, V[3][3];
						int cnt = 0;
						for (int it = 0; it < 3; ++it)
						{
							double S[3][3] = {{0}}, s1[3] = {0, 0, 0};
							cnt = 0;
							for (int pass = 0; pass < 2; ++pass)
							{
								for (const P3& q : pts)
								{
									const double v[3] = {q.x, q.y, q.z};
									if (std::fabs((v[0] - m0[0]) * n[0] + (v[1] - m0[1]) * n[1] + (v[2] - m0[2]) * n[2]) > 0.03)
										continue;
									if (pass == 0)
										s1[0] += v[0], s1[1] += v[1], s1[2] += v[2], ++cnt;
									else
										for (int a = 0; a < 3; ++a)
											for (int b = 0; b < 3; ++b)
												S[a][b] += (v[a] - s1[a]) * (v[b] - s1[b]) / cnt;
								}
								if (cnt < 15)
									break;
								if (pass == 0)
									for (double& v : s1)
										v /= cnt;
							}
							if (cnt < 15)
								break;
							slamnrm::eigenSym3(S, w, V);
							for (int k = 0; k < 3; ++k)
								n[k] = V[k][0], m0[k] = s1[k];
						}
						if (cnt < 15)
							break;
						std::vector<P3> rest;
						for (const P3& q : pts)
							if (std::fabs((q.x - m0[0]) * n[0] + (q.y - m0[1]) * n[1] + (q.z - m0[2]) * n[2]) > 0.05)
								rest.push_back(q);
						if (std::fabs(n[2]) < 0.15 && w[1] > 0.06 * 0.06 && w[0] < 0.06 * w[1] && size_t(cnt) * 4 >= total)
						{
							Piece P;
							P.i = int((m0[0] - lo[0]) / cube), P.j = int((m0[1] - lo[1]) / cube), P.k = int((m0[2] - lo[2]) / cube), P.count = cnt;
							for (int k = 0; k < 3; ++k)
								P.c[k] = m0[k], P.n[k] = n[k];
							mine.push_back(P);
						}
						pts.swap(rest);
					}
				}
			}
		}
		std::lock_guard<std::mutex> g(lock);
		all.insert(all.end(), mine.begin(), mine.end());
	};
	{
		std::vector<std::thread> pool;
		for (int t = 1; t < threads; ++t)
			pool.emplace_back(work, t);
		work(0);
		for (auto& th : pool)
			th.join();
	}
	if (stop)
		throw slamkit::Cancelled{};

	// ---- joined into walls
	std::sort(all.begin(), all.end(), [](const Piece& a, const Piece& b) { return a.count != b.count ? a.count > b.count : std::lexicographical_compare(a.c, a.c + 3, b.c, b.c + 3); });
	std::unordered_map<int64_t, std::vector<int>> grid;
	for (size_t k = 0; k < all.size(); ++k)
		grid[Near::key(all[k].i, all[k].j, all[k].k)].push_back(int(k));
	std::vector<char> used(all.size(), 0);
	for (size_t s = 0; s < all.size(); ++s)
	{
		if (used[s])
			continue;
		Wall L;
		for (int k = 0; k < 3; ++k)
			L.o[k] = all[s].c[k], L.n[k] = all[s].n[k];
		std::vector<int> mine;
		for (int round = 0; round < 3; ++round)
		{
			std::vector<int> stack{int(s)};
			std::unordered_map<int, char> in{{int(s), 1}};
			mine.clear();
			while (!stack.empty())
			{
				const Piece& q = all[size_t(stack.back())];
				mine.push_back(stack.back());
				stack.pop_back();
				for (int dk = -2; dk <= 2; ++dk)
					for (int dj = -2; dj <= 2; ++dj)
						for (int di = -2; di <= 2; ++di)
						{
							const auto it = grid.find(Near::key(q.i + di, q.j + dj, q.k + dk));
							if (it == grid.end())
								continue;
							for (int o : it->second)
							{
								const Piece& b = all[size_t(o)];
								if (used[size_t(o)] || in.count(o))
									continue;
								const double dot = b.n[0] * L.n[0] + b.n[1] * L.n[1] + b.n[2] * L.n[2], off = (b.c[0] - L.o[0]) * L.n[0] + (b.c[1] - L.o[1]) * L.n[1] + (b.c[2] - L.o[2]) * L.n[2];
								if (std::fabs(dot) > 0.985 && std::fabs(off) < 0.08)
									in[o] = 1, stack.push_back(o);
							}
						}
			}
			if (mine.size() < 6)
				break;
			// the plane through the middles of the pieces
			double m[3] = {0, 0, 0}, S[3][3] = {{0}}, w[3], V[3][3], n = 0;
			for (int o : mine)
				for (int k = 0; k < 3; ++k)
					m[k] += all[size_t(o)].c[k] * all[size_t(o)].count;
			for (int o : mine)
				n += all[size_t(o)].count;
			for (double& v : m)
				v /= n;
			for (int o : mine)
				for (int a = 0; a < 3; ++a)
					for (int b = 0; b < 3; ++b)
						S[a][b] += all[size_t(o)].count * (all[size_t(o)].c[a] - m[a]) * (all[size_t(o)].c[b] - m[b]) / n;
			slamnrm::eigenSym3(S, w, V);
			if (w[1] < 0.05 || std::fabs(V[0][0] * L.n[0] + V[1][0] * L.n[1] + V[2][0] * L.n[2]) < 0.97)
				break; // too narrow to tell
			for (int k = 0; k < 3; ++k)
				L.o[k] = m[k], L.n[k] = V[k][0];
		}
		for (int o : mine)
			used[size_t(o)] = 1;
		used[s] = 1;
		if (mine.size() < 3)
			continue;
		const double l = std::hypot(L.n[0], L.n[1]), u[3] = {-L.n[1] / l, L.n[0] / l, 0};
		const double v[3] = {-L.n[2] * u[1], L.n[2] * u[0], L.n[0] * u[1] - L.n[1] * u[0]};
		L.u0 = L.v0 = 1e30, L.u1 = L.v1 = -1e30;
		for (int o : mine)
		{
			double a = 0, b = 0;
			for (int k = 0; k < 3; ++k)
				a += (all[size_t(o)].c[k] - L.o[k]) * u[k], b += (all[size_t(o)].c[k] - L.o[k]) * v[k];
			L.u0 = std::min(L.u0, a - 0.7), L.u1 = std::max(L.u1, a + 0.7), L.v0 = std::min(L.v0, b - 0.7), L.v1 = std::max(L.v1, b + 0.7);
		}
		walls.push_back(L);
	}
	wallsReady = true;
}

std::vector<Hit> Finder::Impl::searchWall(const Example& E, const Params& P, const slamkit::Progress& progress)
{
	const Region& R = E.region;
	findWalls([&](const char* s, double f) { return !progress || progress(s, 0.25 * f); });
	auto part = [&](double from, double to) { return [&progress, from, to](const char* s, double f) { return !progress || progress(s, from + (to - from) * f); }; };
	// ---- every wall from both sides; the part around the example is the first one
	double s = std::max(0.01, 0.4 * E.voxel), area = 0;
	for (const Wall& w : walls)
		area += 2 * (w.u1 - w.u0) * (w.v1 - w.v0);
	s = std::max(s, std::sqrt(area / 2.5e8)); // memory
	auto S = std::make_shared<Sheet>();
	{
		const double o[3] = {R.x, R.y, R.ground}, half = 2 * R.radius + 1;
		layOut(*S, o, R.out, -half, half, -half, half, s);
	}
	std::atomic<size_t> next{0};
	std::atomic<bool> stop{false};
	auto work = [&](int t) {
		for (;;)
		{
			const size_t k = next++;
			if (k >= 2 * walls.size())
				return;
			if (stop)
			{
				// the others wait for their turn
				std::unique_lock<std::mutex> lock(S->busy);
				S->next.wait(lock, [&] { return S->turn == int(k) + 1; });
				++S->turn;
				S->next.notify_all();
				continue;
			}
			if (t == 0 && progress && !progress("Rozkladám steny", 0.25 + 0.2 * double(k) / double(2 * walls.size())))
				stop = true;
			const Wall& w = walls[k / 2];
			if (k & 1)
			{
				const double n[3] = {-w.n[0], -w.n[1], -w.n[2]};
				layOut(*S, w.o, n, -w.u1, -w.u0, w.v0, w.v1, s, int(k) + 1); // to the right is the other way
			}
			else
				layOut(*S, w.o, w.n, w.u0, w.u1, w.v0, w.v1, s, int(k) + 1);
		}
	};
	{
		std::vector<std::thread> pool;
		for (int t = 1; t < threads; ++t)
			pool.emplace_back(work, t);
		work(0);
		for (auto& th : pool)
			th.join();
	}
	if (stop)
		throw slamkit::Cancelled{};
	finish(*S, bool(intensity), threads);
	Example F = E;
	F.region = S->region(R), F.kind = KIND_FLAT;
	F.points.resize(S->count(F.region));
	const Figure G = S->f->figure(F);
	Params Q = P;
	Q.maxHits = 3 * P.maxHits;
	std::vector<Hit> hits = S->f->d->searchFlat(F, G, Q, part(0.45, 1.0));

	// ---- back into the cloud, each only once (a wall is there from both sides)
	const Sheet::Strip& s0 = S->strips.front();
	std::stable_sort(hits.begin(), hits.end(), [&](const Hit& a, const Hit& b) {
		// the example itself first
		auto own = [&](const Hit& h) { return h.x < s0.x + s0.w && h.y < s0.y + s0.h && std::hypot(h.x - F.region.x, h.y - F.region.y) < 0.3 * R.radius; };
		return own(a) != own(b) ? own(a) : a.score > b.score;
	});
	const double hl = R.box ? 0.5 * R.length : 0.5 * std::max(G.length, 0.2), hw = R.box ? 0.5 * R.width : 0.5 * std::max(G.width, 0.2);
	// the real relief on a net over the mark: tells the outer face of a wall from the inner one
	auto relief = [&](double x, double y) {
		std::array<float, 225> v{};
		for (int k = 0; k < 225; ++k)
			v[size_t(k)] = float(std::max(-0.3, std::min(0.3, S->f->d->heightNear(x + (k % 15 - 7) * 0.164 * hl, y + (k / 15 - 7) * 0.164 * hw, 0))));
		return v;
	};
	const std::array<float, 225> like = relief(F.region.x, F.region.y);
	std::vector<double> differs;
	Region own0;
	const bool standing = R.box && S->f->d->offWall(F.region.x, F.region.y, own0) && std::fabs(own0.length - R.length) < 0.03 && std::fabs(own0.width - R.width) < 0.03;
	std::vector<Hit> out;
	for (const Hit& h0 : hits)
	{
		Hit h = h0;
		const Sheet::Strip* t = S->at(h.x, h.y);
		if (!t || out.size() >= P.maxHits)
			continue;
		Region M;
		if (standing)
		{
			// the middle of what really is here
			if (S->f->d->offWall(h.x, h.y, M) && std::fabs(M.length - R.length) < std::max(0.03, 0.12 * R.length) && std::fabs(M.width - R.width) < std::max(0.03, 0.12 * R.width))
				h.x = M.x, h.y = M.y;
		}
		else
			S->f->d->measure(F.region, G, std::max(0.01, 0.5 * E.voxel), h.x, h.y, h.yaw);
		const double a = h.x - t->x, b = h.y - t->y;
		// on the front one of the pattern and the wall around it: a board on the wall, the edge of a window
		double z = -1;
		int beside = 0;
		for (int k = 0; k < 5; ++k)
		{
			const double x = h.x + (k == 1 ? hl + 0.06 : k == 2 ? -hl - 0.06 : 0), y = h.y + (k == 3 ? hw + 0.06 : k == 4 ? -hw - 0.06 : 0);
			const double v = S->f->d->heightNear(x, y, 0);
			if (k == 0 || std::fabs(v) < 0.1)
				z = std::max(z, v), beside += k > 0;
		}
		// this plane is hidden here behind the other face of the wall
		if (!beside && !out.empty())
			continue;
		const std::array<float, 225> is = relief(h.x, h.y);
		double off = 0;
		for (size_t k = 0; k < 225; ++k)
			off += std::fabs(is[k] - like[k]) / 225;
		h.x = t->o[0] + a * t->u[0] + b * t->v[0] + z * t->n[0];
		h.y = t->o[1] + a * t->u[1] + b * t->v[1] + z * t->n[1];
		h.z = t->o[2] + b * t->v[2] + z * t->n[2];
		for (int k = 0; k < 3; ++k)
			h.out[k] = t->n[k];
		bool twice = false;
		for (size_t i = 0; i < out.size() && !twice; ++i)
		{
			Hit& o = out[i];
			const double d[3] = {h.x - o.x, h.y - o.y, h.z - o.z}, l = std::hypot(o.out[0], o.out[1]);
			const double u = (-o.out[1] * d[0] + o.out[0] * d[1]) / l, n = d[0] * o.out[0] + d[1] * o.out[1] + d[2] * o.out[2];
			twice = std::fabs(u) < 1.2 * hl && std::fabs(d[2]) < 1.2 * hw && std::fabs(n) < 0.45;
			if (twice && i > 0 && off < differs[i] - 0.004 && h.score > o.score - 0.1)
				h.score = o.score, o = h, differs[i] = off;
		}
		if (!twice)
			out.push_back(h), differs.push_back(off);
	}
	return out;
}

namespace
{
Placed onWall(const Region& R, const Figure& F, const Hit& h)
{
	Placed P;
	const double* n = std::fabs(h.out[0]) + std::fabs(h.out[1]) > 0 ? h.out : R.out;
	const double l = std::hypot(n[0], n[1]), u[3] = {-n[1] / l, n[0] / l, 0};
	const double v[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};
	auto at = [&](double a, double b) { return std::array<double, 3>{h.x + a * u[0] + b * v[0], h.y + a * u[1] + b * v[1], h.z + a * u[2] + b * v[2]}; };
	const double cy = std::cos(h.yaw), sy = std::sin(h.yaw), fx = cy * F.x - sy * F.y, fy = sy * F.x + cy * F.y;
	P.foot = P.top = at(fx, fy);
	P.round = F.round, P.radius = 0.5 * F.length, P.dir = F.dir;
	Plate q;
	q.width = F.length, q.height = F.width, q.turn = F.dir, q.shape = F.round ? PLATE_CIRCLE : PLATE_RECTANGLE;
	for (const P2& c : corners(q))
		P.outline.push_back(at(fx + c[0], fy + c[1]));
	return P;
}
} // namespace

Placed Finder::placeOnWall(const Example& E, const Figure& F, const Hit& h)
{
	return onWall(E.region, F, h);
}

double naturalCut(const std::vector<double>& s, double lowest)
{
	// the first one is the example itself: how far the next one is from it says nothing. What is not in the
	// list any more is below `lowest` (a long list is only the top of what there is)
	double gap = 0.06, cut = std::max(lowest, 0.85);
	const size_t end = s.size() < 200 ? s.size() + 1 : s.size();
	for (size_t i = 2; i < end; ++i)
	{
		const double next = i < s.size() ? s[i] : lowest;
		// many continuous scores above the gap are a mixture already (posts of a crash barrier and the barrier)
		if (s[i - 1] - next > std::max(gap, i > 50 ? 0.12 : 0.0) && s[i - 1] > 0.5)
			gap = s[i - 1] - next, cut = 0.5 * (s[i - 1] + next);
	}
	return std::max(lowest, cut);
}
} // namespace patfind
