#include "TreeTerrain.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>

namespace treeterrain
{
namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

template <class F>
void parallelFor(size_t n, int threads, F&& f)
{
	unsigned nt = threads > 0 ? unsigned(threads) : std::max(1u, std::thread::hardware_concurrency());
	nt = unsigned(std::min<size_t>(nt, std::max<size_t>(1, n / 4096)));
	if (nt <= 1)
	{
		f(size_t(0), n);
		return;
	}
	std::vector<std::thread> pool;
	const size_t chunk = (n + nt - 1) / nt;
	for (unsigned t = 0; t < nt; ++t)
	{
		const size_t a = size_t(t) * chunk, b = std::min(n, a + chunk);
		if (a < b)
			pool.emplace_back([&f, a, b]() { f(a, b); });
	}
	for (auto& th : pool)
		th.join();
}

//! nearest-valid fill (multi-source BFS, 8-connected)
void fillNearest(std::vector<float>& g, int nx, int ny)
{
	std::vector<int> q;
	q.reserve(g.size());
	for (size_t i = 0; i < g.size(); ++i)
		if (!std::isnan(g[i]))
			q.push_back(int(i));
	if (q.empty())
	{
		std::fill(g.begin(), g.end(), 0.f);
		return;
	}
	for (size_t h = 0; h < q.size(); ++h)
	{
		const int c = q[h], cx = c % nx, cy = c / nx;
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int x = cx + dx, y = cy + dy;
				if (x < 0 || y < 0 || x >= nx || y >= ny)
					continue;
				const int k = y * nx + x;
				if (std::isnan(g[size_t(k)]))
				{
					g[size_t(k)] = g[size_t(c)];
					q.push_back(k);
				}
			}
	}
}

//! nearest-valid fill carrying the level label
void fillNearestLabel(std::vector<float>& g, std::vector<int32_t>& lab, int nx, int ny)
{
	std::vector<int> q;
	q.reserve(g.size());
	for (size_t i = 0; i < g.size(); ++i)
		if (!std::isnan(g[i]))
			q.push_back(int(i));
	if (q.empty())
	{
		std::fill(g.begin(), g.end(), 0.f);
		return;
	}
	for (size_t h = 0; h < q.size(); ++h)
	{
		const int c = q[h], cx = c % nx, cy = c / nx;
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int x = cx + dx, y = cy + dy;
				if (x < 0 || y < 0 || x >= nx || y >= ny)
					continue;
				const int k = y * nx + x;
				if (std::isnan(g[size_t(k)]))
				{
					g[size_t(k)] = g[size_t(c)];
					lab[size_t(k)] = lab[size_t(c)];
					q.push_back(k);
				}
			}
	}
}

//! Gaussian smoothing that only mixes cells of the same level and of similar height (a level may
//! wrap around a drop, e.g. the side of a ramp connected to the street at its head)
void gaussSmoothLabel(std::vector<float>& g, const std::vector<int32_t>& lab, int nx, int ny, float maxDiff = 1e30f)
{
	const float k5[5] = {0.0545f, 0.2442f, 0.4026f, 0.2442f, 0.0545f};
	std::vector<float> tmp(g.size());
	for (int pass = 0; pass < 2; ++pass)
	{
		const std::vector<float>& src = pass == 0 ? g : tmp;
		std::vector<float>& dst = pass == 0 ? tmp : g;
		std::vector<float> copy = src;
		for (int y = 0; y < ny; ++y)
			for (int x = 0; x < nx; ++x)
			{
				const size_t k0 = size_t(y) * size_t(nx) + size_t(x);
				float s = 0, w = 0;
				for (int t = -2; t <= 2; ++t)
				{
					const int xx = pass == 0 ? std::min(nx - 1, std::max(0, x + t)) : x;
					const int yy = pass == 1 ? std::min(ny - 1, std::max(0, y + t)) : y;
					const size_t k = size_t(yy) * size_t(nx) + size_t(xx);
					if (lab[k] != lab[k0] || std::fabs(copy[k] - copy[k0]) > maxDiff)
						continue;
					s += k5[t + 2] * copy[k];
					w += k5[t + 2];
				}
				dst[k0] = w > 0 ? s / w : copy[k0];
			}
	}
}

void gaussSmooth(std::vector<float>& g, int nx, int ny)
{
	const float k5[5] = {0.0545f, 0.2442f, 0.4026f, 0.2442f, 0.0545f};
	std::vector<float> tmp(g.size());
	for (int y = 0; y < ny; ++y)
		for (int x = 0; x < nx; ++x)
		{
			float s = 0;
			for (int t = -2; t <= 2; ++t)
				s += k5[t + 2] * g[size_t(y) * size_t(nx) + size_t(std::min(nx - 1, std::max(0, x + t)))];
			tmp[size_t(y) * size_t(nx) + size_t(x)] = s;
		}
	for (int y = 0; y < ny; ++y)
		for (int x = 0; x < nx; ++x)
		{
			float s = 0;
			for (int t = -2; t <= 2; ++t)
				s += k5[t + 2] * tmp[size_t(std::min(ny - 1, std::max(0, y + t))) * size_t(nx) + size_t(x)];
			g[size_t(y) * size_t(nx) + size_t(x)] = s;
		}
}

} // namespace

float Raster::height(double x, double y) const
{
	double fx = (x - x0) / cell - 0.5, fy = (y - y0) / cell - 0.5;
	fx = std::min(std::max(fx, 0.0), double(nx - 1) - 1e-6);
	fy = std::min(std::max(fy, 0.0), double(ny - 1) - 1e-6);
	const int i = int(fx), j = int(fy);
	const int i1 = std::min(i + 1, nx - 1), j1 = std::min(j + 1, ny - 1);
	const double ax = fx - i, ay = fy - j;
	auto at = [&](int a, int b) { return double(z[size_t(b) * size_t(nx) + size_t(a)]); };
	if (!level.empty())
	{
		// interpolate only between cells of the level the point lies on (no blending across a
		// retaining wall)
		const int ci = std::min(nx - 1, std::max(0, int((x - x0) / cell))), cj = std::min(ny - 1, std::max(0, int((y - y0) / cell)));
		const int32_t own = level[size_t(cj) * size_t(nx) + size_t(ci)];
		double s = 0, w = 0;
		const int ii[4] = {i, i1, i, i1}, jj[4] = {j, j, j1, j1};
		const double ww[4] = {(1 - ax) * (1 - ay), ax * (1 - ay), (1 - ax) * ay, ax * ay};
		for (int q = 0; q < 4; ++q)
			if (level[size_t(jj[q]) * size_t(nx) + size_t(ii[q])] == own)
				s += ww[q] * at(ii[q], jj[q]), w += ww[q];
		if (w > 1e-9)
			return float(s / w);
		return float(at(ci, cj));
	}
	return float(at(i, j) * (1 - ax) * (1 - ay) + at(i1, j) * ax * (1 - ay) + at(i, j1) * (1 - ax) * ay + at(i1, j1) * ax * ay);
}

Result classify(const float* xyz, size_t n, const NormalZ& normalZ, const Params& p, const External* ext, const Progress& progress)
{
	Result R;
	std::ostringstream log;
	auto report = [&](const char* s, double f) {
		if (progress && !progress(s, f))
		{
			R.cancelled = true;
			R.error = "cancelled";
			return false;
		}
		return true;
	};
	if (!xyz || n == 0)
	{
		R.error = "empty cloud";
		return R;
	}
	const bool useN = p.useNormals && bool(normalZ);
	const float minNz = float(std::cos(std::max(0.0, std::min(89.0, p.maxSlopeDeg)) * 3.14159265358979323846 / 180.0));

	// ---- grid
	float mn[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), 0};
	float mx[3] = {-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), 0};
	for (size_t i = 0; i < n; ++i)
		for (int d = 0; d < 2; ++d)
		{
			mn[d] = std::min(mn[d], xyz[3 * i + d]);
			mx[d] = std::max(mx[d], xyz[3 * i + d]);
		}
	Raster& D = R.dtm;
	D.cell = std::max(0.05, p.cell);
	// keep the grid reasonable for huge extents
	while ((double(mx[0] - mn[0]) / D.cell + 1) * (double(mx[1] - mn[1]) / D.cell + 1) > 40e6)
		D.cell *= 1.5;
	if (D.cell > p.cell * 1.01)
		log << "Terrain grid enlarged to " << D.cell << " m (large extent)\n";
	D.x0 = mn[0];
	D.y0 = mn[1];
	D.nx = int(double(mx[0] - mn[0]) / D.cell) + 1;
	D.ny = int(double(mx[1] - mn[1]) / D.cell) + 1;
	const size_t cells = size_t(D.nx) * size_t(D.ny);
	auto cellOf = [&](float x, float y) -> long {
		const int i = int((double(x) - D.x0) / D.cell), j = int((double(y) - D.y0) / D.cell);
		if (i < 0 || j < 0 || i >= D.nx || j >= D.ny)
			return -1;
		return long(j) * D.nx + i;
	};

	// ---- robust lowest surface: second lowest point of each cell (a single noise point below the
	// terrain does not pull it down); steep points (walls, curb faces) do not take part; cells with
	// fewer than 3 points stay empty
	if (!report("Terén: najnižšie body", 0.0))
		return R;
	std::vector<float> lo1(cells, std::numeric_limits<float>::max()), lo2(cells, std::numeric_limits<float>::max());
	std::vector<uint8_t> any(cells, 0);
	std::vector<uint8_t> cnt(cells, 0); // qualifying points per cell (saturating)
	for (size_t i = 0; i < n; ++i)
	{
		const long c = cellOf(xyz[3 * i], xyz[3 * i + 1]);
		if (c < 0)
			continue;
		any[size_t(c)] = 1;
		if (useN && std::fabs(normalZ(i)) < minNz)
			continue;
		if (p.skip && p.skip(i))
			continue;
		const float z = xyz[3 * i + 2];
		if (cnt[size_t(c)] < 255)
			++cnt[size_t(c)];
		float& a = lo1[size_t(c)];
		float& b = lo2[size_t(c)];
		if (z < a)
		{
			b = a;
			a = z;
		}
		else if (z < b)
			b = z;
		if ((i & 0xFFFFF) == 0 && !report("Terén: najnižšie body", 0.3 * double(i) / double(n)))
			return R;
	}
	std::vector<float> g(cells, kNaN);
	// a cell with only a couple of points (stray noise, a reflection) does not define the terrain
	for (size_t c = 0; c < cells; ++c)
		if (cnt[c] >= 3)
			g[c] = lo2[c];
	lo1.clear();
	lo1.shrink_to_fit();
	lo2.clear();
	lo2.shrink_to_fit();

	// ---- levels: connected patches of the lowest surface without a step above maxStep (a retaining
	// wall, a terrace edge or the edge of a car roof separates patches; a ramp or a slope does not)
	std::vector<int32_t> lab(cells, -1);
	std::vector<size_t> patchArea;
	{
		std::vector<int> st;
		for (size_t s0 = 0; s0 < cells; ++s0)
		{
			if (std::isnan(g[s0]) || lab[s0] >= 0)
				continue;
			const int32_t id = int32_t(patchArea.size());
			size_t area = 0;
			st.assign(1, int(s0));
			lab[s0] = id;
			while (!st.empty())
			{
				const int k = st.back();
				st.pop_back();
				++area;
				const int x = k % D.nx, y = k / D.nx;
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const int xx = x + dx, yy = y + dy;
						if ((!dx && !dy) || xx < 0 || yy < 0 || xx >= D.nx || yy >= D.ny)
							continue;
						const size_t kk = size_t(yy) * size_t(D.nx) + size_t(xx);
						if (lab[kk] >= 0 || std::isnan(g[kk]) || std::fabs(g[kk] - g[size_t(k)]) > float(p.maxStep))
							continue;
						lab[kk] = id;
						st.push_back(int(kk));
					}
			}
			patchArea.push_back(area);
		}
	}
	{
		// which patches are terrain: walked on (under the trajectory), large, or the largest one
		const size_t np = patchArea.size();
		std::vector<uint8_t> keep(np, 0);
		size_t largest = 0;
		for (size_t i = 1; i < np; ++i)
			if (patchArea[i] > patchArea[largest])
				largest = i;
		if (np)
			keep[largest] = 1;
		const size_t minCells = size_t(std::max(1.0, p.minLevelArea / (D.cell * D.cell)));
		for (size_t i = 0; i < np; ++i)
			if (patchArea[i] >= minCells)
				keep[i] = 1;
		size_t walked = 0;
		if (p.trajectory && !p.trajectory->empty())
			for (const auto& s : *p.trajectory)
			{
				const long cc = cellOf(float(s[0]), float(s[1]));
				if (cc < 0)
					continue;
				// the patch right under the scanner (it was carried 0.3 .. 3 m above the ground)
				for (int dy = -2; dy <= 2; ++dy)
					for (int dx = -2; dx <= 2; ++dx)
					{
						const long x = cc % D.nx + dx, y = cc / D.nx + dy;
						if (x < 0 || y < 0 || x >= D.nx || y >= D.ny)
							continue;
						const size_t k = size_t(y) * size_t(D.nx) + size_t(x);
						if (lab[k] < 0)
							continue;
						const double dz = s[2] - double(g[k]);
						if (dz > 0.3 && dz < 3.0 && !keep[size_t(lab[k])])
						{
							keep[size_t(lab[k])] = 1;
							++walked;
						}
					}
			}
		size_t kept = 0, dropped = 0;
		for (size_t k = 0; k < cells; ++k)
			if (lab[k] >= 0 && !keep[size_t(lab[k])])
			{
				g[k] = kNaN;
				lab[k] = -1;
				++dropped;
			}
		for (size_t i = 0; i < np; ++i)
			kept += keep[i];
		log << "Terrain levels: " << kept << " of " << np << " surface patches (" << walked << " found under the trajectory), " << dropped
		    << " cells of objects removed\n";
	}

	const std::vector<float> gAll = g;      // lowest surface before the filter (for the second chance)
	const std::vector<int32_t> labAll = lab; // and its levels
	// ---- window filter: cells high above (objects) or deep below (noise) their surroundings go away
	const int half = std::max(1, int(std::round(p.window / D.cell / 2.0)));
	// the window is sampled sparsely when it is large (the 20th percentile does not need every cell)
	const int stepW = std::max(1, half / 8);
	for (int it = 0; it < 4; ++it)
	{
		if (!report("Terén: filter", 0.3 + 0.1 * it))
			return R;
		std::vector<float> filled = g;
		fillNearest(filled, D.nx, D.ny);
		std::vector<float> ref(cells);
		parallelFor(size_t(D.ny), p.threads, [&](size_t y0, size_t y1) {
			std::vector<float> buf;
			for (size_t yy = y0; yy < y1; ++yy)
			{
				const int y = int(yy);
				for (int x = 0; x < D.nx; ++x)
				{
					// local quadratic surface through the window (terrain may slope and bend), then the
					// 20th percentile of the residuals above it: objects stick out, the terrain shape does not
					double M[6][7];
					for (auto& r : M)
						for (double& v : r)
							v = 0;
					size_t m = 0;
					const int32_t own = lab[size_t(y) * size_t(D.nx) + size_t(x)];
					for (int j = std::max(0, y - half); j <= std::min(D.ny - 1, y + half); j += stepW)
						for (int i = std::max(0, x - half); i <= std::min(D.nx - 1, x + half); i += stepW)
						{
							if (own >= 0 && lab[size_t(j) * size_t(D.nx) + size_t(i)] != own && !std::isnan(g[size_t(j) * size_t(D.nx) + size_t(i)]))
								continue; // another level: not part of this cell's surroundings
							const double u = double(i - x) / half, v = double(j - y) / half, z = filled[size_t(j) * size_t(D.nx) + size_t(i)];
							const double b[6] = {1, u, v, u * u, u * v, v * v};
							for (int r = 0; r < 6; ++r)
							{
								for (int q = 0; q < 6; ++q)
									M[r][q] += b[r] * b[q];
								M[r][6] += b[r] * z;
							}
							++m;
						}
					double coef[6] = {0, 0, 0, 0, 0, 0};
					bool solved = m >= 12;
					// Gauss-Jordan with partial pivoting (a little ridge keeps it stable at the borders)
					for (int r = 0; r < 6 && solved; ++r)
						M[r][r] += 1e-6 * double(m);
					for (int col = 0; col < 6 && solved; ++col)
					{
						int piv = col;
						for (int r = col + 1; r < 6; ++r)
							if (std::fabs(M[r][col]) > std::fabs(M[piv][col]))
								piv = r;
						if (std::fabs(M[piv][col]) < 1e-12)
						{
							solved = false;
							break;
						}
						for (int q = 0; q < 7; ++q)
							std::swap(M[col][q], M[piv][q]);
						for (int r = 0; r < 6; ++r)
							if (r != col)
							{
								const double f = M[r][col] / M[col][col];
								for (int q = col; q < 7; ++q)
									M[r][q] -= f * M[col][q];
							}
					}
					if (solved)
						for (int r = 0; r < 6; ++r)
							coef[r] = M[r][6] / M[r][r];
					else
						coef[0] = filled[size_t(y) * size_t(D.nx) + size_t(x)];
					buf.clear();
					for (int j = std::max(0, y - half); j <= std::min(D.ny - 1, y + half); j += stepW)
						for (int i = std::max(0, x - half); i <= std::min(D.nx - 1, x + half); i += stepW)
						{
							if (own >= 0 && lab[size_t(j) * size_t(D.nx) + size_t(i)] != own && !std::isnan(g[size_t(j) * size_t(D.nx) + size_t(i)]))
								continue;
							const double u = double(i - x) / half, v = double(j - y) / half;
							const double f = coef[0] + coef[1] * u + coef[2] * v + coef[3] * u * u + coef[4] * u * v + coef[5] * v * v;
							buf.push_back(float(filled[size_t(j) * size_t(D.nx) + size_t(i)] - f));
						}
					const double pc = coef[0];
					const size_t k = buf.size() / 5; // 20th percentile
					std::nth_element(buf.begin(), buf.begin() + long(k), buf.end());
					ref[size_t(y) * size_t(D.nx) + size_t(x)] = float(pc) + buf[k];
				}
			}
		});
		bool changed = false;
		for (size_t c = 0; c < cells; ++c)
			if (!std::isnan(g[c]) && (g[c] > ref[c] + float(p.maxStep) || g[c] < ref[c] - float(p.maxDrop)))
			{
				g[c] = kNaN;
				lab[c] = -1;
				changed = true;
			}
		if (!changed)
			break;
	}
	// ---- second chance: rejected cells reachable from the terrain through a smooth surface
	if (p.secondChance)
	{
		const float tol = float(p.stepTol > 0 ? p.stepTol : std::max(0.04, 0.35 * D.cell));
		std::vector<size_t> queue;
		for (size_t c = 0; c < cells; ++c)
			if (!std::isnan(g[c]))
				queue.push_back(c);
		size_t reverted = 0;
		for (size_t qi = 0; qi < queue.size(); ++qi)
		{
			const size_t c = queue[qi];
			const int x = int(c % size_t(D.nx)), y = int(c / size_t(D.nx));
			for (int dy = -1; dy <= 1; ++dy)
				for (int dx = -1; dx <= 1; ++dx)
				{
					if (!dx && !dy)
						continue;
					const int i = x + dx, j = y + dy;
					if (i < 0 || j < 0 || i >= D.nx || j >= D.ny)
						continue;
					const size_t e = size_t(j) * size_t(D.nx) + size_t(i);
					if (!std::isnan(g[e]) || std::isnan(gAll[e]))
						continue;
					// smooth continuation (diagonals are a little longer)
					if (std::fabs(gAll[e] - g[c]) > tol * ((dx && dy) ? 1.4142f : 1.f))
						continue;
					g[e] = gAll[e];
					lab[e] = labAll[e] >= 0 ? labAll[e] : lab[c]; // its own level (smoothing stays within it)
					queue.push_back(e);
					++reverted;
				}
		}
		if (reverted)
			log << "Second chance: " << reverted << " cells reconnected to the terrain (smooth surface, step up to " << tol << " m)\n";
	}
	D.mask.assign(cells, 0);
	size_t observed = 0;
	for (size_t c = 0; c < cells; ++c)
	{
		D.mask[c] = !std::isnan(g[c]) ? 2 : (any[c] ? 1 : 0);
		observed += D.mask[c] == 2;
	}
	if (observed < 4)
	{
		R.error = "no terrain found";
		return R;
	}
	// fill the gaps from the nearest terrain (the level travels with the value) and smooth within
	// each level only, so the step at a retaining wall stays sharp
	fillNearestLabel(g, lab, D.nx, D.ny);
	gaussSmoothLabel(g, lab, D.nx, D.ny, float(p.maxStep));
	D.z = g;
	D.level = lab;
	log << "Terrain model: " << D.nx << " x " << D.ny << " cells of " << D.cell << " m, terrain seen in " << observed << " cells\n";

	// ---- external terrain (e.g. airborne lidar ground)
	if (ext && ext->xyz && ext->n > 0)
	{
		if (!report("Terén: externý terén", 0.75))
			return R;
		std::vector<double> sum(cells, 0.0);
		std::vector<uint32_t> cnt(cells, 0);
		for (size_t i = 0; i < ext->n; ++i)
		{
			const long c = cellOf(ext->xyz[3 * i], ext->xyz[3 * i + 1]);
			if (c < 0)
				continue;
			sum[size_t(c)] += ext->xyz[3 * i + 2];
			cnt[size_t(c)]++;
		}
		std::vector<float> e(cells, kNaN);
		size_t used = 0;
		for (size_t c = 0; c < cells; ++c)
			if (cnt[c])
			{
				e[c] = float(sum[c] / cnt[c]);
				++used;
			}
		if (used < 10)
			log << "External terrain: only " << used << " cells covered - terrain from the SLAM cloud kept\n";
		else
		{
			double offset = 0;
			if (ext->alignHeight)
			{
				std::vector<float> d;
				for (size_t c = 0; c < cells; ++c)
					if (cnt[c] && D.mask[c] == 2)
						d.push_back(D.z[c] - e[c]);
				if (d.size() >= 10)
				{
					std::nth_element(d.begin(), d.begin() + long(d.size() / 2), d.end());
					offset = d[d.size() / 2];
				}
				else
					log << "External terrain: too few common cells to align the height\n";
			}
			// external terrain where it has data, SLAM terrain elsewhere (smooth transition by the fill)
			std::vector<float> m(cells, kNaN);
			for (size_t c = 0; c < cells; ++c)
				if (cnt[c])
					m[c] = e[c] + float(offset);
			fillNearest(m, D.nx, D.ny);
			gaussSmooth(m, D.nx, D.ny);
			// outside the external coverage (beyond ~2 cells) keep the SLAM terrain
			std::vector<float> cov(cells, kNaN);
			for (size_t c = 0; c < cells; ++c)
				if (cnt[c])
					cov[c] = 1.f;
			for (int y = 0; y < D.ny; ++y)
				for (int x = 0; x < D.nx; ++x)
				{
					bool near = false;
					for (int j = std::max(0, y - 2); j <= std::min(D.ny - 1, y + 2) && !near; ++j)
						for (int i = std::max(0, x - 2); i <= std::min(D.nx - 1, x + 2) && !near; ++i)
							near = !std::isnan(cov[size_t(j) * size_t(D.nx) + size_t(i)]);
					if (near)
						D.z[size_t(y) * size_t(D.nx) + size_t(x)] = m[size_t(y) * size_t(D.nx) + size_t(x)];
				}
			R.externalUsed = true;
			R.externalOffset = offset;
			log << "External terrain: " << used << " cells, height offset " << offset << " m\n";
		}
	}

	// ---- classification
	if (!report("Terén: klasifikácia", 0.8))
		return R;
	try
	{
		R.ground.assign(n, 0);
		R.hag.assign(n, 0.f);
	}
	catch (const std::bad_alloc&)
	{
		R.error = "not enough memory";
		return R;
	}
	std::atomic<size_t> groundCount{0};
	parallelFor(n, p.threads, [&](size_t a, size_t b) {
		size_t local = 0;
		for (size_t i = a; i < b; ++i)
		{
			const float h = xyz[3 * i + 2] - D.height(xyz[3 * i], xyz[3 * i + 1]);
			R.hag[i] = h;
			if (h <= float(p.tolerance) && h >= -float(p.below) && (!useN || std::fabs(normalZ(i)) >= minNz) && !(p.skip && p.skip(i)))
			{
				R.ground[i] = 1;
				++local;
			}
		}
		groundCount += local;
	});
	R.groundCount = groundCount;
	log << "Terrain points: " << R.groundCount << " of " << n << "\n";
	report("Terén: hotovo", 1.0);
	R.log = log.str();
	R.ok = true;
	return R;
}

} // namespace treeterrain
