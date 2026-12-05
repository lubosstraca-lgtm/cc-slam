#include "BreakCore.h"

#include "Parallel.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace breakcore
{

const char* layerName(int type)
{
	switch (type)
	{
	case TOP:
		return "HRANA_SVAHU";
	case FOOT:
		return "PATA_SVAHU";
	case DITCH:
		return "PRIEKOPA_OS";
	case RIDGE:
		return "HREBEN";
	case VALLEY:
		return "UDOLNICA";
	default:
		return "INE";
	}
}

namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kPi = 3.14159265358979323846;

using slamkit::Cancelled;

struct Grid
{
	double x0 = 0, y0 = 0, cell = 1;
	int nx = 0, ny = 0;
	size_t size() const { return size_t(nx) * size_t(ny); }
	size_t idx(int i, int j) const { return size_t(j) * size_t(nx) + size_t(i); }
	bool inside(int i, int j) const { return i >= 0 && j >= 0 && i < nx && j < ny; }
};

//! bilinear sample of a raster with missing values (NaN); false when no valid corner
bool sample(const Grid& g, const std::vector<float>& a, double x, double y, double& out)
{
	const double fx = (x - g.x0) / g.cell - 0.5, fy = (y - g.y0) / g.cell - 0.5;
	const int i0 = int(std::floor(fx)), j0 = int(std::floor(fy));
	const double tx = fx - i0, ty = fy - j0;
	double s = 0, w = 0;
	for (int dj = 0; dj < 2; ++dj)
		for (int di = 0; di < 2; ++di)
		{
			const int i = i0 + di, j = j0 + dj;
			if (!g.inside(i, j))
				continue;
			const float v = a[g.idx(i, j)];
			if (std::isnan(v))
				continue;
			const double wt = (di ? tx : 1 - tx) * (dj ? ty : 1 - ty);
			s += wt * v;
			w += wt;
		}
	if (w < 0.25)
		return false;
	out = s / w;
	return true;
}

using P2 = std::array<double, 2>;
using P3 = std::array<double, 3>;

double dist2(const P2& a, const P2& b)
{
	return std::hypot(a[0] - b[0], a[1] - b[1]);
}

//! Douglas-Peucker in 3D (keeps the first and the last point)
void douglasPeucker(const std::vector<P3>& in, double tol, std::vector<P3>& out)
{
	out.clear();
	if (in.size() <= 2)
	{
		out = in;
		return;
	}
	std::vector<char> keep(in.size(), 0);
	keep.front() = keep.back() = 1;
	std::vector<std::pair<size_t, size_t>> stack{{0, in.size() - 1}};
	while (!stack.empty())
	{
		const auto [a, b] = stack.back();
		stack.pop_back();
		if (b <= a + 1)
			continue;
		const P3& A = in[a];
		const P3& B = in[b];
		const double ux = B[0] - A[0], uy = B[1] - A[1], uz = B[2] - A[2];
		const double L2 = ux * ux + uy * uy + uz * uz;
		double best = -1;
		size_t bi = a;
		for (size_t k = a + 1; k < b; ++k)
		{
			const double vx = in[k][0] - A[0], vy = in[k][1] - A[1], vz = in[k][2] - A[2];
			double d;
			if (L2 < 1e-12)
				d = std::sqrt(vx * vx + vy * vy + vz * vz);
			else
			{
				const double t = std::clamp((vx * ux + vy * uy + vz * uz) / L2, 0.0, 1.0);
				const double ex = vx - t * ux, ey = vy - t * uy, ez = vz - t * uz;
				d = std::sqrt(ex * ex + ey * ey + ez * ez);
			}
			if (d > best)
				best = d, bi = k;
		}
		if (best > tol)
		{
			keep[bi] = 1;
			stack.push_back({a, bi});
			stack.push_back({bi, b});
		}
	}
	for (size_t k = 0; k < in.size(); ++k)
		if (keep[k])
			out.push_back(in[k]);
}

double median(std::vector<double> v)
{
	if (v.empty())
		return 0;
	const size_t m = v.size() / 2;
	std::nth_element(v.begin(), v.begin() + long(m), v.end());
	return v[m];
}

//! one chain of edge cells (sub-cell positions), sign -1 = convex, +1 = concave
struct Chain
{
	std::vector<P2> xy;
	int sign = 0;
	bool closed = false;
	double length() const
	{
		double L = 0;
		for (size_t k = 1; k < xy.size(); ++k)
			L += dist2(xy[k - 1], xy[k]);
		if (closed && xy.size() > 2)
			L += dist2(xy.back(), xy.front());
		return L;
	}
};

//! outward unit tangent at an end (end = 0: start, 1: end), from the point ~`back` metres inside
P2 endTangent(const Chain& c, int end, double back)
{
	const size_t n = c.xy.size();
	const P2& E = end ? c.xy[n - 1] : c.xy[0];
	P2 I = E;
	double acc = 0;
	for (size_t k = 1; k < n; ++k)
	{
		const P2& a = end ? c.xy[n - k] : c.xy[k - 1];
		const P2& b = end ? c.xy[n - 1 - k] : c.xy[k];
		acc += dist2(a, b);
		I = b;
		if (acc >= back)
			break;
	}
	double tx = E[0] - I[0], ty = E[1] - I[1];
	const double L = std::hypot(tx, ty);
	if (L < 1e-9)
		return {1, 0};
	return {tx / L, ty / L};
}

double angleDeg(const P2& a, const P2& b)
{
	return std::acos(std::clamp(a[0] * b[0] + a[1] * b[1], -1.0, 1.0)) * 180.0 / kPi;
}

//! links chain ends that continue each other (same sign, within maxGap, consistent directions)
std::vector<Chain> joinChains(std::vector<Chain> chains, double maxGap, double cell)
{
	const double back = std::max(4 * cell, 0.3);
	struct Cand
	{
		int ea, eb;
		double score;
	};
	const int nc = int(chains.size());
	std::vector<P2> endP(size_t(2 * nc)), endT(size_t(2 * nc));
	for (int c = 0; c < nc; ++c)
		for (int s = 0; s < 2; ++s)
		{
			endP[size_t(2 * c + s)] = s ? chains[size_t(c)].xy.back() : chains[size_t(c)].xy.front();
			endT[size_t(2 * c + s)] = endTangent(chains[size_t(c)], s, back);
		}
	// spatial hash of the ends
	const double hc = std::max(maxGap, 2 * cell);
	std::unordered_map<int64_t, std::vector<int>> hash;
	auto key = [hc](const P2& p, int dx, int dy) {
		const int64_t ix = int64_t(std::floor(p[0] / hc)) + dx, iy = int64_t(std::floor(p[1] / hc)) + dy;
		return (ix << 32) ^ (iy & 0xffffffff);
	};
	for (int c = 0; c < nc; ++c)
		if (!chains[size_t(c)].closed)
			for (int s = 0; s < 2; ++s)
				hash[key(endP[size_t(2 * c + s)], 0, 0)].push_back(2 * c + s);
	std::vector<Cand> cands;
	const double touch = 1.6 * cell;
	for (int ea = 0; ea < 2 * nc; ++ea)
	{
		const int ca = ea / 2;
		if (chains[size_t(ca)].closed)
			continue;
		for (int dx = -1; dx <= 1; ++dx)
			for (int dy = -1; dy <= 1; ++dy)
			{
				auto it = hash.find(key(endP[size_t(ea)], dx, dy));
				if (it == hash.end())
					continue;
				for (int eb : it->second)
				{
					if (eb <= ea)
						continue;
					const int cb = eb / 2;
					if (chains[size_t(ca)].sign != chains[size_t(cb)].sign)
						continue;
					if (ca == cb && chains[size_t(ca)].length() < 4 * std::max(maxGap, 0.5))
						continue; // a short chain does not close on itself
					const P2& A = endP[size_t(ea)];
					const P2& B = endP[size_t(eb)];
					const double d = dist2(A, B);
					if (d > maxGap + 1e-9)
						continue;
					const P2& ta = endT[size_t(ea)];
					const P2 tbIn = {-endT[size_t(eb)][0], -endT[size_t(eb)][1]};
					const double aT = angleDeg(ta, tbIn);
					if (aT > 40)
						continue;
					double aD = 0;
					if (d > touch)
					{
						const P2 dir = {(B[0] - A[0]) / d, (B[1] - A[1]) / d};
						aD = std::max(angleDeg(ta, dir), angleDeg(dir, tbIn));
						if (aD > 35)
							continue;
					}
					cands.push_back({ea, eb, d / std::max(maxGap, cell) + (aT + aD) / 45.0});
				}
			}
	}
	std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score < b.score; });
	std::vector<int> link(size_t(2 * nc), -1);
	for (const Cand& c : cands)
		if (link[size_t(c.ea)] < 0 && link[size_t(c.eb)] < 0)
			link[size_t(c.ea)] = c.eb, link[size_t(c.eb)] = c.ea;

	std::vector<Chain> out;
	std::vector<char> used(size_t(nc), 0);
	auto append = [&](Chain& dst, const Chain& src, bool reversed) {
		const size_t n = src.xy.size();
		for (size_t k = 0; k < n; ++k)
		{
			const P2& p = reversed ? src.xy[n - 1 - k] : src.xy[k];
			if (!dst.xy.empty() && dist2(dst.xy.back(), p) < 0.5 * cell)
				continue;
			dst.xy.push_back(p);
		}
	};
	auto walk = [&](int startEnd, bool cyclic) {
		Chain C;
		C.sign = chains[size_t(startEnd / 2)].sign;
		int e = startEnd;
		for (;;)
		{
			const int c = e / 2;
			if (used[size_t(c)])
			{
				C.closed = cyclic;
				break;
			}
			used[size_t(c)] = 1;
			if (chains[size_t(c)].closed)
				C.closed = true;
			append(C, chains[size_t(c)], (e & 1) != 0); // entering at the end: reversed
			const int eo = e ^ 1;
			const int nxt = link[size_t(eo)];
			if (nxt < 0)
				break;
			e = nxt;
		}
		if (C.closed && C.xy.size() > 2 && dist2(C.xy.front(), C.xy.back()) < 0.5 * cell)
			C.xy.pop_back();
		out.push_back(std::move(C));
	};
	for (int c = 0; c < nc; ++c)
		if (!used[size_t(c)] && (link[size_t(2 * c)] < 0 || link[size_t(2 * c + 1)] < 0))
			walk(link[size_t(2 * c)] < 0 ? 2 * c : 2 * c + 1, false);
	for (int c = 0; c < nc; ++c)
		if (!used[size_t(c)])
			walk(2 * c, true);
	return out;
}

struct ProfileSample
{
	bool pass = false;
	int type = TOP;
	bool refined = false; //!< moved to a vertical step (wall, terrace edge): shift across and own height
	double shift = 0;     //!< (m) along the profile direction
	double zEdge = 0;     //!< height of the edge on its own side
	std::array<double, 2> o{{0, 0}}, e{{0, 0}}; //!< position on the chain, profile direction
	double dh = 0, angle = 0;
};

} // namespace

Result detect(const float* xyz, size_t n, const IsGround& isGround, const Params& params, bool wantPreview, const Progress& progress)
{
	Params p = params; // the cell, the scale and the hole size may be adapted to the data below
	Result R;
	std::ostringstream log;
	auto report = [&](const char* s, double f) {
		if (progress && !progress(s, f))
			throw Cancelled{};
	};
	const int threads = p.threads > 0 ? p.threads : int(std::max(1u, std::thread::hardware_concurrency()));
	try
	{
		// ---------------------------------------------------------------- extent of the terrain
		report("Terénne hrany: model terénu", 0.0);
		double xmin = std::numeric_limits<double>::max(), ymin = xmin, zmin = xmin;
		double xmax = -xmin, ymax = -xmin;
		size_t ng = 0;
		for (size_t i = 0; i < n; ++i)
		{
			if ((i & 0x3FFFFF) == 0)
				report("Terénne hrany: model terénu", 0.1 * double(i) / double(n));
			if (!isGround(i))
				continue;
			const double x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
			xmin = std::min(xmin, x), xmax = std::max(xmax, x);
			ymin = std::min(ymin, y), ymax = std::max(ymax, y);
			zmin = std::min(zmin, z);
			++ng;
		}
		R.groundPoints = ng;
		if (ng < 100)
		{
			R.error = "no terrain";
			return R;
		}
		// density of the terrain points (per occupied 0.5 m cell): a sparse cloud (thinned, far from the
		// scanner) gets a cell with ~3 points, otherwise the model is mostly holes and no edge is found
		{
			const double cc = 0.5;
			const size_t cnx = size_t((xmax - xmin) / cc) + 1, cny = size_t((ymax - ymin) / cc) + 1;
			std::vector<uint8_t> occ(cnx * cny, 0);
			for (size_t i = 0; i < n; i += 7) // a sample is enough for the occupancy
				if (isGround(i))
					occ[size_t((xyz[3 * i + 1] - ymin) / cc) * cnx + size_t((xyz[3 * i] - xmin) / cc)] = 1;
			size_t occupied = 0;
			for (uint8_t o : occ)
				occupied += o;
			const double density = double(ng) / std::max(1.0, double(occupied) * cc * cc);
			const double densCell = std::sqrt(3.0 / std::max(density, 1e-6));
			if (densCell > 1.2 * p.cell)
			{
				log << "DTM cell enlarged to " << densCell << " m (terrain density " << density << " points/m2)\n";
				p.cell = densCell;
			}
			if (p.sigma < 2 * p.cell)
			{
				p.sigma = 2 * p.cell;
				log << "Breakline scale enlarged to " << p.sigma << " m (2 cells)\n";
			}
			p.holeFill = std::max(p.holeFill, 5 * p.cell);
		}
		Grid g;
		g.cell = std::max(p.cell, 0.005);
		if (g.cell < p.sigma / 6.0)
		{
			g.cell = p.sigma / 6.0;
			log << "DTM cell enlarged to " << g.cell << " m (sigma / 6 is enough for the breakline scale)\n";
		}
		const double W = xmax - xmin, H = ymax - ymin;
		const double needed = (W / g.cell + 1) * (H / g.cell + 1);
		if (needed > double(p.maxCells))
		{
			g.cell *= std::sqrt(needed / double(p.maxCells)) * 1.01;
			log << "DTM cell enlarged to " << g.cell << " m (large extent " << W << " x " << H << " m)\n";
		}
		g.x0 = xmin, g.y0 = ymin;
		g.nx = int(W / g.cell) + 1, g.ny = int(H / g.cell) + 1;
		const size_t N = g.size();
		R.cellUsed = g.cell;
		auto cellOf = [&](size_t i) {
			const int ci = std::min(g.nx - 1, int((xyz[3 * i] - g.x0) / g.cell));
			const int cj = std::min(g.ny - 1, int((xyz[3 * i + 1] - g.y0) / g.cell));
			return g.idx(ci, cj);
		};

		// ---------------------------------------------------------------- DTM: lower mean of every cell
		std::vector<float> z(N, 0.f);
		{
			std::vector<uint16_t> cnt(N, 0);
			for (size_t i = 0; i < n; ++i)
			{
				if ((i & 0x3FFFFF) == 0)
					report("Terénne hrany: model terénu", 0.1 + 0.1 * double(i) / double(n));
				if (!isGround(i))
					continue;
				const size_t k = cellOf(i);
				if (cnt[k] < 65535)
					z[k] += float(xyz[3 * i + 2] - zmin), ++cnt[k];
			}
			for (size_t k = 0; k < N; ++k)
				z[k] = cnt[k] ? z[k] / float(cnt[k]) : kNaN;
			std::vector<float> low(N, 0.f);
			std::fill(cnt.begin(), cnt.end(), 0);
			for (size_t i = 0; i < n; ++i)
			{
				if ((i & 0x3FFFFF) == 0)
					report("Terénne hrany: model terénu", 0.2 + 0.1 * double(i) / double(n));
				if (!isGround(i))
					continue;
				const size_t k = cellOf(i);
				const float v = float(xyz[3 * i + 2] - zmin);
				if (v <= z[k] + 1e-6f && cnt[k] < 65535)
					low[k] += v, ++cnt[k];
			}
			for (size_t k = 0; k < N; ++k)
				if (cnt[k])
					z[k] = low[k] / float(cnt[k]);
		}
		size_t observed = 0;
		for (float v : z)
			observed += !std::isnan(v);

		// ---------------------------------------------------------------- small enclosed holes filled
		report("Terénne hrany: diery", 0.32);
		size_t filled = 0;
		{
			const int rFill = std::max(1, int(std::ceil(0.5 * p.holeFill / g.cell)));
			std::vector<uint8_t> dist(N, 255); // steps to the nearest observed cell (255 = far)
			std::vector<size_t> front, next;
			for (size_t k = 0; k < N; ++k)
				if (!std::isnan(z[k]))
					dist[k] = 0, front.push_back(k);
			for (int d = 1; d <= std::min(rFill + 1, 254) && !front.empty(); ++d)
			{
				next.clear();
				for (size_t k : front)
				{
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					for (int dj = -1; dj <= 1; ++dj)
						for (int di = -1; di <= 1; ++di)
							if (g.inside(i + di, j + dj))
							{
								const size_t q = g.idx(i + di, j + dj);
								if (dist[q] == 255)
									dist[q] = uint8_t(d), next.push_back(q);
							}
				}
				front.swap(next);
			}
			// components of missing cells: filled only when enclosed and thin (every cell near the data)
			std::vector<uint8_t> seen(N, 0);
			std::vector<size_t> comp, stack;
			for (size_t s = 0; s < N; ++s)
			{
				if (!std::isnan(z[s]) || seen[s])
					continue;
				comp.clear();
				stack.assign(1, s);
				seen[s] = 1;
				bool border = false, thick = false;
				while (!stack.empty())
				{
					const size_t k = stack.back();
					stack.pop_back();
					comp.push_back(k);
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					if (i == 0 || j == 0 || i == g.nx - 1 || j == g.ny - 1)
						border = true;
					if (dist[k] > rFill)
						thick = true;
					const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
					for (const auto& o : nb)
						if (g.inside(i + o[0], j + o[1]))
						{
							const size_t q = g.idx(i + o[0], j + o[1]);
							if (std::isnan(z[q]) && !seen[q])
								seen[q] = 1, stack.push_back(q);
						}
				}
				if (border || thick)
					continue;
				// fill from the outside in (by distance), mean of the already known neighbours
				std::sort(comp.begin(), comp.end(), [&dist](size_t a, size_t b) { return dist[a] < dist[b]; });
				for (size_t k : comp)
				{
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					double s2 = 0;
					int c2 = 0;
					for (int dj = -1; dj <= 1; ++dj)
						for (int di = -1; di <= 1; ++di)
							if ((di || dj) && g.inside(i + di, j + dj))
							{
								const size_t q = g.idx(i + di, j + dj);
								if (!std::isnan(z[q]) && dist[q] < dist[k])
									s2 += z[q], ++c2;
							}
					if (c2)
						z[k] = float(s2 / c2), ++filled;
				}
			}
		}
		log << "Terrain model: " << g.nx << " x " << g.ny << " cells of " << g.cell << " m, " << ng << " terrain points, " << observed
		    << " cells observed, " << filled << " filled\n";

		// ---------------------------------------------------------------- Gaussian smoothing (normalized)
		const double sc = p.sigma / g.cell;
		const int rad = std::max(1, int(std::ceil(3 * sc)));
		std::vector<double> ker(size_t(2 * rad + 1));
		{
			double s = 0;
			for (int d = -rad; d <= rad; ++d)
				s += ker[size_t(d + rad)] = std::exp(-0.5 * d * d / (sc * sc));
			for (double& v : ker)
				v /= s;
		}
		std::vector<float> S(N), C(N);
		{
			std::vector<float> hz(N), hw(N);
			slamkit::parallelFor(N, threads, "Terénne hrany: vyhladenie", {}, [&](size_t b, size_t e) {
				for (size_t k = b; k < e; ++k)
				{
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					double sz = 0, sw = 0;
					for (int d = -rad; d <= rad; ++d)
					{
						const int ii = i + d;
						if (ii < 0 || ii >= g.nx)
							continue;
						const float v = z[g.idx(ii, j)];
						if (std::isnan(v))
							continue;
						sz += ker[size_t(d + rad)] * v;
						sw += ker[size_t(d + rad)];
					}
					hz[k] = float(sz), hw[k] = float(sw);
				}
			});
			report("Terénne hrany: vyhladenie", 0.45);
			slamkit::parallelFor(N, threads, "Terénne hrany: vyhladenie", {}, [&](size_t b, size_t e) {
				for (size_t k = b; k < e; ++k)
				{
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					double sz = 0, sw = 0;
					for (int d = -rad; d <= rad; ++d)
					{
						const int jj = j + d;
						if (jj < 0 || jj >= g.ny)
							continue;
						const size_t q = g.idx(i, jj);
						sz += ker[size_t(d + rad)] * hz[q];
						sw += ker[size_t(d + rad)] * hw[q];
					}
					C[k] = float(sw);
					S[k] = sw > 0.05 ? float(sz / sw) : kNaN;
				}
			});
		}
		report("Terénne hrany: krivosť", 0.55);

		// ---------------------------------------------------------------- Hessian: curvature across
		const double c2 = g.cell * g.cell;
		// largest-magnitude eigenvalue of the Hessian at (i,j) and its eigenvector (across the line)
		auto hessian = [&](int i, int j, double& lam, double& ex, double& ey) {
			if (i < 1 || j < 1 || i >= g.nx - 1 || j >= g.ny - 1)
				return false;
			const float s0 = S[g.idx(i, j)];
			const float sxm = S[g.idx(i - 1, j)], sxp = S[g.idx(i + 1, j)], sym = S[g.idx(i, j - 1)], syp = S[g.idx(i, j + 1)];
			const float spp = S[g.idx(i + 1, j + 1)], spm = S[g.idx(i + 1, j - 1)], smp = S[g.idx(i - 1, j + 1)], smm = S[g.idx(i - 1, j - 1)];
			if (std::isnan(s0) || std::isnan(sxm) || std::isnan(sxp) || std::isnan(sym) || std::isnan(syp) || std::isnan(spp) ||
			    std::isnan(spm) || std::isnan(smp) || std::isnan(smm))
				return false;
			const double a = (sxp - 2.0 * s0 + sxm) / c2, d = (syp - 2.0 * s0 + sym) / c2;
			const double b = (double(spp) - spm - smp + smm) / (4 * c2);
			const double m = 0.5 * (a + d), r = std::sqrt(0.25 * (a - d) * (a - d) + b * b);
			lam = std::abs(m + r) >= std::abs(m - r) ? m + r : m - r;
			double vx = lam - d, vy = b;
			if (std::hypot(vx, vy) < 1e-12)
				vx = b, vy = lam - a;
			const double L = std::hypot(vx, vy);
			if (L < 1e-12)
				ex = 1, ey = 0;
			else
				ex = vx / L, ey = vy / L;
			return true;
		};
		const double covMin = 0.9; // near the border of the data the derivatives are not reliable
		std::vector<float> curv(N, kNaN);
		slamkit::parallelFor(N, threads, "Terénne hrany: krivosť", {}, [&](size_t b, size_t e) {
			for (size_t k = b; k < e; ++k)
			{
				if (C[k] < covMin)
					continue;
				const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
				double lam, ex, ey;
				if (hessian(i, j, lam, ex, ey))
					curv[k] = float(lam);
			}
		});
		std::vector<float>().swap(C);

		// thresholds from the minimal slope change: a break of the slope by ds gives a peak of
		// ds / (sigma * sqrt(2 pi)) in the smoothed second derivative across it
		const double base = std::tan(p.minAngleDeg * kPi / 180.0) / (p.sigma * std::sqrt(2 * kPi));
		const double strong = 0.6 * base, weak = 0.3 * base;

		// ---------------------------------------------------------------- non-maximum suppression across
		report("Terénne hrany: hrany", 0.62);
		std::vector<int8_t> mark(N, 0); // +-1 weak, +-2 strong (sign: -1 convex, +1 concave)
		std::vector<std::pair<size_t, P2>> subcell;
		{
			std::mutex mtx;
			auto curvAt = [&](double fi, double fj) {
				// bilinear on cell indices
				const int i0 = int(std::floor(fi)), j0 = int(std::floor(fj));
				const double tx = fi - i0, ty = fj - j0;
				double s = 0, w = 0;
				for (int dj = 0; dj < 2; ++dj)
					for (int di = 0; di < 2; ++di)
					{
						if (!g.inside(i0 + di, j0 + dj))
							continue;
						const float v = curv[g.idx(i0 + di, j0 + dj)];
						if (std::isnan(v))
							continue;
						const double wt = (di ? tx : 1 - tx) * (dj ? ty : 1 - ty);
						s += wt * v, w += wt;
					}
				return w > 0.25 ? s / w : 0.0;
			};
			slamkit::parallelFor(N, threads, "Terénne hrany: hrany", {}, [&](size_t b, size_t e) {
				std::vector<std::pair<size_t, P2>> local;
				for (size_t k = b; k < e; ++k)
				{
					const float c0 = curv[k];
					if (std::isnan(c0) || std::abs(c0) < weak)
						continue;
					const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
					double lam, ex, ey;
					if (!hessian(i, j, lam, ex, ey))
						continue;
					const double sgn = c0 < 0 ? -1.0 : 1.0;
					const double f0 = std::abs(c0);
					const double fp = std::max(0.0, sgn * curvAt(i + ex, j + ey));
					const double fm = std::max(0.0, sgn * curvAt(i - ex, j - ey));
					if (!(f0 >= fp && f0 > fm))
						continue;
					double t = 0;
					const double den = fm - 2 * f0 + fp;
					if (den < -1e-12)
						t = std::clamp(0.5 * (fm - fp) / den, -0.5, 0.5);
					const P2 pos = {g.x0 + (i + 0.5 + t * ex) * g.cell, g.y0 + (j + 0.5 + t * ey) * g.cell};
					mark[k] = int8_t((f0 >= strong ? 2 : 1) * (c0 < 0 ? -1 : 1));
					local.push_back({k, pos});
				}
				if (!local.empty())
				{
					std::lock_guard<std::mutex> lk(mtx);
					subcell.insert(subcell.end(), local.begin(), local.end());
				}
			});
		}
		std::unordered_map<size_t, P2> pos;
		pos.reserve(subcell.size() * 2);
		for (const auto& kv : subcell)
			pos[kv.first] = kv.second;
		std::vector<std::pair<size_t, P2>>().swap(subcell);

		// ---------------------------------------------------------------- hysteresis (8-connected, same sign)
		std::vector<size_t> on;
		{
			std::vector<size_t> stack;
			std::vector<uint8_t> keep(N, 0);
			for (const auto& kv : pos)
			{
				const size_t k = kv.first;
				if (std::abs(mark[k]) != 2 || keep[k])
					continue;
				keep[k] = 1;
				stack.assign(1, k);
				while (!stack.empty())
				{
					const size_t q = stack.back();
					stack.pop_back();
					on.push_back(q);
					const int i = int(q % size_t(g.nx)), j = int(q / size_t(g.nx));
					const int sg = mark[q] < 0 ? -1 : 1;
					for (int dj = -1; dj <= 1; ++dj)
						for (int di = -1; di <= 1; ++di)
							if ((di || dj) && g.inside(i + di, j + dj))
							{
								const size_t r = g.idx(i + di, j + dj);
								if (!keep[r] && mark[r] * sg > 0)
									keep[r] = 1, stack.push_back(r);
							}
				}
			}
			for (const auto& kv : pos)
				if (!keep[kv.first])
					mark[kv.first] = 0;
			for (size_t k : on)
				mark[k] = int8_t(mark[k] < 0 ? -1 : 1);
		}
		// ---------------------------------------------------------------- thinning (Zhang-Suen, per sign)
		{
			auto isOn = [&](int i, int j, int sg) { return g.inside(i, j) && mark[g.idx(i, j)] == sg; };
			bool changed = true;
			std::vector<size_t> del;
			while (changed)
			{
				changed = false;
				for (int pass = 0; pass < 2; ++pass)
				{
					del.clear();
					for (size_t k : on)
					{
						const int sg = mark[k];
						if (!sg)
							continue;
						const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
						// p2..p9 clockwise from north (j+1 = north)
						const bool P[8] = {isOn(i, j + 1, sg),     isOn(i + 1, j + 1, sg), isOn(i + 1, j, sg), isOn(i + 1, j - 1, sg),
						                   isOn(i, j - 1, sg),     isOn(i - 1, j - 1, sg), isOn(i - 1, j, sg), isOn(i - 1, j + 1, sg)};
						int B = 0, A = 0;
						for (int q = 0; q < 8; ++q)
						{
							B += P[q];
							A += (!P[q] && P[(q + 1) % 8]);
						}
						if (B < 2 || B > 6 || A != 1)
							continue;
						const bool c1 = pass == 0 ? !(P[0] && P[2] && P[4]) : !(P[0] && P[2] && P[6]);
						const bool c2b = pass == 0 ? !(P[2] && P[4] && P[6]) : !(P[0] && P[4] && P[6]);
						if (c1 && c2b)
							del.push_back(k);
					}
					for (size_t k : del)
						mark[k] = 0;
					changed |= !del.empty();
				}
			}
			on.erase(std::remove_if(on.begin(), on.end(), [&](size_t k) { return mark[k] == 0; }), on.end());
		}

		// ---------------------------------------------------------------- chains
		report("Terénne hrany: reťazce", 0.7);
		std::vector<Chain> chains;
		{
			// neighbours on the same line; a diagonal neighbour is dropped when a common 4-neighbour is on
			auto nbrs = [&](size_t k, size_t* out) {
				const int i = int(k % size_t(g.nx)), j = int(k / size_t(g.nx));
				const int sg = mark[k];
				int c = 0;
				auto onAt = [&](int a, int b) { return g.inside(a, b) && mark[g.idx(a, b)] == sg; };
				for (int dj = -1; dj <= 1; ++dj)
					for (int di = -1; di <= 1; ++di)
					{
						if (!(di || dj) || !onAt(i + di, j + dj))
							continue;
						if (di && dj && (onAt(i + di, j) || onAt(i, j + dj)))
							continue;
						out[c++] = g.idx(i + di, j + dj);
					}
				return c;
			};
			std::unordered_set<uint64_t> usedEdge;
			auto ekey = [N](size_t a, size_t b) { return uint64_t(std::min(a, b)) * uint64_t(N) + uint64_t(std::max(a, b)); };
			auto toChain = [&](const std::vector<size_t>& cells, bool closed) {
				Chain c;
				c.sign = mark[cells.front()];
				c.closed = closed;
				for (size_t k : cells)
				{
					auto it = pos.find(k);
					c.xy.push_back(it != pos.end() ? it->second
					                               : P2{g.x0 + (double(k % size_t(g.nx)) + 0.5) * g.cell, g.y0 + (double(k / size_t(g.nx)) + 0.5) * g.cell});
				}
				chains.push_back(std::move(c));
			};
			size_t nb[8], nb2[8];
			std::vector<size_t> cells;
			for (size_t k : on)
			{
				const int deg = nbrs(k, nb);
				if (deg == 2)
					continue;
				for (int a = 0; a < deg; ++a)
				{
					if (usedEdge.count(ekey(k, nb[a])))
						continue;
					cells.assign(1, k);
					size_t prev = k, cur = nb[a];
					usedEdge.insert(ekey(prev, cur));
					for (;;)
					{
						cells.push_back(cur);
						const int d2 = nbrs(cur, nb2);
						if (d2 != 2)
							break;
						const size_t nx2 = nb2[0] == prev ? nb2[1] : nb2[0];
						if (usedEdge.count(ekey(cur, nx2)))
							break;
						usedEdge.insert(ekey(cur, nx2));
						prev = cur, cur = nx2;
					}
					toChain(cells, false);
				}
				if (deg == 0)
					toChain({k}, false);
			}
			// loops (every cell of degree 2)
			for (size_t k : on)
			{
				if (nbrs(k, nb) != 2 || usedEdge.count(ekey(k, nb[0])))
					continue;
				cells.assign(1, k);
				size_t prev = k, cur = nb[0];
				usedEdge.insert(ekey(prev, cur));
				while (cur != k)
				{
					cells.push_back(cur);
					nbrs(cur, nb2);
					const size_t nx2 = nb2[0] == prev ? nb2[1] : nb2[0];
					if (usedEdge.count(ekey(cur, nx2)))
						break;
					usedEdge.insert(ekey(cur, nx2));
					prev = cur, cur = nx2;
				}
				toChain(cells, cur == k);
			}
		}
		const size_t rawChains = chains.size();
		// tiny fragments (a few cells) only matter when they bridge something: drop single cells
		chains.erase(std::remove_if(chains.begin(), chains.end(), [](const Chain& c) { return c.xy.size() < 2; }), chains.end());
		// a gap of maxGap in the terrain is wider in the lines: near the border of the data (coverage < covMin,
		// ~1.3 sigma) there are no candidates
		const double gapLines = p.maxGap + 2.6 * p.sigma;
		chains = joinChains(std::move(chains), std::max(gapLines, 1.6 * g.cell), g.cell);
		log << "Edge candidates: " << on.size() << " cells, " << rawChains << " chains, " << chains.size() << " after joining\n";
		std::vector<int8_t>().swap(mark);
		std::vector<float>().swap(S);

		// ---------------------------------------------------------------- significance profiles, type
		report("Terénne hrany: profily", 0.8);
		const double delta = std::max(2 * g.cell, 0.5 * p.sigma); // inner end of the side bands
		const double wband = std::max(0.5, 2 * p.sigma);          // width of the side bands
		const double reach = std::max(2.5, 5 * p.sigma);          // how far the departure is measured
		const double flatT = std::tan(std::min(4.0, p.minAngleDeg / 3.0) * kPi / 180.0);
		auto zAt = [&](double x, double y, double& v) {
			if (!sample(g, z, x, y, v))
				return false;
			v += zmin;
			return true;
		};
		// height of a line vertex: median of the DTM cells within ~10 cm
		const int zr = std::max(1, int(std::ceil(std::max(0.1, 1.5 * g.cell) / g.cell)));
		auto zMedian = [&](double x, double y, double& v) {
			const int ci = int(std::floor((x - g.x0) / g.cell)), cj = int(std::floor((y - g.y0) / g.cell));
			std::vector<double> vals;
			const double r2 = (zr + 0.5) * (zr + 0.5);
			for (int dj = -zr; dj <= zr; ++dj)
				for (int di = -zr; di <= zr; ++di)
				{
					if (di * di + dj * dj > r2 || !g.inside(ci + di, cj + dj))
						continue;
					const float q = z[g.idx(ci + di, cj + dj)];
					if (!std::isnan(q))
						vals.push_back(q);
				}
			if (vals.size() < 3)
				return zAt(x, y, v);
			v = median(vals) + zmin;
			return true;
		};
		// slope (dz/dt) and intercept of the profile between t0 and t1
		auto fitBand = [&](const P2& o, const P2& e, double t0, double t1, double& a, double& s, double* rms = nullptr) {
			double n0 = 0, st = 0, sz = 0, stt = 0, stz = 0, szz = 0;
			const double step = g.cell;
			for (double t = t0; t <= t1 + 1e-9; t += step)
			{
				double v;
				if (!zAt(o[0] + t * e[0], o[1] + t * e[1], v))
					continue;
				n0 += 1, st += t, sz += v, stt += t * t, stz += t * v, szz += v * v;
			}
			if (n0 < 3)
				return false;
			const double den = n0 * stt - st * st;
			if (std::abs(den) < 1e-12)
				return false;
			s = (n0 * stz - st * sz) / den;
			a = (sz - s * st) / n0;
			if (rms)
			{
				// residual of the line: sum (z - a - s t)^2 = szz - a sz - s stz
				*rms = std::sqrt(std::max(0.0, (szz - a * sz - s * stz) / n0));
			}
			return true;
		};
		auto departure = [&](const P2& o, const P2& e, double t0, double t1, double a, double s) {
			double best = 0;
			const double step = g.cell;
			for (double t = t0; t <= t1 + 1e-9; t += step)
			{
				double v;
				if (zAt(o[0] + t * e[0], o[1] + t * e[1], v))
					best = std::max(best, std::abs(v - (a + s * t)));
			}
			return best;
		};
		auto profile = [&](const P2& o, const P2& e, int sign) {
			ProfileSample ps;
			double aA, sA, aB, sB;
			if (!fitBand(o, e, -(delta + wband), -delta, aA, sA) || !fitBand(o, e, delta, delta + wband, aB, sB))
				return ps;
			// convex: the slope decreases across (sB < sA)
			if ((sign < 0) != (sB < sA))
				return ps;
			ps.angle = std::abs(std::atan(sB) - std::atan(sA)) * 180.0 / kPi;
			const double dB = departure(o, e, delta, reach, aA, sA);
			const double dA = departure(o, e, -reach, -delta, aB, sB);
			ps.dh = std::min(dA, dB);
			if (sign < 0)
				ps.type = (sA > flatT && sB < -flatT) ? RIDGE : TOP;
			else if (sA < -flatT && sB > flatT)
			{
				bool lip = false;
				double ao, so;
				const double t0 = std::max(delta + wband, reach - wband);
				if (fitBand(o, e, t0, reach, ao, so) && so < 0.5 * sB)
					lip = true;
				if (fitBand(o, e, -reach, -t0, ao, so) && so > 0.5 * sA)
					lip = true;
				ps.type = lip ? DITCH : VALLEY;
			}
			else
				ps.type = FOOT;
			if (ps.type == DITCH || ps.type == VALLEY || ps.type == RIDGE)
			{
				// both sides go the same way (up for a ditch / valley, down for a ridge): the height is the
				// depth / height against the lower of the two sides within the reach (the departure from the
				// other side's continuation would count the steepness twice)
				double z0;
				if (!zAt(o[0], o[1], z0))
					return ps;
				const double sg = ps.type == RIDGE ? -1.0 : 1.0;
				double side[2] = {0, 0};
				for (int sd = 0; sd < 2; ++sd)
					for (double t = delta; t <= reach + 1e-9; t += g.cell)
					{
						const double tt = sd ? t : -t;
						double v;
						if (zAt(o[0] + tt * e[0], o[1] + tt * e[1], v))
							side[sd] = std::max(side[sd], sg * (v - z0));
					}
				ps.dh = std::min(side[0], side[1]);
			}
			// terrain on both sides: a line in a narrow strip of data (corridor, footpath between walls) is not a breakline
			for (int sd = 0; sd < 2; ++sd)
			{
				int valid = 0;
				for (double t = delta; t <= reach + 1e-9; t += g.cell)
				{
					const double tt = sd ? t : -t;
					double v;
					valid += zAt(o[0] + tt * e[0], o[1] + tt * e[1], v);
				}
				if (valid * g.cell < delta + wband + 0.25)
					return ps;
			}
			// a vertical step (wall, terrace edge, gap between two terrain levels) is found by the smoothed
			// curvature ~sigma in front of / behind it: the line moves to where the terrain of its own side ends
			// (top edge: the upper side, foot: the lower side)
			if (ps.type == TOP || ps.type == FOOT)
			{
				const double S = 2 * p.sigma + 0.1;
				// the two sides beyond the search window: a slope break is where their lines meet (near the
				// line), a step leaves them apart by its height (the face between is not terrain or is a fill)
				double a1, s1, r1, a2, s2, r2;
				if (fitBand(o, e, -(S + wband), -S, a1, s1, &r1) && fitBand(o, e, S, S + wband, a2, s2, &r2) &&
				    std::abs(a1 - a2) >= std::max(0.10, 0.5 * p.minDh))
				{
					const bool refA = (ps.type == TOP) == (a1 > a2);
					const double a = refA ? a1 : a2, sl = refA ? s1 : s2;
					// noise of the own side and a part of the step height: grass or a rough edge does not stop it early
					const double tol = std::max({0.04, 3 * (refA ? r1 : r2), 0.15 * std::abs(a1 - a2)});
					double last = std::numeric_limits<double>::quiet_NaN();
					int out = 0;
					for (double u = 0; u <= 2 * S + 1e-9; u += g.cell)
					{
						const double t = refA ? (-S + u) : (S - u);
						double v;
						if (zAt(o[0] + t * e[0], o[1] + t * e[1], v) && std::abs(v - (a + sl * t)) <= tol)
							last = t, out = 0;
						else if (++out >= 3)
							break;
					}
					if (!std::isnan(last))
					{
						ps.refined = true;
						ps.shift = last + (refA ? 0.5 : -0.5) * g.cell;
						ps.zEdge = a + sl * ps.shift;
					}
				}
			}
			ps.pass = ps.angle >= p.minAngleDeg && ps.dh >= p.minDh;
			return ps;
		};

		size_t byType[TYPE_COUNT] = {0, 0, 0, 0, 0};
		for (size_t ci = 0; ci < chains.size(); ++ci)
		{
			if ((ci & 63) == 0)
				report("Terénne hrany: profily", 0.8 + 0.19 * double(ci) / double(chains.size()));
			Chain& ch = chains[ci];
			if (ch.length() < 0.5 * p.minLength)
				continue;
			// light smoothing of the cell staircase
			for (int it = 0; it < 2; ++it)
			{
				std::vector<P2> sm = ch.xy;
				const size_t m = ch.xy.size();
				for (size_t k = 0; k < m; ++k)
				{
					if (!ch.closed && (k == 0 || k + 1 == m))
						continue;
					const P2& a = ch.xy[(k + m - 1) % m];
					const P2& b = ch.xy[(k + 1) % m];
					sm[k] = {0.25 * a[0] + 0.5 * ch.xy[k][0] + 0.25 * b[0], 0.25 * a[1] + 0.5 * ch.xy[k][1] + 0.25 * b[1]};
				}
				ch.xy.swap(sm);
			}
			std::vector<P2> xy = ch.xy;
			if (ch.closed)
				xy.push_back(xy.front());
			std::vector<double> sAcc(xy.size(), 0.0);
			for (size_t k = 1; k < xy.size(); ++k)
				sAcc[k] = sAcc[k - 1] + dist2(xy[k - 1], xy[k]);
			const double L = sAcc.back();
			auto at = [&](double s) {
				s = std::clamp(s, 0.0, L);
				const size_t k = size_t(std::upper_bound(sAcc.begin(), sAcc.end(), s) - sAcc.begin());
				if (k == 0)
					return xy.front();
				if (k >= xy.size())
					return xy.back();
				const double seg = sAcc[k] - sAcc[k - 1];
				const double t = seg > 1e-12 ? (s - sAcc[k - 1]) / seg : 0;
				return P2{xy[k - 1][0] + t * (xy[k][0] - xy[k - 1][0]), xy[k - 1][1] + t * (xy[k][1] - xy[k - 1][1])};
			};
			// samples along the line
			const int ns = std::max(2, int(std::ceil(L / p.profileStep)) + 1);
			const double ds = L / double(ns - 1);
			std::vector<ProfileSample> smp(static_cast<size_t>(ns));
			const double half = std::max(0.25, 2 * g.cell);
			for (int k = 0; k < ns; ++k)
			{
				const double s = k * ds;
				const P2 o = at(s);
				const P2 a = at(s - half), b = at(s + half);
				double tx = b[0] - a[0], ty = b[1] - a[1];
				const double tl = std::hypot(tx, ty);
				if (tl < 1e-9)
					continue;
				tx /= tl, ty /= tl;
				smp[size_t(k)] = profile(o, {-ty, tx}, ch.sign);
				smp[size_t(k)].o = o;
				smp[size_t(k)].e = {-ty, tx};
			}
			// the step position is noisy where the edge of the terrain is rough: running median of the shifts (~2 m)
			{
				std::vector<double> sh(static_cast<size_t>(ns), 0.0);
				const int hw = std::max(1, int(std::round(1.0 / std::max(ds, 1e-9))));
				for (int k = 0; k < ns; ++k)
				{
					if (!smp[size_t(k)].refined)
						continue;
					// median of the refined positions of the neighbours, measured across at this sample (the chain
					// itself may jog where two pieces were joined: the positions, not the shifts, are smoothed)
					const ProfileSample& K = smp[size_t(k)];
					std::vector<double> v;
					for (int q = std::max(0, k - hw); q <= std::min(ns - 1, k + hw); ++q)
						if (smp[size_t(q)].refined)
						{
							const ProfileSample& Q = smp[size_t(q)];
							const double qx = Q.o[0] + Q.shift * Q.e[0], qy = Q.o[1] + Q.shift * Q.e[1];
							v.push_back((qx - K.o[0]) * K.e[0] + (qy - K.o[1]) * K.e[1]);
						}
					sh[size_t(k)] = median(v);
				}
				for (int k = 0; k < ns; ++k)
					if (smp[size_t(k)].refined)
						smp[size_t(k)].shift = sh[size_t(k)];
				// a sample of a step line that was not refined (a car, a bush on the edge) takes the shift of
				// its refined neighbours on both sides (no jog in the line)
				for (int k = 0; k < ns; ++k)
				{
					ProfileSample& S0 = smp[size_t(k)];
					// (also a failing sample: it may be bridged into the run)
					if (S0.refined)
						continue;
					int a = k - 1, b = k + 1;
					while (a >= std::max(0, k - 2 * hw) && !smp[size_t(a)].refined)
						--a;
					while (b <= std::min(ns - 1, k + 2 * hw) && !smp[size_t(b)].refined)
						++b;
					if (a < std::max(0, k - 2 * hw) || b > std::min(ns - 1, k + 2 * hw))
						continue;
					const double w = double(k - a) / double(b - a);
					S0.shift = (1 - w) * smp[size_t(a)].shift + w * smp[size_t(b)].shift;
					S0.zEdge = (1 - w) * smp[size_t(a)].zEdge + w * smp[size_t(b)].zEdge;
					S0.refined = true;
				}
			}
			// runs of passing samples; failing gaps up to maxGap are bridged
			std::vector<char> ok(static_cast<size_t>(ns));
			for (int k = 0; k < ns; ++k)
				ok[size_t(k)] = smp[size_t(k)].pass;
			const int bridge = int(std::floor(gapLines / std::max(ds, 1e-9)));
			for (int k = 0; k < ns;)
			{
				if (ok[size_t(k)])
				{
					++k;
					continue;
				}
				int e = k;
				while (e < ns && !ok[size_t(e)])
					++e;
				if (k > 0 && e < ns && e - k <= bridge)
					for (int q = k; q < e; ++q)
						ok[size_t(q)] = 2;
				k = e;
			}
			const bool allOk = std::all_of(ok.begin(), ok.end(), [](char c) { return c != 0; });
			for (int k = 0; k < ns;)
			{
				if (!ok[size_t(k)])
				{
					++k;
					continue;
				}
				int e = k;
				while (e < ns && ok[size_t(e)])
					++e;
				// the run covers samples k..e-1; extend by half a step to the neighbouring failing ones
				const double s0 = (k == 0) ? 0.0 : (k - 0.5) * ds;
				const double s1 = (e == ns) ? L : (e - 0.5) * ds;
				const bool closedRun = ch.closed && allOk;
				k = e;
				if (s1 - s0 < p.minLength && !closedRun)
					continue;
				int votes[TYPE_COUNT] = {0, 0, 0, 0, 0};
				std::vector<double> dhs, angs;
				for (int q = int(std::floor(s0 / ds + 0.5)); q <= int(std::floor(s1 / ds + 1e-9)) && q < ns; ++q)
					if (smp[size_t(q)].pass)
					{
						++votes[smp[size_t(q)].type];
						dhs.push_back(smp[size_t(q)].dh);
						angs.push_back(smp[size_t(q)].angle);
					}
				int type = int(std::max_element(votes, votes + TYPE_COUNT) - votes);
				if (!p.types[type])
					continue;
				// dense 3D points of the run: height = median of the DTM cells around (robust to noise and
				// grass), then a running mean along the line (~0.5 m)
				std::vector<P3> dense;
				// shift and height of refined samples (vertical steps), interpolated along the line
				auto stepAt = [&](double s, double& shift, double& zE) {
					const double f = s / ds;
					const int k0 = std::clamp(int(std::floor(f)), 0, ns - 1), k1 = std::min(ns - 1, k0 + 1);
					const ProfileSample& A = smp[size_t(k0)];
					const ProfileSample& B = smp[size_t(k1)];
					const bool ra = A.refined, rb = B.refined;
					if (!ra && !rb)
						return false;
					const double w = std::clamp(f - k0, 0.0, 1.0);
					if (ra && rb)
						shift = (1 - w) * A.shift + w * B.shift, zE = (1 - w) * A.zEdge + w * B.zEdge;
					else
						shift = ra ? A.shift : B.shift, zE = ra ? A.zEdge : B.zEdge;
					return true;
				};
				auto addPt = [&](const P2& q0, double s) {
					P2 q = q0;
					double v, sh, zE;
					if (stepAt(s, sh, zE))
					{
						const P2 a = at(s - half), b = at(s + half);
						double tx = b[0] - a[0], ty = b[1] - a[1];
						const double tl = std::hypot(tx, ty);
						if (tl > 1e-9)
							q = {q0[0] - sh * ty / tl, q0[1] + sh * tx / tl};
						dense.push_back({q[0], q[1], zE});
						return;
					}
					if (!zMedian(q[0], q[1], v))
						return;
					dense.push_back({q[0], q[1], v});
				};
				// between two refined samples the line goes through their refined positions (chain vertices
				// there are skipped); elsewhere the chain vertices, shifted when next to a refined sample
				auto bothRefined = [&](double s) {
					const int k0 = std::clamp(int(std::floor(s / ds)), 0, ns - 1), k1 = std::min(ns - 1, k0 + 1);
					return smp[size_t(k0)].refined && smp[size_t(k1)].refined;
				};
				std::vector<std::pair<double, P2>> stations; // (s, point) in order
				stations.push_back({s0, at(s0)});
				for (size_t q = 0; q < xy.size(); ++q)
					if (sAcc[q] > s0 + 1e-9 && sAcc[q] < s1 - 1e-9 && !bothRefined(sAcc[q]))
						stations.push_back({sAcc[q], xy[q]});
				for (int k = 0; k < ns; ++k)
				{
					const double sk = k * ds;
					if (sk > s0 + 1e-9 && sk < s1 - 1e-9 && smp[size_t(k)].refined)
						stations.push_back({sk, at(sk)});
				}
				stations.push_back({s1, at(s1)});
				std::stable_sort(stations.begin(), stations.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
				for (const auto& st : stations)
					addPt(st.second, st.first);
				if (dense.size() < 2)
					continue;
				{
					const size_t m = dense.size();
					std::vector<double> cum(m + 1, 0.0);
					for (size_t q = 0; q < m; ++q)
						cum[q + 1] = cum[q] + dense[q][2];
					const size_t hw = size_t(std::max(1.0, 0.25 / g.cell));
					std::vector<double> zs(m);
					for (size_t q = 0; q < m; ++q)
					{
						// the window shrinks symmetrically at the ends (the ends keep their own height)
						const size_t h = std::min({hw, q, m - 1 - q});
						zs[q] = (cum[q + h + 1] - cum[q - h]) / double(2 * h + 1);
					}
					for (size_t q = 0; q < m; ++q)
						dense[q][2] = zs[q];
				}
				Line line;
				line.type = type;
				line.closed = closedRun;
				if (closedRun && dense.size() > 3 && std::hypot(dense.front()[0] - dense.back()[0], dense.front()[1] - dense.back()[1]) < 1e-6)
					dense.pop_back();
				if (line.closed)
				{
					std::vector<P3> loop = dense;
					loop.push_back(dense.front());
					douglasPeucker(loop, p.simplify, line.pts);
					if (line.pts.size() > 1)
						line.pts.pop_back();
					if (line.pts.size() < 3)
						line.closed = false;
				}
				else
					douglasPeucker(dense, p.simplify, line.pts);
				const size_t m = line.pts.size();
				for (size_t q = 1; q <= m; ++q)
				{
					if (q == m && !line.closed)
						break;
					const P3& A = line.pts[q - 1];
					const P3& B = line.pts[q % m];
					line.length += std::sqrt((B[0] - A[0]) * (B[0] - A[0]) + (B[1] - A[1]) * (B[1] - A[1]) + (B[2] - A[2]) * (B[2] - A[2]));
				}
				if (line.length < p.minLength)
					continue;
				line.dh = median(dhs);
				line.angleDeg = median(angs);
				++byType[type];
				R.lines.push_back(std::move(line));
			}
		}
		// two lines of the same type next to each other (a step found from both of its chains, a rough edge
		// found twice): the shorter one goes when most of it lies within ~sigma of the longer one
		{
			const double dmax = std::max(0.25, p.sigma);
			auto distToLine = [](const P3& q, const Line& L) {
				double best = std::numeric_limits<double>::max();
				const size_t m = L.pts.size();
				for (size_t k = 1; k <= m; ++k)
				{
					if (k == m && !L.closed)
						break;
					const P3& a = L.pts[k - 1];
					const P3& b = L.pts[k % m];
					const double ux = b[0] - a[0], uy = b[1] - a[1], l2 = ux * ux + uy * uy;
					const double t = l2 > 1e-12 ? std::clamp(((q[0] - a[0]) * ux + (q[1] - a[1]) * uy) / l2, 0.0, 1.0) : 0.0;
					best = std::min(best, std::hypot(q[0] - a[0] - t * ux, q[1] - a[1] - t * uy));
				}
				return best;
			};
			std::vector<size_t> order(R.lines.size());
			for (size_t k = 0; k < order.size(); ++k)
				order[k] = k;
			std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return R.lines[a].length > R.lines[b].length; });
			std::vector<char> drop(R.lines.size(), 0);
			for (size_t ia = 0; ia < order.size(); ++ia)
			{
				const Line& A = R.lines[order[ia]];
				if (drop[order[ia]])
					continue;
				for (size_t ib = ia + 1; ib < order.size(); ++ib)
				{
					Line& B = R.lines[order[ib]];
					if (drop[order[ib]] || B.type != A.type)
						continue;
					int near = 0, all = 0;
					for (size_t k = 1; k < B.pts.size(); ++k)
					{
						const P3& a = B.pts[k - 1];
						const P3& b = B.pts[k];
						const int steps = std::max(1, int(std::hypot(b[0] - a[0], b[1] - a[1]) / 0.25));
						for (int q = 0; q < steps; ++q)
						{
							const double t = double(q) / steps;
							++all;
							near += distToLine({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), 0}, A) <= dmax;
						}
					}
					if (all && near >= 0.7 * all)
						drop[order[ib]] = 1;
				}
			}
			size_t dropped = 0;
			std::vector<Line> kept;
			for (size_t k = 0; k < R.lines.size(); ++k)
			{
				if (drop[k])
				{
					--byType[R.lines[k].type];
					++dropped;
				}
				else
					kept.push_back(std::move(R.lines[k]));
			}
			R.lines.swap(kept);
			if (dropped)
				log << "Duplicate lines dropped: " << dropped << "\n";
		}
		log << "Breaklines: " << R.lines.size() << " (top " << byType[TOP] << ", foot " << byType[FOOT] << ", ditch axis " << byType[DITCH]
		    << ", ridge " << byType[RIDGE] << ", valley " << byType[VALLEY] << ")\n";

		if (wantPreview)
		{
			R.preview.x0 = g.x0, R.preview.y0 = g.y0, R.preview.cell = g.cell, R.preview.nx = g.nx, R.preview.ny = g.ny;
			R.preview.z.resize(N);
			for (size_t k = 0; k < N; ++k)
				R.preview.z[k] = std::isnan(z[k]) ? kNaN : float(z[k] + zmin);
			R.preview.curv = std::move(curv);
		}
		report("Terénne hrany: hotovo", 1.0);
		R.ok = true;
	}
	catch (const Cancelled&)
	{
		R.cancelled = true;
		R.error = "cancelled";
	}
	R.log = log.str();
	return R;
}

} // namespace breakcore
