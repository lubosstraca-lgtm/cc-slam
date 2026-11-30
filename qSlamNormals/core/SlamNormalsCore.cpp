#include "SlamNormalsCore.h"

#include "SymEigen3.h"
#include "nanoflann.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <numeric>
#include <thread>

namespace slamnrm
{
namespace
{

using Clock = std::chrono::steady_clock;

// ------------------------------------------------------------------------------------- kd-tree
struct PtsAdaptor
{
	const float* p = nullptr;
	size_t n = 0;
	inline size_t kdtree_get_point_count() const { return n; }
	inline float kdtree_get_pt(size_t i, size_t d) const { return p[3 * i + d]; }
	template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
using KDTree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, PtsAdaptor>, PtsAdaptor, 3, uint32_t>;

// ------------------------------------------------------------------------------------- threads
struct Cancelled
{
};

//! runs body(begin, end) over [0, n) in blocks on `threads` workers; reports progress / cancel
template <class F>
void parallelFor(size_t n, int threads, const char* stage, const Progress& progress, F&& body)
{
	if (n == 0)
		return;
	const size_t block = 4096;
	std::atomic<size_t> next{0};
	std::atomic<size_t> done{0};
	std::atomic<bool> stop{false};
	auto worker = [&]() {
		for (;;)
		{
			if (stop.load(std::memory_order_relaxed))
				return;
			size_t b = next.fetch_add(block);
			if (b >= n)
				return;
			size_t e = std::min(n, b + block);
			body(b, e);
			done.fetch_add(e - b);
		}
	};
	const int nt = std::max(1, threads);
	std::vector<std::thread> pool;
	for (int t = 1; t < nt; ++t)
		pool.emplace_back(worker);
	// the calling thread works too, and is the only one talking to the progress callback
	auto lastReport = Clock::now();
	for (;;)
	{
		if (stop.load())
			break;
		size_t b = next.fetch_add(block);
		if (b >= n)
			break;
		size_t e = std::min(n, b + block);
		body(b, e);
		done.fetch_add(e - b);
		if (progress && Clock::now() - lastReport > std::chrono::milliseconds(200))
		{
			lastReport = Clock::now();
			if (!progress(stage, double(done.load()) / double(n)))
				stop = true;
		}
	}
	for (auto& th : pool)
		th.join();
	if (stop.load())
		throw Cancelled{};
	if (progress && !progress(stage, 1.0))
		throw Cancelled{};
}

// ------------------------------------------------------------------------------------- eigen
// ------------------------------------------------------------------------------------- work cloud
//! one representative (lowest input index) per voxel. Memory-light: points are first bucketed by a
//! coarse XY column (counting sort, 4 bytes / point), voxels are then de-duplicated per column.
//! `owner` (if not null) receives, for every input point, the working index of its voxel's representative.
std::vector<uint32_t> buildWorkCloud(const float* xyz, size_t n, float spacing, int threads, const Progress& progress,
                                     std::vector<uint32_t>* owner)
{
	std::vector<uint32_t> rep;
	if (spacing <= 0.0f)
	{
		rep.resize(n);
		std::iota(rep.begin(), rep.end(), 0u);
		return rep;
	}
	// bounding box (parallel)
	const int nt = std::max(1, threads);
	std::vector<std::array<float, 6>> part(size_t(nt), {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
	                                                     std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(),
	                                                     -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()});
	{
		std::vector<std::thread> pool;
		for (int t = 0; t < nt; ++t)
			pool.emplace_back([&, t]() {
				auto& b = part[size_t(t)];
				for (size_t i = size_t(t); i < n; i += size_t(nt))
					for (int d = 0; d < 3; ++d)
					{
						const float v = xyz[3 * i + d];
						b[d] = std::min(b[d], v);
						b[3 + d] = std::max(b[3 + d], v);
					}
			});
		for (auto& th : pool)
			th.join();
	}
	float mn[3], mx[3];
	for (int d = 0; d < 3; ++d)
	{
		mn[d] = part[0][d];
		mx[d] = part[0][3 + d];
		for (auto& b : part)
		{
			mn[d] = std::min(mn[d], b[d]);
			mx[d] = std::max(mx[d], b[3 + d]);
		}
	}
	// coarse columns of ~ (256 voxels)^2 in XY, capped so the bucket table stays small
	double col = std::max(double(spacing) * 256.0, std::max(mx[0] - mn[0], mx[1] - mn[1]) / 4096.0);
	const size_t cx = size_t((mx[0] - mn[0]) / col) + 1, cy = size_t((mx[1] - mn[1]) / col) + 1;
	auto colOf = [&](size_t i) {
		size_t a = std::min(cx - 1, size_t((xyz[3 * i] - mn[0]) / col));
		size_t b = std::min(cy - 1, size_t((xyz[3 * i + 1] - mn[1]) / col));
		return a * cy + b;
	};
	std::vector<uint32_t> start(cx * cy + 1, 0);
	for (size_t i = 0; i < n; ++i)
		++start[colOf(i) + 1];
	for (size_t c = 0; c < cx * cy; ++c)
		start[c + 1] += start[c];
	std::vector<uint32_t> order(n);
	{
		std::vector<uint32_t> fill(start.begin(), start.end() - 1);
		for (size_t i = 0; i < n; ++i)
			order[fill[colOf(i)]++] = uint32_t(i); // ascending i inside every column
	}
	if (owner)
		owner->assign(n, 0);
	const double inv = 1.0 / spacing;
	std::vector<std::vector<uint32_t>> perCol(cx * cy);
	parallelFor(cx * cy, threads, "voxel grid", progress, [&](size_t b, size_t e) {
		std::vector<std::pair<uint64_t, uint32_t>> kv;
		for (size_t c = b; c < e; ++c)
		{
			const uint32_t s = start[c], t = start[c + 1];
			if (s == t)
				continue;
			kv.resize(t - s);
			for (uint32_t j = s; j < t; ++j)
			{
				const uint32_t i = order[j];
				uint64_t kx = uint64_t((xyz[3 * i] - mn[0]) * inv) & 0x1FFFFF;
				uint64_t ky = uint64_t((xyz[3 * i + 1] - mn[1]) * inv) & 0x1FFFFF;
				uint64_t kz = uint64_t((xyz[3 * i + 2] - mn[2]) * inv) & 0x1FFFFF;
				kv[j - s] = {(kx << 42) | (ky << 21) | kz, i};
			}
			std::sort(kv.begin(), kv.end()); // by key, then by index -> first = lowest index
			auto& out = perCol[c];
			for (size_t j = 0; j < kv.size(); ++j)
			{
				if (j == 0 || kv[j].first != kv[j - 1].first)
					out.push_back(kv[j].second);
				if (owner)
					(*owner)[kv[j].second] = uint32_t(out.size() - 1); // local index, made global below
			}
		}
	});
	std::vector<size_t> off(cx * cy + 1, 0);
	for (size_t c = 0; c < cx * cy; ++c)
		off[c + 1] = off[c] + perCol[c].size();
	if (owner)
		parallelFor(cx * cy, threads, "voxel grid", progress, [&](size_t b, size_t e) {
			for (size_t c = b; c < e; ++c)
				for (uint32_t j = start[c]; j < start[c + 1]; ++j)
					(*owner)[order[j]] += uint32_t(off[c]);
		});
	rep.reserve(off.back());
	for (auto& v : perCol)
	{
		rep.insert(rep.end(), v.begin(), v.end());
		std::vector<uint32_t>().swap(v);
	}
	return rep; // column order (deterministic, spatially coherent)
}

// ------------------------------------------------------------------------------------- trajectory
struct Traj
{
	std::vector<double> t, x, y, z;
	bool fromInput(const Trajectory& in)
	{
		const size_t m = in.t.size();
		if (m < 2 || in.x.size() != m || in.y.size() != m || in.z.size() != m)
			return false;
		std::vector<size_t> o(m);
		std::iota(o.begin(), o.end(), size_t(0));
		std::sort(o.begin(), o.end(), [&](size_t a, size_t b) { return in.t[a] < in.t[b]; });
		t.resize(m), x.resize(m), y.resize(m), z.resize(m);
		for (size_t i = 0; i < m; ++i)
		{
			t[i] = in.t[o[i]];
			x[i] = in.x[o[i]];
			y[i] = in.y[o[i]];
			z[i] = in.z[o[i]];
		}
		return t.back() > t.front();
	}
	//! linear interpolation, clamped at the ends (like numpy.interp)
	void at(double q, double s[3]) const
	{
		if (q <= t.front())
		{
			s[0] = x.front(), s[1] = y.front(), s[2] = z.front();
			return;
		}
		if (q >= t.back())
		{
			s[0] = x.back(), s[1] = y.back(), s[2] = z.back();
			return;
		}
		size_t j = size_t(std::upper_bound(t.begin(), t.end(), q) - t.begin());
		size_t i = j - 1;
		double dt = t[j] - t[i];
		double a = dt > 0 ? (q - t[i]) / dt : 0.0;
		s[0] = x[i] + a * (x[j] - x[i]);
		s[1] = y[i] + a * (y[j] - y[i]);
		s[2] = z[i] + a * (z[j] - z[i]);
	}
};

double percentile(std::vector<double> v, double p)
{
	if (v.empty())
		return 0;
	size_t k = std::min(v.size() - 1, size_t(p / 100.0 * double(v.size() - 1) + 0.5));
	std::nth_element(v.begin(), v.begin() + k, v.end());
	return v[k];
}

bool timeChecks(const Input& in, const Params& p, const Traj& tr, Report& rep)
{
	// sampled: up to 200k points spread over the whole cloud
	const size_t n = in.n;
	const size_t step = std::max<size_t>(1, n / 200000);
	size_t inside = 0, cnt = 0;
	double tmin = std::numeric_limits<double>::max(), tmax = -tmin;
	std::vector<double> range;
	range.reserve(n / step + 1);
	for (size_t i = 0; i < n; i += step)
	{
		const double q = in.time(i);
		tmin = std::min(tmin, q);
		tmax = std::max(tmax, q);
		++cnt;
		if (q >= tr.t.front() && q <= tr.t.back())
			++inside;
		double s[3];
		tr.at(q, s);
		const double dx = s[0] - in.xyz[3 * i], dy = s[1] - in.xyz[3 * i + 1], dz = s[2] - in.xyz[3 * i + 2];
		range.push_back(std::sqrt(dx * dx + dy * dy + dz * dz));
	}
	std::vector<double> dts;
	for (size_t i = 1; i < tr.t.size(); ++i)
		dts.push_back(tr.t[i] - tr.t[i - 1]);
	rep.trajDtMedian = percentile(dts, 50);
	rep.timeInside = cnt ? double(inside) / double(cnt) : 0;
	rep.pointTimeSpan = tmax - tmin;
	rep.trajTimeSpan = tr.t.back() - tr.t.front();
	rep.rangeP50 = percentile(range, 50);
	rep.rangeP99 = percentile(range, 99);
	if (rep.pointTimeSpan <= 0)
	{
		rep.code = ErrorCode::ConstantTime;
		rep.error = "GPS time of the points is constant (the point format probably has no GPS time).";
		return false;
	}
	if (rep.timeInside < p.minTimeInside)
	{
		rep.code = ErrorCode::TimeBase;
		rep.error = "Only " + std::to_string(int(rep.timeInside * 1000) / 10.0).substr(0, 5) +
		            " % of the point times fall inside the trajectory time range - different time base "
		            "(e.g. GPS week seconds vs. adjusted GPS time, seconds vs. microseconds) or a trajectory "
		            "of another scan.";
		return false;
	}
	if (rep.rangeP99 > p.maxRange)
	{
		rep.code = ErrorCode::Range;
		rep.error = "Point-scanner distances are implausible (99th percentile " + std::to_string(int(rep.rangeP99)) +
		            " m) - the trajectory is probably in a different coordinate frame / global shift than the cloud.";
		return false;
	}
	return true;
}

} // namespace

// ===================================================================================== API
std::vector<uint32_t> voxelRepresentatives(const float* xyz, size_t n, float spacing, int threads)
{
	const int nt = threads > 0 ? threads : int(std::max(1u, std::thread::hardware_concurrency()));
	return buildWorkCloud(xyz, n, spacing, nt, Progress{}, nullptr);
}

bool checkTimeBase(const Input& in, const Params& p, Report& rep)
{
	rep = Report{};
	rep.nInput = in.n;
	if (!in.xyz || in.n == 0 || !in.time || !in.trajectory)
	{
		rep.code = ErrorCode::MissingInput;
		rep.error = "Missing points, GPS time or trajectory.";
		return false;
	}
	Traj tr;
	if (!tr.fromInput(*in.trajectory))
	{
		rep.code = ErrorCode::BadTrajectory;
		rep.error = "Trajectory has fewer than 2 samples or no time span.";
		return false;
	}
	rep.ok = timeChecks(in, p, tr, rep);
	return rep.ok;
}

bool compute(const Input& in, const Params& pIn, Output& out, Report& rep, const Progress& progress)
{
	const auto t0 = Clock::now();
	auto lap = t0;
	auto stageDone = [&](const char* name) {
		auto now = Clock::now();
		rep.stageSeconds.emplace_back(name, std::chrono::duration<double>(now - lap).count());
		lap = now;
	};

	Params p = pIn;
	p.k = std::max(5, p.k);
	p.candK = std::max(p.k, p.candK);
	p.dilateK = std::max(0, p.dilateK);
	p.transferK = std::max(1, p.transferK);
	const int threads = p.threads > 0 ? p.threads : std::max(1u, std::thread::hardware_concurrency());

	// without a trajectory the normals are oriented toward the local "mass" of the cloud (the side
	// where the scanned space is: into the room, out of a facade toward the street)
	const bool useTraj = in.trajectory != nullptr;
	if (useTraj && !checkTimeBase(in, p, rep))
		return false;
	if (!useTraj && (!in.xyz || in.n == 0))
	{
		rep.code = ErrorCode::MissingInput;
		rep.error = "no points";
		return false;
	}
	rep.ok = false;
	rep.nInput = in.n;
	Traj tr;
	if (useTraj)
		tr.fromInput(*in.trajectory);

	try
	{
		const size_t n = in.n;
		// ---------------------------------------------------------------- 1. working cloud
		std::vector<uint32_t> owner;
		std::vector<uint32_t> rep_idx = buildWorkCloud(in.xyz, n, p.workSpacing, threads, progress, &owner);
		const size_t m = rep_idx.size();
		rep.nWork = m;
		if (m < size_t(p.k) + 1)
		{
			rep.code = ErrorCode::TooFewPoints;
			rep.error = "Too few points for the neighbourhood size.";
			return false;
		}
		const bool identity = (m == n);
		std::vector<float> wxyzBuf;
		const float* W = in.xyz;
		if (!identity)
		{
			wxyzBuf.resize(3 * m);
			for (size_t j = 0; j < m; ++j)
				for (int d = 0; d < 3; ++d)
					wxyzBuf[3 * j + d] = in.xyz[3 * size_t(rep_idx[j]) + d];
			W = wxyzBuf.data();
		}
		stageDone("work cloud");

		PtsAdaptor ad{W, m};
		KDTree tree(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16, nanoflann::KDTreeSingleIndexAdaptorFlags::None, unsigned(threads)));
		tree.buildIndex();
		stageDone("kd-tree");

		// ---------------------------------------------------------------- 2. PCA
		std::vector<float> N0(3 * m), curv(m), sig(m);
		parallelFor(m, threads, "normals (PCA)", progress, [&](size_t b, size_t e) {
			const size_t K = size_t(p.k);
			std::vector<uint32_t> idx(K);
			std::vector<float> d2(K);
			for (size_t i = b; i < e; ++i)
			{
				size_t f = tree.knnSearch(W + 3 * i, K, idx.data(), d2.data());
				// centred on the query point for numerical stability, then mean-corrected
				double c[3] = {0, 0, 0}, C[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
				const double qx = W[3 * i], qy = W[3 * i + 1], qz = W[3 * i + 2];
				for (size_t a = 0; a < f; ++a)
				{
					const float* P = W + 3 * size_t(idx[a]);
					double v[3] = {P[0] - qx, P[1] - qy, P[2] - qz};
					for (int r = 0; r < 3; ++r)
					{
						c[r] += v[r];
						for (int s = r; s < 3; ++s)
							C[r][s] += v[r] * v[s];
					}
				}
				const double inv = 1.0 / double(f);
				for (int r = 0; r < 3; ++r)
					c[r] *= inv;
				for (int r = 0; r < 3; ++r)
					for (int s = r; s < 3; ++s)
					{
						C[r][s] = C[r][s] * inv - c[r] * c[s];
						C[s][r] = C[r][s];
					}
				double w[3], V[3][3];
				eigenSym3(C, w, V);
				const double l0 = std::max(0.0, w[0]);
				const double sum = std::max(1e-30, std::max(0.0, w[0]) + std::max(0.0, w[1]) + std::max(0.0, w[2]));
				N0[3 * i] = float(V[0][0]);
				N0[3 * i + 1] = float(V[1][0]);
				N0[3 * i + 2] = float(V[2][0]);
				curv[i] = float(l0 / sum);
				sig[i] = float(std::sqrt(l0));
			}
		});
		stageDone("PCA");

		// ---------------------------------------------------------------- 3. suspects + shifted neighbourhood
		std::vector<uint8_t> sus(m, 0);
		for (size_t i = 0; i < m; ++i)
			sus[i] = curv[i] > p.curvThresh ? 1 : 0;
		if (p.dilateK > 0)
		{
			std::vector<uint32_t> seeds;
			for (size_t i = 0; i < m; ++i)
				if (sus[i])
					seeds.push_back(uint32_t(i));
			std::vector<uint8_t> add(m, 0);
			parallelFor(seeds.size(), threads, "edges (dilate)", progress, [&](size_t b, size_t e) {
				const size_t K = size_t(p.dilateK);
				std::vector<uint32_t> idx(K);
				std::vector<float> d2(K);
				for (size_t s = b; s < e; ++s)
				{
					size_t f = tree.knnSearch(W + 3 * size_t(seeds[s]), K, idx.data(), d2.data());
					for (size_t a = 0; a < f; ++a)
						add[idx[a]] = 1; // benign race: only ever writes 1
				}
			});
			for (size_t i = 0; i < m; ++i)
				sus[i] |= add[i];
		}
		std::vector<uint32_t> susList;
		for (size_t i = 0; i < m; ++i)
			if (sus[i])
				susList.push_back(uint32_t(i));
		rep.nSuspect = susList.size();

		std::vector<float> N(N0);
		parallelFor(susList.size(), threads, "edges (shifted neighbourhood)", progress, [&](size_t b, size_t e) {
			const size_t K = size_t(p.candK);
			std::vector<uint32_t> idx(K);
			std::vector<float> d2(K);
			for (size_t s = b; s < e; ++s)
			{
				const size_t i = susList[s];
				const float* P = W + 3 * i;
				size_t f = tree.knnSearch(P, K, idx.data(), d2.data());
				float best = std::numeric_limits<float>::infinity();
				size_t pick = i;
				bool has = false;
				for (size_t a = 0; a < f; ++a)
				{
					const size_t q = idx[a];
					const float* Q = W + 3 * q;
					const float* nq = &N0[3 * q];
					const float dist = std::fabs((P[0] - Q[0]) * nq[0] + (P[1] - Q[1]) * nq[1] + (P[2] - Q[2]) * nq[2]);
					const float tol = std::max(p.tolMin, p.tolMult * sig[q]);
					if (dist <= tol && curv[q] < best)
					{
						best = curv[q];
						pick = q;
						has = true;
					}
				}
				if (has)
					for (int d = 0; d < 3; ++d)
						N[3 * i + d] = N0[3 * pick + d];
			}
		});
		std::vector<float>().swap(N0);
		stageDone("edges");

		// ---------------------------------------------------------------- 4. orientation toward the scanner
		std::vector<float> cosv(m);
		bool pseudo = false;
		if (!useTraj && in.time)
		{
			// no trajectory, but GPS time: the points captured within one time bin surround the
			// scanner (a rotating lidar sweeps all around it), so their centroid is a usable
			// stand-in for the scanner position at that time
			double tmin = 1e300, tmax = -1e300;
			for (size_t i = 0; i < m; i += 7)
			{
				const double q = in.time(identity ? i : size_t(rep_idx[i]));
				tmin = std::min(tmin, q), tmax = std::max(tmax, q);
			}
			double bw = 0.5;
			if (tmax > tmin)
				while ((tmax - tmin) / bw > 2e6)
					bw *= 2;
			const size_t nb = tmax > tmin ? size_t((tmax - tmin) / bw) + 1 : 0;
			if (nb >= 10)
			{
				std::vector<double> sx(nb, 0), sy(nb, 0), sz(nb, 0), cnt(nb, 0);
				for (size_t i = 0; i < m; ++i)
				{
					const double q = in.time(identity ? i : size_t(rep_idx[i]));
					const double f = (q - tmin) / bw;
					if (!(f >= 0) || f >= double(nb))
						continue;
					const size_t k = size_t(f);
					sx[k] += W[3 * i], sy[k] += W[3 * i + 1], sz[k] += W[3 * i + 2], cnt[k] += 1;
				}
				Trajectory P;
				for (size_t k = 0; k < nb; ++k)
				{
					// smoothed over the neighbouring bins
					double a = 0, bx = 0, by = 0, bz = 0;
					for (size_t j = k > 0 ? k - 1 : 0; j <= std::min(nb - 1, k + 1); ++j)
						a += cnt[j], bx += sx[j], by += sy[j], bz += sz[j];
					if (cnt[k] < 20 || a <= 0)
						continue;
					P.t.push_back(tmin + (double(k) + 0.5) * bw);
					P.x.push_back(bx / a), P.y.push_back(by / a), P.z.push_back(bz / a);
				}
				if (P.t.size() >= 10 && tr.fromInput(P))
					pseudo = true;
			}
		}
		rep.orientation = useTraj ? "trajectory" : (pseudo ? "time" : "geometry");
		if (!useTraj && !pseudo)
		{
			// free-space test: a surface is seen from the empty side. Along +n and -n the occupied
			// cells of a 10 cm grid are counted (0.15..1.5 m); the normal goes to the emptier side.
			// The evidence weight feeds the sign consensus, which settles the undecided points.
			double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
			for (size_t i = 0; i < m; ++i)
				for (int d = 0; d < 3; ++d)
					mn[d] = std::min(mn[d], double(W[3 * i + d])), mx[d] = std::max(mx[d], double(W[3 * i + d]));
			double g = 0.1;
			size_t dim[3];
			for (;;)
			{
				for (int d = 0; d < 3; ++d)
					dim[d] = size_t((mx[d] - mn[d]) / g) + 1;
				if (double(dim[0]) * double(dim[1]) * double(dim[2]) <= 2e9)
					break;
				g *= 1.5;
			}
			std::vector<uint8_t> occ((dim[0] * dim[1] * dim[2] + 7) / 8, 0);
			auto cell = [&](double x, double y, double z, size_t& k) {
				const double fx = (x - mn[0]) / g, fy = (y - mn[1]) / g, fz = (z - mn[2]) / g;
				if (fx < 0 || fy < 0 || fz < 0 || fx >= double(dim[0]) || fy >= double(dim[1]) || fz >= double(dim[2]))
					return false;
				k = (size_t(fz) * dim[1] + size_t(fy)) * dim[0] + size_t(fx);
				return true;
			};
			for (size_t i = 0; i < m; ++i)
			{
				size_t k;
				if (cell(W[3 * i], W[3 * i + 1], W[3 * i + 2], k))
					occ[k >> 3] |= uint8_t(1u << (k & 7));
			}
			auto occupied = [&](double x, double y, double z) {
				size_t k;
				return cell(x, y, z, k) && (occ[k >> 3] >> (k & 7) & 1);
			};
			const int steps = int(1.5 / g);
			// tie-breaker: centroid of the points in a +-1.5 m box (summed-volume tables, 0.5 m grid)
			const double G = std::max(0.5, g);
			const int R = int(std::lround(1.5 / G));
			const size_t sx = size_t((mx[0] - mn[0]) / G) + 2, sy = size_t((mx[1] - mn[1]) / G) + 2, sz = size_t((mx[2] - mn[2]) / G) + 2;
			std::vector<float> S(sx * sy * sz * 4, 0.f);
			auto at = [&](size_t x, size_t y, size_t z) { return &S[((z * sy + y) * sx + x) * 4]; };
			for (size_t i = 0; i < m; ++i)
			{
				float* a = at(std::min(sx - 1, size_t((W[3 * i] - mn[0]) / G) + 1), std::min(sy - 1, size_t((W[3 * i + 1] - mn[1]) / G) + 1),
				              std::min(sz - 1, size_t((W[3 * i + 2] - mn[2]) / G) + 1));
				a[0] += 1.f, a[1] += float(W[3 * i] - mn[0]), a[2] += float(W[3 * i + 1] - mn[1]), a[3] += float(W[3 * i + 2] - mn[2]);
			}
			for (size_t z = 0; z < sz; ++z)
				for (size_t y = 0; y < sy; ++y)
					for (size_t x = 1; x < sx; ++x)
						for (int k = 0; k < 4; ++k)
							at(x, y, z)[k] += at(x - 1, y, z)[k];
			for (size_t z = 0; z < sz; ++z)
				for (size_t y = 1; y < sy; ++y)
					for (size_t x = 0; x < sx; ++x)
						for (int k = 0; k < 4; ++k)
							at(x, y, z)[k] += at(x, y - 1, z)[k];
			for (size_t z = 1; z < sz; ++z)
				for (size_t y = 0; y < sy; ++y)
					for (size_t x = 0; x < sx; ++x)
						for (int k = 0; k < 4; ++k)
							at(x, y, z)[k] += at(x, y, z - 1)[k];
			auto massDir = [&](const double P[3], const double n3[3]) {
				const long cx = long((P[0] - mn[0]) / G) + 1, cy = long((P[1] - mn[1]) / G) + 1, cz = long((P[2] - mn[2]) / G) + 1;
				const size_t x0 = size_t(std::max(0L, cx - R - 1)), x1 = size_t(std::min(long(sx) - 1, cx + R));
				const size_t y0 = size_t(std::max(0L, cy - R - 1)), y1 = size_t(std::min(long(sy) - 1, cy + R));
				const size_t z0 = size_t(std::max(0L, cz - R - 1)), z1 = size_t(std::min(long(sz) - 1, cz + R));
				double v[4];
				for (int k = 0; k < 4; ++k)
					v[k] = double(at(x1, y1, z1)[k]) - at(x0, y1, z1)[k] - at(x1, y0, z1)[k] - at(x1, y1, z0)[k] + at(x0, y0, z1)[k] + at(x0, y1, z0)[k] +
					       at(x1, y0, z0)[k] - at(x0, y0, z0)[k];
				if (!(v[0] > 0))
					return 0.0;
				const double r[3] = {v[1] / v[0] + mn[0] - P[0], v[2] / v[0] + mn[1] - P[1], v[3] / v[0] + mn[2] - P[2]};
				const double len = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
				return (n3[0] * r[0] + n3[1] * r[1] + n3[2] * r[2]) / std::max(len, 1e-9);
			};
			parallelFor(m, threads, "orientation", progress, [&](size_t b, size_t e) {
				for (size_t i = b; i < e; ++i)
				{
					const double P[3] = {W[3 * i], W[3 * i + 1], W[3 * i + 2]};
					const double n3[3] = {N[3 * i], N[3 * i + 1], N[3 * i + 2]};
					int hit[2] = {0, 0};
					double firstHit[2] = {2.0, 2.0};
					for (int side = 0; side < 2; ++side)
					{
						const double sgn = side == 0 ? 1.0 : -1.0;
						for (int s = 2; s <= steps; ++s)
						{
							const double t = sgn * (double(s) * g);
							if (occupied(P[0] + n3[0] * t, P[1] + n3[1] * t, P[2] + n3[2] * t))
							{
								if (hit[side] == 0)
									firstHit[side] = std::fabs(t);
								++hit[side];
							}
						}
					}
					// the clearly emptier side wins, otherwise the side of the local mass
					double d = double(hit[1] - hit[0]) / double(std::max(1, steps - 1));
					if (std::abs(hit[1] - hit[0]) < 2)
					{
						const double dm = massDir(P, n3);
						d = std::fabs(dm) > 0.05 ? 0.5 * dm : 0.2 * (firstHit[0] - firstHit[1]);
					}
					if (std::fabs(d) < 1e-3)
						d = n3[2] >= 0 ? 1e-3 : -1e-3; // no evidence: up
					if (d < 0)
						for (int k = 0; k < 3; ++k)
							N[3 * i + k] = -N[3 * i + k];
					cosv[i] = float(std::min(1.0, std::fabs(d)));
				}
			});
		}
		else
		parallelFor(m, threads, "orientation", progress, [&](size_t b, size_t e) {
			for (size_t i = b; i < e; ++i)
			{
				const size_t src = identity ? i : size_t(rep_idx[i]);
				double s[3];
				tr.at(in.time(src), s);
				double r[3] = {s[0] - W[3 * i], s[1] - W[3 * i + 1], s[2] - W[3 * i + 2]};
				double len = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
				double d = (N[3 * i] * r[0] + N[3 * i + 1] * r[1] + N[3 * i + 2] * r[2]) / std::max(len, 1e-9);
				if (d < 0)
					for (int k = 0; k < 3; ++k)
						N[3 * i + k] = -N[3 * i + k];
				cosv[i] = float(std::fabs(d));
			}
		});
		stageDone("orientation");

		// ---------------------------------------------------------------- 5. sign consensus
		if (p.consensus && p.consensusIters > 0)
		{
			const float cosA = float(std::cos(double(p.consensusAngleDeg) * 3.14159265358979323846 / 180.0));
			const size_t Kc = size_t(std::max(2, p.consensusK > 0 ? std::min(p.consensusK, p.k) : p.k));
			// pass 1 visits every point; a later pass only the flipped points and their neighbours
			std::vector<uint32_t> visit(m);
			std::iota(visit.begin(), visit.end(), 0u);
			std::vector<uint8_t> flip(m, 0);
			for (int it = 0; it < p.consensusIters && !visit.empty(); ++it)
			{
				parallelFor(visit.size(), threads, "sign consensus", progress, [&](size_t b, size_t e) {
					std::vector<uint32_t> idx(Kc);
					std::vector<float> d2(Kc);
					for (size_t s = b; s < e; ++s)
					{
						const size_t i = visit[s];
						const float* P = W + 3 * i;
						const float* ni = &N[3 * i];
						size_t f = tree.knnSearch(P, Kc, idx.data(), d2.data());
						double vote = cosv[i];
						for (size_t a = 0; a < f; ++a)
						{
							const size_t j = idx[a];
							if (j == i)
								continue;
							const float* nj = &N[3 * j];
							const float dot = ni[0] * nj[0] + ni[1] * nj[1] + ni[2] * nj[2];
							if (std::fabs(dot) <= cosA)
								continue;
							const float* Q = W + 3 * j;
							const float cop = std::fabs((Q[0] - P[0]) * ni[0] + (Q[1] - P[1]) * ni[1] + (Q[2] - P[2]) * ni[2]);
							if (cop >= p.consensusCoplanar)
								continue;
							vote += (dot > 0 ? 1.0 : -1.0) * cosv[j];
						}
						flip[i] = vote < 0 ? 1 : 0;
					}
				});
				std::vector<uint32_t> flipped;
				for (uint32_t i : visit)
					if (flip[i])
					{
						flipped.push_back(i);
						flip[i] = 0;
					}
				if (flipped.empty())
					break;
				for (uint32_t i : flipped)
					for (int k = 0; k < 3; ++k)
						N[3 * size_t(i) + k] = -N[3 * size_t(i) + k];
				rep.nConsensusFlips += flipped.size();
				// next pass: the flipped points and everyone who had them as a voter
				std::vector<uint8_t> mark(m, 0);
				parallelFor(flipped.size(), threads, "sign consensus", progress, [&](size_t b, size_t e) {
					std::vector<uint32_t> idx(Kc);
					std::vector<float> d2(Kc);
					for (size_t s = b; s < e; ++s)
					{
						size_t f = tree.knnSearch(W + 3 * size_t(flipped[s]), Kc, idx.data(), d2.data());
						for (size_t a = 0; a < f; ++a)
							mark[idx[a]] = 1; // benign race: only ever writes 1
					}
				});
				visit.clear();
				for (size_t i = 0; i < m; ++i)
					if (mark[i])
						visit.push_back(uint32_t(i));
			}
		}
		stageDone("sign consensus");

		// ---------------------------------------------------------------- 6. transfer to every input point
		out.normals.resize(3 * n);
		out.curvature.resize(n);
		out.viewCos.resize(n);
		if (identity)
		{
			std::copy(N.begin(), N.end(), out.normals.begin());
			std::copy(curv.begin(), curv.end(), out.curvature.begin());
			std::copy(cosv.begin(), cosv.end(), out.viewCos.begin());
		}
		else
		{
			parallelFor(n, threads, "transfer to all points", progress, [&](size_t b, size_t e) {
				const size_t K = size_t(p.transferK);
				std::vector<uint32_t> idx(K);
				std::vector<float> d2(K);
				for (size_t i = b; i < e; ++i)
				{
					const float* P = in.xyz + 3 * i;
					// fast path: the voxel's own working point, when it is away from edges and its plane fits
					const size_t o = owner[i];
					if (!sus[o])
					{
						const float* Q = W + 3 * o;
						const float* no = &N[3 * o];
						const float pd = std::fabs((P[0] - Q[0]) * no[0] + (P[1] - Q[1]) * no[1] + (P[2] - Q[2]) * no[2]);
						if (pd <= std::max(p.tolMin, p.tolMult * sig[o]))
						{
							for (int d = 0; d < 3; ++d)
								out.normals[3 * i + d] = no[d];
							out.curvature[i] = curv[o];
							out.viewCos[i] = cosv[o];
							continue;
						}
					}
					size_t f = tree.knnSearch(P, K, idx.data(), d2.data());
					float best = std::numeric_limits<float>::infinity();
					size_t pick = idx[0];
					for (size_t a = 0; a < f; ++a)
					{
						const size_t w = idx[a];
						const float* Q = W + 3 * w;
						const float* nw = &N[3 * w];
						const float pd = std::fabs((P[0] - Q[0]) * nw[0] + (P[1] - Q[1]) * nw[1] + (P[2] - Q[2]) * nw[2]);
						const float score = pd + 1e-4f * curv[w] + 1e-3f * std::sqrt(d2[a]);
						if (score < best)
						{
							best = score;
							pick = w;
						}
					}
					for (int d = 0; d < 3; ++d)
						out.normals[3 * i + d] = N[3 * pick + d];
					out.curvature[i] = curv[pick];
					out.viewCos[i] = cosv[pick];
				}
			});
		}
		stageDone("transfer");
	}
	catch (const Cancelled&)
	{
		rep.code = ErrorCode::Cancelled;
		rep.error = "Cancelled.";
		return false;
	}
	catch (const std::bad_alloc&)
	{
		rep.code = ErrorCode::OutOfMemory;
		rep.error = "Not enough memory.";
		return false;
	}
	rep.seconds = std::chrono::duration<double>(Clock::now() - t0).count();
	rep.ok = true;
	return true;
}

} // namespace slamnrm
