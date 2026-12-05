#include "IntensityCore.h"

#include "Parallel.h"
#include "SymEigen3.h"
#include "nanoflann.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <thread>

namespace intnorm
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;

inline uint64_t splitmix(uint64_t x)
{
	x += 0x9E3779B97F4A7C15ull;
	x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
	x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
	return x ^ (x >> 31);
}
//! deterministic pseudo-random number in [0, 1) for (seed, a, b)
inline double urand(unsigned seed, uint64_t a, uint64_t b)
{
	return double(splitmix(splitmix(uint64_t(seed) * 0x100000001B3ull ^ a) ^ b) >> 11) * (1.0 / 9007199254740992.0);
}

inline void hat(const std::vector<double>& k, double v, int& j, double& w)
{
	v = std::clamp(v, k.front(), k.back());
	j = int(std::upper_bound(k.begin(), k.end(), v) - k.begin()) - 1;
	j = std::clamp(j, 0, int(k.size()) - 2);
	w = (v - k[size_t(j)]) / (k[size_t(j) + 1] - k[size_t(j)]);
}
inline double interp(const std::vector<double>& k, const std::vector<double>& c, double v)
{
	int j;
	double w;
	hat(k, v, j, w);
	return c[size_t(j)] * (1 - w) + c[size_t(j) + 1] * w;
}

int threadCount(int t)
{
	return t > 0 ? t : int(std::max(1u, std::thread::hardware_concurrency()));
}

//! per-point features
struct Feat
{
	double t = 0;
	float R = 0, el = 0, cos = -1, az = -1;
};

bool features(const CloudData& c, const Geometry& g, const RawLidar* raw, const Params& p, size_t i, size_t& hint, size_t& ahint, Feat& f)
{
	f.t = c.time(i);
	double pos[3];
	if (!c.traj || !c.traj->poseAt(f.t, hint, pos))
		return false;
	const float* P = c.xyz + 3 * i;
	const double dx = P[0] - pos[0], dy = P[1] - pos[1], dz = P[2] - pos[2];
	const double R = std::sqrt(dx * dx + dy * dy + dz * dz);
	if (!(R > 0.05))
		return false;
	f.R = float(R);
	f.el = float(std::atan2(dz, std::sqrt(dx * dx + dy * dy)) * kRad2Deg);
	const uint32_t v = g.voxel[i];
	if (g.planar[v])
	{
		const float* n = &g.normal[3 * size_t(v)];
		f.cos = float(std::fabs(n[0] * dx + n[1] * dy + n[2] * dz) / R);
	}
	else
		f.cos = -1;
	f.az = -1;
	float a;
	if (raw && p.useAzimuth && raw->azimuthAt(f.t * (1e6 / p.unitsPerSecond), a, &ahint))
		f.az = a;
	return true;
}

//! sample point of the pair search
struct Sample
{
	uint64_t id;   //!< cloud << 40 | index
	double t;
	float logI, R, el, cos, az;
};

struct PtsAdaptor
{
	const float* p = nullptr;
	size_t n = 0;
	inline size_t kdtree_get_point_count() const { return n; }
	inline float kdtree_get_pt(size_t i, size_t d) const { return p[3 * i + d]; }
	template <class BBOX> bool kdtree_get_bbox(BBOX&) const { return false; }
};
using KDTree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float, PtsAdaptor>, PtsAdaptor, 3, uint32_t>;

//! dense symmetric positive definite solve (Cholesky), false if not positive definite
bool cholSolve(std::vector<double> A, std::vector<double> b, int K, std::vector<double>& x)
{
	for (int j = 0; j < K; ++j)
	{
		double d = A[size_t(j) * K + j];
		for (int k = 0; k < j; ++k)
			d -= A[size_t(j) * K + k] * A[size_t(j) * K + k];
		if (!(d > 0))
			return false;
		d = std::sqrt(d);
		A[size_t(j) * K + j] = d;
		for (int i = j + 1; i < K; ++i)
		{
			double s = A[size_t(i) * K + j];
			for (int k = 0; k < j; ++k)
				s -= A[size_t(i) * K + k] * A[size_t(j) * K + k];
			A[size_t(i) * K + j] = s / d;
		}
	}
	for (int i = 0; i < K; ++i)
	{
		double s = b[size_t(i)];
		for (int k = 0; k < i; ++k)
			s -= A[size_t(i) * K + k] * b[size_t(k)];
		b[size_t(i)] = s / A[size_t(i) * K + i];
	}
	for (int i = K - 1; i >= 0; --i)
	{
		double s = b[size_t(i)];
		for (int k = i + 1; k < K; ++k)
			s -= A[size_t(k) * K + i] * b[size_t(k)];
		b[size_t(i)] = s / A[size_t(i) * K + i];
	}
	x = std::move(b);
	return true;
}

std::string fmt(const char* f, double a)
{
	char buf[64];
	std::snprintf(buf, sizeof(buf), f, a);
	return buf;
}

} // namespace

double robustStd(std::vector<double> v)
{
	if (v.empty())
		return 0.0;
	const size_t m = v.size() / 2;
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(m), v.end());
	const double med = v[m];
	for (double& x : v)
		x = std::fabs(x - med);
	std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(m), v.end());
	return 1.4826 * v[m];
}

double Report::explained() const
{
	const double sys0 = before * before - noise * noise, sys1 = after * after - noise * noise;
	return sys0 > 0 ? std::clamp(1.0 - std::max(0.0, sys1) / sys0, 0.0, 1.0) : 0.0;
}

double Model::correction(double R, double el, double cos, double az) const
{
	double c = 0;
	if (!kR.empty())
		c += interp(kR, cR, std::log(std::max(R, 0.3)));
	if (!kC.empty())
		c += interp(kC, cC, cos >= 0 ? cos : cosRef);
	if (!kE.empty())
		c += interp(kE, cE, el);
	if (hasAz && az >= 0)
		c += interp(kA, cA, az);
	const double lim = std::log(std::max(1.0, maxGain));
	return std::clamp(c, -lim, lim);
}

std::string Model::describe() const
{
	std::ostringstream s;
	auto curve = [&](const char* name, const std::vector<double>& k, const std::vector<double>& c, double ref, bool logk, int every) {
		if (k.empty())
			return;
		const double r = interp(k, c, ref);
		s << name << ":";
		for (size_t i = 0; i < k.size(); i += size_t(every))
			s << " " << fmt(logk ? "%.3g" : "%.3g", logk ? std::exp(k[i]) : k[i]) << "=" << fmt("%.2f", std::exp(c[i] - r));
		s << "\n";
	};
	curve("vzdialenost [m]", kR, cR, std::log(3.0), true, 1);
	curve("cos dopadu", kC, cC, 1.0, false, 1);
	curve("elevacia [deg]", kE, cE, 0.0, false, 3);
	if (hasAz)
		curve("azimut XT32 [deg]", kA, cA, 180.0, false, 2);
	return s.str();
}

bool computeGeometry(const CloudData& c, const Params& p, Geometry& g, std::string& error, const slamkit::Progress& progress)
{
	g = Geometry{};
	const size_t n = c.n;
	if (n == 0 || !c.xyz)
	{
		error = "empty cloud";
		return false;
	}
	if (n >= size_t(std::numeric_limits<uint32_t>::max()))
	{
		error = "too many points";
		return false;
	}
	float lo[3] = {c.xyz[0], c.xyz[1], c.xyz[2]}, hi[3] = {lo[0], lo[1], lo[2]};
	for (size_t i = 0; i < n; ++i)
		for (int d = 0; d < 3; ++d)
		{
			const float v = c.xyz[3 * i + size_t(d)];
			lo[d] = std::min(lo[d], v), hi[d] = std::max(hi[d], v);
		}
	const double inv = 1.0 / p.voxel;
	for (int d = 0; d < 3; ++d)
		if ((hi[d] - lo[d]) * inv >= double(1 << 21))
		{
			error = "cloud too large for the voxel";
			return false;
		}
	const int nt = threadCount(p.threads);
	std::vector<uint64_t> key(n);
	slamkit::parallelFor(n, nt, "Roviny: voxely", progress, [&](size_t b, size_t e) {
		for (size_t i = b; i < e; ++i)
		{
			const float* P = c.xyz + 3 * i;
			const uint64_t x = uint64_t((P[0] - lo[0]) * inv), y = uint64_t((P[1] - lo[1]) * inv), z = uint64_t((P[2] - lo[2]) * inv);
			key[i] = (z << 42) | (y << 21) | x;
		}
	});
	std::vector<uint32_t> order(n);
	std::iota(order.begin(), order.end(), 0u);
	if (progress && !progress("Roviny: triedenie", 0.0))
		throw slamkit::Cancelled{};
	std::sort(order.begin(), order.end(), [&key](uint32_t a, uint32_t b) { return key[a] < key[b]; });
	std::vector<size_t> starts;
	starts.reserve(n / 20 + 16);
	for (size_t j = 0; j < n; ++j)
		if (j == 0 || key[order[j]] != key[order[j - 1]])
			starts.push_back(j);
	starts.push_back(n);
	std::vector<uint64_t>().swap(key);
	const size_t nv = starts.size() - 1;
	g.voxel.resize(n);
	g.normal.assign(3 * nv, 0.0f);
	g.planar.assign(nv, 0);
	std::vector<uint32_t> planarCount(nv, 0);
	slamkit::parallelFor(nv, nt, "Roviny: normály", progress, [&](size_t b, size_t e) {
		for (size_t v = b; v < e; ++v)
		{
			const size_t s0 = starts[v], s1 = starts[v + 1];
			const float* o = c.xyz + 3 * size_t(order[s0]);
			double m[3] = {0, 0, 0}, C[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
			for (size_t j = s0; j < s1; ++j)
			{
				const uint32_t i = order[j];
				g.voxel[i] = uint32_t(v);
				const float* P = c.xyz + 3 * size_t(i);
				const double d[3] = {double(P[0]) - o[0], double(P[1]) - o[1], double(P[2]) - o[2]};
				for (int a = 0; a < 3; ++a)
				{
					m[a] += d[a];
					for (int q = 0; q < 3; ++q)
						C[a][q] += d[a] * d[q];
				}
			}
			const double cnt = double(s1 - s0);
			if (s1 - s0 < size_t(std::max(3, p.minVoxelPoints)))
				continue;
			for (int a = 0; a < 3; ++a)
				m[a] /= cnt;
			for (int a = 0; a < 3; ++a)
				for (int q = 0; q < 3; ++q)
					C[a][q] = C[a][q] / cnt - m[a] * m[q];
			double w[3], V[3][3];
			slamnrm::eigenSym3(C, w, V);
			const double pla = (w[1] - w[0]) / std::max(w[2], 1e-12);
			const double thick = std::sqrt(std::max(w[0], 0.0));
			for (int a = 0; a < 3; ++a)
				g.normal[3 * v + size_t(a)] = float(V[a][0]);
			if (pla > p.minPlanarity && thick < p.maxThickness)
			{
				g.planar[v] = 1;
				planarCount[v] = uint32_t(s1 - s0);
			}
		}
	});
	for (uint32_t k : planarCount)
		g.planarPoints += k;
	return true;
}

bool fit(const std::vector<CloudData>& clouds, const std::vector<Geometry>& geom, const RawLidar* raw, const Params& p, Model& model,
         Report& rep, std::string& error, const slamkit::Progress& progress)
{
	rep = Report{};
	model = Model{};
	model.maxGain = p.maxGain;
	const int nt = threadCount(p.threads);
	std::ostringstream log;

	// ---- sample of planar points (common frame, relative to an origin)
	size_t candidates = 0;
	for (size_t ci = 0; ci < clouds.size(); ++ci)
		candidates += geom[ci].planarPoints;
	if (candidates < 1000)
	{
		error = "too few points on planar surfaces";
		return false;
	}
	const double keepP = std::min(1.0, double(p.maxSample) / double(candidates));
	double origin[3] = {0, 0, 0};
	{
		const CloudData& c0 = clouds.front();
		for (int d = 0; d < 3; ++d)
			origin[d] = double(c0.xyz[size_t(d)]) + c0.shift[d];
	}
	std::vector<Sample> sample;
	std::vector<float> sxyz;
	std::mutex mtx;
	for (size_t ci = 0; ci < clouds.size(); ++ci)
	{
		const CloudData& c = clouds[ci];
		const Geometry& g = geom[ci];
		slamkit::parallelFor(c.n, nt, "Páry: výber bodov", progress, [&](size_t b, size_t e) {
			std::vector<Sample> ls;
			std::vector<float> lx;
			size_t hint = 0, ahint = 0;
			Feat f;
			for (size_t i = b; i < e; ++i)
			{
				if (!g.planar[g.voxel[i]])
					continue;
				const float I = c.intensity[i];
				if (!(I >= p.minIntensity && I < p.maxIntensity))
					continue;
				if (keepP < 1.0 && urand(p.seed, ci, i) >= keepP)
					continue;
				if (!features(c, g, raw, p, i, hint, ahint, f))
					continue;
				ls.push_back({(uint64_t(ci) << 40) | uint64_t(i), f.t, float(std::log(double(I))), f.R, f.el, f.cos, f.az});
				const float* P = c.xyz + 3 * i;
				for (int d = 0; d < 3; ++d)
					lx.push_back(float(double(P[d]) + c.shift[d] - origin[d]));
			}
			std::lock_guard<std::mutex> lk(mtx);
			sample.insert(sample.end(), ls.begin(), ls.end());
			sxyz.insert(sxyz.end(), lx.begin(), lx.end());
		});
	}
	// deterministic order (the threads append in any order)
	{
		std::vector<uint32_t> idx(sample.size());
		std::iota(idx.begin(), idx.end(), 0u);
		std::sort(idx.begin(), idx.end(), [&](uint32_t a, uint32_t b) { return sample[a].id < sample[b].id; });
		std::vector<Sample> s2(sample.size());
		std::vector<float> x2(sxyz.size());
		for (size_t k = 0; k < idx.size(); ++k)
		{
			s2[k] = sample[idx[k]];
			std::copy_n(&sxyz[3 * size_t(idx[k])], 3, &x2[3 * k]);
		}
		sample.swap(s2);
		sxyz.swap(x2);
	}
	rep.sample = sample.size();
	if (sample.size() < 1000)
	{
		error = "too few points with a trajectory pose (check the trajectory and the GPS time field)";
		return false;
	}

	// ---- pairs: the same spot in another pass (fit) / in the same pass (sensor noise)
	PtsAdaptor ad{sxyz.data(), sample.size()};
	if (progress && !progress("Páry: KD strom", 0.0))
		throw slamkit::Cancelled{};
	KDTree tree(3, ad, nanoflann::KDTreeSingleIndexAdaptorParams(16, nanoflann::KDTreeSingleIndexAdaptorFlags::None, unsigned(nt)));
	tree.buildIndex();
	const size_t nq = std::min(sample.size(), p.maxPairs * 2);
	const double qP = double(nq) / double(sample.size());
	const double gap = p.minPassGap * p.unitsPerSecond;
	const double same0 = 0.02 * p.unitsPerSecond, same1 = 0.2 * p.unitsPerSecond;
	const float r2 = float(p.pairRadius * p.pairRadius);
	std::vector<std::pair<uint32_t, uint32_t>> pairs, same;
	size_t queries = 0;
	slamkit::parallelFor(sample.size(), nt, "Páry: hľadanie", progress, [&](size_t b, size_t e) {
		std::vector<std::pair<uint32_t, uint32_t>> lp, ls;
		std::vector<nanoflann::ResultItem<uint32_t, float>> res;
		nanoflann::SearchParameters sp;
		sp.sorted = false;
		size_t lq = 0;
		for (size_t i = b; i < e; ++i)
		{
			if (qP < 1.0 && urand(p.seed + 7, 0, i) >= qP)
				continue;
			++lq;
			res.clear();
			tree.radiusSearch(&sxyz[3 * i], r2, res, sp);
			float bestC = r2 * 2, bestS = r2 * 2;
			uint32_t jc = 0, js = 0;
			for (const auto& q : res)
			{
				if (q.first == i || q.second <= 0.0f)
					continue;
				const double dt = std::fabs(sample[q.first].t - sample[i].t);
				if (dt > gap && q.second < bestC)
					bestC = q.second, jc = q.first;
				else if (dt > same0 && dt < same1 && q.second < bestS)
					bestS = q.second, js = q.first;
			}
			if (bestC <= r2)
				lp.emplace_back(uint32_t(i), jc);
			if (bestS <= r2)
				ls.emplace_back(uint32_t(i), js);
		}
		std::lock_guard<std::mutex> lk(mtx);
		pairs.insert(pairs.end(), lp.begin(), lp.end());
		same.insert(same.end(), ls.begin(), ls.end());
		queries += lq;
	});
	std::sort(pairs.begin(), pairs.end());
	std::sort(same.begin(), same.end());
	if (pairs.size() > p.maxPairs)
	{
		// thin out deterministically
		std::vector<std::pair<uint32_t, uint32_t>> kept;
		const double kp = double(p.maxPairs) / double(pairs.size());
		for (size_t k = 0; k < pairs.size(); ++k)
			if (urand(p.seed + 11, pairs[k].first, pairs[k].second) < kp)
				kept.push_back(pairs[k]);
		pairs.swap(kept);
	}
	rep.queries = queries;
	rep.pairs = pairs.size();
	rep.samePairs = same.size();
	{
		std::vector<double> d;
		d.reserve(same.size());
		for (const auto& q : same)
			d.push_back(double(sample[q.first].logI) - sample[q.second].logI);
		rep.noise = robustStd(std::move(d));
	}
	if (pairs.size() < 2000)
	{
		error = "too few overlaps between passes (" + std::to_string(pairs.size()) + " pairs): one pass only, or the trajectory does not match";
		return false;
	}

	// ---- model
	model.kR.clear();
	for (double r : {0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 32.0, 40.0, 55.0})
		model.kR.push_back(std::log(r));
	for (int k = 0; k <= 10; ++k)
		model.kC.push_back(k / 10.0);
	for (int k = -90; k <= 90; k += 5)
		model.kE.push_back(double(k));
	size_t withAz = 0;
	for (const auto& q : pairs)
		withAz += (sample[q.first].az >= 0 && sample[q.second].az >= 0) ? 1 : 0;
	rep.azCoverage = double(withAz) / double(pairs.size());
	model.hasAz = p.useAzimuth && raw && rep.azCoverage > 0.5;
	if (model.hasAz)
		for (int k = 35; k <= 325; k += 5)
			model.kA.push_back(double(k));
	const int nR = int(model.kR.size()), nC = int(model.kC.size()), nE = int(model.kE.size()), nA = int(model.kA.size());
	const int oR = 0, oC = nR, oE = oC + nC, oA = oE + nE, K = oA + nA;

	auto row = [&](const std::pair<uint32_t, uint32_t>& q, int* col, double* val) {
		int m = 0;
		const Sample* s[2] = {&sample[q.first], &sample[q.second]};
		for (int end = 0; end < 2; ++end)
		{
			const double sg = end == 0 ? 1.0 : -1.0;
			int j;
			double w;
			hat(model.kR, std::log(std::max(double(s[end]->R), 0.3)), j, w);
			col[m] = oR + j, val[m++] = sg * (1 - w), col[m] = oR + j + 1, val[m++] = sg * w;
			hat(model.kC, s[end]->cos, j, w);
			col[m] = oC + j, val[m++] = sg * (1 - w), col[m] = oC + j + 1, val[m++] = sg * w;
			hat(model.kE, s[end]->el, j, w);
			col[m] = oE + j, val[m++] = sg * (1 - w), col[m] = oE + j + 1, val[m++] = sg * w;
		}
		if (model.hasAz && s[0]->az >= 0 && s[1]->az >= 0)
			for (int end = 0; end < 2; ++end)
			{
				const double sg = end == 0 ? 1.0 : -1.0;
				int j;
				double w;
				hat(model.kA, s[end]->az, j, w);
				col[m] = oA + j, val[m++] = sg * (1 - w), col[m] = oA + j + 1, val[m++] = sg * w;
			}
		return m;
	};
	const size_t np = pairs.size();
	std::vector<uint8_t> isTest(np);
	std::vector<double> y(np);
	for (size_t k = 0; k < np; ++k)
	{
		isTest[k] = urand(p.seed + 3, pairs[k].first, pairs[k].second) < p.holdout ? 1 : 0;
		y[k] = double(sample[pairs[k].first].logI) - sample[pairs[k].second].logI;
		(isTest[k] ? rep.test : rep.train)++;
	}
	// smoothness (2nd differences) of every curve + a tiny ridge (each curve is defined up to a constant)
	std::vector<double> Reg(size_t(K) * K, 0.0);
	auto addSmooth = [&](int o, int k) {
		const double lam = p.smooth * std::sqrt(double(rep.train) / double(k));
		const double l2 = lam * lam;
		for (int r = 0; r + 2 < k; ++r)
		{
			const int cidx[3] = {o + r, o + r + 1, o + r + 2};
			const double cv[3] = {1, -2, 1};
			for (int a = 0; a < 3; ++a)
				for (int b2 = 0; b2 < 3; ++b2)
					Reg[size_t(cidx[a]) * K + cidx[b2]] += l2 * cv[a] * cv[b2];
		}
	};
	addSmooth(oR, nR), addSmooth(oC, nC), addSmooth(oE, nE);
	if (nA)
		addSmooth(oA, nA);
	std::vector<double> x(size_t(K), 0.0), wts(np, 1.0);
	for (int it = 0; it < std::max(1, p.irls); ++it)
	{
		std::vector<double> N(Reg), bvec(size_t(K), 0.0);
		slamkit::parallelFor(np, nt, "Vyrovnanie", progress, [&](size_t b, size_t e) {
			std::vector<double> lN(size_t(K) * K, 0.0), lb(size_t(K), 0.0);
			int col[24];
			double val[24];
			for (size_t k = b; k < e; ++k)
			{
				if (isTest[k])
					continue;
				const int m = row(pairs[k], col, val);
				const double w = wts[k];
				for (int a = 0; a < m; ++a)
				{
					lb[size_t(col[a])] += w * val[a] * y[k];
					for (int c2 = 0; c2 < m; ++c2)
						lN[size_t(col[a]) * K + col[c2]] += w * val[a] * val[c2];
				}
			}
			std::lock_guard<std::mutex> lk(mtx);
			for (size_t q = 0; q < lN.size(); ++q)
				N[q] += lN[q];
			for (size_t q = 0; q < lb.size(); ++q)
				bvec[q] += lb[q];
		});
		double dmax = 0;
		for (int k = 0; k < K; ++k)
			dmax = std::max(dmax, N[size_t(k) * K + k]);
		for (int k = 0; k < K; ++k)
			N[size_t(k) * K + k] += 1e-9 * dmax + 1e-12;
		if (!cholSolve(N, bvec, K, x))
		{
			error = "the adjustment is singular";
			return false;
		}
		// Huber weights from the training residuals
		std::vector<double> r;
		r.reserve(rep.train);
		std::vector<double> res(np, 0.0);
		int col[24];
		double val[24];
		for (size_t k = 0; k < np; ++k)
		{
			const int m = row(pairs[k], col, val);
			double pred = 0;
			for (int a = 0; a < m; ++a)
				pred += val[a] * x[size_t(col[a])];
			res[k] = y[k] - pred;
			if (!isTest[k])
				r.push_back(res[k]);
		}
		const double c = 1.345 * std::max(robustStd(std::move(r)), 1e-6);
		for (size_t k = 0; k < np; ++k)
			wts[k] = std::fabs(res[k]) <= c ? 1.0 : c / std::fabs(res[k]);
		if (it == std::max(1, p.irls) - 1)
		{
			std::vector<double> t0, t1;
			for (size_t k = 0; k < np; ++k)
				if (isTest[k])
					t0.push_back(y[k]), t1.push_back(res[k]);
			rep.before = robustStd(std::move(t0));
			rep.after = robustStd(std::move(t1));
		}
	}
	auto take = [&](int o, int k, std::vector<double>& c) { c.assign(x.begin() + o, x.begin() + o + k); };
	take(oR, nR, model.cR), take(oC, nC, model.cC), take(oE, nE, model.cE);
	if (nA)
		take(oA, nA, model.cA);
	{
		std::vector<double> cs;
		cs.reserve(sample.size() / 16 + 1);
		for (size_t k = 0; k < sample.size(); k += 16)
			cs.push_back(sample[k].cos);
		std::nth_element(cs.begin(), cs.begin() + std::ptrdiff_t(cs.size() / 2), cs.end());
		model.cosRef = cs.empty() ? 0.6 : cs[cs.size() / 2];
	}
	log << "body na rovinách " << candidates << ", vzorka " << rep.sample << ", dopyty " << rep.queries << ", páry medzi prechodmi "
	    << rep.pairs << " (overenie " << rep.test << "), páry v tom istom prechode " << rep.samePairs << "\n";
	if (raw && p.useAzimuth)
		log << "azimut XT32 zo surových dát: " << fmt("%.0f", 100.0 * rep.azCoverage) << " % párov"
		    << (model.hasAz ? "" : " – málo, azimut sa nepoužije") << "\n";
	log << "rozptyl log I (robust. smer. odch.): šum senzora " << fmt("%.3f", rep.noise) << ", medzi prechodmi pred " << fmt("%.3f", rep.before)
	    << ", po " << fmt("%.3f", rep.after) << " (odstránené " << fmt("%.0f", 100.0 * rep.explained()) << " % systematickej časti)\n";
	log << model.describe();
	rep.log = log.str();
	return true;
}

void apply(const CloudData& c, const Geometry& g, const RawLidar* raw, const Model& m, const Params& p, Output& out,
           const slamkit::Progress& progress)
{
	const size_t n = c.n;
	out.intensity.assign(c.intensity, c.intensity + n);
	out.azimuth.assign(n, std::numeric_limits<float>::quiet_NaN());
	out.edge.assign(n, 0);
	out.posed = out.edgeCount = 0;
	std::mutex mtx;
	Params pa = p;
	pa.useAzimuth = raw != nullptr;
	slamkit::parallelFor(n, threadCount(p.threads), "Korekcia intenzity", progress, [&](size_t b, size_t e) {
		size_t hint = 0, ahint = 0, posed = 0, edges = 0;
		Feat f;
		for (size_t i = b; i < e; ++i)
		{
			if (!features(c, g, raw, pa, i, hint, ahint, f))
				continue;
			++posed;
			if (f.az >= 0)
			{
				out.azimuth[i] = f.az;
				if (f.az < p.edgeLo || f.az > p.edgeHi)
					out.edge[i] = 1, ++edges;
			}
			const double corr = m.correction(f.R, f.el, f.cos, m.hasAz ? f.az : -1.0);
			out.intensity[i] = float(double(c.intensity[i]) * std::exp(-corr));
		}
		std::lock_guard<std::mutex> lk(mtx);
		out.posed += posed;
		out.edgeCount += edges;
	});
}

double finishScale(const std::vector<CloudData>& clouds, std::vector<Output>& outs, Model& m)
{
	std::vector<double> a, b;
	size_t total = 0;
	for (const CloudData& c : clouds)
		total += c.n;
	const size_t stride = std::max<size_t>(1, total / 2000000);
	for (size_t ci = 0; ci < clouds.size(); ++ci)
		for (size_t i = 0; i < clouds[ci].n; i += stride)
			if (clouds[ci].intensity[i] > 0)
				a.push_back(clouds[ci].intensity[i]), b.push_back(outs[ci].intensity[i]);
	if (a.empty())
		return 1.0;
	std::nth_element(a.begin(), a.begin() + std::ptrdiff_t(a.size() / 2), a.end());
	std::nth_element(b.begin(), b.begin() + std::ptrdiff_t(b.size() / 2), b.end());
	const double s = b[b.size() / 2] > 0 ? a[a.size() / 2] / b[b.size() / 2] : 1.0;
	for (Output& o : outs)
		for (float& v : o.intensity)
			v = float(v * s);
	m.scale = s;
	return s;
}

} // namespace intnorm
