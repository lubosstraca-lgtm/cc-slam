#include "RunIndex.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <thread>

namespace slamkit
{

RunIndex::RunIndex(const float* xyz, size_t n, double tile)
    : m_xyz(xyz)
    , m_n(n)
    , m_tile(tile > 0 ? tile : 6.0)
{
}

void RunIndex::build() const
{
	if (m_ready)
		return;
	m_ready = true;
	const size_t n = m_n;
	const float* X = m_xyz;
	if (!X || n == 0)
	{
		m_useless = true;
		return;
	}
	const unsigned nt = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
	std::vector<std::unordered_map<int64_t, std::vector<std::pair<size_t, size_t>>>> part(nt);
	std::vector<size_t> count(nt, 0);
	std::vector<char> gaveUp(nt, 0);
	const size_t limit = n / 16 + 10000; // more runs than this: the order is too random to help
	auto work = [&](unsigned t) {
		const size_t i0 = n * t / nt, i1 = n * (t + 1) / nt;
		auto& M = part[t];
		int64_t cur = 0;
		size_t start = i0;
		bool open = false;
		for (size_t i = i0; i < i1; ++i)
		{
			const int64_t k = key(int(std::floor(X[3 * i] / m_tile)), int(std::floor(X[3 * i + 1] / m_tile)));
			if (open && k == cur)
				continue;
			if (open)
			{
				M[cur].push_back({start, i});
				if (++count[t] > limit / nt + 1000)
				{
					gaveUp[t] = 1; // useless, give up early (its runs are incomplete: never used)
					return;
				}
			}
			cur = k, start = i, open = true;
		}
		if (open)
			M[cur].push_back({start, i1}), ++count[t];
	};
	std::vector<std::thread> th;
	for (unsigned t = 1; t < nt; ++t)
		th.emplace_back(work, t);
	work(0);
	for (auto& t : th)
		t.join();
	size_t total = 0;
	for (size_t c : count)
		total += c;
	if (total > limit || std::find(gaveUp.begin(), gaveUp.end(), 1) != gaveUp.end())
	{
		m_useless = true;
		return;
	}
	for (auto& M : part)
		for (auto& kv : M)
		{
			auto& dst = m_runs[kv.first];
			dst.insert(dst.end(), kv.second.begin(), kv.second.end());
		}
}

bool RunIndex::usable() const
{
	if (!m_ready)
		build();
	return !m_useless;
}

void RunIndex::forEachIn(double x0, double y0, double x1, double y1, const std::function<void(size_t)>& f) const
{
	const float* X = m_xyz;
	auto inside = [&](size_t i) { return X[3 * i] >= x0 && X[3 * i] <= x1 && X[3 * i + 1] >= y0 && X[3 * i + 1] <= y1; };
	if (!usable())
	{
		for (size_t i = 0; i < m_n; ++i)
			if (inside(i))
				f(i);
		return;
	}
	const int tx0 = int(std::floor(x0 / m_tile)), tx1 = int(std::floor(x1 / m_tile));
	const int ty0 = int(std::floor(y0 / m_tile)), ty1 = int(std::floor(y1 / m_tile));
	for (int ty = ty0; ty <= ty1; ++ty)
		for (int tx = tx0; tx <= tx1; ++tx)
		{
			auto it = m_runs.find(key(tx, ty));
			if (it == m_runs.end())
				continue;
			for (const auto& r : it->second)
				for (size_t i = r.first; i < r.second; ++i)
					if (inside(i))
						f(i);
		}
}

size_t RunIndex::nearest(const double q[3], double r) const
{
	const float* X = m_xyz;
	double best = r * r;
	size_t bi = SIZE_MAX;
	auto test = [&](size_t i, double& b, size_t& k) {
		const double dx = X[3 * i] - q[0], dy = X[3 * i + 1] - q[1], dz = X[3 * i + 2] - q[2];
		const double d = dx * dx + dy * dy + dz * dz;
		if (d <= b)
			b = d, k = i;
	};
	if (usable())
	{
		forEachIn(q[0] - r, q[1] - r, q[0] + r, q[1] + r, [&](size_t i) { test(i, best, bi); });
		return bi;
	}
	// unordered cloud: parallel scan
	const unsigned nt = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
	std::vector<double> pb(nt, r * r);
	std::vector<size_t> pi(nt, SIZE_MAX);
	auto work = [&](unsigned t) {
		const size_t i0 = m_n * t / nt, i1 = m_n * (t + 1) / nt;
		for (size_t i = i0; i < i1; ++i)
			if (std::fabs(X[3 * i] - q[0]) <= r && std::fabs(X[3 * i + 1] - q[1]) <= r)
				test(i, pb[t], pi[t]);
	};
	std::vector<std::thread> th;
	for (unsigned t = 1; t < nt; ++t)
		th.emplace_back(work, t);
	work(0);
	for (auto& t : th)
		t.join();
	for (unsigned t = 0; t < nt; ++t)
		if (pi[t] != SIZE_MAX && pb[t] <= best)
			best = pb[t], bi = pi[t];
	return bi;
}

} // namespace slamkit
