#include "Voxel.h"
#include "Parallel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <thread>
#include <utility>

namespace slamkit
{
std::vector<uint32_t> voxelRepresentatives(const float* xyz, size_t n, float spacing, int threads, const Progress& progress,
                                           std::vector<uint32_t>* owner)
{
	if (threads <= 0)
		threads = int(std::max(1u, std::thread::hardware_concurrency()));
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

} // namespace slamkit
