#pragma once
// slamkit: parallel loop with progress / cancel (pure C++17)

#include "Progress.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

namespace slamkit
{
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
	auto lastReport = std::chrono::steady_clock::now();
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
		if (progress && std::chrono::steady_clock::now() - lastReport > std::chrono::milliseconds(200))
		{
			lastReport = std::chrono::steady_clock::now();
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

} // namespace slamkit
