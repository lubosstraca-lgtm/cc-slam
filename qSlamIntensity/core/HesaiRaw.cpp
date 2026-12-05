#include "HesaiRaw.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>

namespace fs = std::filesystem;

namespace intnorm
{
namespace
{
constexpr size_t kPacket = 1080;         //!< XT32 UDP payload
constexpr size_t kBody = 12;             //!< pre-header + header
constexpr size_t kBlockSize = 130;       //!< azimuth + 32 x 4 bytes
constexpr size_t kTail = kBody + 8 * kBlockSize; //!< 1052
constexpr double kDayUs = 86400e6;

inline uint16_t u16(const uint8_t* p)
{
	return uint16_t(p[0] | (p[1] << 8));
}
inline uint32_t u32(const uint8_t* p)
{
	return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
inline bool isXt32(const uint8_t* p)
{
	return p[0] == 0xEE && p[1] == 0xFF && p[6] == 32 && p[7] == 8;
}

struct Parser
{
	RawLidar& out;
	bool dual = false;
	explicit Parser(RawLidar& o)
	    : out(o)
	{
	}
	//! one UDP payload (or a record whose payload starts somewhere in the first 64 bytes)
	void record(const uint8_t* rec, size_t len)
	{
		const uint8_t* p = nullptr;
		for (size_t k = 0; k + kPacket <= len && k <= 64; ++k)
			if (isXt32(rec + k))
			{
				p = rec + k;
				break;
			}
		if (!p)
		{
			++out.skipped;
			return;
		}
		const uint8_t* tail = p + kTail;
		const uint8_t mode = tail[10];
		if (mode == 0x39 || mode == 0x3B || mode == 0x3C)
			dual = true; // dual return: other block timing (not supported)
		const int h = tail[16], m = tail[17], s = tail[18];
		if (h > 23 || m > 59 || s > 60)
		{
			++out.skipped;
			return;
		}
		const uint32_t us = u32(tail + 19);
		if (us >= 1000000u)
		{
			++out.skipped;
			return;
		}
		out.T.push_back((h * 3600.0 + m * 60.0 + s) * 1e6 + double(us));
		for (int b = 0; b < 8; ++b)
			out.az.push_back(u16(p + kBody + size_t(b) * kBlockSize));
	}
};
} // namespace

double RawLidar::firstTime() const
{
	return T.empty() ? 0.0 : T.front() + kLasOffsetUs - 8 * kBlockUs;
}
double RawLidar::lastTime() const
{
	return T.empty() ? 0.0 : T.back() + kLasOffsetUs;
}

bool RawLidar::azimuthAt(double t, float& azDeg, size_t* hint) const
{
	const size_t n = T.size();
	if (n == 0)
		return false;
	// first packet whose last block ends after t: T[p] + kLasOffsetUs > t
	size_t p;
	const double key = t - kLasOffsetUs;
	if (hint && *hint < n && T[*hint] > key && (*hint == 0 || T[*hint - 1] <= key))
		p = *hint;
	else
		p = size_t(std::upper_bound(T.begin(), T.end(), key) - T.begin());
	if (p >= n)
		return false;
	if (hint)
		*hint = p;
	const double start = T[p] + kLasOffsetUs - 8 * kBlockUs;
	if (t < start - kBlockUs) // more than a block between two packets: dropped packets
		return false;
	const int b = std::clamp(int(std::floor((t - start) / kBlockUs)), 0, 7);
	azDeg = float(az[p * 8 + size_t(b)]) * 0.01f;
	return true;
}

std::vector<std::string> findRawFiles(const std::string& folder)
{
	std::vector<std::string> out;
	std::error_code ec;
	const fs::path root = fs::u8path(folder);
	for (const fs::path& d : {root / "data", root, root.parent_path()})
	{
		if (fs::is_regular_file(d / "lidar1.ls", ec))
			return {(d / "lidar1.ls").u8string()};
		for (const fs::path& pd : {d / "lidar_parts", d})
		{
			std::vector<std::string> parts;
			if (!fs::is_directory(pd, ec))
				continue;
			for (const auto& e : fs::directory_iterator(pd, ec))
			{
				const std::string name = e.path().filename().u8string();
				if (e.is_regular_file(ec) && name.rfind("lidar1_part", 0) == 0 && e.path().extension() == ".ls")
					parts.push_back(e.path().u8string());
			}
			if (!parts.empty())
			{
				std::sort(parts.begin(), parts.end());
				return parts;
			}
		}
	}
	return out;
}

bool loadRaw(const std::vector<std::string>& files, RawLidar& out, std::string& error, const slamkit::Progress& progress)
{
	out = RawLidar{};
	out.files = files;
	if (files.empty())
	{
		error = "no raw lidar file (lidar1.ls)";
		return false;
	}
	uint64_t total = 0;
	std::error_code ec;
	for (const std::string& f : files)
		total += uint64_t(fs::file_size(fs::u8path(f), ec));
	out.T.reserve(size_t(total / 1138 + 16));
	out.az.reserve(size_t(total / 1138 + 16) * 8);

	Parser parser(out);
	std::vector<uint8_t> buf;
	size_t pos = 0;
	bool first = true;
	const size_t chunk = size_t(64) << 20;
	uint64_t done = 0;
	for (const std::string& f : files)
	{
		std::FILE* fp = nullptr;
#ifdef _WIN32
		fp = _wfopen(fs::u8path(f).wstring().c_str(), L"rb");
#else
		fp = std::fopen(f.c_str(), "rb");
#endif
		if (!fp)
		{
			error = "cannot open " + f;
			return false;
		}
		for (;;)
		{
			// keep the unparsed tail, append the next chunk
			buf.erase(buf.begin(), buf.begin() + std::ptrdiff_t(pos));
			pos = 0;
			const size_t old = buf.size();
			buf.resize(old + chunk);
			const size_t got = std::fread(buf.data() + old, 1, chunk, fp);
			buf.resize(old + got);
			done += got;
			if (first && buf.size() >= 24)
			{
				const uint32_t magic = u32(buf.data());
				if (magic == 0xA1B2C3D4u || magic == 0xA1B23C4Du)
					pos = 24; // pcap global header
				first = false;
			}
			// records: 16 B header (sec, usec, incl_len, orig_len) + incl_len bytes
			while (buf.size() - pos >= 16)
			{
				const uint32_t incl = u32(buf.data() + pos + 8);
				const uint32_t orig = u32(buf.data() + pos + 12);
				if (incl < 16 || incl > 65535 || orig < incl)
				{
					// lost the record boundary (a part that does not start with a record): find the next
					// XT32 packet and step back over its pcap + Ethernet / IP / UDP headers
					size_t k = pos + 1;
					while (k + kPacket <= buf.size() && !isXt32(buf.data() + k))
						++k;
					if (k + kPacket > buf.size())
					{
						// nothing complete here: keep the end for the next chunk
						pos = std::max(pos, buf.size() > 2 * kPacket ? buf.size() - 2 * kPacket : pos);
						break;
					}
					const size_t h = k >= pos + 58 ? k - 58 : size_t(-1);
					const uint32_t hi = h != size_t(-1) ? u32(buf.data() + h + 8) : 0;
					if (h != size_t(-1) && hi >= kPacket && hi <= 65535)
						pos = h; // a regular record again
					else
					{
						parser.record(buf.data() + k, kPacket);
						pos = k + kPacket;
					}
					continue;
				}
				if (buf.size() - pos < 16 + size_t(incl))
					break; // record continues in the next chunk / part
				parser.record(buf.data() + pos + 16, incl);
				pos += 16 + size_t(incl);
			}
			if (progress && !progress("Surové dáta lidaru", total ? double(done) / double(total) : 0.0))
			{
				std::fclose(fp);
				throw slamkit::Cancelled{};
			}
			if (got < chunk)
				break;
		}
		std::fclose(fp);
	}
	out.bytes = total;
	if (parser.dual)
	{
		error = "dual-return XT32 data are not supported";
		out = RawLidar{};
		return false;
	}
	if (out.T.size() < 100)
	{
		error = "no Hesai XT32 packets found";
		out = RawLidar{};
		return false;
	}
	// broken packets: a clock far from both neighbours (seen: 3 of 2.7 million, e.g. 51788 s inside 1013 s)
	{
		const size_t n = out.T.size();
		std::vector<uint8_t> bad(n, 0);
		auto far = [](double a, double b) { return std::fabs(a - b) > 1e5; }; // 0.1 s = 250 packets
		for (size_t i = 0; i < n; ++i)
		{
			const bool l = i > 0 && far(out.T[i], out.T[i - 1]);
			const bool r = i + 1 < n && far(out.T[i], out.T[i + 1]);
			const bool bridged = i > 0 && i + 1 < n && !far(out.T[i - 1], out.T[i + 1]);
			if ((l && r && bridged) || (i == 0 && r && n > 2 && !far(out.T[1], out.T[2])) || (i + 1 == n && l && n > 2 && !far(out.T[n - 2], out.T[n - 3])))
				bad[i] = 1;
		}
		size_t w = 0;
		for (size_t i = 0; i < n; ++i)
			if (!bad[i])
			{
				out.T[w] = out.T[i];
				std::memmove(&out.az[w * 8], &out.az[i * 8], 8 * sizeof(uint16_t));
				++w;
			}
		out.skipped += n - w;
		out.T.resize(w);
		out.az.resize(w * 8);
		// midnight: the clock of the day restarts
		double add = 0.0;
		for (size_t i = 1; i < w; ++i)
		{
			const double raw = out.T[i];
			if (raw + add < out.T[i - 1] - kDayUs / 2 && raw < 3600e6 && out.T[i - 1] - add > kDayUs - 3600e6)
				add += kDayUs;
			out.T[i] = raw + add;
		}
	}
	// packets are written in order; make sure (stable: equal clocks keep the order)
	if (!std::is_sorted(out.T.begin(), out.T.end()))
	{
		std::vector<size_t> idx(out.T.size());
		for (size_t i = 0; i < idx.size(); ++i)
			idx[i] = i;
		std::stable_sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return out.T[a] < out.T[b]; });
		std::vector<double> T2(idx.size());
		std::vector<uint16_t> a2(idx.size() * 8);
		for (size_t i = 0; i < idx.size(); ++i)
		{
			T2[i] = out.T[idx[i]];
			std::memcpy(&a2[i * 8], &out.az[idx[i] * 8], 8 * sizeof(uint16_t));
		}
		out.T.swap(T2);
		out.az.swap(a2);
	}
	return true;
}

} // namespace intnorm
