#include "TiledTiff.h"

#include <cstring>

namespace xraytiff
{
namespace
{
enum : uint16_t
{
	T_ASCII = 2,
	T_SHORT = 3,
	T_LONG = 4,
	T_DOUBLE = 12,
	T_LONG8 = 16
};

struct Entry
{
	uint16_t tag, type;
	uint64_t count;
	std::vector<uint8_t> data; //!< value bytes (little endian)
};

template <class T> void put(std::vector<uint8_t>& b, T v)
{
	const size_t k = b.size();
	b.resize(k + sizeof(T));
	std::memcpy(b.data() + k, &v, sizeof(T)); // little endian hosts (x86, ARM)
}

size_t typeSize(uint16_t t)
{
	return t == T_SHORT ? 2 : (t == T_LONG ? 4 : (t == T_ASCII ? 1 : 8));
}
} // namespace

TiledTiffWriter::~TiledTiffWriter()
{
	if (m_f)
		std::fclose(m_f);
}

bool TiledTiffWriter::fail(const std::string& e)
{
	m_error = e;
	if (m_f)
		std::fclose(m_f);
	m_f = nullptr;
	return false;
}

bool TiledTiffWriter::open(const std::string& path, uint32_t width, uint32_t height, uint32_t tile, const Deflate& deflate, bool bigTiff)
{
	return open(std::fopen(path.c_str(), "wb"), width, height, tile, deflate, bigTiff) || fail("cannot create " + path);
}

bool TiledTiffWriter::open(FILE* f, uint32_t width, uint32_t height, uint32_t tile, const Deflate& deflate, bool bigTiff)
{
	m_f = f;
	if (width == 0 || height == 0 || tile < 16 || tile % 16)
		return fail("invalid size");
	m_w = width, m_h = height, m_tile = tile, m_deflate = deflate;
	m_tx = (width + tile - 1) / tile, m_ty = (height + tile - 1) / tile;
	const uint64_t raw = uint64_t(m_tx) * m_ty * tile * tile * 3;
	m_big = bigTiff || raw > 3900ull * 1000 * 1000; // compressed size is not known in advance
	m_offsets.assign(size_t(m_tx) * m_ty, 0);
	m_counts.assign(m_offsets.size(), 0);
	if (!m_f)
		return fail("cannot create the file");
	std::vector<uint8_t> h;
	h.push_back('I'), h.push_back('I');
	if (m_big)
	{
		put<uint16_t>(h, 43), put<uint16_t>(h, 8), put<uint16_t>(h, 0), put<uint64_t>(h, 0);
	}
	else
	{
		put<uint16_t>(h, 42), put<uint32_t>(h, 0);
	}
	if (std::fwrite(h.data(), 1, h.size(), m_f) != h.size())
		return fail("write error");
	m_pos = h.size();
	return true;
}

void TiledTiffWriter::setGeo(double x0, double y0, double pixel)
{
	m_geo[0] = x0, m_geo[1] = y0, m_geo[2] = pixel;
	m_hasGeo = true;
}

bool TiledTiffWriter::writeTile(uint32_t tx, uint32_t ty, const uint8_t* rgb)
{
	if (!m_f || tx >= m_tx || ty >= m_ty)
		return false;
	const size_t raw = size_t(m_tile) * m_tile * 3;
	std::vector<uint8_t> z;
	const uint8_t* data = rgb;
	size_t size = raw;
	if (m_deflate)
	{
		z = m_deflate(rgb, raw);
		if (z.empty())
			return fail("compression failed");
		data = z.data(), size = z.size();
	}
	if (!m_big && m_pos + size > 0xFFFFFFF0ull)
		return fail("file exceeds 4 GB - use BigTIFF");
	if (std::fwrite(data, 1, size, m_f) != size)
		return fail("write error (disk full?)");
	const size_t k = size_t(ty) * m_tx + tx;
	m_offsets[k] = m_pos, m_counts[k] = size;
	m_pos += size;
	if (m_pos & 1) // word alignment
	{
		std::fputc(0, m_f);
		++m_pos;
	}
	return true;
}

bool TiledTiffWriter::close()
{
	if (!m_f)
		return false;
	std::vector<Entry> E;
	auto add = [&](uint16_t tag, uint16_t type, const std::vector<uint8_t>& d) { E.push_back({tag, type, d.size() / typeSize(type), d}); };
	auto num = [&](uint16_t tag, uint32_t v) {
		std::vector<uint8_t> d;
		put<uint32_t>(d, v);
		add(tag, T_LONG, d);
	};
	auto shorts = [&](uint16_t tag, std::initializer_list<uint16_t> v) {
		std::vector<uint8_t> d;
		for (uint16_t x : v)
			put<uint16_t>(d, x);
		add(tag, T_SHORT, d);
	};
	num(256, m_w);
	num(257, m_h);
	shorts(258, {8, 8, 8});
	shorts(259, {uint16_t(m_deflate ? 8 : 1)});
	shorts(262, {2});
	{
		const char* sw = "SLAM plugins for CloudCompare - X-ray";
		std::vector<uint8_t> d(sw, sw + std::strlen(sw) + 1);
		add(305, T_ASCII, d);
	}
	shorts(277, {3});
	shorts(284, {1});
	num(322, m_tile);
	num(323, m_tile);
	{
		std::vector<uint8_t> o, c;
		for (size_t k = 0; k < m_offsets.size(); ++k)
		{
			if (m_big)
				put<uint64_t>(o, m_offsets[k]), put<uint64_t>(c, m_counts[k]);
			else
				put<uint32_t>(o, uint32_t(m_offsets[k])), put<uint32_t>(c, uint32_t(m_counts[k]));
		}
		add(324, m_big ? T_LONG8 : T_LONG, o);
		add(325, m_big ? T_LONG8 : T_LONG, c);
	}
	if (m_hasGeo)
	{
		std::vector<uint8_t> s, t;
		put<double>(s, m_geo[2]), put<double>(s, m_geo[2]), put<double>(s, 0.0);
		add(33550, T_DOUBLE, s);
		for (double v : {0.0, 0.0, 0.0, m_geo[0], m_geo[1], 0.0})
			put<double>(t, v);
		add(33922, T_DOUBLE, t);
		// GeoKeyDirectory: version 1.1.0, 2 keys: GTModelType = projected, GTRasterType = PixelIsArea
		shorts(34735, {1, 1, 0, 2, 1024, 0, 1, 1, 1025, 0, 1, 1});
	}
	// values longer than the inline slot go before the directory
	const size_t slot = m_big ? 8 : 4;
	std::vector<uint64_t> where(E.size(), 0);
	for (size_t i = 0; i < E.size(); ++i)
		if (E[i].data.size() > slot)
		{
			where[i] = m_pos;
			if (std::fwrite(E[i].data.data(), 1, E[i].data.size(), m_f) != E[i].data.size())
				return fail("write error");
			m_pos += E[i].data.size();
			if (m_pos & 1)
				std::fputc(0, m_f), ++m_pos;
		}
	const uint64_t ifd = m_pos;
	std::vector<uint8_t> d;
	if (m_big)
		put<uint64_t>(d, E.size());
	else
		put<uint16_t>(d, uint16_t(E.size()));
	for (size_t i = 0; i < E.size(); ++i)
	{
		put<uint16_t>(d, E[i].tag), put<uint16_t>(d, E[i].type);
		if (m_big)
			put<uint64_t>(d, E[i].count);
		else
			put<uint32_t>(d, uint32_t(E[i].count));
		std::vector<uint8_t> v(slot, 0);
		if (E[i].data.size() > slot)
		{
			if (m_big)
				std::memcpy(v.data(), &where[i], 8);
			else
			{
				const uint32_t w = uint32_t(where[i]);
				std::memcpy(v.data(), &w, 4);
			}
		}
		else
			std::memcpy(v.data(), E[i].data.data(), E[i].data.size());
		d.insert(d.end(), v.begin(), v.end());
	}
	if (m_big)
		put<uint64_t>(d, 0);
	else
		put<uint32_t>(d, 0);
	if (std::fwrite(d.data(), 1, d.size(), m_f) != d.size())
		return fail("write error");
	// first directory offset in the header
	std::fseek(m_f, m_big ? 8 : 4, SEEK_SET);
	if (m_big)
		std::fwrite(&ifd, 8, 1, m_f);
	else
	{
		const uint32_t i32 = uint32_t(ifd);
		std::fwrite(&i32, 4, 1, m_f);
	}
	const bool ok = std::fclose(m_f) == 0;
	m_f = nullptr;
	return ok || fail("close failed");
}
} // namespace xraytiff
