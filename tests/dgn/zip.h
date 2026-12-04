#pragma once
// zlib for the DGN tests (the plugins use Qt's qCompress / qUncompress)
#include <string>
#include <zlib.h>

inline std::string zDeflate(const std::string& raw)
{
	uLongf n = compressBound(uLong(raw.size()));
	std::string out(n, '\0');
	if (compress2(reinterpret_cast<Bytef*>(&out[0]), &n, reinterpret_cast<const Bytef*>(raw.data()), uLong(raw.size()), 6) != Z_OK)
		return std::string();
	out.resize(n);
	return out;
}

inline std::string zInflate(const std::string& z)
{
	z_stream s{};
	if (inflateInit(&s) != Z_OK)
		return std::string();
	s.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(z.data()));
	s.avail_in = uInt(z.size());
	std::string out;
	char buf[65536];
	int rc = Z_OK;
	while (rc == Z_OK)
	{
		s.next_out = reinterpret_cast<Bytef*>(buf);
		s.avail_out = sizeof(buf);
		rc = inflate(&s, Z_NO_FLUSH);
		out.append(buf, sizeof(buf) - s.avail_out);
	}
	inflateEnd(&s);
	return rc == Z_STREAM_END ? out : std::string();
}
