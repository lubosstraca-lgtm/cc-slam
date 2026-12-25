#include "DgnV8.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

namespace slamkit
{
namespace dgn
{
namespace
{
// ------------------------------------------------------------------ little-endian helpers
template <typename T> T rd(const std::string& b, size_t off)
{
	T v{};
	if (off + sizeof(T) <= b.size())
		std::memcpy(&v, b.data() + off, sizeof(T));
	return v;
}
template <typename T> void wr(std::string& b, size_t off, T v)
{
	if (off + sizeof(T) > b.size())
		b.resize(off + sizeof(T), '\0');
	std::memcpy(&b[off], &v, sizeof(T));
}
template <typename T> void put(std::string& b, T v)
{
	b.append(reinterpret_cast<const char*>(&v), sizeof(T));
}

std::string lower(std::string s)
{
	for (char& c : s)
		if (c >= 'A' && c <= 'Z')
			c = char(c - 'A' + 'a');
	return s;
}

// ------------------------------------------------------------------ windows-1250
const uint16_t kCp1250[128] = {
    0x20AC, 0,      0x201A, 0,      0x201E, 0x2026, 0x2020, 0x2021, 0,      0x2030, 0x0160, 0x2039, 0x015A, 0x0164, 0x017D, 0x0179,
    0,      0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0,      0x2122, 0x0161, 0x203A, 0x015B, 0x0165, 0x017E, 0x017A,
    0x00A0, 0x02C7, 0x02D8, 0x0141, 0x00A4, 0x0104, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x015E, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x017B,
    0x00B0, 0x00B1, 0x02DB, 0x0142, 0x00B4, 0x00B5, 0x00B6, 0x00B7, 0x00B8, 0x0105, 0x015F, 0x00BB, 0x013D, 0x02DD, 0x013E, 0x017C,
    0x0154, 0x00C1, 0x00C2, 0x0102, 0x00C4, 0x0139, 0x0106, 0x00C7, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x011A, 0x00CD, 0x00CE, 0x010E,
    0x0110, 0x0143, 0x0147, 0x00D3, 0x00D4, 0x0150, 0x00D6, 0x00D7, 0x0158, 0x016E, 0x00DA, 0x0170, 0x00DC, 0x00DD, 0x0162, 0x00DF,
    0x0155, 0x00E1, 0x00E2, 0x0103, 0x00E4, 0x013A, 0x0107, 0x00E7, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x011B, 0x00ED, 0x00EE, 0x010F,
    0x0111, 0x0144, 0x0148, 0x00F3, 0x00F4, 0x0151, 0x00F6, 0x00F7, 0x0159, 0x016F, 0x00FA, 0x0171, 0x00FC, 0x00FD, 0x0163, 0x02D9};

std::u32string toUtf32(const std::string& s)
{
	std::u32string out;
	for (size_t i = 0; i < s.size();)
	{
		const unsigned char c = static_cast<unsigned char>(s[i]);
		char32_t cp = 0xFFFD;
		size_t n = 1;
		if (c < 0x80)
			cp = c;
		else if ((c >> 5) == 6 && i + 1 < s.size())
			cp = char32_t(((c & 0x1F) << 6) | (s[i + 1] & 0x3F)), n = 2;
		else if ((c >> 4) == 14 && i + 2 < s.size())
			cp = char32_t(((c & 0x0F) << 12) | ((s[i + 1] & 0x3F) << 6) | (s[i + 2] & 0x3F)), n = 3;
		else if ((c >> 3) == 30 && i + 3 < s.size())
			cp = char32_t(((c & 0x07) << 18) | ((s[i + 1] & 0x3F) << 12) | ((s[i + 2] & 0x3F) << 6) | (s[i + 3] & 0x3F)), n = 4;
		out.push_back(cp);
		i += n;
	}
	return out;
}

void appendUtf8(std::string& out, char32_t cp)
{
	if (cp < 0x80)
		out.push_back(char(cp));
	else if (cp < 0x800)
		out.push_back(char(0xC0 | (cp >> 6))), out.push_back(char(0x80 | (cp & 0x3F)));
	else if (cp < 0x10000)
		out.push_back(char(0xE0 | (cp >> 12))), out.push_back(char(0x80 | ((cp >> 6) & 0x3F))), out.push_back(char(0x80 | (cp & 0x3F)));
	else
		out.push_back(char(0xF0 | (cp >> 18))), out.push_back(char(0x80 | ((cp >> 12) & 0x3F))),
		    out.push_back(char(0x80 | ((cp >> 6) & 0x3F))), out.push_back(char(0x80 | (cp & 0x3F)));
}

std::string cp1250Decode(const std::string& s)
{
	std::string out;
	for (unsigned char c : s)
		appendUtf8(out, c < 0x80 ? char32_t(c) : char32_t(kCp1250[c - 0x80] ? kCp1250[c - 0x80] : 0xFFFD));
	return out;
}

// ------------------------------------------------------------------ page records
struct Page
{
	uint32_t version = 0;
	std::vector<std::string> recs;
};

bool readPage(const std::string& s, const Inflate& inflate, Page& page)
{
	if (s.size() < 16)
		return false;
	const uint32_t n = rd<uint32_t>(s, 0);
	page.version = rd<uint32_t>(s, 4);
	page.recs.clear();
	if (s.size() == 16 || n == 0)
		return n == 0;
	const std::string d = inflate(s.substr(16));
	size_t off = 0;
	while (off + 12 <= d.size())
	{
		off += 4;
		const size_t len = size_t(rd<uint32_t>(d, off + 4)) * 2;
		if (len < 8 || off + len > d.size())
			return false;
		page.recs.push_back(d.substr(off, len));
		off += len;
	}
	return page.recs.size() == n;
}

std::string writePage(uint32_t version, const std::vector<std::string>& recs, const Deflate& deflate)
{
	std::string h;
	put<uint32_t>(h, uint32_t(recs.size()));
	put<uint32_t>(h, version);
	put<uint32_t>(h, 0);
	put<uint32_t>(h, 0);
	if (recs.empty())
		return h;
	std::string body;
	size_t total = 0;
	for (const std::string& r : recs)
		total += 4 + r.size();
	body.reserve(total);
	for (const std::string& r : recs)
	{
		put<uint32_t>(body, 0);
		body += r;
	}
	const std::string z = deflate(body);
	return z.empty() ? std::string() : h + z;
}

uint32_t typeOf(const std::string& rec)
{
	return rd<uint32_t>(rec, 0) & 0xFFFF;
}

//! name of a dictionary entry: string linkage 0x56D2, id 1
std::string entryName(const std::string& e)
{
	size_t off = size_t(rd<uint32_t>(e, 8)) * 2;
	while (off + 12 <= e.size())
	{
		const size_t size = 2 * (size_t(uint8_t(e[off])) + 1);
		if (size <= 2)
			break;
		if (rd<uint16_t>(e, off + 2) == 0x56D2 && rd<uint32_t>(e, off + 4) == 1)
		{
			const uint32_t len = rd<uint32_t>(e, off + 8);
			std::string b = e.substr(off + 12, std::min<size_t>(len, e.size() - off - 12));
			if (b.size() >= 2 && uint8_t(b[0]) == 0xFF && uint8_t(b[1]) == 0xFD)
			{
				std::u16string u((b.size() - 2) / 2, u'\0');
				std::memcpy(&u[0], b.data() + 2, u.size() * 2);
				return fromUtf16(u);
			}
			return cp1250Decode(b);
		}
		off += size;
	}
	return std::string();
}

std::string stringLinkage(uint32_t id, const std::string& utf8)
{
	std::string b;
	bool ascii = true;
	for (unsigned char c : utf8)
		ascii &= c < 0x80;
	if (ascii)
		b = utf8;
	else
	{
		const std::u16string u = toUtf16(utf8);
		b = "\xFF\xFD";
		b.append(reinterpret_cast<const char*>(u.data()), u.size() * 2);
	}
	const size_t size = (12 + b.size() + 7) & ~size_t(7);
	std::string l(size, '\0');
	l[0] = char(size / 2 - 1);
	l[1] = 0x10;
	wr<uint16_t>(l, 2, 0x56D2);
	wr<uint32_t>(l, 4, id);
	wr<uint32_t>(l, 8, uint32_t(b.size()));
	std::memcpy(&l[12], b.data(), b.size());
	return l;
}

std::string readFile(const std::string& path)
{
	std::ifstream f(path, std::ios::binary);
	if (!f)
		return std::string();
	std::ostringstream s;
	s << f.rdbuf();
	return s.str();
}

// ------------------------------------------------------------------ CFB
constexpr uint32_t FREESECT = 0xFFFFFFFFu, ENDOFCHAIN = 0xFFFFFFFEu, FATSECT = 0xFFFFFFFDu, DIFSECT = 0xFFFFFFFCu,
                   NOSTREAM = 0xFFFFFFFFu;

bool nameLess(const std::u16string& a, const std::u16string& b)
{
	if (a.size() != b.size())
		return a.size() < b.size();
	for (size_t i = 0; i < a.size(); ++i)
	{
		char16_t x = a[i], y = b[i];
		if (x >= u'a' && x <= u'z')
			x = char16_t(x - 32);
		if (y >= u'a' && y <= u'z')
			y = char16_t(y - 32);
		if (x != y)
			return x < y;
	}
	return false;
}
} // namespace

// ================================================================== text helpers
std::string cp1250ToUtf8(const std::string& s)
{
	return cp1250Decode(s);
}

std::u16string toUtf16(const std::string& utf8)
{
	std::u16string out;
	for (char32_t cp : toUtf32(utf8))
	{
		if (cp >= 0x10000)
		{
			cp -= 0x10000;
			out.push_back(char16_t(0xD800 + (cp >> 10)));
			out.push_back(char16_t(0xDC00 + (cp & 0x3FF)));
		}
		else
			out.push_back(char16_t(cp));
	}
	return out;
}

std::string fromUtf16(const std::u16string& s)
{
	std::string out;
	for (size_t i = 0; i < s.size(); ++i)
	{
		char32_t cp = s[i];
		if (cp == 0)
			break;
		if (cp >= 0xD800 && cp < 0xDC00 && i + 1 < s.size())
			cp = 0x10000 + ((cp - 0xD800) << 10) + (s[++i] - 0xDC00);
		appendUtf8(out, cp);
	}
	return out;
}

bool toCp1250(const std::string& utf8, std::string& out)
{
	out.clear();
	for (char32_t cp : toUtf32(utf8))
	{
		if (cp < 0x80)
		{
			out.push_back(char(cp));
			continue;
		}
		int k = -1;
		for (int i = 0; i < 128 && k < 0; ++i)
			if (kCp1250[i] && kCp1250[i] == cp)
				k = i;
		if (k < 0)
			return false;
		out.push_back(char(0x80 + k));
	}
	return true;
}

// ================================================================== CFB
CfbNode* CfbNode::child(const std::string& asciiName) const
{
	const std::u16string n(asciiName.begin(), asciiName.end());
	for (const auto& c : children)
		if (c->name == n)
			return c.get();
	return nullptr;
}

CfbNode* CfbNode::get(const std::string& path) const
{
	const CfbNode* n = this;
	size_t start = 0;
	while (n && start <= path.size())
	{
		const size_t slash = path.find('/', start);
		const std::string part = path.substr(start, slash == std::string::npos ? std::string::npos : slash - start);
		n = n->child(part);
		if (slash == std::string::npos)
			break;
		start = slash + 1;
	}
	return const_cast<CfbNode*>(n);
}

std::unique_ptr<CfbNode> cfbRead(const std::string& b, std::string* error)
{
	auto fail = [&](const char* e) -> std::unique_ptr<CfbNode> {
		if (error)
			*error = e;
		return nullptr;
	};
	if (b.size() < 512 || std::memcmp(b.data(), "\xD0\xCF\x11\xE0\xA1\xB1\x1A\xE1", 8) != 0)
		return fail("nie je to súbor DGN V8 (OLE2)");
	const uint32_t ssz = 1u << rd<uint16_t>(b, 0x1E), msz = 1u << rd<uint16_t>(b, 0x20);
	if (ssz != 512 && ssz != 4096)
		return fail("neznáma veľkosť sektora");
	const uint32_t nFat = rd<uint32_t>(b, 0x2C), dirStart = rd<uint32_t>(b, 0x30), cutoff = rd<uint32_t>(b, 0x38);
	const uint32_t miniFatStart = rd<uint32_t>(b, 0x3C), difStart = rd<uint32_t>(b, 0x44);
	auto sector = [&](uint32_t sid) -> const char* {
		const size_t off = (size_t(sid) + 1) * ssz;
		return off + ssz <= b.size() ? b.data() + off : nullptr;
	};
	std::vector<uint32_t> fatSecs;
	for (int i = 0; i < 109 && fatSecs.size() < nFat; ++i)
		fatSecs.push_back(rd<uint32_t>(b, 0x4C + 4 * i));
	for (uint32_t d = difStart, guard = 0; fatSecs.size() < nFat && d < DIFSECT && guard < 1000000; ++guard)
	{
		const char* s = sector(d);
		if (!s)
			return fail("poškodená tabuľka DIFAT");
		for (uint32_t i = 0; i + 1 < ssz / 4 && fatSecs.size() < nFat; ++i)
			fatSecs.push_back(reinterpret_cast<const uint32_t*>(s)[i]);
		d = reinterpret_cast<const uint32_t*>(s)[ssz / 4 - 1];
	}
	std::vector<uint32_t> fat;
	for (uint32_t s : fatSecs)
	{
		const char* p = sector(s);
		if (!p)
			return fail("poškodená tabuľka FAT");
		fat.insert(fat.end(), reinterpret_cast<const uint32_t*>(p), reinterpret_cast<const uint32_t*>(p) + ssz / 4);
	}
	auto chain = [&](uint32_t start, uint64_t size) -> std::string {
		std::string out;
		for (uint32_t s = start, guard = 0; s < DIFSECT && guard <= fat.size() && (size == 0 || out.size() < size); ++guard)
		{
			const char* p = sector(s);
			if (!p)
				break;
			out.append(p, ssz);
			s = s < fat.size() ? fat[s] : ENDOFCHAIN;
		}
		if (size && out.size() > size)
			out.resize(size_t(size));
		return out;
	};
	const std::string dir = chain(dirStart, 0);
	const size_t nEnt = dir.size() / 128;
	if (!nEnt)
		return fail("chýba adresár súboru");
	struct E
	{
		std::u16string name;
		int kind;
		uint32_t left, right, child, start;
		uint64_t size;
		size_t off;
	};
	std::vector<E> ents(nEnt);
	for (size_t i = 0; i < nEnt; ++i)
	{
		const size_t o = i * 128;
		E& e = ents[i];
		const uint16_t nl = rd<uint16_t>(dir, o + 0x40);
		e.name.resize(nl >= 2 ? nl / 2 - 1 : 0);
		if (!e.name.empty())
			std::memcpy(&e.name[0], dir.data() + o, e.name.size() * 2);
		e.kind = uint8_t(dir[o + 0x42]);
		e.left = rd<uint32_t>(dir, o + 0x44), e.right = rd<uint32_t>(dir, o + 0x48), e.child = rd<uint32_t>(dir, o + 0x4C);
		e.start = rd<uint32_t>(dir, o + 0x74);
		e.size = ssz == 512 ? rd<uint32_t>(dir, o + 0x78) : rd<uint64_t>(dir, o + 0x78);
		e.off = o;
	}
	if (ents[0].kind != 5)
		return fail("chýba koreň súboru");
	const std::string mini = chain(ents[0].start, ents[0].size);
	std::vector<uint32_t> miniFat;
	{
		const std::string mf = chain(miniFatStart, 0);
		miniFat.resize(mf.size() / 4);
		if (!miniFat.empty())
			std::memcpy(miniFat.data(), mf.data(), miniFat.size() * 4);
	}
	auto stream = [&](const E& e) -> std::string {
		if (e.size >= cutoff)
			return chain(e.start, e.size);
		std::string out;
		for (uint32_t s = e.start, guard = 0; s < DIFSECT && out.size() < e.size && guard <= miniFat.size(); ++guard)
		{
			const size_t off = size_t(s) * msz;
			if (off + msz > mini.size())
				break;
			out.append(mini.data() + off, msz);
			s = s < miniFat.size() ? miniFat[s] : ENDOFCHAIN;
		}
		out.resize(std::min<size_t>(out.size(), size_t(e.size)));
		return out;
	};
	std::vector<bool> used(nEnt, false);
	std::function<std::unique_ptr<CfbNode>(size_t)> build = [&](size_t i) -> std::unique_ptr<CfbNode> {
		used[i] = true;
		const E& e = ents[i];
		auto n = std::make_unique<CfbNode>();
		n->name = e.name;
		n->kind = e.kind;
		std::memcpy(n->clsid, dir.data() + e.off + 0x50, 16);
		n->state = rd<uint32_t>(dir, e.off + 0x60);
		n->ctime = rd<uint64_t>(dir, e.off + 0x64);
		n->mtime = rd<uint64_t>(dir, e.off + 0x6C);
		if (e.kind == 2)
			n->data = stream(e);
		else
		{
			std::function<void(uint32_t)> walk = [&](uint32_t k) {
				if (k == NOSTREAM || k >= nEnt || used[k])
					return;
				walk(ents[k].left);
				if (!used[k])
					n->children.push_back(build(k));
				walk(ents[k].right);
			};
			walk(e.child);
		}
		return n;
	};
	return build(0);
}

std::string cfbWrite(const CfbNode& root)
{
	const uint32_t SEC = 512, MINI = 64, CUTOFF = 4096;
	std::vector<const CfbNode*> ents;
	std::function<void(const CfbNode*)> flat = [&](const CfbNode* n) {
		ents.push_back(n);
		for (const auto& c : n->children)
			flat(c.get());
	};
	flat(&root);
	std::map<const CfbNode*, uint32_t> idx;
	for (size_t i = 0; i < ents.size(); ++i)
		idx[ents[i]] = uint32_t(i);
	std::vector<uint32_t> left(ents.size(), NOSTREAM), right(ents.size(), NOSTREAM), child(ents.size(), NOSTREAM);
	std::vector<uint8_t> color(ents.size(), 1);
	// siblings: balanced binary tree in CFB order; the deepest level red (a valid red-black tree)
	for (const CfbNode* n : ents)
	{
		if (n->kind == 2 || n->children.empty())
			continue;
		std::vector<const CfbNode*> kids;
		for (const auto& c : n->children)
			kids.push_back(c.get());
		std::sort(kids.begin(), kids.end(), [](const CfbNode* a, const CfbNode* b) { return nameLess(a->name, b->name); });
		std::vector<int> depth(kids.size(), 0);
		std::function<int(int, int, int)> build = [&](int lo, int hi, int d) -> int {
			if (lo >= hi)
				return -1;
			const int mid = (lo + hi) / 2;
			depth[mid] = d;
			const int l = build(lo, mid, d + 1), r = build(mid + 1, hi, d + 1);
			const uint32_t me = idx[kids[mid]];
			left[me] = l < 0 ? NOSTREAM : idx[kids[l]];
			right[me] = r < 0 ? NOSTREAM : idx[kids[r]];
			return mid;
		};
		const int r = build(0, int(kids.size()), 0);
		child[idx[n]] = idx[kids[r]];
		const int maxd = *std::max_element(depth.begin(), depth.end());
		for (size_t i = 0; i < kids.size(); ++i)
			color[idx[kids[i]]] = (depth[i] == maxd && maxd > 0) ? 0 : 1;
	}
	color[0] = 1;

	std::string mini;
	std::vector<uint32_t> miniFat, start(ents.size(), ENDOFCHAIN);
	std::vector<uint64_t> size(ents.size(), 0);
	std::vector<size_t> big;
	for (size_t i = 0; i < ents.size(); ++i)
	{
		const CfbNode* n = ents[i];
		if (n->kind != 2)
			continue;
		size[i] = n->data.size();
		if (n->data.empty())
			continue;
		if (n->data.size() < CUTOFF)
		{
			const uint32_t first = uint32_t(mini.size() / MINI), cnt = uint32_t((n->data.size() + MINI - 1) / MINI);
			mini += n->data;
			mini.resize(size_t(first + cnt) * MINI, '\0');
			for (uint32_t k = 0; k < cnt; ++k)
				miniFat.push_back(k + 1 < cnt ? first + k + 1 : ENDOFCHAIN);
			start[i] = first;
		}
		else
			big.push_back(i);
	}
	auto nsec = [&](uint64_t bytes) { return uint32_t((bytes + SEC - 1) / SEC); };
	uint32_t dataSecs = 0;
	for (size_t i : big)
		dataSecs += nsec(size[i]);
	const uint32_t nMini = nsec(mini.size()), nMiniFat = nsec(miniFat.size() * 4), nDir = nsec(ents.size() * 128);
	dataSecs += nMini + nMiniFat + nDir;
	uint32_t nFat = 1, nDif = 0;
	for (;;)
	{
		const uint32_t total = dataSecs + nFat + nDif;
		const uint32_t needFat = (total + 127) / 128;
		const uint32_t needDif = needFat <= 109 ? 0 : (needFat - 109 + 126) / 127;
		if (needFat == nFat && needDif == nDif)
			break;
		nFat = needFat, nDif = needDif;
	}
	std::vector<uint32_t> fat(size_t(nFat) * 128, FREESECT);
	uint32_t cur = 0;
	auto chain = [&](uint32_t cnt) {
		const uint32_t s = cur;
		for (uint32_t k = 0; k < cnt; ++k)
			fat[cur + k] = k + 1 < cnt ? cur + k + 1 : ENDOFCHAIN;
		cur += cnt;
		return s;
	};
	std::string body;
	auto append = [&](const std::string& d, uint32_t secs) {
		body += d;
		body.resize(body.size() + (size_t(secs) * SEC - d.size()), '\0');
	};
	for (size_t i : big)
	{
		const uint32_t cnt = nsec(size[i]);
		start[i] = chain(cnt);
		append(ents[i]->data, cnt);
	}
	const uint32_t miniStart = nMini ? chain(nMini) : ENDOFCHAIN;
	append(mini, nMini);
	const uint32_t miniFatStart = nMiniFat ? chain(nMiniFat) : ENDOFCHAIN;
	{
		std::string mf;
		for (uint32_t v : miniFat)
			put<uint32_t>(mf, v);
		while (mf.size() < size_t(nMiniFat) * SEC)
			put<uint32_t>(mf, FREESECT);
		body += mf;
	}
	const uint32_t dirStart = chain(nDir);
	std::vector<uint32_t> fatSecs, difSecs;
	for (uint32_t k = 0; k < nFat; ++k)
		fat[cur] = FATSECT, fatSecs.push_back(cur++);
	for (uint32_t k = 0; k < nDif; ++k)
		fat[cur] = DIFSECT, difSecs.push_back(cur++);

	std::string dir;
	for (size_t i = 0; i < ents.size(); ++i)
	{
		const CfbNode* n = ents[i];
		std::string e(128, '\0');
		const size_t nl = std::min<size_t>(n->name.size(), 31);
		std::memcpy(&e[0], n->name.data(), nl * 2);
		wr<uint16_t>(e, 0x40, uint16_t((nl + 1) * 2));
		e[0x42] = char(n->kind);
		e[0x43] = char(color[i]);
		wr<uint32_t>(e, 0x44, left[i]);
		wr<uint32_t>(e, 0x48, right[i]);
		wr<uint32_t>(e, 0x4C, child[i]);
		std::memcpy(&e[0x50], n->clsid, 16);
		wr<uint32_t>(e, 0x60, n->state);
		wr<uint64_t>(e, 0x64, n->ctime);
		wr<uint64_t>(e, 0x6C, n->mtime);
		if (n->kind == 5)
			wr<uint32_t>(e, 0x74, miniStart), wr<uint64_t>(e, 0x78, mini.size());
		else if (n->kind == 2)
			wr<uint32_t>(e, 0x74, start[i]), wr<uint64_t>(e, 0x78, size[i]);
		dir += e;
	}
	while (dir.size() < size_t(nDir) * SEC)
	{
		std::string e(128, '\0');
		wr<uint32_t>(e, 0x44, NOSTREAM), wr<uint32_t>(e, 0x48, NOSTREAM), wr<uint32_t>(e, 0x4C, NOSTREAM);
		dir += e;
	}
	body += dir;
	for (uint32_t v : fat)
		put<uint32_t>(body, v);
	for (size_t k = 0; k < difSecs.size(); ++k)
	{
		for (uint32_t j = 0; j < 127; ++j)
		{
			const size_t f = 109 + k * 127 + j;
			put<uint32_t>(body, f < fatSecs.size() ? fatSecs[f] : FREESECT);
		}
		put<uint32_t>(body, k + 1 < difSecs.size() ? difSecs[k + 1] : ENDOFCHAIN);
	}

	std::string h(512, '\0');
	std::memcpy(&h[0], "\xD0\xCF\x11\xE0\xA1\xB1\x1A\xE1", 8);
	wr<uint16_t>(h, 0x18, 0x3E);
	wr<uint16_t>(h, 0x1A, 3);
	wr<uint16_t>(h, 0x1C, 0xFFFE);
	wr<uint16_t>(h, 0x1E, 9);
	wr<uint16_t>(h, 0x20, 6);
	wr<uint32_t>(h, 0x2C, nFat);
	wr<uint32_t>(h, 0x30, dirStart);
	wr<uint32_t>(h, 0x38, CUTOFF);
	wr<uint32_t>(h, 0x3C, miniFatStart);
	wr<uint32_t>(h, 0x40, nMiniFat);
	wr<uint32_t>(h, 0x44, difSecs.empty() ? ENDOFCHAIN : difSecs[0]);
	wr<uint32_t>(h, 0x48, nDif);
	for (int i = 0; i < 109; ++i)
		wr<uint32_t>(h, 0x4C + 4 * i, size_t(i) < fatSecs.size() ? fatSecs[size_t(i)] : FREESECT);
	return h + body;
}

// ================================================================== seed writer
bool SeedWriter::open(const std::string& seedPath, Deflate deflate, Inflate inflate)
{
	const std::string b = readFile(seedPath);
	if (b.empty())
		return fail("seed sa nedá prečítať: " + seedPath);
	return openBytes(b, std::move(deflate), std::move(inflate));
}

bool SeedWriter::openBytes(const std::string& seed, Deflate deflate, Inflate inflate)
{
	m_deflate = std::move(deflate);
	m_inflate = std::move(inflate);
	m_graphics.clear();
	m_levels.clear();
	m_newLevels.clear();
	m_byName.clear();
	for (int k = 0; k < 3; ++k)
		m_lo[k] = std::numeric_limits<double>::infinity(), m_hi[k] = -std::numeric_limits<double>::infinity();
	m_root = cfbRead(seed, &m_error);
	if (!m_root)
		return false;
	CfbNode* h = m_root->get("Dgn~H");
	CfbNode* mh = m_root->get("Dgn-Md/#000000/Dgn~Mh");
	CfbNode* g = m_root->get("Dgn-Md/#000000/Dgn^G");
	if (!h || !mh || !g || h->data.size() < 0x14)
		return fail("seed nie je súbor DGN V8 (chýba hlavička alebo predvolený model)");
	m_hPrefix = h->data.substr(0, 0x14);
	m_h = m_inflate(h->data.substr(0x14));
	m_mh = m_inflate(mh->data);
	if (m_h.size() < 0x138 || m_mh.size() < m_mel + 0xE8)
		return fail("hlavička seedu sa nedá rozbaliť");
	m_nextId = rd<uint64_t>(m_h, 0x128) + 1;
	const uint32_t mtype = rd<uint32_t>(m_mh, m_mel);
	if ((mtype & 0xFFFF) != 66)
		return fail("v seede chýba hlavička modelu");
	if (mtype & 0x00800000)
		return fail("predvolený model seedu je 2D – treba 3D seed");
	m_uor = rd<double>(m_mh, m_mel + 0xE0);
	for (int k = 0; k < 3; ++k)
		m_origin[k] = rd<double>(m_mh, m_mel + 0x70 + 8 * k);
	if (!(m_uor > 0))
		return fail("seed má neplatné jednotky");
	// elements already in the seed stay (all pages are merged into one)
	std::vector<std::string> names;
	for (const auto& c : g->children)
		names.push_back(fromUtf16(c->name));
	std::sort(names.begin(), names.end(), [](const std::string& a, const std::string& b) {
		return std::atoi(a.c_str() + 1) < std::atoi(b.c_str() + 1);
	});
	for (const std::string& n : names)
	{
		Page p;
		if (n.empty() || n[0] != '$' || !readPage(g->child(n)->data, m_inflate, p))
			continue;
		for (std::string& r : p.recs)
			m_graphics.push_back(std::move(r));
	}
	const auto now = std::chrono::system_clock::now().time_since_epoch();
	m_time = double(std::chrono::duration_cast<std::chrono::milliseconds>(now).count());

	// level table (type 96, table 1) and font table (type 96, table 2) in the dictionary pages
	CfbNode* nm = m_root->get("Dgn^Nm");
	if (!nm)
		return fail("v seede chýba tabuľka hladín");
	m_levelNode = nullptr;
	m_font = 0;
	bool fontFound = false;
	for (const auto& c : nm->children)
	{
		Page p;
		const std::string cn = fromUtf16(c->name);
		if (cn.empty() || cn[0] != '$' || !readPage(c->data, m_inflate, p))
			continue;
		for (size_t i = 0; i < p.recs.size(); ++i)
		{
			const std::string& r = p.recs[i];
			if (typeOf(r) != 96)
				continue;
			const uint32_t table = rd<uint32_t>(r, 0x0C), count = rd<uint32_t>(r, 0x20);
			if (table == 2 && !fontFound)
				for (size_t k = i + 1; k < p.recs.size() && k <= i + count; ++k)
					if (typeOf(p.recs[k]) == 95)
					{
						m_font = rd<uint32_t>(p.recs[k], 0x28);
						fontFound = true;
						break;
					}
			if (table != 1 || m_levelNode)
				continue;
			m_levelNode = c.get();
			m_levelPageVer = p.version;
			m_levelRecs = p.recs;
			m_levelHeader = i;
			m_levelCount = std::min<size_t>(count, p.recs.size() - i - 1);
			for (size_t k = i + 1; k <= i + m_levelCount; ++k)
			{
				const std::string& e = p.recs[k];
				Level lv;
				lv.name = entryName(e);
				lv.id = rd<uint32_t>(e, 0x20);
				lv.color = rd<uint32_t>(e, 0x48);
				m_maxLevelId = std::max(m_maxLevelId, lv.id);
				m_maxCode = std::max(m_maxCode, rd<uint32_t>(e, 0x5C));
				if (m_levelTemplate.empty() && lv.name != "Default" && e.size() >= 0x60)
					m_levelTemplate = e.substr(0, size_t(rd<uint32_t>(e, 8)) * 2);
				m_byName.emplace(lower(lv.name), lv.id);
				m_levels.push_back(lv);
			}
		}
	}
	if (!m_levelNode || m_levelTemplate.empty())
		return fail("v seede sa nenašla tabuľka hladín");
	m_error.clear();
	return true;
}

uint32_t SeedWriter::level(const std::string& name, uint32_t newLevelColor)
{
	const std::string key = lower(name);
	auto it = m_byName.find(key);
	if (it != m_byName.end())
		return it->second;
	const uint32_t id = ++m_maxLevelId, code = ++m_maxCode;
	std::string e = m_levelTemplate + stringLinkage(1, name);
	wr<uint32_t>(e, 0x04, uint32_t(e.size() / 2));
	wr<uint64_t>(e, 0x10, nextId());
	wr<double>(e, 0x18, m_time);
	wr<uint32_t>(e, 0x20, id);
	wr<uint32_t>(e, 0x48, newLevelColor);
	wr<uint32_t>(e, 0x4C, newLevelColor);
	wr<uint32_t>(e, 0x5C, code);
	m_newLevels.push_back(e);
	m_byName.emplace(key, id);
	m_levels.push_back({name, id, newLevelColor, false});
	return id;
}

P3 SeedWriter::uor(const P3& p) const
{
	return {p.x * m_uor + m_origin[0], p.y * m_uor + m_origin[1], p.z * m_uor + m_origin[2]};
}

std::string SeedWriter::header(uint32_t type, size_t size, uint32_t level, const std::vector<P3>& pts, const Symbology& s)
{
	std::string b(size, '\0');
	wr<uint32_t>(b, 0x00, 0x10C00000u | type);
	wr<uint32_t>(b, 0x04, uint32_t(size / 2));
	wr<uint32_t>(b, 0x08, uint32_t(size / 2));
	wr<uint32_t>(b, 0x0C, level);
	wr<uint64_t>(b, 0x10, nextId());
	wr<double>(b, 0x18, m_time);
	wr<uint32_t>(b, 0x28, 0x0E00); // 3D
	wr<uint32_t>(b, 0x2C, s.style);
	wr<uint32_t>(b, 0x30, s.weight);
	wr<uint32_t>(b, 0x34, s.color);
	double lo[3] = {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
	double hi[3] = {-lo[0], -lo[1], -lo[2]};
	for (const P3& p : pts)
	{
		const double c[3] = {p.x, p.y, p.z};
		for (int k = 0; k < 3; ++k)
			lo[k] = std::min(lo[k], c[k]), hi[k] = std::max(hi[k], c[k]);
	}
	for (int k = 0; k < 3; ++k)
	{
		const int64_t l = int64_t(std::floor(lo[k])), u = int64_t(std::ceil(hi[k]));
		wr<int64_t>(b, 0x38 + 8 * k, l);
		wr<int64_t>(b, 0x50 + 8 * k, u - l);
		m_lo[k] = std::min(m_lo[k], double(l));
		m_hi[k] = std::max(m_hi[k], double(u));
	}
	return b;
}

void SeedWriter::line(const P3& a, const P3& b, uint32_t level, const Symbology& s)
{
	const P3 ua = uor(a), ub = uor(b);
	std::string e = header(3, 0x98, level, {ua, ub}, s);
	const double v[6] = {ua.x, ua.y, ua.z, ub.x, ub.y, ub.z};
	for (int k = 0; k < 6; ++k)
		wr<double>(e, 0x68 + 8 * k, v[k]);
	m_graphics.push_back(std::move(e));
}

void SeedWriter::polyline(std::vector<P3> pts, bool closed, uint32_t level, const Symbology& s)
{
	// drop consecutive duplicates
	std::vector<P3> q;
	for (const P3& p : pts)
		if (q.empty() || p.x != q.back().x || p.y != q.back().y || p.z != q.back().z)
			q.push_back(p);
	if (q.empty())
		return;
	if (q.size() == 1)
		return point(q[0], level, s);
	const size_t kMax = 5000;
	auto emit = [&](uint32_t type, const std::vector<P3>& v) {
		std::vector<P3> u;
		u.reserve(v.size());
		for (const P3& p : v)
			u.push_back(uor(p));
		std::string e = header(type, 0x70 + 24 * u.size(), level, u, s);
		wr<uint32_t>(e, 0x68, uint32_t(u.size()));
		for (size_t i = 0; i < u.size(); ++i)
		{
			wr<double>(e, 0x70 + 24 * i, u[i].x);
			wr<double>(e, 0x78 + 24 * i, u[i].y);
			wr<double>(e, 0x80 + 24 * i, u[i].z);
		}
		m_graphics.push_back(std::move(e));
	};
	if (closed && q.size() >= 3)
	{
		const P3 f = q.front(), l = q.back();
		if (f.x != l.x || f.y != l.y || f.z != l.z)
			q.push_back(f);
		if (q.size() <= kMax)
			return emit(6, q);
	}
	if (q.size() == 2)
		return line(q[0], q[1], level, s);
	for (size_t i = 0; i + 1 < q.size(); i += kMax - 1)
	{
		const size_t end = std::min(q.size(), i + kMax);
		const std::vector<P3> piece(q.begin() + long(i), q.begin() + long(end));
		if (piece.size() == 2)
			line(piece[0], piece[1], level, s);
		else
			emit(4, piece);
	}
}

void SeedWriter::ellipse(const P3& c, double r1, double r2, double rot, uint32_t level, const Symbology& s)
{
	const P3 uc = uor(c);
	const double a = r1 * m_uor, b = r2 * m_uor, m = std::max(a, b);
	std::string e = header(15, 0xB0, level, {{uc.x - m, uc.y - m, uc.z}, {uc.x + m, uc.y + m, uc.z}}, s);
	wr<double>(e, 0x68, a);
	wr<double>(e, 0x70, b);
	// rotation about Z as DGN stores it (w, -x, -y, -z)
	wr<double>(e, 0x78, std::cos(rot / 2));
	wr<double>(e, 0x80, 0.0);
	wr<double>(e, 0x88, 0.0);
	wr<double>(e, 0x90, -std::sin(rot / 2));
	wr<double>(e, 0x98, uc.x);
	wr<double>(e, 0xA0, uc.y);
	wr<double>(e, 0xA8, uc.z);
	m_graphics.push_back(std::move(e));
}

void SeedWriter::text(const P3& anchor, const std::string& utf8, double height, double rot, int just, uint32_t level,
                      const Symbology& s, uint32_t font)
{
	if (utf8.empty() || !(height > 0))
		return;
	std::string payload, link;
	if (toCp1250(utf8, payload))
	{
		// code page linkage 1250, as MicroStation writes it
		link = std::string("\x07\x10\xD4\x80\x00\x02\x00\x00\x00\x00\x00\x00", 12);
		put<uint32_t>(link, 1250);
	}
	else
	{
		const std::u16string u = toUtf16(utf8);
		payload = "\xFF\xFD";
		payload.append(reinterpret_cast<const char*>(u.data()), u.size() * 2);
	}
	if (payload.size() > 0xFFFF - 0xCA)
		payload.resize(0xFFFF - 0xCA);
	if (just < 0 || just > 14)
		just = 2;
	const double h = height * m_uor;
	const double len = 0.55 * h * double(toUtf32(utf8).size()); // no font metrics: estimate
	const double fx = just <= 5 ? 0.0 : (just <= 8 ? 0.5 : 1.0);
	const double fy = just % 3 == 0 ? 1.0 : (just % 3 == 1 ? 0.5 : 0.0);
	const double ca = std::cos(rot), sa = std::sin(rot);
	const P3 an = uor(anchor);
	const double sx = fx * len, sy = fy * h;
	const P3 o{an.x - (ca * sx - sa * sy), an.y - (sa * sx + ca * sy), an.z}; // lower-left of the text box
	std::vector<P3> corners;
	const double dx[4] = {0, len, 0, len}, dy[4] = {0, 0, h, h};
	for (int k = 0; k < 4; ++k)
		corners.push_back({o.x + ca * dx[k] - sa * dy[k], o.y + sa * dx[k] + ca * dy[k], o.z});
	const size_t body = (0xCA + payload.size() + 7) & ~size_t(7);
	std::string e = header(17, body + link.size(), level, corners, s);
	wr<uint32_t>(e, 0x08, uint32_t(body / 2));
	wr<uint32_t>(e, 0x68, font ? font : m_font);
	wr<uint16_t>(e, 0x6C, uint16_t(just));
	wr<uint16_t>(e, 0x6E, uint16_t(payload.size()));
	wr<double>(e, 0x70, h / 0.006); // width multiplier
	wr<double>(e, 0x78, h / 0.006); // height multiplier
	wr<double>(e, 0x80, len);
	wr<double>(e, 0x88, h);
	wr<double>(e, 0x90, std::cos(rot / 2));
	wr<double>(e, 0x98, 0.0);
	wr<double>(e, 0xA0, 0.0);
	wr<double>(e, 0xA8, -std::sin(rot / 2));
	wr<double>(e, 0xB0, o.x);
	wr<double>(e, 0xB8, o.y);
	wr<double>(e, 0xC0, o.z);
	std::memcpy(&e[0xCA], payload.data(), payload.size());
	std::memcpy(&e[body], link.data(), link.size());
	m_graphics.push_back(std::move(e));
}

std::string SeedWriter::saveBytes()
{
	if (!m_root)
		{
			fail("seed nie je otvorený");
			return std::string();
		}
	// levels
	if (!m_newLevels.empty())
	{
		std::vector<std::string> recs = m_levelRecs;
		wr<uint32_t>(recs[m_levelHeader], 0x20, uint32_t(m_levelCount + m_newLevels.size()));
		recs.insert(recs.begin() + long(m_levelHeader + 1 + m_levelCount), m_newLevels.begin(), m_newLevels.end());
		const std::string page = writePage(m_levelPageVer, recs, m_deflate);
		if (page.empty())
			{
			fail("kompresia tabuľky hladín zlyhala");
			return std::string();
		}
		m_levelNode->data = page;
	}
	// one graphic page (MicroStation does not read graphics from the following pages)
	CfbNode* g = m_root->get("Dgn-Md/#000000/Dgn^G");
	uint32_t ver = 3;
	if (CfbNode* p1 = g->child("$1"))
		ver = rd<uint32_t>(p1->data, 4) ? rd<uint32_t>(p1->data, 4) : 3;
	const std::string page = writePage(ver, m_graphics, m_deflate);
	if (page.empty())
		{
			fail("kompresia elementov zlyhala");
			return std::string();
		}
	auto node = std::make_unique<CfbNode>();
	node->name = u"$1";
	node->kind = 2;
	node->data = page;
	g->children.clear();
	g->children.push_back(std::move(node));
	// model header: extents + count of pages holding records
	std::string mh = m_mh;
	if (!m_graphics.empty() && m_lo[0] <= m_hi[0])
		for (int k = 0; k < 3; ++k)
		{
			wr<int64_t>(mh, m_mel + 0x90 + 8 * k, int64_t(m_lo[k]));
			wr<int64_t>(mh, m_mel + 0xA8 + 8 * k, int64_t(m_hi[k]));
		}
	uint32_t pages = m_graphics.empty() ? 0 : 1;
	if (CfbNode* c = m_root->get("Dgn-Md/#000000/Dgn^C"))
		for (const auto& p : c->children)
			if (!p->name.empty() && p->name[0] == u'$' && p->data.size() >= 4 && rd<uint32_t>(p->data, 0))
				++pages;
	wr<uint32_t>(mh, 0, pages);
	const std::string zmh = m_deflate(mh);
	std::string h = m_h;
	wr<uint64_t>(h, 0x128, m_nextId - 1);
	const std::string zh = m_deflate(h);
	if (zmh.empty() || zh.empty())
		{
			fail("kompresia hlavičky zlyhala");
			return std::string();
		}
	m_root->get("Dgn-Md/#000000/Dgn~Mh")->data = zmh;
	m_root->get("Dgn~H")->data = m_hPrefix + zh;
	return cfbWrite(*m_root);
}

bool SeedWriter::save(const std::string& path)
{
	const std::string b = saveBytes();
	if (b.empty())
		return false;
	std::ofstream f(path, std::ios::binary | std::ios::trunc);
	if (!f)
		return fail("súbor sa nedá zapísať: " + path);
	f.write(b.data(), std::streamsize(b.size()));
	return f.good() || fail("zápis zlyhal: " + path);
}
} // namespace dgn
} // namespace slamkit
