#include "DxfDgn.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <sstream>

namespace slamkit
{
namespace dgn
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Pair
{
	int code;
	std::string value;
};

std::string trim(const std::string& s)
{
	size_t a = 0, b = s.size();
	while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r'))
		++a;
	while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r'))
		--b;
	return s.substr(a, b - a);
}

double num(const std::string& s)
{
	return std::strtod(s.c_str(), nullptr);
}

bool validUtf8(const std::string& s)
{
	for (size_t i = 0; i < s.size();)
	{
		const unsigned char c = static_cast<unsigned char>(s[i]);
		size_t n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 0;
		if (!n || i + n > s.size())
			return false;
		for (size_t k = 1; k < n; ++k)
			if ((static_cast<unsigned char>(s[i + k]) >> 6) != 2)
				return false;
		i += n;
	}
	return true;
}

std::string cpToUtf8(unsigned cp)
{
	std::u16string u;
	if (cp >= 0x10000)
		u = {char16_t(0xD800 + ((cp - 0x10000) >> 10)), char16_t(0xDC00 + ((cp - 0x10000) & 0x3FF))};
	else
		u = {char16_t(cp)};
	return fromUtf16(u);
}

//! DXF text value -> UTF-8: \U+XXXX escapes, %%c / %%d / %%p, raw bytes as UTF-8 or windows-1250
std::string decodeText(const std::string& raw)
{
	std::string bytes;
	for (size_t i = 0; i < raw.size(); ++i)
	{
		if (raw[i] == '\\' && i + 6 < raw.size() && (raw[i + 1] == 'U' || raw[i + 1] == 'u') && raw[i + 2] == '+')
		{
			const std::string hex = raw.substr(i + 3, 4);
			char* end = nullptr;
			const unsigned long cp = std::strtoul(hex.c_str(), &end, 16);
			if (end && *end == '\0' && hex.size() == 4)
			{
				bytes += "\x01" + std::to_string(cp) + "\x02"; // placeholder, resolved after the byte decoding
				i += 6;
				continue;
			}
		}
		if (raw[i] == '%' && i + 2 < raw.size() && raw[i + 1] == '%')
		{
			const char c = char(raw[i + 2] | 0x20);
			const char* rep = c == 'c' ? "\x01" "216\x02" : c == 'd' ? "\x01" "176\x02" : c == 'p' ? "\x01" "177\x02" : nullptr;
			if (rep)
			{
				bytes += rep;
				i += 2;
				continue;
			}
		}
		bytes.push_back(raw[i]);
	}
	const std::string text = validUtf8(bytes) ? bytes : cp1250ToUtf8(bytes);
	std::string out;
	for (size_t i = 0; i < text.size(); ++i)
	{
		if (text[i] == '\x01')
		{
			const size_t e = text.find('\x02', i);
			if (e != std::string::npos)
			{
				out += cpToUtf8(unsigned(std::strtoul(text.substr(i + 1, e - i - 1).c_str(), nullptr, 10)));
				i = e;
				continue;
			}
		}
		out.push_back(text[i]);
	}
	return out;
}

struct Raw
{
	std::string type;
	std::vector<Pair> g;
	std::string str(int code, const std::string& def = std::string()) const
	{
		for (const Pair& p : g)
			if (p.code == code)
				return p.value;
		return def;
	}
	double d(int code, double def = 0) const
	{
		for (const Pair& p : g)
			if (p.code == code)
				return num(p.value);
		return def;
	}
	bool has(int code) const
	{
		for (const Pair& p : g)
			if (p.code == code)
				return true;
		return false;
	}
	int i(int code, int def = 0) const { return has(code) ? int(d(code)) : def; }
};

struct Xform
{
	double ox = 0, oy = 0, oz = 0, sx = 1, sy = 1, sz = 1, rot = 0, bx = 0, by = 0, bz = 0;
	std::string layer; // INSERT layer (for entities on layer 0)
	int color = 256;   // INSERT color (for ByBlock entities)
	bool identity = true;
	P3 apply(const P3& p) const
	{
		if (identity)
			return p;
		const double x = (p.x - bx) * sx, y = (p.y - by) * sy, z = (p.z - bz) * sz;
		const double c = std::cos(rot), s = std::sin(rot);
		return {ox + c * x - s * y, oy + s * x + c * y, oz + z};
	}
};

//! points of a bulged segment a->b (b excluded), arcs split every <= 5 degrees
void bulgeSegment(const P3& a, const P3& b, double bulge, std::vector<P3>& out)
{
	out.push_back(a);
	if (std::abs(bulge) < 1e-12)
		return;
	const double ang = 4 * std::atan(bulge);
	const double dx = b.x - a.x, dy = b.y - a.y, chord = std::hypot(dx, dy);
	if (chord < 1e-12)
		return;
	const double r = chord / (2 * std::sin(std::abs(ang) / 2));
	const double mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2;
	const double h = r * std::cos(std::abs(ang) / 2);
	const double nx = -dy / chord, ny = dx / chord;
	const double side = (ang > 0) == (std::abs(ang) < kPi) ? 1.0 : -1.0;
	const double cx = mx + side * nx * h, cy = my + side * ny * h;
	const double a0 = std::atan2(a.y - cy, a.x - cx);
	const int n = std::max(2, int(std::ceil(std::abs(ang) / (5 * kPi / 180))));
	for (int k = 1; k < n; ++k)
	{
		const double t = double(k) / n, an = a0 + ang * t;
		out.push_back({cx + r * std::cos(an), cy + r * std::sin(an), a.z + (b.z - a.z) * t});
	}
}

int justOf(int h72, int v73)
{
	int col = 0, row = 2;
	switch (h72)
	{
	case 1: col = 1; break;
	case 2: col = 2; break;
	case 4: col = 1, row = 1; break;
	default: col = 0;
	}
	if (h72 != 4)
		row = v73 == 3 ? 0 : v73 == 2 ? 1 : 2;
	return col * 6 + row;
}
} // namespace

std::string upperAscii(std::string s)
{
	for (char& c : s)
		if (c >= 'a' && c <= 'z')
			c = char(c - 'a' + 'A');
	return s;
}

std::vector<std::pair<std::string, size_t>> DxfData::layers() const
{
	std::vector<std::pair<std::string, size_t>> out;
	std::map<std::string, size_t> at;
	for (const DxfEntity& e : entities)
	{
		const std::string k = upperAscii(e.layer);
		auto it = at.find(k);
		if (it == at.end())
		{
			at[k] = out.size();
			out.push_back({e.layer, 1});
		}
		else
			++out[it->second].second;
	}
	return out;
}

bool readDxf(const std::string& path, DxfData& out, std::string* error)
{
	std::ifstream f(path, std::ios::binary);
	if (!f)
	{
		if (error)
			*error = "DXF sa nedá otvoriť: " + path;
		return false;
	}
	std::ostringstream s;
	s << f.rdbuf();
	return parseDxf(s.str(), out, error);
}

bool parseDxf(const std::string& text, DxfData& out, std::string* error)
{
	out = DxfData();
	// group code / value pairs
	std::vector<Pair> pairs;
	{
		std::istringstream in(text);
		std::string a, b;
		while (std::getline(in, a) && std::getline(in, b))
		{
			const std::string t = trim(a);
			if (t.empty() || !(std::isdigit(static_cast<unsigned char>(t[0])) || t[0] == '-'))
			{
				if (error)
					*error = "DXF nie je v textovom formáte (binárny DXF nie je podporovaný)";
				return false;
			}
			std::string v = b;
			if (!v.empty() && v.back() == '\r')
				v.pop_back();
			pairs.push_back({std::atoi(t.c_str()), v});
		}
	}
	// split into sections and objects
	std::map<std::string, std::vector<Raw>> blocks;
	std::vector<Raw> entities;
	std::string section;
	std::string block;
	for (size_t i = 0; i < pairs.size();)
	{
		const Pair& p = pairs[i];
		if (p.code != 0)
		{
			++i;
			continue;
		}
		Raw r;
		r.type = trim(p.value);
		++i;
		while (i < pairs.size() && pairs[i].code != 0)
			r.g.push_back({pairs[i].code, pairs[i].value}), ++i;
		if (r.type == "SECTION")
		{
			section = trim(r.str(2));
			continue;
		}
		if (r.type == "ENDSEC")
		{
			section.clear();
			continue;
		}
		if (section == "TABLES" && r.type == "LAYER")
			out.layerColor[trim(r.str(2))] = std::abs(r.i(62, 7));
		else if (section == "BLOCKS")
		{
			if (r.type == "BLOCK")
			{
				block = trim(r.str(2));
				Raw base;
				base.type = "BASE";
				base.g = r.g;
				blocks[block].push_back(base);
			}
			else if (r.type == "ENDBLK")
				block.clear();
			else if (!block.empty())
				blocks[block].push_back(r);
		}
		else if (section == "ENTITIES")
			entities.push_back(r);
	}

	// entities -> DxfEntity (blocks expanded)
	std::function<void(const std::vector<Raw>&, size_t, const std::vector<Xform>&, int)> emit;
	emit = [&](const std::vector<Raw>& list, size_t first, const std::vector<Xform>& stack, int depth) {
		auto tf = [&](P3 p) {
			for (auto it = stack.rbegin(); it != stack.rend(); ++it)
				p = it->apply(p);
			return p;
		};
		double rotSum = 0, scale = 1;
		for (const Xform& x : stack)
			rotSum += x.rot, scale *= std::abs(x.sy);
		auto layerOf = [&](const Raw& r) {
			std::string l = trim(r.str(8, "0"));
			for (auto it = stack.rbegin(); it != stack.rend(); ++it)
				if (l == "0" && !it->layer.empty())
					l = it->layer;
			return l;
		};
		auto colorOf = [&](const Raw& r) {
			int c = r.i(62, 256);
			for (auto it = stack.rbegin(); it != stack.rend(); ++it)
				if (c == 0)
					c = it->color;
			return c == 0 ? 256 : std::abs(c);
		};
		for (size_t i = first; i < list.size(); ++i)
		{
			const Raw& r = list[i];
			DxfEntity e;
			e.layer = layerOf(r);
			e.color = colorOf(r);
			const P3 p10{r.d(10), r.d(20), r.d(30)};
			if (r.type == "LINE")
			{
				e.kind = DxfEntity::Line;
				e.pts = {tf(p10), tf({r.d(11), r.d(21), r.d(31)})};
			}
			else if (r.type == "POINT")
			{
				e.kind = DxfEntity::Point;
				e.pts = {tf(p10)};
			}
			else if (r.type == "CIRCLE" || r.type == "ARC")
			{
				const double rad = r.d(40) * (stack.empty() ? 1.0 : scale);
				const P3 c = tf(p10);
				if (r.type == "CIRCLE")
				{
					e.kind = DxfEntity::Circle;
					e.pts = {c};
					e.radius = rad;
				}
				else
				{
					e.kind = DxfEntity::Poly;
					double a0 = r.d(50) * kPi / 180 + rotSum, a1 = r.d(51) * kPi / 180 + rotSum;
					while (a1 <= a0)
						a1 += 2 * kPi;
					const int n = std::max(2, int(std::ceil((a1 - a0) / (5 * kPi / 180))));
					for (int k = 0; k <= n; ++k)
					{
						const double a = a0 + (a1 - a0) * k / n;
						e.pts.push_back({c.x + rad * std::cos(a), c.y + rad * std::sin(a), c.z});
					}
				}
			}
			else if (r.type == "TEXT" || r.type == "ATTRIB")
			{
				if (r.type == "ATTRIB" && (r.i(70) & 1))
					continue; // invisible attribute
				e.kind = DxfEntity::Text;
				const int h72 = r.i(72), v73 = r.i(r.type == "TEXT" ? 73 : 74);
				const bool second = (h72 != 0 || v73 != 0) && h72 != 3 && h72 != 5 && r.has(11);
				e.pts = {tf(second ? P3{r.d(11), r.d(21), r.d(31)} : p10)};
				e.just = second ? justOf(h72, v73) : 2;
				e.height = r.d(40, 0.2) * scale;
				e.rotation = r.d(50) * kPi / 180 + rotSum;
				e.text = decodeText(r.str(1));
				if (e.text.empty())
					continue;
			}
			else if (r.type == "3DFACE" || r.type == "SOLID")
			{
				e.kind = DxfEntity::Poly;
				e.closed = true;
				for (int k = 0; k < 4; ++k)
				{
					const P3 q = tf({r.d(10 + k), r.d(20 + k), r.d(30 + k)});
					if (e.pts.empty() || q.x != e.pts.back().x || q.y != e.pts.back().y || q.z != e.pts.back().z)
						e.pts.push_back(q);
				}
			}
			else if (r.type == "LWPOLYLINE")
			{
				e.kind = DxfEntity::Poly;
				e.closed = r.i(70) & 1;
				const double z = r.d(38);
				std::vector<P3> v;
				std::vector<double> bulge;
				for (const Pair& p : r.g)
				{
					if (p.code == 10)
						v.push_back({num(p.value), 0, z}), bulge.push_back(0);
					else if (p.code == 20 && !v.empty())
						v.back().y = num(p.value);
					else if (p.code == 42 && !bulge.empty())
						bulge.back() = num(p.value);
				}
				for (size_t k = 0; k < v.size(); ++k)
				{
					if (k + 1 < v.size())
						bulgeSegment(v[k], v[k + 1], bulge[k], e.pts);
					else if (e.closed && v.size() > 1 && std::abs(bulge[k]) > 1e-12)
						bulgeSegment(v[k], v[0], bulge[k], e.pts);
					else
						e.pts.push_back(v[k]);
				}
				for (P3& q : e.pts)
					q = tf(q);
			}
			else if (r.type == "POLYLINE")
			{
				const int flags = r.i(70);
				const bool is3d = flags & 8;
				const double elev = r.d(30);
				std::vector<P3> v;
				std::vector<double> bulge;
				size_t k = i + 1;
				for (; k < list.size() && list[k].type == "VERTEX"; ++k)
				{
					const Raw& vx = list[k];
					v.push_back({vx.d(10), vx.d(20), is3d ? vx.d(30) : (vx.has(30) && vx.d(30) != 0 ? vx.d(30) : elev)});
					bulge.push_back(vx.d(42));
				}
				if (k < list.size() && list[k].type == "SEQEND")
					++k;
				i = k - 1;
				if (flags & (16 | 64))
					continue; // meshes / polyface: not used by the plugins
				e.kind = DxfEntity::Poly;
				e.closed = flags & 1;
				for (size_t j = 0; j < v.size(); ++j)
				{
					if (j + 1 < v.size())
						bulgeSegment(v[j], v[j + 1], bulge[j], e.pts);
					else if (e.closed && v.size() > 1 && std::abs(bulge[j]) > 1e-12)
						bulgeSegment(v[j], v[0], bulge[j], e.pts);
					else
						e.pts.push_back(v[j]);
				}
				for (P3& q : e.pts)
					q = tf(q);
			}
			else if (r.type == "INSERT" && depth < 8)
			{
				auto it = blocks.find(trim(r.str(2)));
				if (it == blocks.end() || it->second.empty())
					continue;
				Xform x;
				x.identity = false;
				x.ox = r.d(10), x.oy = r.d(20), x.oz = r.d(30);
				x.sx = r.d(41, 1), x.sy = r.d(42, 1), x.sz = r.d(43, 1);
				x.rot = r.d(50) * kPi / 180;
				const Raw& base = it->second.front();
				x.bx = base.d(10), x.by = base.d(20), x.bz = base.d(30);
				x.layer = e.layer;
				x.color = e.color;
				std::vector<Xform> st = stack;
				st.push_back(x);
				emit(it->second, 1, st, depth + 1);
				continue;
			}
			else
				continue;
			if (e.pts.empty())
				continue;
			out.entities.push_back(std::move(e));
		}
	};
	emit(entities, 0, {}, 0);
	return true;
}

void dxfToDgn(const DxfData& dxf, SeedWriter& w, const ConvertOptions& opt, ConvertReport& rep)
{
	std::map<std::string, uint32_t> levelId; // DXF layer (upper) -> level id
	std::map<std::string, std::string> levelName;
	auto levelFor = [&](const std::string& layer) {
		const std::string key = upperAscii(layer);
		auto it = levelId.find(key);
		if (it != levelId.end())
			return it->second;
		auto m = opt.levelOf.find(key);
		const std::string name = m != opt.levelOf.end() && !m->second.empty() ? m->second : layer;
		int aci = 7;
		for (const auto& lc : dxf.layerColor)
			if (upperAscii(lc.first) == key)
				aci = lc.second;
		const size_t before = w.newLevelCount();
		const uint32_t id = w.level(name, uint32_t(std::min(255, std::max(0, aci))));
		if (w.newLevelCount() > before)
			rep.newLevels.push_back(name);
		levelId[key] = id;
		levelName[key] = name;
		return id;
	};
	for (const DxfEntity& e : dxf.entities)
	{
		const uint32_t lv = levelFor(e.layer);
		Symbology s;
		if (opt.colorsFromDxf && e.color >= 1 && e.color <= 255)
			s.color = uint32_t(e.color);
		const size_t before = w.elementCount();
		switch (e.kind)
		{
		case DxfEntity::Line:
			if (e.pts.size() >= 2)
				w.line(e.pts[0], e.pts[1], lv, s);
			break;
		case DxfEntity::Point:
			w.point(e.pts[0], lv, s);
			break;
		case DxfEntity::Poly:
			w.polyline(e.pts, e.closed, lv, s);
			break;
		case DxfEntity::Circle:
			if (e.radius > 0)
				w.ellipse(e.pts[0], e.radius, e.radius, 0, lv, s);
			break;
		case DxfEntity::Text:
			w.text(e.pts[0], e.text, e.height > 0 ? e.height : 0.2, e.rotation, e.just, lv, s);
			break;
		}
		const size_t added = w.elementCount() - before;
		rep.elements += added;
		rep.perLevel[levelName[upperAscii(e.layer)]] += added;
	}
}
} // namespace dgn
} // namespace slamkit
