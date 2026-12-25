#pragma once
// slamkit: MicroStation DGN V8 writer built on a seed file (pure C++17, no CloudCompare / Qt).
//
// The seed (an empty V8 design file from the user's template) gives units, global origin, named levels,
// fonts and every other table; the writer appends graphic elements to the default model and new named
// levels to the level table, then rebuilds the OLE2 compound file. Layouts follow the public notes of
// cadkit (docs/dgn/FORMAT_NOTES.md, MIT/Apache); no code is taken from it. Verified in OpenBuildings
// (Dec 2026): lines, line strings, shapes, points, texts, new levels; MicroStation reads only the first
// graphic page, so every element goes into one page.
//
// zlib comes from the caller (Qt's qCompress / qUncompress in the plugins, zlib in the tests).

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace slamkit
{
namespace dgn
{
//! zlib stream <-> raw bytes; an empty result means failure
using Deflate = std::function<std::string(const std::string& raw)>;
using Inflate = std::function<std::string(const std::string& zlib)>;

constexpr uint32_t kByLevel = 0xFFFFFFFFu;      // color / weight by level
constexpr uint32_t kStyleByLevel = 0x7FFFFFFFu; // line style by level

//! OLE2 compound file (MS-CFB): read into a tree, write back as version 3
struct CfbNode
{
	std::u16string name;
	int kind = 2; // 1 storage, 2 stream, 5 root
	uint8_t clsid[16] = {};
	uint32_t state = 0;
	uint64_t ctime = 0, mtime = 0;
	std::string data;
	std::vector<std::unique_ptr<CfbNode>> children;

	CfbNode* child(const std::string& asciiName) const;
	CfbNode* get(const std::string& path) const; // "a/b/c"
};
std::unique_ptr<CfbNode> cfbRead(const std::string& bytes, std::string* error);
std::string cfbWrite(const CfbNode& root);

struct Level
{
	std::string name; // UTF-8
	uint32_t id = 0;
	uint32_t color = 0;
	bool fromSeed = true;
};

struct Symbology
{
	uint32_t color = kByLevel;
	uint32_t weight = kByLevel;
	uint32_t style = kStyleByLevel;
};

struct P3
{
	double x = 0, y = 0, z = 0;
};

class SeedWriter
{
public:
	//! loads the seed (must hold an empty 3D default model); false + error() otherwise
	bool open(const std::string& seedPath, Deflate deflate, Inflate inflate);
	bool openBytes(const std::string& seedBytes, Deflate deflate, Inflate inflate);
	const std::string& error() const { return m_error; }

	//! levels of the seed (and the ones added so far)
	const std::vector<Level>& levels() const { return m_levels; }
	//! id of the level with this name (case-insensitive); a new level (color = level color) if none
	uint32_t level(const std::string& utf8Name, uint32_t newLevelColor = 0);
	//! first font of the seed's font table (0 when it has none)
	uint32_t defaultFont() const { return m_font; }
	double uorPerMeter() const { return m_uor; }

	void line(const P3& a, const P3& b, uint32_t level, const Symbology& s = {});
	void point(const P3& p, uint32_t level, const Symbology& s = {}) { line(p, p, level, s); }
	//! open line string (split into pieces of at most 5000 vertices) or closed shape
	void polyline(std::vector<P3> pts, bool closed, uint32_t level, const Symbology& s = {});
	//! circle / ellipse in a horizontal plane (radii in meters, rotation of the primary axis in radians)
	void ellipse(const P3& center, double r1, double r2, double rotation, uint32_t level, const Symbology& s = {});
	//! text: anchor = the point of the justification; just: 0..14 (0 left-top, 1 left-middle, 2 left-bottom,
	//! 6..8 center, 12..14 right); height in meters; rotation in radians (about Z); font 0 = defaultFont()
	void text(const P3& anchor, const std::string& utf8, double height, double rotation, int just, uint32_t level,
	          const Symbology& s = {}, uint32_t font = 0);

	size_t elementCount() const { return m_graphics.size(); }
	size_t newLevelCount() const { return m_newLevels.size(); }

	bool save(const std::string& path);
	std::string saveBytes();

private:
	std::string header(uint32_t type, size_t size, uint32_t level, const std::vector<P3>& uorPts, const Symbology& s);
	P3 uor(const P3& p) const;
	uint64_t nextId() { return m_nextId++; }
	bool fail(const std::string& e)
	{
		m_error = e;
		return false;
	}

	Deflate m_deflate;
	Inflate m_inflate;
	std::string m_error;
	std::unique_ptr<CfbNode> m_root;
	std::string m_hPrefix, m_h;     // file header stream: prefix + inflated
	std::string m_mh;               // inflated model header stream
	size_t m_mel = 0x1004;          // model header element offset
	double m_uor = 1000, m_origin[3] = {0, 0, 0};
	double m_time = 0;
	uint64_t m_nextId = 1;
	uint32_t m_font = 0;
	std::vector<std::string> m_graphics;
	double m_lo[3], m_hi[3];
	// level table
	CfbNode* m_levelNode = nullptr;
	uint32_t m_levelPageVer = 0;
	std::vector<std::string> m_levelRecs;
	size_t m_levelHeader = 0, m_levelCount = 0;
	std::string m_levelTemplate;
	uint32_t m_maxLevelId = 0, m_maxCode = 0;
	std::vector<Level> m_levels;
	std::vector<std::string> m_newLevels;
	std::map<std::string, uint32_t> m_byName; // lower-case UTF-8
};

//! UTF-8 -> windows-1250 (false if a character has no cp1250 code)
bool toCp1250(const std::string& utf8, std::string& out);
//! windows-1250 -> UTF-8
std::string cp1250ToUtf8(const std::string& s);
//! UTF-8 -> UTF-16LE
std::u16string toUtf16(const std::string& utf8);
std::string fromUtf16(const std::u16string& s);
} // namespace dgn
} // namespace slamkit
