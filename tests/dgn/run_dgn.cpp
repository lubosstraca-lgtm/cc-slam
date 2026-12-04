// DGN V8 writer (slamkit/core/DgnV8, DxfDgn): text encodings, compound file round trip (incl. DIFAT),
// DXF reading. With SLAMKIT_DGN_SEED=<seed.dgn> also a full DXF -> DGN conversion and a re-read of it.
#include "DgnV8.h"
#include "DxfDgn.h"
#include "zip.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>

using namespace slamkit::dgn;

static int failures = 0;
#define CHECK(c)                                                                                                       \
	do                                                                                                                 \
	{                                                                                                                  \
		if (!(c))                                                                                                      \
		{                                                                                                              \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);                                                    \
			++failures;                                                                                                \
		}                                                                                                              \
	} while (0)

static void testText()
{
	std::string cp;
	CHECK(toCp1250(u8"Kóta 140,25 – ľščťžýáíé ĽŠČŤŽ ôäň", cp));
	CHECK(cp == "K\xf3ta 140,25 \x96 \xbe\x9a\xe8\x9d\x9e\xfd\xe1\xed\xe9 \xbc\x8a\xc8\x8d\x8e \xf4\xe4\xf2");
	CHECK(cp1250ToUtf8(cp) == u8"Kóta 140,25 – ľščťžýáíé ĽŠČŤŽ ôäň");
	CHECK(!toCp1250(u8"日本", cp));
	CHECK(fromUtf16(toUtf16(u8"Žltý kôň 😀")) == u8"Žltý kôň 😀");
	// every cp1250 byte maps back to itself
	for (int c = 0x80; c < 0x100; ++c)
	{
		const std::string one(1, char(c)), u = cp1250ToUtf8(one);
		std::string back;
		if (u != "\xEF\xBF\xBD")
			CHECK(toCp1250(u, back) && back == one);
	}
}

static void testCfb()
{
	CfbNode root;
	root.name = u"Root Entry";
	root.kind = 5;
	std::mt19937 rng(7);
	auto blob = [&](size_t n) {
		std::string s(n, '\0');
		for (char& c : s)
			c = char(rng());
		return s;
	};
	std::vector<std::pair<std::string, std::string>> expect;
	for (int k = 0; k < 40; ++k)
	{
		auto n = std::make_unique<CfbNode>();
		const std::string name = "S" + std::to_string(k * 7 % 40);
		n->name = std::u16string(name.begin(), name.end());
		n->data = blob(k % 3 == 0 ? 5000 + 97 * k : 13 * k);
		expect.push_back({name, n->data});
		root.children.push_back(std::move(n));
	}
	auto st = std::make_unique<CfbNode>();
	st->name = u"Dgn-Md";
	st->kind = 1;
	auto big = std::make_unique<CfbNode>();
	big->name = u"$1";
	big->data = blob(9 * 1024 * 1024); // > 7 MB: FAT sectors beyond the header (DIFAT)
	const std::string bigData = big->data;
	st->children.push_back(std::move(big));
	root.children.push_back(std::move(st));
	const std::string file = cfbWrite(root);
	std::string err;
	auto back = cfbRead(file, &err);
	CHECK(back != nullptr);
	if (!back)
		return;
	for (auto& e : expect)
		CHECK(back->child(e.first) && back->child(e.first)->data == e.second);
	CHECK(back->get("Dgn-Md/$1") && back->get("Dgn-Md/$1")->data == bigData);
	const std::string again = cfbWrite(*back); // stable once in CFB order
	CHECK(cfbWrite(*cfbRead(again, &err)) == again);
}

static const char* kDxf = R"(0
SECTION
2
TABLES
0
TABLE
2
LAYER
0
LAYER
2
VRSTEVNICE
62
9
0
LAYER
2
GCP_CISLO
62
1
0
ENDTAB
0
ENDSEC
0
SECTION
2
BLOCKS
0
BLOCK
8
0
2
STROM
10
0
20
0
30
0
0
CIRCLE
8
0
10
0
20
0
30
0
40
0.5
0
ENDBLK
0
ENDSEC
0
SECTION
2
ENTITIES
0
LINE
8
HRANY
10
1
20
2
30
3
11
4
21
5
31
6
0
POLYLINE
8
VRSTEVNICE
66
1
70
8
0
VERTEX
8
VRSTEVNICE
10
0
20
0
30
140
0
VERTEX
8
VRSTEVNICE
10
10
20
0
30
140.5
0
SEQEND
0
POLYLINE
8
OBRYS
66
1
70
1
30
2.5
0
VERTEX
8
OBRYS
10
0
20
0
42
1
0
VERTEX
8
OBRYS
10
2
20
0
0
SEQEND
0
TEXT
8
GCP_CISLO
10
5
20
5
30
0
40
0.25
1
\U+013Dav\U+00FD %%c12
72
1
73
2
11
6
21
7
31
0
0
TEXT
8
GCP_CISLO
10
1
20
1
30
0
40
0.1
1
)"
                           "K\xf3ta"
                           R"(
0
INSERT
8
STROMY
2
STROM
10
100
20
200
30
10
41
2
42
2
0
POINT
8
TEREN_BODY
10
7
20
8
30
9
0
ENDSEC
0
EOF
)";

static void testDxf()
{
	DxfData d;
	std::string err;
	CHECK(parseDxf(kDxf, d, &err));
	CHECK(d.entities.size() == 7);
	if (d.entities.size() != 7)
	{
		std::printf("  entities %zu (%s)\n", d.entities.size(), err.c_str());
		return;
	}
	CHECK(d.layerColor["VRSTEVNICE"] == 9);
	const DxfEntity& line = d.entities[0];
	CHECK(line.kind == DxfEntity::Line && line.pts[1].z == 6);
	const DxfEntity& contour = d.entities[1];
	CHECK(contour.kind == DxfEntity::Poly && contour.pts.size() == 2 && contour.pts[1].z == 140.5);
	const DxfEntity& arc = d.entities[2]; // bulge 1 = half circle from (0,0) to (2,0), closed back with a straight segment
	CHECK(arc.kind == DxfEntity::Poly && arc.closed && arc.pts.size() > 10);
	double maxDist = 0;
	for (const P3& p : arc.pts)
		maxDist = std::max(maxDist, std::hypot(p.x - 1, p.y));
	CHECK(std::abs(maxDist - 1) < 1e-9 && arc.pts[0].z == 2.5);
	const DxfEntity& t1 = d.entities[3];
	CHECK(t1.kind == DxfEntity::Text && t1.text == u8"Ľavý Ø12" && t1.just == 7 && t1.pts[0].x == 6 && t1.pts[0].y == 7);
	const DxfEntity& t2 = d.entities[4];
	CHECK(t2.text == u8"Kóta" && t2.just == 2 && t2.pts[0].x == 1);
	const DxfEntity& tree = d.entities[5];
	CHECK(tree.kind == DxfEntity::Circle && tree.layer == "STROMY" && tree.radius == 1.0 && tree.pts[0].x == 100 &&
	      tree.pts[0].y == 200 && tree.pts[0].z == 10);
	CHECK(d.entities[6].kind == DxfEntity::Point);
	CHECK(d.layers().size() == 6);
}

static void testSeed(const char* seed)
{
	SeedWriter w;
	CHECK(w.open(seed, zDeflate, zInflate));
	if (!w.error().empty())
	{
		std::printf("  seed: %s\n", w.error().c_str());
		return;
	}
	const size_t seedLevels = w.levels().size();
	DxfData d;
	std::string err;
	CHECK(parseDxf(kDxf, d, &err));
	ConvertOptions o;
	o.levelOf["VRSTEVNICE"] = "vrstevnice";
	o.levelOf["GCP_CISLO"] = "body_cislo";
	o.levelOf["STROMY"] = "SLAM stromy";
	ConvertReport rep;
	dxfToDgn(d, w, o, rep);
	CHECK(rep.elements == 7);
	// HRANY, OBRYS, SLAM stromy (TEREN_BODY = the seed's teren_body: names match without case)
	CHECK(rep.newLevels.size() == 3);
	const std::string out = std::string(std::getenv("TMPDIR") ? std::getenv("TMPDIR") : "/tmp") + "/slamkit_dgn_test.dgn";
	CHECK(w.save(out));
	SeedWriter r; // re-open the output: levels and elements come back
	CHECK(r.open(out, zDeflate, zInflate));
	CHECK(r.levels().size() == seedLevels + rep.newLevels.size());
	CHECK(r.elementCount() == rep.elements);
	std::printf("  seed test: %zu elements, %zu new levels -> %s\n", rep.elements, rep.newLevels.size(), out.c_str());
}

int main()
{
	testText();
	testCfb();
	testDxf();
	if (const char* seed = std::getenv("SLAMKIT_DGN_SEED"))
		testSeed(seed);
	if (failures)
		std::printf("dgn: %d FAILED\n", failures);
	else
		std::printf("dgn: all OK\n");
	return failures ? 1 : 0;
}
