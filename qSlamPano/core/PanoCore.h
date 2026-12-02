#pragma once
// SLAM panorámy - jadro bez CloudCompare / Qt (C++17)
//
// Stanoviská panorám z camera.csv (OmniSLAM Mapper), mapovanie ekvirektangulárnej panorámy,
// perspektívny pohľad, hĺbková mapa z mračna (zákryt čiar, meranie klikom) a premietanie čiar.
//
// Konvencia OmniSLAM (overené na LMRK1, R8 + Insta360, korelácia farieb mračna a panorámy):
//   R = Rz(rot_z) * Ry(rot_y) * Rx(rot_x)          (kamera -> svet)
//   d = R^T * (P - C)                              (smer bodu P v súradniciach kamery)
//   lon = atan2(-d.y, -d.x), lat = asin(d.z / |d|)
//   u = (0.5 - lon / 2pi) * W,  v = (0.5 - lat / pi) * H     (stred obrázka = -x kamery)

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace panocore
{
using Vec3 = std::array<double, 3>;

inline Vec3 sub(const Vec3& a, const Vec3& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vec3 add(const Vec3& a, const Vec3& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vec3 mul(const Vec3& a, double s)
{
	return {a[0] * s, a[1] * s, a[2] * s};
}
inline double dot(const Vec3& a, const Vec3& b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Vec3 cross(const Vec3& a, const Vec3& b)
{
	return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double norm(const Vec3& a);

//! stanovisko panorámy (súradnice ako v camera.csv - globálne, napr. S-JTSK)
struct Station
{
	int index = -1;         //!< číslo panorámy (stĺpec index)
	double time = 0;        //!< timestamp (µs, rovnaký ako GPS čas mračna)
	std::string file;       //!< súbor relatívne k priečinku camera.csv (napr. camera/20_pano.jpg)
	Vec3 C{0, 0, 0};        //!< stred kamery
	Vec3 rot{0, 0, 0};      //!< rot_x, rot_y, rot_z (rad)
	double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; //!< kamera -> svet, po riadkoch
};

//! R = Rz(rz) * Ry(ry) * Rx(rx), po riadkoch
void rotationZYX(double rx, double ry, double rz, double R[9]);
inline Vec3 toCamera(const double R[9], const Vec3& w) //!< R^T * w
{
	return {R[0] * w[0] + R[3] * w[1] + R[6] * w[2], R[1] * w[0] + R[4] * w[1] + R[7] * w[2], R[2] * w[0] + R[5] * w[1] + R[8] * w[2]};
}
inline Vec3 toWorld(const double R[9], const Vec3& c) //!< R * c
{
	return {R[0] * c[0] + R[1] * c[1] + R[2] * c[2], R[3] * c[0] + R[4] * c[1] + R[5] * c[2], R[6] * c[0] + R[7] * c[1] + R[8] * c[2]};
}

//! načíta obsah camera.csv (hlavička index, timestamp, file, x, y, z, rot_x, rot_y, rot_z; poradie
//! stĺpcov podľa hlavičky). false + err pri chybe. Stanoviská zoradené podľa času.
bool parseCameraCsv(const std::string& text, std::vector<Station>& out, std::string& err);

//! smer v kamere -> pixel panorámy (spojité súradnice 0..W, 0..H)
void dirToPano(const Vec3& d, double W, double H, double& u, double& v);
//! pixel panorámy -> jednotkový smer v kamere
Vec3 panoToDir(double u, double v, double W, double H);

//! perspektívny pohľad zo stanoviska: azimut (yaw, rad, od +X proti smeru hodín), sklon (pitch,
//! rad, + hore), zvislé zorné pole (rad), rozmer výstupu v pixeloch
struct View
{
	double yaw = 0, pitch = 0, fov = 1.5708;
	int w = 800, h = 600;

	Vec3 forward() const;
	Vec3 right() const;
	Vec3 up() const;
	//! smer lúča (svet, nie jednotkový) cez stred pixelu (px, py)
	Vec3 ray(double px, double py) const;
	//! svetový vektor d (od stanoviska) -> pixel; false ak je za kamerou (hĺbka < nearZ)
	bool project(const Vec3& d, double& px, double& py, double nearZ = 0.05) const;
	//! hĺbka pozdĺž osi pohľadu
	double depth(const Vec3& d) const { return dot(d, forward()); }
	//! uhol na pixel (rad) v strede obrazu
	double radPerPixel() const;
};

//! panoráma v pamäti (0xAARRGGBB po riadkoch, ako QImage::Format_RGB32)
struct PanoImage
{
	const uint32_t* px = nullptr;
	int W = 0, H = 0;
	int stride = 0; //!< v pixeloch (uint32)
};

enum class Sample
{
	Bilinear, //!< fotka (výsledok vždy nepriehľadný)
	Nearest   //!< obraz mračna (zachová alfu: 0 = bez bodu)
};

//! vykreslí perspektívny pohľad `view` zo stanoviska `st` z panorámy `img` do out (view.w x
//! view.h, stride outStride pixelov) na `threads` vláknach. maskLat (rad, v súradniciach kamery):
//! pixely pod týmto sklonom (nosič - auto, operátor) dostanú alfu 0.
void renderView(const PanoImage& img, const Station& st, const View& view, uint32_t* out, int outStride, int threads,
                Sample sample = Sample::Bilinear, double maskLat = -10.0);

//! zmenší panorámu na polovicu (priemer 2x2); out má (W/2) x (H/2)
void halve(const PanoImage& img, std::vector<uint32_t>& out, int& W2, int& H2);

// ---------------------------------------------------------------------------------------------
// Mračno: mriežkový index (XY) a hĺbková mapa zo stanoviska

//! mračno ako súvislé float xyz v lokálnych súradniciach; globálne = lokálne / scale - shift
struct CloudRef
{
	const float* xyz = nullptr;
	size_t n = 0;
	Vec3 shift{0, 0, 0};
	double scale = 1.0;
	Vec3 toGlobal(size_t i) const
	{
		const float* p = xyz + 3 * i;
		return {p[0] / scale - shift[0], p[1] / scale - shift[1], p[2] / scale - shift[2]};
	}
};

//! mriežka bodov v rovine XY (zoradené indexy podľa buniek); pri veľkom mračne berie každý k-ty bod
class GridIndex
{
public:
	//! false pri zrušení / chybe; maxPoints obmedzí počet indexovaných bodov (pamäť 4 B / bod)
	bool build(const CloudRef& cloud, size_t maxPoints, const std::function<bool(double)>& progress = {});
	bool empty() const { return m_ids.empty(); }
	size_t indexedPoints() const { return m_ids.size(); }
	size_t stride() const { return m_stride; }
	//! zavolá fn(i) pre body v bunkách, ktoré zasahujú do kruhu (cx, cy, r) - globálne súradnice
	void forEachNear(double cx, double cy, double r, const std::function<void(uint32_t)>& fn) const;
	const CloudRef& cloud() const { return m_cloud; }

private:
	CloudRef m_cloud;
	double m_minX = 0, m_minY = 0, m_cell = 1; //!< lokálne súradnice
	int m_nx = 0, m_ny = 0;
	size_t m_stride = 1;
	std::vector<uint32_t> m_start; //!< nx*ny+1
	std::vector<uint32_t> m_ids;
};

//! body mračna okolo stanoviska (do polomeru), relatívne k stanovisku; s voxelovým indexom na
//! hľadanie najbližšieho bodu (odchýlky čiar)
class LocalCloud
{
public:
	//! body do vzdialenosti radius (bez bodov bližšie ako 0.5 m - nosič); viac ako maxPoints sa riedi
	void build(const GridIndex& grid, const Vec3& C, double radius, size_t maxPoints);
	size_t size() const { return m_id.size(); }
	const Vec3& center() const { return m_C; }
	uint32_t id(size_t i) const { return m_id[i]; }
	Vec3 rel(size_t i) const { return {m_p[3 * i], m_p[3 * i + 1], m_p[3 * i + 2]}; }
	const float* relPtr(size_t i) const { return &m_p[3 * i]; }
	Vec3 global(size_t i) const { return add(m_C, rel(i)); }
	bool thinned() const { return m_thinned; }
	const GridIndex* grid() const { return m_grid; }
	//! voxely na hľadanie najbližšieho bodu (velkosť voxelu v m)
	void buildVoxels(double voxel);
	bool hasVoxels() const { return !m_keys.empty(); }
	//! vzdialenosť globálneho bodu P k najbližšiemu bodu (do maxR, inak -1); po buildVoxels
	double nearest(const Vec3& P, double maxR) const;

private:
	Vec3 m_C{0, 0, 0};
	std::vector<uint32_t> m_id;
	std::vector<float> m_p;
	bool m_thinned = false;
	const GridIndex* m_grid = nullptr;
	double m_vox = 0;
	std::vector<uint64_t> m_keys;   //!< zoradené kľúče voxelov
	std::vector<uint32_t> m_start;  //!< začiatok voxelu v m_order (+1 na konci)
	std::vector<uint32_t> m_order;  //!< lokálne indexy bodov podľa voxelov
};

//! obraz mračna zo stanoviska v projekcii panorámy (ako fotka: rovnaké otočenie kamery), s hĺbkou;
//! body sa kreslia ako štvorce podľa vzdialenosti (z-buffer), prázdne bunky majú alfu 0
struct CloudImage
{
	int W = 0, H = 0;
	std::vector<uint32_t> argb;
	std::vector<float> depth;
	//! colors[i] = 0xRRGGBB pre bod i lokálneho mračna (0xFF000000 bit = vynechať); sizeFactor:
	//! násobok veľkosti bodu (1 = bod pokryje ~2 cm)
	void build(const LocalCloud& lc, const Station& st, int W, const std::vector<uint32_t>& colors, double sizeFactor);
	PanoImage image() const { return {argb.data(), W, H, W}; }
	bool empty() const { return W == 0; }
	//! hĺbka obrazu mračna v smere d (svet, od stanoviska); < 0 ak nič
	double depthAt(const Station& st, const Vec3& d) const;
};

//! hĺbková mapa zo stanoviska vo svetovo orientovanej ekvirektangulárnej projekcii
//! (lon = atan2(dy, dx), lat = asin(dz/|d|)); v každej bunke najbližší bod
class DepthMap
{
public:
	static constexpr uint32_t None = 0xFFFFFFFFu;
	//! W x H buniek (H = W/2), body lokálneho mračna stanoviska
	void build(const LocalCloud& lc, int W);
	bool empty() const { return m_W == 0; }
	const Vec3& center() const { return m_C; }
	int width() const { return m_W; }
	int height() const { return m_H; }
	void cellOf(const Vec3& d, int& cx, int& cy) const;
	//! najbližšia hĺbka v bunke smeru d; ak je bunka prázdna, minimum v okolí do `ring` buniek;
	//! < 0 ak nič
	double depthAt(const Vec3& d, int ring = 2) const;
	//! je bod P (globálny) zakrytý mračnom? (neznáme = viditeľný; zakrytý musí byť aj 30 cm nad P,
	//! aby čiary na teréne pri šikmom pohľade neblikali)
	bool occluded(const Vec3& P) const;
	//! bod mračna v smere d (svet, od stanoviska): najprv bunka smeru, potom okolie do `ring`;
	//! vracia index bodu v mračne a jeho globálne súradnice
	bool pick(const Vec3& d, uint32_t& id, Vec3& P, int ring = 3) const;

private:
	Vec3 m_C{0, 0, 0};
	int m_W = 0, m_H = 0;
	std::vector<float> m_depth;  //!< W*H, < 0 prázdne
	std::vector<uint32_t> m_id;  //!< W*H, lokálny index bodu
	const LocalCloud* m_lc = nullptr;
};

// ---------------------------------------------------------------------------------------------
// Čiary (polyline z CloudCompare / DXF) v pohľade

//! úsek čiary rozdelený podľa zákrytu
struct VisPiece
{
	Vec3 a, b;     //!< globálne
	bool hidden;   //!< zakrytý mračnom
	int line;      //!< index čiary (farba, hrúbka)
	float dev = -2; //!< odchýlka od mračna (m); -1 = žiadny bod v dosahu, -2 = nepočítaná
};

//! rozdelí kúsky na úseky do `step` m a každému určí vzdialenosť stredu k najbližšiemu bodu mračna
//! (do maxR; lc musí mať voxely)
void deviationPieces(const std::vector<VisPiece>& in, const LocalCloud& lc, double step, double maxR, std::vector<VisPiece>& out);

//! rozdelí úseky čiar do vzdialenosti `radius` od stanoviska na kúsky (krok ~0.25° pri danej
//! vzdialenosti) a určí zákryt hĺbkovou mapou (prázdna mapa = všetko viditeľné); susedné kúsky
//! s rovnakým stavom sa spoja
void splitByVisibility(const std::vector<std::vector<Vec3>>& lines, const std::vector<char>& closed, const Vec3& C, double radius,
                       const DepthMap* depth, std::vector<VisPiece>& out);

//! orez úsečky (relatívne k stanovisku) rovinou pred kamerou; false ak je celá za kamerou
bool clipToView(const View& view, Vec3& a, Vec3& b, double nearZ = 0.05);

// ---------------------------------------------------------------------------------------------
// Navigácia

//! najbližšie stanovisko k bodu P (výška sa váži 3x - iné podlažie); -1 ak nie je
int nearestStation(const std::vector<Station>& st, const Vec3& P);
//! stanovisko v smere azimutu yaw od stanoviska cur (do 40 m, odklon do 40°); -1 ak nie je
int stationToward(const std::vector<Station>& st, int cur, double yaw, double maxDist = 40.0);

// ---------------------------------------------------------------------------------------------
// Farby

//! farba triedy ASPRS (LAS): 2 terén, 3-5 vegetácia, 6 budova, 7/18 šum, 9 voda, …
uint32_t classColor(int cls);
//! farebná škála modrá - zelená - žltá - červená (t 0..1), ako v CloudCompare
uint32_t rampColor(double t);

// ---------------------------------------------------------------------------------------------
// Rozmazanie (ŠPZ) a maska

//! obdĺžnik v priestore (4 rohy)
struct Quad
{
	Vec3 c[4];
};

//! ŠPZ z retroreflexných bodov (vysoká intenzita): zhluky (5 cm) zvislé, ploché, 0.3-0.75 x
//! 0.08-0.3 m, 0.15-1.6 m nad terénom (groundZ(x, y) = výška terénu, NaN ak neznáma);
//! obdĺžnik sa zväčší o `grow` (1.3 = +30 %)
std::vector<Quad> detectPlates(const std::vector<Vec3>& bright, const std::function<double(double, double)>& groundZ, double grow = 1.35);

//! pixeluje (mozaika) oblasť polygónu v obraze (0xAARRGGBB), blok `block` px
void pixelatePolygon(uint32_t* img, int w, int h, int stride, const std::vector<std::array<double, 2>>& poly, int block);

// ---------------------------------------------------------------------------------------------
// Súbory

//! body zo súboru (GCP): názov a tri čísla v riadku; oddeľovač ; , tab medzery, # komentár
struct NamedPoint
{
	std::string name;
	double a = 0, b = 0, z = 0;
};
std::vector<NamedPoint> parseNamedPoints(const std::string& text);
//! priradenie osí súboru k mračnu (výmena, znamienka) tak, aby body ležali najbližšie k stanoviskám
void mapToStations(std::vector<NamedPoint>& pts, const std::vector<Station>& st, std::string& how);

//! jednoduchý DXF (R12): vrstvy, body, texty, kružnice, 3D polyline
class DxfWriter
{
public:
	void layer(const std::string& name, int color);
	void point(const std::string& layer, const Vec3& p);
	void text(const std::string& layer, const Vec3& p, double height, const std::string& t);
	void circle(const std::string& layer, const Vec3& c, double r);
	void polyline(const std::string& layer, const std::vector<Vec3>& pts, bool closed, int color = 256);
	std::string str() const;

private:
	std::vector<std::pair<std::string, int>> m_layers;
	std::string m_ent;
};

constexpr double kPi = 3.14159265358979323846;
} // namespace panocore
