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

//! vykreslí perspektívny pohľad `view` zo stanoviska `st` z panorámy `img` do out (view.w x
//! view.h, stride outStride pixelov); bilineárne, na `threads` vláknach
void renderView(const PanoImage& img, const Station& st, const View& view, uint32_t* out, int outStride, int threads);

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

//! hĺbková mapa zo stanoviska vo svetovo orientovanej ekvirektangulárnej projekcii
//! (lon = atan2(dy, dx), lat = asin(dz/|d|)); v každej bunke najbližší bod
class DepthMap
{
public:
	static constexpr uint32_t None = 0xFFFFFFFFu;
	//! W x H buniek (H = W/2), body do vzdialenosti radius od stanoviska C
	void build(const GridIndex& grid, const Vec3& C, double radius, int W);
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
	//! vracia index bodu a jeho globálne súradnice
	bool pick(const Vec3& d, uint32_t& id, Vec3& P, int ring = 3) const;
	//! obsadené bunky (pre zobrazenie bodov): index bodu a vektor od stanoviska
	struct Cell
	{
		uint32_t id;
		float d[3];
	};
	const std::vector<Cell>& cells() const { return m_list; }

private:
	Vec3 m_C{0, 0, 0};
	int m_W = 0, m_H = 0;
	std::vector<float> m_depth;  //!< W*H, < 0 prázdne
	std::vector<uint32_t> m_id;  //!< W*H
	std::vector<Cell> m_list;
	const GridIndex* m_grid = nullptr;
};

// ---------------------------------------------------------------------------------------------
// Čiary (polyline z CloudCompare / DXF) v pohľade

//! úsek čiary rozdelený podľa zákrytu
struct VisPiece
{
	Vec3 a, b;     //!< globálne
	bool hidden;   //!< zakrytý mračnom
	int line;      //!< index čiary (farba, hrúbka)
};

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

constexpr double kPi = 3.14159265358979323846;
} // namespace panocore
