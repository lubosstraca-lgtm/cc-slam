#include "ProfilePresets.h"

#include <cmath>

namespace edgecore
{
namespace
{
constexpr double kDeg = 3.14159265358979323846 / 180.0;

VecVertex at(double x, double y, const char* name = nullptr, int group = 0)
{
	VecVertex v;
	v.x = x, v.y = y, v.group = group;
	if (name)
		v.follow = true, v.name = name;
	return v;
}

//! a flat-bottomed rail (m): head width, head height (to where its underside meets the web), web
//! thickness, whole height, foot width
struct Rail
{
	double head, headH, web, height, foot;
};
const Rail k49E1 = {0.067, 0.0515, 0.014, 0.149, 0.125};
const Rail k60E1 = {0.072, 0.051, 0.0165, 0.172, 0.150};
const Rail kR65 = {0.075, 0.045, 0.018, 0.180, 0.150};

//! the head of a rail: its top and sides. The underside and the web are in its shadow for a scanner above
//! it, the foot mostly under ballast and clips. The origin is the middle of the top (moved by x)
void addRail(VecProfile& P, const Rail& r, double x, const char* topName)
{
	const double h = r.head / 2;
	const double under = -(r.headH - 0.4 * (h - r.web / 2)); // the lower edge of the head's side
	P.v.push_back(at(x - h, under));
	P.v.push_back(at(x - h, -0.012));
	P.v.push_back(at(x - h + 0.010, 0));
	P.v.push_back(at(x, 0, topName));
	P.v.push_back(at(x + h - 0.010, 0));
	P.v.push_back(at(x + h, -0.012));
	P.v.push_back(at(x + h, under));
	P.empty.push_back({x - h - 0.065, x - h - 0.02, -0.045, 0.04});
	P.empty.push_back({x + h + 0.02, x + h + 0.065, -0.045, 0.04});
	// nor above it and in the steel: the web with the foot looks like a head lying lower
	P.empty.push_back({x - h, x + h, 0.03, 0.13});
	P.empty.push_back({x - h + 0.022, x + h - 0.022, -0.038, -0.022});
	// the rest of the rail, to compare with the points when it is placed by hand
	for (int s : {-1, 1})
	{
		const std::array<double, 2> q[] = {{x + s * h, under}, {x + s * r.web / 2, -r.headH}, {x + s * r.web / 2, -(r.height - 0.027)}, {x + s * r.foot / 2, -(r.height - 0.011)}, {x + s * r.foot / 2, -r.height}};
		for (int k = 0; k + 1 < 5; ++k)
			P.ghost.push_back(q[k]), P.ghost.push_back(q[k + 1]);
	}
}

VecProfile rail(const Rail& r)
{
	VecProfile P;
	addRail(P, r, 0, "temeno koľajnice");
	P.partial = true;
	return P;
}

//! both rails and the axis between them; the origin on the first rail, the whole turns with the cant
VecProfile track(const Rail& r, double gauge)
{
	VecProfile P;
	const double e = gauge + r.head; // between the middles of the heads
	addRail(P, r, 0, "temeno 1. koľajnice");
	P.v.back().gap = true;
	P.v.push_back(at(e / 2, 0, "os koľaje"));
	P.v.back().gap = true;
	addRail(P, r, e, "temeno 2. koľajnice");
	P.partial = true;
	P.tiltMin = -7 * kDeg, P.tiltMax = 7 * kDeg; // cant 150 mm = 5.7 degrees
	return P;
}

//! W-beam of a guardrail, its face towards -x; x = 0 the front of the waves, y = 0 the lower edge
VecProfile beam(double height, double depth)
{
	VecProfile P;
	const double h = height, d = depth;
	P.v = {at(0.88 * d, 0, "dolná hrana zvodnice"),
	       at(0, 0.14 * h),
	       at(0, 0.27 * h),
	       at(d, 0.43 * h),
	       at(d, 0.57 * h),
	       at(0, 0.73 * h),
	       at(0, 0.80 * h, "líce zvodnice"),
	       at(0, 0.86 * h),
	       at(0.88 * d, h, "horná hrana zvodnice")};
	P.partial = true;
	P.tiltMin = -8 * kDeg, P.tiltMax = 8 * kDeg;
	return P;
}

//! concrete barrier of the New Jersey shape: 7.5 cm upright, then 55 degrees to 33 cm, then 84 degrees to
//! the top; the origin is the foot of the near face (towards -x). oneSided: upright back
VecProfile jersey(double height, double width, bool oneSided)
{
	VecProfile P;
	const double x1 = 0.255 / std::tan(55 * kDeg), x2 = x1 + (height - 0.33) / std::tan(84 * kDeg);
	P.v = {at(0, 0, "päta"), at(0, 0.075), at(x1, 0.33), at(x2, height, "horná hrana")};
	if (oneSided)
	{
		P.v.push_back(at(width, height, "zadná horná hrana", 1));
		P.v.push_back(at(width, 0, "zadná päta", 1));
	}
	else
	{
		P.v.push_back(at(width - x2, height, "druhá horná hrana", 1));
		P.v.push_back(at(width - x1, 0.33, nullptr, 1));
		P.v.push_back(at(width, 0.075, nullptr, 1));
		P.v.push_back(at(width, 0, "druhá päta", 1));
	}
	VecGroup g;
	g.name = "šírka";
	g.dxMin = -0.05, g.dxMax = 0.07;
	VecGroup ramp; // the end pieces (and those between two heights): the same body cut off lower and lower
	ramp.name = "nábeh";
	ramp.dyMin = 0.18 - height;
	P.groups = {g, ramp};
	P.cutGroup = 2;
	P.partial = true;
	P.tiltMin = -5 * kDeg, P.tiltMax = 5 * kDeg;
	return P;
}

//! a kerb between a road (-x) and a pavement: `reveal` its usual height above the road, `slope` how far
//! its top edge is set back; the height adapts between lo and hi
VecProfile kerb(double reveal, double slope, double lo, double hi, bool gutter = false)
{
	VecProfile P;
	if (gutter)
		P.v = {at(-0.40, 0), at(-0.25, 0, "okraj prídlažby")};
	else
		P.v = {at(-0.25, 0)};
	P.v.push_back(at(0, 0, "päta obrubníka"));
	P.v.push_back(at(slope, reveal, "horná hrana obrubníka", 1));
	P.v.push_back(at(0.15, reveal, nullptr, 1));
	VecGroup g;
	g.name = "výška";
	g.dyMin = lo - reveal, g.dyMax = hi - reveal;
	P.groups = {g};
	P.cutEnds = true;
	return P;
}

std::vector<ProfilePreset> make()
{
	const std::string rails = "Koľajnice", steel = "Oceľové zvodidlá", concrete = "Betónové zvodidlá (jersey)", kerbs = "Obrubníky", other = "Ostatné";
	std::vector<ProfilePreset> L;
	auto add = [&](const char* id, const std::string& group, const char* name, const char* note, VecProfile P) {
		P.name = name;
		L.push_back({id, group, name, note, std::move(P)});
	};
	const char* trackNote = "Obe koľajnice naraz a os koľaje, rozchod 1435 mm. Prevýšenie sa prispôsobí. Oba kliky daj na hlavu tej istej koľajnice.";
	add("track-49E1", rails, "Koľaj 1435 mm (49E1 / S49)", trackNote, track(k49E1, 1.435));
	add("track-60E1", rails, "Koľaj 1435 mm (60E1 / UIC60)", trackNote, track(k60E1, 1.435));
	add("rail-49E1", rails, "Koľajnica 49E1 (S49)", "Výška 149 mm, hlava 67 mm. Klikaj na hlavu koľajnice.", rail(k49E1));
	add("rail-60E1", rails, "Koľajnica 60E1 (UIC60)", "Výška 172 mm, hlava 72 mm. Klikaj na hlavu koľajnice.", rail(k60E1));
	add("rail-R65", rails, "Koľajnica R65", "Výška 180 mm, hlava 75 mm. Klikaj na hlavu koľajnice.", rail(kR65));
	add("beam-310", steel, "Zvodnica 310 mm (profil A, B)", "Výška 310 mm, hĺbka 80 mm. Bez stĺpikov. Obojstranné zvodidlo: každá strana zvlášť.", beam(0.310, 0.080));
	add("beam-350", steel, "Zvodnica NH4 350 mm", "Výška 350 mm, hĺbka 94 mm. Bez stĺpikov. Obojstranné zvodidlo: každá strana zvlášť.", beam(0.350, 0.094));
	const char* nj = "Šírka v päte 59 až 71 cm sa prispôsobí, výška tiež: pri nábehu na konci klesá až na 18 cm. Stačí, ak je v mračne jedna strana a vrch.";
	add("nj-080", concrete, "Jersey 0,80 m obojstranné", nj, jersey(0.80, 0.64, false));
	add("nj-100", concrete, "Jersey 1,00 m obojstranné", nj, jersey(1.00, 0.64, false));
	add("nj-120", concrete, "Jersey 1,20 m obojstranné", nj, jersey(1.20, 0.64, false));
	const char* nj1 = "Zvislý chrbát, šírka v päte 46 až 58 cm sa prispôsobí, výška tiež: pri nábehu na konci klesá až na 18 cm.";
	add("nj-100-1", concrete, "Jersey 1,00 m jednostranné", nj1, jersey(1.00, 0.51, true));
	add("nj-120-1", concrete, "Jersey 1,20 m jednostranné", nj1, jersey(1.20, 0.51, true));
	add("kerb-15", kerbs, "Cestný obrubník 15 cm", "Líce so skosením 3 × 15 cm. Výška 6 až 18 cm nad cestou sa prispôsobí, pri vjazde klesne až na 2 cm.", kerb(0.12, 0.024, 0.02, 0.18));
	add("kerb-low", kerbs, "Nízky (nájazdový) obrubník", "Výška 2 až 7 cm nad cestou sa prispôsobí.", kerb(0.04, 0.02, 0.02, 0.07));
	add("kerb-gutter", kerbs, "Obrubník s prídlažbou 25 cm", "Ako cestný obrubník, navyše okraj prídlažby 25 cm od päty (dopočítaný, nie meraný).", kerb(0.12, 0.024, 0.02, 0.18, true));
	{
		VecProfile P;
		P.v = {at(-0.20, 0), at(0, 0, "päta múrika"), at(0, 0.50, "horná hrana", 1), at(0.30, 0.50, "zadná horná hrana", 2)};
		VecGroup a, b;
		a.name = "výška", a.dyMin = -0.30, a.dyMax = 0.70;
		b.name = "šírka", b.dxMin = -0.15, b.dxMax = 0.20, b.dyMin = -0.30, b.dyMax = 0.70;
		P.groups = {a, b};
		add("wall", other, "Múrik, podmurovka", "Výška 20 až 120 cm a šírka 15 až 50 cm sa prispôsobia.", P);
	}
	{
		VecProfile P;
		P.v = {at(-0.285, 0, "okraj žľabu"), at(-0.17, -0.06, nullptr, 1), at(0, -0.08, "dno žľabu", 1), at(0.17, -0.06, nullptr, 1), at(0.285, 0, "druhý okraj žľabu")};
		VecGroup g;
		g.name = "hĺbka", g.dyMin = -0.08, g.dyMax = 0.03;
		P.groups = {g};
		P.tiltMin = -6 * kDeg, P.tiltMax = 6 * kDeg;
		add("channel-60", other, "Betónová žľabovka 60 cm", "Šírka 57 cm, hĺbka 5 až 16 cm sa prispôsobí.", P);
	}
	return L;
}
} // namespace

const std::vector<ProfilePreset>& profilePresets()
{
	static const std::vector<ProfilePreset> L = make();
	return L;
}

const ProfilePreset* findPreset(const std::string& id)
{
	for (const ProfilePreset& p : profilePresets())
		if (p.id == id)
			return &p;
	return nullptr;
}

} // namespace edgecore
