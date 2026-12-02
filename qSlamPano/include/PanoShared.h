#pragma once
// SLAM panorámy - spoločné pomôcky okna (formát čísel, entity pluginu, vrstvy, typy, triedy)

#include "PanoCore.h"

#include <ccHObject.h>
#include <ccPointCloud.h>

#include <QColor>
#include <QString>
#include <QStringList>

#include <cmath>

namespace panoshared
{
constexpr const char* kMeta = "SlamPano"; //!< entity pluginu (stanoviská, výsek, pasport, rozmazanie)
constexpr double kDeg = panocore::kPi / 180.0;

inline QString tag()
{
	return QStringLiteral("[SLAM panorámy] ");
}

inline QString fmt(double v, int dec = 3)
{
	return QString::number(v, 'f', dec);
}

//! azimut od +Y (sever v zobrazení S-JTSK so zápornými súradnicami), v smere hodín
inline double azimuthDeg(double yaw)
{
	double a = std::fmod(90.0 - yaw / kDeg, 360.0);
	if (a < 0)
		a += 360.0;
	return a;
}

inline CCVector3 toPC(const CCVector3d& d)
{
	return CCVector3(PointCoordinateType(d.x), PointCoordinateType(d.y), PointCoordinateType(d.z));
}

//! entita patrí pluginu (sama alebo niektorý rodič)
inline bool isOurs(const ccHObject* e)
{
	for (const ccHObject* p = e; p; p = p->getParent())
		if (p->hasMetaData(kMeta))
			return true;
	return false;
}

//! vrstvy kresby (rovnaké ako DXF export SLAM vektorizácie)
inline QStringList drawLayers()
{
	return {"LINIE", "HRANY", "OBRYS_DOLE", "OBRYS_HORE", "ZVISLE_HRANY", "OTVORY", "ZNACENIE", "VEDENIE",
	        "ZNACKY", "PROFILY", "POTRUBIA", "STLPY", "VYLOZNIKY", "PODORYS", "INE"};
}

inline QStringList defaultTypes()
{
	return {"Šachta", "Vpust", "Hydrant", "Uzáver", "Stĺp", "Dopravná značka", "Strom", "Lampa", "Kôš", "Iné"};
}

//! triedy ASPRS pre štetec (číslo na začiatku)
inline QStringList classList()
{
	return {"1 neklasifikované", "2 terén", "3 nízka vegetácia", "4 stredná vegetácia", "5 vysoká vegetácia", "6 budova",
	        "7 šum (nízky)", "9 voda", "11 cesta", "13 vodič", "15 stožiar", "17 most", "18 šum (vysoký)", "64 vlastná 64"};
}

inline QColor typeColor(const QString& type)
{
	const uint h = qHash(type);
	return QColor::fromHsv(int(h % 360), 200, 255);
}
} // namespace panoshared
