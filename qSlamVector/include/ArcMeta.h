#pragma once
// Polylines with arcs: CloudCompare draws them densified, the exact vertices and bulges are kept in
// the metadata "SN_arcs" (local coordinates of the polyline: "x y z bulge;...") for the DXF export
// and for joining lines.

#include "EdgeCore.h"

#include <ccPolyline.h>

#include <QString>
#include <QStringList>

#include <vector>

namespace arcmeta
{
inline QString encode(const std::vector<edgecore::ArcVertex>& v)
{
	QStringList parts;
	for (const auto& a : v)
		parts << QString("%1 %2 %3 %4").arg(a.p[0], 0, 'g', 12).arg(a.p[1], 0, 'g', 12).arg(a.p[2], 0, 'g', 12).arg(a.bulge, 0, 'g', 12);
	return parts.join(';');
}

inline bool hasArcs(const std::vector<edgecore::ArcVertex>& v)
{
	for (const auto& a : v)
		if (a.bulge != 0.0)
			return true;
	return false;
}

//! vertices with bulges of a polyline (local coordinates); plain polylines get bulge 0
inline std::vector<edgecore::ArcVertex> read(ccPolyline* pl)
{
	std::vector<edgecore::ArcVertex> out;
	if (!pl)
		return out;
	const QString s = pl->getMetaData("SN_arcs").toString();
	if (!s.isEmpty())
	{
		for (const QString& part : s.split(';', Qt::SkipEmptyParts))
		{
			const QStringList f = part.split(' ', Qt::SkipEmptyParts);
			if (f.size() != 4)
			{
				out.clear();
				break;
			}
			out.push_back({{f[0].toDouble(), f[1].toDouble(), f[2].toDouble()}, f[3].toDouble()});
		}
		if (out.size() >= 2)
			return out;
		out.clear();
	}
	for (unsigned i = 0; i < pl->size(); ++i)
	{
		const CCVector3* P = pl->getPoint(i);
		out.push_back({{P->x, P->y, P->z}, 0.0});
	}
	return out;
}
} // namespace arcmeta
