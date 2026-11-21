// TreeSeg - DXF (R12) export of segmentation results: crowns, stems, labels, attribute
// blocks, contours, spot heights and understory areas. Each element can be switched off.
#pragma once

#include "TreeSegCore.h"

#include <functional>
#include <string>

namespace treeseg
{

struct DxfOptions
{
	// trees
	bool crowns = true;           // crown projection, layer KORUNY
	bool crownAsCircle = false;   // false: convex hull, true: circle (equal-area radius) around the stem
	bool crownAtWidestHeight = true; // at the height of the widest part of the crown, else on terrain
	bool stemPoints = true;       // stem base point, layer KMENE
	bool dbhCircles = true;       // DBH circle at 1.3 m, layer KMENE_DBH
	bool labels = true;           // text: number, height, DBH, layer POPIS
	bool blocks = true;           // block STROM with attributes, layer STROMY
	bool stemAxis = true;         // 3D stem axis, layer KMENE_OS
	int  axisMode = 0;            // 0 polyline through the sections, 1 simplified polyline, 2 straight line base-top
	bool stemSections = true;     // stem cross-section circles, layer KMENE_REZY
	bool crownLayers = true;      // crown outlines per height interval, layer KORUNY_REZY
	bool skeleton = true;         // branches / secondary stems, layer KOSTRA
	bool qcMarkers = true;        // trees flagged by the quality control, layer QC_KONTROLA
	bool protectionZone = false;  // crown projection + distance, layer OCHRANNE_PASMO
	double protectionDist = 1.5;  // [m] (STN 83 7010: 1.5 m)
	// terrain
	bool contours = true;         // layers VRSTEVNICE / VRSTEVNICE_HLAVNE
	double contourStep = 0.5;     // [m]
	int majorEvery = 5;           // every n-th contour is a major one
	bool spotHeights = true;      // layers TEREN_BODY / TEREN_KOTY
	double spotSpacing = 5.0;     // [m]
	// understory
	bool understory = true;       // layer PODRAST
	int understoryMode = 1;       // 0 detailed outlines, 1 convex hulls of shrub areas (draped on the terrain)
	bool understoryLabels = true; // max. height of every shrub area, layer PODRAST_POPIS
	double understoryMinArea = 2.0; // [m2]
	double textHeight = 0.3;      // [m]
	bool circlesAsPolylines = true; // CloudCompare does not import DXF circles: write them as closed polylines
};

// converts coordinates of the segmented points to the output (global) system, in place
using CoordTransform = std::function<void(double& x, double& y, double& z)>;

bool writeDXF(const std::string& path, const Analysis& a, const DxfOptions& opt, const CoordTransform& toGlobal, std::string& error);

} // namespace treeseg
