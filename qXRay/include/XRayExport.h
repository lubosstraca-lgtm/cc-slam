#pragma once
// X-ray: georeferenced image export of a top view, any size (rendered tile by tile)

class ccGLWindowInterface;
class QWidget;

//! the 3D view to export: the one the X-ray filter drew last, else the first visible one
ccGLWindowInterface* xrayExportWindow();
//! dialog + export (current view / selected objects / all clouds) to GeoTIFF, PNG, JPEG or PNG tiles
void xrayExportGeoImage(QWidget* parent);
