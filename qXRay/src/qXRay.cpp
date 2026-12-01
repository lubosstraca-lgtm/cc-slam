#include "qXRay.h"
#include "SlamUi.h"
#include "XRayExport.h"
#include "ccXRayFilter.h"

#include <QAction>
#include <QIcon>
#include <QMainWindow>
#include <QTimer>

qXRay::qXRay(QObject* parent)
    : QObject(parent)
    , ccGLPluginInterface(":/CC/plugin/qXRay/info.json")
{
	// the georeferenced export also in the SLAM menu / toolbar / panel (a GL plugin has no actions
	// of its own: added once the main window exists)
	QTimer::singleShot(0, this, [this]() {
		QMainWindow* mw = slamkit::ui::mainWindow();
		if (!mw)
			return;
		auto* exportAct = new QAction(QIcon(QStringLiteral(":/CC/plugin/qXRay/images/export.png")), QString::fromUtf8("Export obrazu X-ray…"), this);
		exportAct->setToolTip(QString::fromUtf8("Pohľad zhora do GeoTIFF / PNG / JPEG s world súborom (ľubovoľná veľkosť, po blokoch)"));
		connect(exportAct, &QAction::triggered, this, []() { xrayExportGeoImage(slamkit::ui::mainWindow()); });
		slamkit::ui::addActions(nullptr, mw, QString::fromUtf8("Zobrazenie"), 70, {exportAct});
	});
}

ccGlFilter* qXRay::getFilter()
{
	return new ccXRayFilter;
}
