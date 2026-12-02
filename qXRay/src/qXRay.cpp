#include "qXRay.h"
#include "SlamUi.h"
#include "XRayExport.h"
#include "ccXRayFilter.h"

#include <QAction>
#include <QIcon>
#include <QMainWindow>
#include <QTimer>
#include <ccGLWindowInterface.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <QApplication>
#include <cstdio>
#include <cstdlib>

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
		// automated test (Linux CI / developer): SLAMKIT_XRAY_TEST_RUN=1 + SLAMKIT_XRAY_TEST="area;res;format;path"
		// -> top orthographic view of everything, X-ray filter on (unless =nofilter), export, quit
		const QByteArray run = qgetenv("SLAMKIT_XRAY_TEST_RUN");
		if (!run.isEmpty())
			QTimer::singleShot(6000, mw, [run]() {
				// synthetic test scene in S-JTSK-like coordinates (global shift), red 1 m markers at known spots
				if (!qgetenv("SLAMKIT_XRAY_TEST_SYNTH").isEmpty())
					if (auto* app = dynamic_cast<ccMainAppInterface*>(slamkit::ui::mainWindow()))
					{
						auto* pc = new ccPointCloud("synth");
						const CCVector3d shift(403900.0, 1188000.0, -500.0); // global = local - shift
						pc->reserve(3000000);
						pc->reserveTheRGBTable();
						auto add = [&](double gx, double gy, double gz, ccColor::Rgb c) {
							pc->addPoint(CCVector3(PointCoordinateType(gx + shift.x), PointCoordinateType(gy + shift.y), PointCoordinateType(gz + shift.z)));
							pc->addColor(c);
						};
						// ground 80 x 60 m (global -403900 .. -403820, -1188000 .. -1187940), grey, random like a scan
						std::srand(5);
						auto rnd = []() { return double(std::rand()) / RAND_MAX; };
						for (int k = 0; k < 900000; ++k)
							add(-403900.0 + 80 * rnd(), -1188000.0 + 60 * rnd(), 500.0 + 0.02 * rnd(), ccColor::Rgb(110, 110, 110));
						// house walls 20 x 12 m, 3 m high, white
						for (double z = 500; z < 503; z += 0.05)
						{
							for (double x = 20; x <= 40; x += 0.03 + 0.01 * rnd())
								add(-403900.0 + x, -1188000.0 + 20, z, ccColor::Rgb(240, 240, 240)), add(-403900.0 + x, -1188000.0 + 32, z, ccColor::Rgb(240, 240, 240));
							for (double y = 20; y <= 32; y += 0.03)
								add(-403900.0 + 20, -1188000.0 + y, z, ccColor::Rgb(240, 240, 240)), add(-403900.0 + 40, -1188000.0 + y, z, ccColor::Rgb(240, 240, 240));
						}
						// red markers 1 x 1 m (centres at 5/5, 75/55, 60/10 m from the corner)
						for (const auto& m : {std::make_pair(5.0, 5.0), std::make_pair(75.0, 55.0), std::make_pair(60.0, 10.0)})
							for (double x = -0.5; x < 0.5; x += 0.02)
								for (double y = -0.5; y < 0.5; y += 0.02)
									add(-403900.0 + m.first + x, -1188000.0 + m.second + y, 500.2, ccColor::Rgb(255, 0, 0));
						pc->setGlobalShift(shift);
						pc->showColors(true);
						app->addToDB(pc, false, true, true, true);
						fprintf(stderr, "[X-ray test] synthetic cloud %u points\n", pc->size());
					}
				ccGLWindowInterface* w = xrayExportWindow();
				if (!w)
				{
					fprintf(stderr, "[X-ray test] no 3D window\n");
					qApp->exit(2);
					return;
				}
				w->setPerspectiveState(false, true);
				w->setView(CC_TOP_VIEW);
				w->zoomGlobal();
				if (run != "nofilter")
					w->setGlFilter(new ccXRayFilter);
				w->redraw();
				QTimer::singleShot(!qgetenv("SLAMKIT_XRAY_TEST_WAIT").isEmpty() ? qgetenv("SLAMKIT_XRAY_TEST_WAIT").toInt() : 3000, qApp, []() {
					xrayExportGeoImage(slamkit::ui::mainWindow());
					qApp->exit(0);
				});
			});
	});
}

ccGlFilter* qXRay::getFilter()
{
	return new ccXRayFilter;
}
