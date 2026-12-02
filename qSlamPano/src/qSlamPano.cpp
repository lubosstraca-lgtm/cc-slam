#include "qSlamPano.h"

#include "BuildInfo.h"
#include "CCCompat.h"
#include "PanoDock.h"
#include "SlamUi.h"

// CloudCompare
#include <ccPointCloud.h>

// Qt
#include <QAction>
#include <QFile>
#include <QMainWindow>
#include <QTimer>

#include <cstdio>
#include <cstring>

#include <type_traits>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamPano expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamPano expects packed CCVector3");

qSlamPano::qSlamPano(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamPano/info.json")
{
}

void qSlamPano::onNewSelection(const ccHObject::Container&)
{
	slamkit::ui::selectionChanged(m_app);
}

PanoDock* qSlamPano::dock()
{
	if (!m_dock && m_app && m_app->getMainWindow())
	{
		QMainWindow* mw = m_app->getMainWindow();
		m_dock = new PanoDock(m_app, mw);
		mw->addDockWidget(Qt::BottomDockWidgetArea, m_dock);
		// prvé otvorenie plávajúce a dosť veľké; neskôr sa dá zadokovať kamkoľvek
		m_dock->setFloating(true);
		m_dock->resize(1200, 720);
	}
	return m_dock;
}

QList<QAction*> qSlamPano::getActions()
{
	if (!m_viewAction)
	{
		m_viewAction = new QAction("Prehliadač panorám", this);
		m_viewAction->setToolTip("Panorámy z OmniSLAM pozdĺž trajektórie: rozhliadanie, prepojenie s 3D oknom,\n"
		                         "čiary a DXF výkresy v panoráme (so zákrytom podľa mračna), meranie klikom.\n" +
		                         slamkit::buildInfo());
		m_viewAction->setIcon(getIcon());
		connect(m_viewAction, &QAction::triggered, this, [this]() {
			PanoDock* d = dock();
			if (!d)
				return;
			d->show();
			d->raise();
			if (!d->hasStations())
				d->askLoad();
		});
		m_loadAction = new QAction("Načítať panorámy (camera.csv)…", this);
		m_loadAction->setToolTip("Stanoviská panorám: output/camera.csv z OmniSLAM Mapper");
		m_loadAction->setIcon(getIcon());
		connect(m_loadAction, &QAction::triggered, this, [this]() {
			if (PanoDock* d = dock())
				d->askLoad();
		});
	}
	// automatický test (Linux CI / vývojár): SLAMKIT_PANO_TEST="camera.csv;index;yaw;pitch;fov;out_dir",
	// voliteľne SLAMKIT_PANO_TEST_CLOUD (float x y z + uint8 r g b, globálne = lokálne - shift; shift
	// v SLAMKIT_PANO_TEST_SHIFT="sx,sy,sz") a SLAMKIT_PANO_TEST_DXF (načíta sa ako polyline)
	static bool testScheduled = false;
	if (!testScheduled && !qgetenv("SLAMKIT_PANO_TEST").isEmpty())
	{
		testScheduled = true;
		QTimer::singleShot(5000, this, [this]() {
			const QString cloudPath = QString::fromLocal8Bit(qgetenv("SLAMKIT_PANO_TEST_CLOUD"));
			if (!cloudPath.isEmpty())
			{
				const QStringList sh = QString::fromLocal8Bit(qgetenv("SLAMKIT_PANO_TEST_SHIFT")).split(',');
				QFile f(cloudPath);
				if (sh.size() == 3 && f.open(QIODevice::ReadOnly))
				{
					// záznam: float x y z, uint8 r g b (+ uint16 intenzita pri SLAMKIT_PANO_TEST_INT=1)
					const bool withInt = !qgetenv("SLAMKIT_PANO_TEST_INT").isEmpty();
					const int rec = withInt ? 17 : 15;
					const QByteArray raw = f.readAll();
					const int n = int(raw.size() / rec);
					auto* pc = new ccPointCloud("test cloud");
					pc->reserve(unsigned(n));
					pc->reserveTheRGBTable();
					std::vector<float> inten(withInt ? size_t(n) : 0);
					for (int i = 0; i < n; ++i)
					{
						float p[3];
						std::memcpy(p, raw.constData() + size_t(rec) * size_t(i), 12);
						const auto* c = reinterpret_cast<const unsigned char*>(raw.constData() + size_t(rec) * size_t(i) + 12);
						pc->addPoint(CCVector3(p[0], p[1], p[2]));
						pc->addColor(ccColor::Rgb(c[0], c[1], c[2]));
						if (withInt)
						{
							uint16_t v;
							std::memcpy(&v, raw.constData() + size_t(rec) * size_t(i) + 15, 2);
							inten[size_t(i)] = v;
						}
					}
					if (withInt)
					{
						cccompat::setScalarField(pc, "Intensity", inten);
						cccompat::setScalarFieldFn(pc, "Classification", size_t(n), [](size_t) { return 1.0; });
					}
					pc->setGlobalShift(CCVector3d(sh[0].toDouble(), sh[1].toDouble(), sh[2].toDouble()));
					pc->showColors(true);
					m_app->addToDB(pc, true, true, false, true);
					fprintf(stderr, "[Pano test] cloud %u points\n", pc->size());
				}
			}
			const QString dxf = QString::fromLocal8Bit(qgetenv("SLAMKIT_PANO_TEST_DXF"));
			if (!dxf.isEmpty())
			{
				ccHObject* o = m_app->loadFile(dxf, true);
				if (o)
				{
					ccHObject::Container pls;
					o->filterChildren(pls, true, CC_TYPES::POLY_LINE, true);
					fprintf(stderr, "[Pano test] DXF %d polylines\n", int(pls.size()));
					m_app->addToDB(o, false, true, false, true);
				}
				else
					fprintf(stderr, "[Pano test] DXF not loaded\n");
			}
			if (PanoDock* d = dock())
				d->runTest(QString::fromLocal8Bit(qgetenv("SLAMKIT_PANO_TEST")));
		});
	}

	// všetky SLAM pluginy spolu: menu „SLAM“, lišta „SLAM“, panel „SLAM“ (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Panorámy"), 65, {m_viewAction, m_loadAction});
	return {m_viewAction, m_loadAction};
}
