#include "qSlamPano.h"

#include "BuildInfo.h"
#include "PanoDock.h"

// Qt
#include <QAction>
#include <QMainWindow>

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
	return {m_viewAction, m_loadAction};
}
