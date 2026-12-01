#include "SlamClip.h"
#include "qGhostFilter.h"
#include "SlamUi.h"
#include "BuildInfo.h"
#include "GhostTool.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>

// Qt
#include <QAction>
#include <QIcon>
#include <QMainWindow>

#include <type_traits>

static_assert(std::is_same<PointCoordinateType, float>::value, "qGhostFilter expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qGhostFilter expects packed CCVector3");

qGhostFilter::qGhostFilter(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qGhostFilter/info.json")
{
}

void qGhostFilter::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qGhostFilter::getActions()
{
	if (!m_action)
	{
		m_action = new QAction("Ghosty – zrkadlá a odrazy", this);
		m_action->setToolTip("Odstráni odrazy zo zrkadiel a vodnej hladiny podľa trajektórie skenera:\n"
		                     "klikni rovinu zrkadla, v mape prechodov lúčov označ jeho obrys.\n"
		                     "Vyber mračno (s GPS časom); trajektória musí byť otvorená.\n" +
		                     slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qGhostFilter::doStart);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Ghosty (odrazy)"), 30, {m_action});
	slamclip::installToolBar(m_app, QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/clip.png")));
	return {m_action};
}

void qGhostFilter::doStart()
{
	if (!m_app)
		return;
	ccPointCloud* pc = nullptr;
	for (ccHObject* e : m_app->getSelectedEntities())
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			pc = ccHObjectCaster::ToPointCloud(e);
			break;
		}
	if (!pc || pc->size() == 0)
	{
		m_app->dispToConsole("[Ghosty] Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole("[Ghosty] Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (m_tool && m_tool->started())
		return;
	if (!m_tool)
	{
		m_tool = new GhostTool(m_app, m_app->getMainWindow());
		connect(m_tool, &ccOverlayDialog::processFinished, this, [this](bool) {
			m_app->unregisterOverlayDialog(m_tool);
			m_app->updateUI();
		});
	}
	m_tool->setCloud(pc);
	m_tool->linkWith(win);
	m_app->registerOverlayDialog(m_tool, Qt::TopRightCorner);
	if (!m_tool->start())
	{
		m_app->unregisterOverlayDialog(m_tool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}
