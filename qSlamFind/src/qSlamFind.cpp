#include "qSlamFind.h"
#include "FindTool.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "SlamUi.h"

#include <ccGLWindowInterface.h>

#include <QAction>
#include <QMainWindow>

namespace
{
const char* kTag = "[Podľa vzoru] ";
}

qSlamFind::qSlamFind(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamFind/info.json")
{
}

void qSlamFind::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamFind::getActions()
{
	if (!m_action)
	{
		m_action = new QAction(QString::fromUtf8("Kreslenie podľa vzoru"), this);
		m_action->setToolTip(QString::fromUtf8("Klikni jeden objekt (poklop, stĺpik, lampu, značku, čiaru na ceste) a nájdu sa všetky\n"
		                                       "podobné v celom mračne. Po kontrole sa zakreslia do zvolenej vrstvy.\nVyber jedno mračno.\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(getIcon());
		connect(m_action, &QAction::triggered, this, &qSlamFind::run);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_DRAW, 25, {m_action});
	return {m_action};
}

void qSlamFind::run()
{
	const std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	if (clouds.size() != 1)
	{
		m_app->dispToConsole(QString::fromUtf8(kTag) + QString::fromUtf8("Vyber jedno mračno."), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(QString::fromUtf8(kTag) + QString::fromUtf8("Nie je otvorené 3D okno."), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (!m_tool)
	{
		m_tool = new FindTool(m_app, m_app->getMainWindow());
		connect(m_tool.data(), &ccOverlayDialog::processFinished, this, [this](bool) { m_app->unregisterOverlayDialog(m_tool); });
	}
	if (m_tool->started())
	{
		m_tool->setCloud(clouds.front());
		m_tool->raise();
		return;
	}
	m_tool->linkWith(win);
	if (!m_tool->setCloud(clouds.front()))
		return;
	m_app->registerOverlayDialog(m_tool, Qt::TopRightCorner);
	m_tool->start();
	m_app->updateOverlayDialogsPlacement();
}
