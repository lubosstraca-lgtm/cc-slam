#include "qSlamBrush.h"
#include "BrushTool.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "SlamUi.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccPointCloud.h>

// Qt
#include <QAction>
#include <QIcon>
#include <QMainWindow>

qSlamBrush::qSlamBrush(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamBrush/info.json")
{
}

void qSlamBrush::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud = hasCloud || (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
}

QList<QAction*> qSlamBrush::getActions()
{
	if (!m_action)
	{
		m_action = new QAction(QString::fromUtf8("Zvýrazňovač"), this);
		m_action->setToolTip(QString::fromUtf8("Jeden nástroj na kreslenie čiar: hrubo prejdi štetcom po mračne, ako fixkou po papieri.\n"
		                                       " • sám spozná obrubník, roh a hranu, vodič, rúru alebo stĺp a čiaru na ceste\n"
		                                       " • nakreslí presnú čiaru z bodov mračna, len tam, kde si prešiel štetcom\n"
		                                       " • kde nič nespozná, nenakreslí nič\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamBrush/images/icon.png")));
		connect(m_action, &QAction::triggered, this, &qSlamBrush::startTool);
	}
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_DRAW, 20, {m_action});
	return {m_action};
}

void qSlamBrush::startTool()
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	const QString tag = QString::fromUtf8("[Zvýrazňovač] ");
	if (clouds.empty())
	{
		m_app->dispToConsole(tag + QString::fromUtf8("Vyber mračno bodov"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(tag + QString::fromUtf8("Nie je otvorené 3D okno"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (m_tool && m_tool->started())
		m_tool->stop(true);
	if (!m_tool)
	{
		m_tool = new BrushTool(m_app, m_app->getMainWindow());
		connect(m_tool, &ccOverlayDialog::processFinished, this, [this](bool) {
			m_app->unregisterOverlayDialog(m_tool);
			m_app->updateUI();
		});
	}
	m_tool->setCloud(clouds.front());
	m_tool->linkWith(win);
	m_app->registerOverlayDialog(m_tool, Qt::TopRightCorner);
	if (!m_tool->start())
	{
		m_app->unregisterOverlayDialog(m_tool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}
