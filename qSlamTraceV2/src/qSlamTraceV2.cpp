#include "qSlamTraceV2.h"
#include "TraceV2Tool.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "SlamUi.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>

// Qt
#include <QAction>
#include <QIcon>
#include <QMainWindow>
#include <QTimer>

#include <cstdlib>

namespace
{
QString kTag()
{
	return QStringLiteral("[Línie V2] ");
}
} // namespace

qSlamTraceV2::qSlamTraceV2(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamTraceV2/info.json")
{
}

void qSlamTraceV2::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud = hasCloud || (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_action)
		m_action->setEnabled(hasCloud);
	if (m_markAction)
		m_markAction->setEnabled(hasCloud);
	if (m_wireAction)
		m_wireAction->setEnabled(hasCloud);
}

QList<QAction*> qSlamTraceV2::getActions()
{
	if (!m_action)
	{
		m_action = new QAction(QString::fromUtf8("Sledovanie línií V2"), this);
		m_action->setToolTip(QString::fromUtf8("Prerobené sledovanie línií a nakreslených profilov:\n"
		                                       " • krok sa prispôsobuje (koniec čiary nájde presne aj pri kroku 1 m)\n"
		                                       " • v každom bode váži tvar, sklon povrchu, intenzitu aj farbu a ide podľa najvhodnejšej\n"
		                                       " • profil sa sleduje celý ako objekt (všetky vrcholy, aj plocha)\n"
		                                       " • pokračovanie klikom len tam, kde klik sedí s líniou\n"
		                                       "Pôvodné sledovanie (SLAM vektorizácia) ostáva bez zmeny.\n") +
		                     slamkit::buildInfo());
		m_action->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamTraceV2/images/icon.png")));
		connect(m_action, &QAction::triggered, this, [this]() { startTool(0); });
		m_markAction = new QAction(QString::fromUtf8("Vodorovné značenie V2"), this);
		m_markAction->setToolTip(QString::fromUtf8("Sledovanie vodorovného dopravného značenia (plné aj prerušované čiary):\n"
		                                           " • stred a šírka čiary, obrys aj os, typ čiary (plná / prerušovaná d / m)\n"
		                                           " • čiarky prerušovanej čiary ako samostatné kusy, medzery sa preskočia\n"
		                                           " • intenzita aj farba, šev medzi prejazdmi nevadí\n") +
		                         slamkit::buildInfo());
		m_markAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamTraceV2/images/marking.png")));
		connect(m_markAction, &QAction::triggered, this, [this]() { startTool(1); });
		m_wireAction = new QAction(QString::fromUtf8("Vedenie V2"), this);
		m_wireAction->setToolTip(QString::fromUtf8("Vzdušné a trakčné vedenie – klik na vodič, alebo všetky vodiče mračna naraz:\n"
		                                           " • vodič sa sleduje cez podpery (cik-cak troleja, zlomy, stromy, portály)\n"
		                                           " • trolej: aj nosné lano nad ním a vešiaky\n"
		                                           " • podpery: stĺpy / portály pri vodiči (päta, výška)\n"
		                                           " • polia: dĺžka, previs, najnižší bod, výška nad terénom; merania do CSV\n") +
		                         slamkit::buildInfo());
		m_wireAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamTraceV2/images/wire.png")));
		connect(m_wireAction, &QAction::triggered, this, [this]() { startTool(2); });
		// GUI test hook (Linux build): SLAMKIT_TRACEV2_TEST_RUN=1 starts the tool on the first cloud
		if (std::getenv("SLAMKIT_TRACEV2_TEST_RUN"))
			QTimer::singleShot(std::getenv("SLAMKIT_TRACEV2_TEST_WAIT") ? atoi(std::getenv("SLAMKIT_TRACEV2_TEST_WAIT")) : 4000, this, [this]() {
				if (!m_app)
					return;
				ccHObject::Container clouds;
				if (ccHObject* root = m_app->dbRootObject())
					root->filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
				if (clouds.empty())
					return;
				const QString which = std::getenv("SLAMKIT_TRACEV2_TEST_TOOL") ? QString(std::getenv("SLAMKIT_TRACEV2_TEST_TOOL")) : QString();
				const int kind = which == "mark" ? 1 : which == "wire" ? 2 : 0;
				startTool(kind, ccHObjectCaster::ToPointCloud(clouds.front()));
				if (TraceV2Tool* t = kind == 1 ? m_markTool : kind == 2 ? m_wireTool : m_tool)
					t->runTestScript();
			});
	}
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Vektorizácia"), 40, {m_action, m_markAction, m_wireAction});
	return {m_action, m_markAction, m_wireAction};
}

void qSlamTraceV2::startTool(int kind, ccPointCloud* forced)
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	if (forced)
		clouds = {forced};
	if (clouds.empty())
	{
		m_app->dispToConsole(kTag() + QString::fromUtf8("Vyber mračno bodov"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(kTag() + QString::fromUtf8("Nie je otvorené 3D okno"), ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	// one tool at a time (both take the clicks in the 3D view)
	for (TraceV2Tool* t : {m_tool, m_markTool, m_wireTool})
		if (t && t->started())
			t->stop(true);
	TraceV2Tool*& tool = kind == 1 ? m_markTool : kind == 2 ? m_wireTool : m_tool;
	if (!tool)
	{
		tool = new TraceV2Tool(m_app, m_app->getMainWindow(), kind == 1 ? TraceV2Tool::K_MARKING : kind == 2 ? TraceV2Tool::K_WIRE : TraceV2Tool::K_LINES);
		TraceV2Tool* t = tool;
		connect(t, &ccOverlayDialog::processFinished, this, [this, t](bool) {
			m_app->unregisterOverlayDialog(t);
			m_app->updateUI();
		});
	}
	tool->setCloud(clouds.front());
	tool->linkWith(win);
	m_app->registerOverlayDialog(tool, Qt::TopRightCorner);
	if (!tool->start())
	{
		m_app->unregisterOverlayDialog(tool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}
