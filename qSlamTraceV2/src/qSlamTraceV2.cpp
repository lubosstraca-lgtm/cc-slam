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
		connect(m_action, &QAction::triggered, this, [this]() { startTool(false); });
		m_markAction = new QAction(QString::fromUtf8("Vodorovné značenie V2"), this);
		m_markAction->setToolTip(QString::fromUtf8("Sledovanie vodorovného dopravného značenia (plné aj prerušované čiary):\n"
		                                           " • stred a šírka čiary, obrys aj os, typ čiary (plná / prerušovaná d / m)\n"
		                                           " • čiarky prerušovanej čiary ako samostatné kusy, medzery sa preskočia\n"
		                                           " • intenzita aj farba, šev medzi prejazdmi nevadí\n") +
		                         slamkit::buildInfo());
		m_markAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamTraceV2/images/marking.png")));
		connect(m_markAction, &QAction::triggered, this, [this]() { startTool(true); });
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
				const bool mark = std::getenv("SLAMKIT_TRACEV2_TEST_TOOL") && QString(std::getenv("SLAMKIT_TRACEV2_TEST_TOOL")) == "mark";
				startTool(mark, ccHObjectCaster::ToPointCloud(clouds.front()));
				if (TraceV2Tool* t = mark ? m_markTool : m_tool)
					t->runTestScript();
			});
	}
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Vektorizácia"), 40, {m_action, m_markAction});
	return {m_action, m_markAction};
}

void qSlamTraceV2::startTool(bool marking, ccPointCloud* forced)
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
	for (TraceV2Tool* t : {m_tool, m_markTool})
		if (t && t->started())
			t->stop(true);
	TraceV2Tool*& tool = marking ? m_markTool : m_tool;
	if (!tool)
	{
		tool = new TraceV2Tool(m_app, m_app->getMainWindow(), marking ? TraceV2Tool::K_MARKING : TraceV2Tool::K_LINES);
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
