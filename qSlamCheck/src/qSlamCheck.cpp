#include "qSlamCheck.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "GcpTool.h"

#include <QAction>
#include <QMainWindow>
#include <QMessageBox>

qSlamCheck::qSlamCheck(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamCheck/info.json")
{
}

void qSlamCheck::onNewSelection(const ccHObject::Container& selectedEntities)
{
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		hasCloud |= (e && e->isA(CC_TYPES::POINT_CLOUD));
	if (m_gcpAction)
		m_gcpAction->setEnabled(hasCloud);
}

QList<QAction*> qSlamCheck::getActions()
{
	if (!m_gcpAction)
	{
		m_gcpAction = new QAction(QString::fromUtf8("Kontrola na GCP"), this);
		m_gcpAction->setToolTip(QString::fromUtf8("Kontrola mračna na vlícovacích bodoch: stred šachovnice / značky z intenzity,\n"
		                                          "ručné body, 1D / 2D / 3D, tolerancia, protokol.\nVyber mračno (alebo viac mračien) s intenzitou.\n") +
		                        slamkit::buildInfo());
		m_gcpAction->setIcon(getIcon());
		connect(m_gcpAction, &QAction::triggered, this, &qSlamCheck::doGcp);
	}
	return {m_gcpAction};
}

void qSlamCheck::doGcp()
{
	const std::vector<ccPointCloud*> clouds = slamkit::selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole("[SLAM kontrola] Vyber mračno.", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	if (!m_tool)
		m_tool = new GcpTool(m_app, m_app->getMainWindow());
	if (!m_tool->setClouds(clouds))
		return;
	m_tool->show();
	m_tool->raise();
}
