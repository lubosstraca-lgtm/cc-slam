#pragma once

#include "ccStdPluginInterface.h"

#include <QPointer>

class GcpTool;

//! SLAM check: control of SLAM clouds on ground control points (GCP)
class qSlamCheck : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamCheck" FILE "../info.json")

public:
	explicit qSlamCheck(QObject* parent = nullptr);
	~qSlamCheck() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doGcp();

	QAction* m_gcpAction = nullptr;
	QPointer<GcpTool> m_tool;
};
