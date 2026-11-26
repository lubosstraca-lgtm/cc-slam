#pragma once

#include "ccStdPluginInterface.h"

class GhostTool;

//! Ghost filter: removes reflection ghosts (mirrors, water) from SLAM clouds using the trajectory
class qGhostFilter : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qGhostFilter" FILE "../info.json")

public:
	explicit qGhostFilter(QObject* parent = nullptr);
	~qGhostFilter() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doStart();

	QAction* m_action = nullptr;
	GhostTool* m_tool = nullptr;
};
