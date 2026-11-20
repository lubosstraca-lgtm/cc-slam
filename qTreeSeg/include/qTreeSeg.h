#pragma once

#include "ccStdPluginInterface.h"

//! TreeSeg plugin: individual tree segmentation of dense forest point clouds
class qTreeSeg : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qTreeSeg" FILE "../info.json")

public:
	explicit qTreeSeg(QObject* parent = nullptr);
	~qTreeSeg() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;
	void registerCommands(ccCommandLineInterface* cmd) override;

private:
	void doAction();

	QAction* m_action = nullptr;
};
