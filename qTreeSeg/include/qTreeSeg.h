#pragma once

#include "ccStdPluginInterface.h"

class TreeEditTool;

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
	void doSegmentation();
	void doExport();
	void doEdit();
	void doBatch();

	QAction* m_actSegment = nullptr;
	QAction* m_actExport = nullptr;
	QAction* m_actEdit = nullptr;
	QAction* m_actBatch = nullptr;
	TreeEditTool* m_editTool = nullptr;
};
