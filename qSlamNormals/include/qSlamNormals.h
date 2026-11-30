#pragma once

#include "ccStdPluginInterface.h"


//! SLAM normals: edge-preserving normals oriented toward the scanner via trajectory + GPS time
class qSlamNormals : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamNormals" FILE "../info.json")

public:
	explicit qSlamNormals(QObject* parent = nullptr);
	~qSlamNormals() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doCompute();

	QAction* m_action = nullptr;
};
