#pragma once

#include "ccStdPluginInterface.h"

#include <QPointer>

class PanoDock;

//! SLAM panorámy: prehliadač panorám z OmniSLAM (camera.csv) prepojený s 3D, čiary a DXF v panoráme
class qSlamPano : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamPano" FILE "../info.json")

public:
	explicit qSlamPano(QObject* parent = nullptr);
	~qSlamPano() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	PanoDock* dock();

	QAction* m_viewAction = nullptr;
	QAction* m_loadAction = nullptr;
	QPointer<PanoDock> m_dock;
};
