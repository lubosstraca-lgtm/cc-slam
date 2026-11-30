#pragma once

#include "ccStdPluginInterface.h"

//! SLAM ground: terrain classification of SLAM clouds (Classification = 2, HeightAboveGround), the
//! common terrain of all SLAM plugins (TreeSeg, SLAM vectorization...)
class qSlamGround : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamGround" FILE "../info.json")

public:
	explicit qSlamGround(QObject* parent = nullptr);
	~qSlamGround() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doGround();

	QAction* m_action = nullptr;
};
