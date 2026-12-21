#pragma once

#include "ccStdPluginInterface.h"

//! TreeSeg V2 (preview): stems from below + tops from above, pairing, reliability score.
//! Separate DLL next to TreeSeg (V1); writes TreeID / TreeClass so the V1 editor and exports work.
class qTreeSegV2 : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qTreeSegV2" FILE "../info.json")

public:
	explicit qTreeSegV2(QObject* parent = nullptr);
	~qTreeSegV2() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doDetect();

	QAction* m_action = nullptr;
};
