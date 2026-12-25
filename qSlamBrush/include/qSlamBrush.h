#pragma once

#include "ccStdPluginInterface.h"

class BrushTool;

//! The highlighter: one tool for drawing kerbs, edges, wires, pipes and painted lines by rough strokes.
class qSlamBrush : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamBrush" FILE "../info.json")

public:
	explicit qSlamBrush(QObject* parent = nullptr);
	~qSlamBrush() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void startTool();

	QAction* m_action = nullptr;
	BrushTool* m_tool = nullptr;
};
