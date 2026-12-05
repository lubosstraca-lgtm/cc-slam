#pragma once

#include "ccStdPluginInterface.h"

class TraceV2Tool;
class ccPointCloud;

//! SLAM line tracing V2: lines (kerbs, wall feet, markings, boundaries) and drawn profiles followed
//! with an adaptive step, exact ends and every property of the cloud weighed at every station.
//! The original tracing of the vector plugin is not touched (both can be used side by side).
class qSlamTraceV2 : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamTraceV2" FILE "../info.json")

public:
	explicit qSlamTraceV2(QObject* parent = nullptr);
	~qSlamTraceV2() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	//! kind: 0 lines, 1 road marking, 2 overhead wires
	void startTool(int kind, ccPointCloud* forced = nullptr);

	QAction* m_action = nullptr;
	QAction* m_markAction = nullptr;
	QAction* m_wireAction = nullptr;
	TraceV2Tool* m_tool = nullptr;
	TraceV2Tool* m_markTool = nullptr;
	TraceV2Tool* m_wireTool = nullptr;
};
