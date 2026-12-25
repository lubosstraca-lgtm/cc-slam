#pragma once

#include "ccStdPluginInterface.h"

#include <QPointer>

class FindTool;

//! SLAM find: search and drawing by example (one object is marked, the others like it are found)
class qSlamFind : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamFind" FILE "../info.json")

public:
	explicit qSlamFind(QObject* parent = nullptr);
	~qSlamFind() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void run();

	QAction* m_action = nullptr;
	QPointer<FindTool> m_tool;
};
