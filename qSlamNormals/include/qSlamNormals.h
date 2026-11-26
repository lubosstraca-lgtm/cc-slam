#pragma once

#include "ccStdPluginInterface.h"

#include <cstdint>
#include <memory>
#include <vector>

class EdgeTool;
namespace edgecore
{
class Index;
}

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
	void doEdgeTool();
	void doGround();

	QAction* m_action = nullptr;
	QAction* m_edgeAction = nullptr;
	QAction* m_dxfAction = nullptr;
	QAction* m_groundAction = nullptr;
	EdgeTool* m_edgeTool = nullptr;
	//! working index of the edge tool (2 cm voxels + normals), reused while the cloud does not change
	std::shared_ptr<edgecore::Index> m_edgeIndex;
	unsigned m_edgeIndexCloud = 0;
	size_t m_edgeIndexSize = 0;
	std::shared_ptr<const std::vector<uint32_t>> m_edgeRep; //!< working point -> cloud point

};
