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
	void doEdgeTool(int family);
	void doGround();

	QAction* m_action = nullptr;
	QAction* m_edgeAction = nullptr;  //!< Roviny a útvary
	QAction* m_lineAction = nullptr;  //!< Sledovanie línie, rezy, kóty
	QAction* m_pipeAction = nullptr;  //!< Potrubia a valce
	QAction* m_devAction = nullptr;   //!< Odchýlky od roviny
	QAction* m_clipAction = nullptr;  //!< permanent height clip
	QAction* m_dxfAction = nullptr;
	QAction* m_groundAction = nullptr;
	EdgeTool* m_edgeTool = nullptr;
	//! working index of the edge tool (2 cm voxels + normals), reused while the cloud does not change
	std::shared_ptr<edgecore::Index> m_edgeIndex;
	unsigned m_edgeIndexCloud = 0;
	size_t m_edgeIndexSize = 0;
	bool m_edgeIndexNormals = false;
	std::shared_ptr<const std::vector<uint32_t>> m_edgeRep; //!< working point -> cloud point

};
