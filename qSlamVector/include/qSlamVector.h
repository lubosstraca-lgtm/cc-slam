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

//! SLAM vectorization: edges, shapes, rooms, openings, floor plans, line tracing, sections, spot
//! heights, pipes, plane deviations, permanent height clip and DXF export (split from SLAM normals)
class qSlamVector : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamVector" FILE "../info.json")

public:
	explicit qSlamVector(QObject* parent = nullptr);
	~qSlamVector() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	void doEdgeTool(int family);

	QAction* m_edgeAction = nullptr;  //!< Roviny a útvary
	QAction* m_lineAction = nullptr;  //!< Sledovanie línie, rezy, kóty
	QAction* m_pipeAction = nullptr;  //!< Potrubia a valce
	QAction* m_devAction = nullptr;   //!< Odchýlky od roviny
	QAction* m_clipAction = nullptr;  //!< permanent height clip
	QAction* m_shapeClipAction = nullptr; //!< clips by an outline (window with the list)
	QAction* m_dxfAction = nullptr;
	EdgeTool* m_edgeTool = nullptr;
	//! working index of the edge tool (2 cm voxels + normals), reused while the cloud does not change
	std::shared_ptr<edgecore::Index> m_edgeIndex;
	unsigned m_edgeIndexCloud = 0;
	size_t m_edgeIndexSize = 0;
	bool m_edgeIndexNormals = false;
	qint64 m_edgeIndexNormalsRev = 0; //!< "SlamNormals.Revision" of the cloud when the index was built
	bool m_edgeIndexEstimated = false; //!< normals estimated in the working index (the cloud has none)
	std::shared_ptr<const std::vector<uint32_t>> m_edgeRep; //!< working point -> cloud point
};
