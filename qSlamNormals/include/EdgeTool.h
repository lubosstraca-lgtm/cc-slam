#pragma once

#include "EdgeCore.h"

// CloudCompare
#include <CCGeom.h>
#include <ccOverlayDialog.h>

// std
#include <memory>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class ccHObject;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;

//! Interactive tool: click a point of one plane, then of another -> their intersection as a polyline
class EdgeTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	EdgeTool(ccMainAppInterface* app, QWidget* parent);
	~EdgeTool() override;

	//! cloud to work on + its working index (built by the caller)
	void setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

private:
	void onItemPicked(ccHObject* entity, unsigned subEntityID, int x, int y, const CCVector3& P, const CCVector3d& uvw);
	void onShortcut(int key);

	edgecore::GrowParams growParams() const;
	edgecore::EdgeParams edgeParams() const;
	void resetPicks(bool keepFirst);
	void showPreview(int which, const edgecore::Plane* plane); //!< which: 0 = A, 1 = B
	void clearPreviews();
	void addEdge(const edgecore::Edge& e, const edgecore::Plane& A, const edgecore::Plane& B);
	void undoLast();
	void setInfo(const QString& text);
	void refresh();
	void loadSettings();
	void saveSettings() const;

	ccMainAppInterface* m_app;
	ccPointCloud* m_cloud = nullptr;
	std::shared_ptr<edgecore::Index> m_index;

	int m_step = 0; //!< 0 = waiting for plane A, 1 = waiting for plane B
	edgecore::Plane m_A;
	ccPointCloud* m_preview[2] = {nullptr, nullptr};

	unsigned m_groupID = 0;                       //!< results group in the DB (looked up by id: the user may delete it)
	std::vector<std::vector<unsigned>> m_edges;   //!< polyline ids of every created edge (for undo)
	int m_counter = 0;

	// UI
	QLabel* m_info = nullptr;
	QDoubleSpinBox* m_angle = nullptr;
	QDoubleSpinBox* m_dist = nullptr;
	QDoubleSpinBox* m_range = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QCheckBox* m_split = nullptr;
	QCheckBox* m_keepFirst = nullptr;
	QCheckBox* m_showPlanes = nullptr;
};
