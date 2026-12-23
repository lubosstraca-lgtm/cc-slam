#pragma once

#include "ccStdPluginInterface.h"

#include <vector>

class NormalsWindow;
class ccPointCloud;
struct NormalsSettings;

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
	//! opens the window in the corner of the 3D view
	void doCompute();
	//! the calculation; returns the text for the window (result or error)
	QString compute(const std::vector<ccPointCloud*>& clouds, const NormalsSettings& s);

	QAction* m_action = nullptr;
	NormalsWindow* m_window = nullptr; //!< owned by the main window
};
