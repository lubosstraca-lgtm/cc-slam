#pragma once

#include "ccStdPluginInterface.h"

#include <vector>

class GroundWindow;
class ModelWindow;
class ccPointCloud;
struct GroundSettings;
struct ModelSettings;

//! SLAM ground: terrain classification of SLAM point clouds (ASPRS class 2 in the field
//! Classification + HeightAboveGround), terrain model (mesh, DXF contours, LandXML TIN, ASCII grid)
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
	void registerCommands(ccCommandLineInterface* cmd) override;

private:
	//! open the windows in the corner of the 3D view
	void doClassify();
	void doModel();
	//! the calculations; they return the text for the window (result or errors)
	QString classify(const std::vector<ccPointCloud*>& clouds, const GroundSettings& s);
	QString makeModel(const std::vector<ccPointCloud*>& clouds, const ModelSettings& s);

	QAction* m_classifyAction = nullptr;
	QAction* m_modelAction = nullptr;
	GroundWindow* m_classifyWindow = nullptr; //!< owned by the main window, as the next one
	ModelWindow* m_modelWindow = nullptr;
};
