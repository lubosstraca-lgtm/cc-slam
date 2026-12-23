#pragma once

#include "ccStdPluginInterface.h"

#include <vector>

class IntensityWindow;
class ccPointCloud;
struct IntensitySettings;

//! SLAM intensity: normalisation of the intensity of SLAM clouds over the scanner passes (range,
//! incidence, elevation of the beam and - from the raw data of OmniSLAM - the azimuth of the XT32 head
//! shaded by the housing), estimated from overlaps of the passes in the cloud itself
class qSlamIntensity : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamIntensity" FILE "../info.json")

public:
	explicit qSlamIntensity(QObject* parent = nullptr);
	~qSlamIntensity() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;

private:
	//! opens the window in the corner of the 3D view
	void doNormalize();
	//! the calculation; returns the text for the window (result or error)
	QString normalize(const std::vector<ccPointCloud*>& clouds, IntensitySettings s);

	QAction* m_action = nullptr;
	IntensityWindow* m_window = nullptr; //!< owned by the main window
};
