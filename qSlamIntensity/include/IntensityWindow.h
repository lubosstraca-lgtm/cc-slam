#pragma once
// window of the intensity normalisation in the corner of the 3D view (slamkit/cc/ToolWindow.h): it
// stays open, so the cloud can be turned and the trajectory loaded meanwhile

#include "IntensityCore.h"

#include <ccOverlayDialog.h>

#include <functional>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QScrollArea;
class QSpinBox;
namespace slamkit
{
namespace win
{
class Hint;
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit

struct IntensitySettings
{
	intnorm::Params p;
	ccPointCloud* trajectory = nullptr;
	QString intensityField;
	QString rawFolder;
	bool useRaw = false;
	bool extraFields = true;
};

class IntensityWindow : public ccOverlayDialog
{
public:
	static constexpr const char* kOutField = "Intensity_norm";

	IntensityWindow(ccMainAppInterface* app, QWidget* parent);
	void setClouds(const std::vector<ccPointCloud*>& clouds);
	//! a trajectory may have been loaded or removed since
	void refreshTrajectories();
	void stop(bool accepted) override;

	//! the calculation of the plugin: returns the text to show
	std::function<QString(const std::vector<ccPointCloud*>&, const IntensitySettings&)> run;

private:
	//! the clouds that still exist (the window does not block the DB tree)
	std::vector<ccPointCloud*> clouds() const;
	void start_();
	void refreshRaw();
	void updateInfo();
	void openSettings();
	void loadSettings(bool defaults = false);
	void saveSettings() const;
	void fitPanel();

	ccMainAppInterface* m_app;
	std::vector<unsigned> m_ids; //!< unique IDs of the clouds
	bool m_hasTime = false;
	bool m_hasRaw = false;
	QString m_result; //!< of the last run, until something is changed

	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	slamkit::win::Hint* m_cloudInfo = nullptr;
	slamkit::win::InfoBox* m_info = nullptr;
	QComboBox* m_traj = nullptr;
	QLineEdit* m_folder = nullptr;
	QLabel* m_rawStatus = nullptr;
	QPushButton* m_run = nullptr;
	// settings
	QComboBox* m_field = nullptr;
	QCheckBox* m_useAz = nullptr;
	QCheckBox* m_extra = nullptr;
	QDoubleSpinBox* m_radius = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QDoubleSpinBox* m_voxel = nullptr;
	QSpinBox* m_pairs = nullptr;
	QDoubleSpinBox* m_gain = nullptr;
	QDoubleSpinBox* m_edgeLo = nullptr;
	QDoubleSpinBox* m_edgeHi = nullptr;
};
