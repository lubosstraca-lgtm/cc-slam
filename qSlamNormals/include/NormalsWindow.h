#pragma once
// window of the normals in the corner of the 3D view (slamkit/cc/ToolWindow.h): trajectory, quality,
// run. It stays open, so the cloud can be turned and the trajectory loaded meanwhile

#include "RunWindow.h"
#include "SlamNormalsCore.h"

#include <QString>

#include <functional>
#include <vector>

class QCheckBox;
class QSpinBox;
class QToolButton;

//! one run: trajectory, GPS time fields, estimation, outputs
struct NormalsSettings
{
	slamnrm::Params p;
	ccPointCloud* trajectory = nullptr;
	QString cloudTime;       //!< GPS time field of the first cloud ("" = none)
	QString trajectoryTime;
	bool skipNoise = true;   //!< points of the classes 7 and 18 must not influence the others
	bool neighbours = true;  //!< a strip of the neighbouring clouds completes the border
	bool normalFields = true; //!< the normals also as scalar fields Nx, Ny, Nz
	bool reliability = true;
	bool curvature = true;
	bool viewCos = false;
};

class NormalsWindow : public slamkit::win::RunWindow
{
public:
	explicit NormalsWindow(ccMainAppInterface* app);

	//! the calculation of the plugin: returns the text to show
	std::function<QString(const std::vector<ccPointCloud*>&, const NormalsSettings&)> compute;

protected:
	void cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other) override;
	void refreshLists() override;
	void updateInfo() override;
	bool inputClosed() const override { return m_traj->closed(); }
	QString runNow(const std::vector<ccPointCloud*>& clouds) override;
	void loadSettings(bool defaults) override;
	void saveSettings() const override;

private:
	bool oldMethod() const;
	//! 0..2 = slamnrm::Quality with the voxels set now, 3 = own voxels
	int quality() const;
	void setQuality(int q);
	void fillTrajectoryFields();
	void updateMethod();
	NormalsSettings settings() const;

	slamkit::win::TrajectoryCombo* m_traj = nullptr;
	QToolButton* m_quality[4] = {nullptr, nullptr, nullptr, nullptr};
	slamkit::win::Hint* m_qualityInfo = nullptr;
	// settings
	QComboBox* m_method = nullptr;
	QDoubleSpinBox* m_cell = nullptr;
	QDoubleSpinBox* m_maxCell = nullptr;
	QDoubleSpinBox* m_noise = nullptr;
	QCheckBox* m_cyl = nullptr;
	QCheckBox* m_consensus = nullptr;
	QCheckBox* m_skipNoise = nullptr;
	QCheckBox* m_border = nullptr;
	QDoubleSpinBox* m_voxel = nullptr;
	QSpinBox* m_k = nullptr;
	QDoubleSpinBox* m_curv = nullptr;
	QSpinBox* m_cand = nullptr;
	QComboBox* m_cloudTime = nullptr;
	QComboBox* m_trajTime = nullptr;
	QCheckBox* m_sfNormals = nullptr;
	QCheckBox* m_sfRel = nullptr;
	QCheckBox* m_sfCurv = nullptr;
	QCheckBox* m_sfCos = nullptr;
};
