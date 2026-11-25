#pragma once

#include "SlamNormalsCore.h"

#include <QDialog>

#include <vector>

class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;

//! parameters of one run: trajectory, GPS time fields, estimation settings, outputs
class SlamNormalsDialog : public QDialog
{
public:
	SlamNormalsDialog(QWidget* parent, ccPointCloud* firstCloud, const std::vector<ccPointCloud*>& trajectoryCandidates);

	ccPointCloud* trajectory() const;
	QString cloudTimeField() const;
	QString trajectoryTimeField() const;
	slamnrm::Params params() const;
	bool saveCurvature() const;
	bool saveViewCos() const;

	void saveSettings() const;

	//! best guess of the GPS time field among a cloud's scalar fields ("" if none)
	static QString guessTimeField(const ccPointCloud* pc);

private:
	void fillTrajectoryFields();
	void restoreDefaults();

	std::vector<ccPointCloud*> m_trajCandidates;
	QComboBox* m_traj = nullptr;
	QComboBox* m_cloudTime = nullptr;
	QComboBox* m_trajTime = nullptr;
	QDoubleSpinBox* m_voxel = nullptr;
	QSpinBox* m_k = nullptr;
	QDoubleSpinBox* m_curv = nullptr;
	QSpinBox* m_cand = nullptr;
	QCheckBox* m_consensus = nullptr;
	QCheckBox* m_sfCurv = nullptr;
	QCheckBox* m_sfCos = nullptr;
};
