#pragma once

#include "SlamNormalsCore.h"

#include <QDialog>

#include <vector>

class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QToolButton;
class QWidget;

//! parameters of one run: trajectory, GPS time fields, estimation settings, outputs
class SlamNormalsDialog : public QDialog
{
public:
	SlamNormalsDialog(QWidget* parent, ccPointCloud* firstCloud, const std::vector<ccPointCloud*>& trajectoryCandidates);

	ccPointCloud* trajectory() const;
	QString cloudTimeField() const;
	QString trajectoryTimeField() const;
	slamnrm::Params params() const;
	//! points of the classes 7 and 18 must not influence the others
	bool skipNoise() const;
	//! a strip of the neighbouring clouds completes the border
	bool useNeighbourTiles() const;
	bool saveReliability() const;
	bool saveCurvature() const;
	bool saveViewCos() const;

	void saveSettings() const;

	//! best guess of the GPS time field among a cloud's scalar fields ("" if none)
	static QString guessTimeField(const ccPointCloud* pc);

private:
	void fillTrajectoryFields();
	void restoreDefaults();
	void applyQuality(); //!< the chosen quality to the advanced fields
	void matchQuality(); //!< the advanced fields to the quality (custom when none matches)
	void updateMethod();

	std::vector<ccPointCloud*> m_trajCandidates;
	QComboBox* m_traj = nullptr;
	QComboBox* m_cloudTime = nullptr;
	QComboBox* m_trajTime = nullptr;
	QComboBox* m_quality = nullptr;
	QCheckBox* m_skipNoise = nullptr;
	QCheckBox* m_border = nullptr;
	QToolButton* m_advToggle = nullptr;
	QComboBox* m_method = nullptr;
	QWidget* m_newBox = nullptr;
	QDoubleSpinBox* m_cell = nullptr;
	QDoubleSpinBox* m_maxCell = nullptr;
	QDoubleSpinBox* m_noise = nullptr;
	QCheckBox* m_cyl = nullptr;
	QWidget* m_oldBox = nullptr;
	QDoubleSpinBox* m_voxel = nullptr;
	QSpinBox* m_k = nullptr;
	QDoubleSpinBox* m_curv = nullptr;
	QSpinBox* m_cand = nullptr;
	QCheckBox* m_consensus = nullptr;
	QCheckBox* m_sfRel = nullptr;
	QCheckBox* m_sfCurv = nullptr;
	QCheckBox* m_sfCos = nullptr;
};
