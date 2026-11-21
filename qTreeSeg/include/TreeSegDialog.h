#pragma once

#include "TreeSegCore.h"
#include "TreeSegDxf.h"

#include <QDialog>
#include <QWidget>

#include <vector>

class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QRadioButton;
class QSpinBox;

//! DXF export settings (own tab / own dialog)
class DxfOptionsWidget : public QWidget
{
	Q_OBJECT

public:
	explicit DxfOptionsWidget(bool withEnableSwitch, QWidget* parent = nullptr);

	bool exportEnabled() const;
	QString path() const;
	treeseg::DxfOptions options() const;
	void applyTo(treeseg::AnalysisParams& ap) const;

	void loadSettings();
	void saveSettings() const;
	void resetDefaults();

private:
	void updateEnabled();

	QCheckBox* m_enable = nullptr;
	QLineEdit* m_path;
	QCheckBox* m_crowns;
	QRadioButton* m_crownHull;
	QRadioButton* m_crownCircle;
	QRadioButton* m_crownAtHeight;
	QRadioButton* m_crownOnTerrain;
	QCheckBox* m_stemPoints;
	QCheckBox* m_dbh;
	QCheckBox* m_labels;
	QCheckBox* m_blocks;
	QCheckBox* m_axis;
	QCheckBox* m_sections;
	QDoubleSpinBox* m_sectionStep;
	QCheckBox* m_layers;
	QDoubleSpinBox* m_layerStep;
	QCheckBox* m_skeleton;
	QCheckBox* m_qc;
	QDoubleSpinBox* m_minBranch;
	QSpinBox* m_branchOrder;
	QCheckBox* m_contours;
	QDoubleSpinBox* m_contourStep;
	QSpinBox* m_majorEvery;
	QCheckBox* m_spots;
	QDoubleSpinBox* m_spotStep;
	QCheckBox* m_understory;
	QDoubleSpinBox* m_textH;
	QCheckBox* m_circlesAsPoly;
	QWidget* m_body;
};

//! Segmentation dialog: tab 'Segmentácia' + tab 'DXF export'
class TreeSegDialog : public QDialog
{
	Q_OBJECT

public:
	//! groundCandidates: other clouds in the DB that may hold classified ground (e.g. airborne lidar)
	explicit TreeSegDialog(QWidget* parent = nullptr, const std::vector<ccPointCloud*>& groundCandidates = {});

	treeseg::Params params() const;

	//! external ground (nullptr = terrain from the SLAM cloud)
	ccPointCloud* groundCloud() const;
	QString groundField() const;
	int groundClass() const;
	bool alignGroundHeight() const;
	bool addHeightField() const;
	bool splitTrees() const;
	bool exportUnderstory() const;
	QString csvPath() const;
	QString pdfPath() const;
	int firstNumber() const;
	DxfOptionsWidget* dxf() const { return m_dxf; }

	void loadSettings();
	void saveSettings() const;

private:
	void resetDefaults();

	QDoubleSpinBox* m_voxel;
	QDoubleSpinBox* m_groundTol;
	QDoubleSpinBox* m_verticality;
	QDoubleSpinBox* m_minStemLength;
	QDoubleSpinBox* m_maxStemBase;
	QDoubleSpinBox* m_maxStemWidth;
	QDoubleSpinBox* m_stemMinH;
	QDoubleSpinBox* m_stemMaxH;
	QDoubleSpinBox* m_graphRadius;
	QDoubleSpinBox* m_gapPenalty;
	QDoubleSpinBox* m_descent;
	QDoubleSpinBox* m_underH;
	QDoubleSpinBox* m_underDist;
	QDoubleSpinBox* m_minTreeH;
	QCheckBox* m_stemless;
	QCheckBox* m_addHag;
	QCheckBox* m_split;
	QCheckBox* m_splitUnder;
	QCheckBox* m_saveCsv;
	QLineEdit* m_csvPath;
	QCheckBox* m_savePdf;
	QLineEdit* m_pdfPath;
	QSpinBox* m_firstNumber;
	DxfOptionsWidget* m_dxf;

	std::vector<ccPointCloud*> m_groundCandidates;
	QRadioButton* m_terrainSlam;
	QRadioButton* m_terrainExt;
	QComboBox* m_groundCloud;
	QComboBox* m_groundField;
	QSpinBox* m_groundClass;
	QCheckBox* m_groundAlign;
	QWidget* m_groundExtWidget = nullptr;
};

//! Export DXF / CSV from an already segmented cloud (TreeID)
class TreeExportDialog : public QDialog
{
	Q_OBJECT

public:
	explicit TreeExportDialog(QWidget* parent = nullptr);
	DxfOptionsWidget* dxf() const { return m_dxf; }
	QString csvPath() const;
	QString pdfPath() const;
	void saveSettings() const;

private:
	DxfOptionsWidget* m_dxf;
	QCheckBox* m_saveCsv;
	QLineEdit* m_csvPath;
	QCheckBox* m_savePdf;
	QLineEdit* m_pdfPath;
};
