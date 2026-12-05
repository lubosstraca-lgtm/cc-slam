#pragma once

#include "TreeSegCore.h"
#include "TreeSegDxf.h"

#include <QDialog>
#include <QWidget>

#include <vector>

class ccPointCloud;
class QCheckBox;
class QComboBox;
class QTabWidget;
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

	void loadSettings(const QString& group = "qTreeSegDxf");
	void saveSettings(const QString& group = "qTreeSegDxf") const;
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
	QComboBox* m_axisMode;
	QCheckBox* m_skelSmooth;
	QCheckBox* m_sections;
	QDoubleSpinBox* m_sectionStep;
	QCheckBox* m_layers;
	QDoubleSpinBox* m_layerStep;
	QCheckBox* m_skeleton;
	QCheckBox* m_qc;
	QCheckBox* m_zone;
	QDoubleSpinBox* m_zoneDist;
	QDoubleSpinBox* m_minBranch;
	QSpinBox* m_branchOrder;
	QCheckBox* m_contours;
	QDoubleSpinBox* m_contourStep;
	QSpinBox* m_majorEvery;
	QCheckBox* m_spots;
	QDoubleSpinBox* m_spotStep;
	QCheckBox* m_understory;
	QComboBox* m_underMode;
	QCheckBox* m_underLabels;
	QDoubleSpinBox* m_shrubMinH;
	QDoubleSpinBox* m_shrubMerge;
	QDoubleSpinBox* m_shrubMinArea;
	QDoubleSpinBox* m_textH;
	QCheckBox* m_circlesAsPoly;
	QWidget* m_body;
};

//! Segmentation dialog: tab 'Segmentácia' + tab 'DXF export'
class QHBoxLayout;
class TreeSegDialog : public QDialog
{
	Q_OBJECT

public:
	//! groundCandidates: other clouds in the DB that may hold classified ground (e.g. airborne lidar)
	explicit TreeSegDialog(QWidget* parent = nullptr, const std::vector<ccPointCloud*>& groundCandidates = {});

	//! re-segmentation of a part of a cloud in the tree editor: parameters only (own saved settings)
	void setRegionMode(const QString& title);
	static constexpr const char* kRegionGroup = "qTreeSegRegion";
	void accept() override;

	treeseg::Params params() const;

	//! the cloud already has terrain from the SLAM ground plugin (Classification = 2): it is
	//! preselected as the terrain source (same cloud, no height alignment)
	void preferClassifiedGround(ccPointCloud* pc);
	//! job profile of the SLAM plugins (top row): Forest / Garden select the matching preset
	void setupProfile(ccPointCloud* pc);
	//! external ground (nullptr = terrain from the SLAM cloud)
	ccPointCloud* groundCloud() const;
	QString groundField() const;
	int groundClass() const;
	bool alignGroundHeight() const;
	bool addHeightField() const;
	//! use the 'Intensity' scalar field (aerial data: bright returns = trunks)
	bool useIntensity() const;
	bool splitTrees() const;
	bool exportUnderstory() const;
	QString csvPath() const;
	QString pdfPath() const;
	int firstNumber() const;
	size_t tilePoints() const; // 0 = no tiling
	double tileOverlap() const;
	bool lasClassification() const;
	QString classifiedCloudPath() const; // empty = do not save
	//! several clouds selected: offer to process them together (tiles of one area)
	void setCloudCount(int count);
	bool processTogether() const;
	DxfOptionsWidget* dxf() const { return m_dxf; }

	void loadSettings(const QString& group = "qTreeSeg2");
	void saveSettings(const QString& group = "qTreeSeg2") const;

private:
	void resetDefaults();
	void refreshPresets(const QString& select = QString());
	QHBoxLayout* m_profileRow = nullptr;
	void applyPreset(const QString& name);
	void savePreset();
	void deletePreset();
	QComboBox* m_preset;

	QDoubleSpinBox* m_voxel;
	QComboBox* m_dataType;
	QCheckBox* m_useIntensity;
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
	QTabWidget* m_tabs = nullptr;
	QWidget* m_outGroup = nullptr;
	QWidget* m_terGroup = nullptr;
	bool m_regionMode = false;
	QCheckBox* m_wallFilter;
	QCheckBox* m_structFilter;
	QCheckBox* m_hedgeFilter;
	QDoubleSpinBox* m_wallWidth;
	QDoubleSpinBox* m_wallHeight;
	QDoubleSpinBox* m_wallTol;
	QCheckBox* m_addHag;
	QCheckBox* m_split;
	QCheckBox* m_splitUnder;
	QCheckBox* m_saveCsv;
	QLineEdit* m_csvPath;
	QCheckBox* m_savePdf;
	QLineEdit* m_pdfPath;
	QSpinBox* m_firstNumber;
	QDoubleSpinBox* m_tileMillions;
	QDoubleSpinBox* m_tileOverlap;
	QCheckBox* m_lasClass;
	QCheckBox* m_saveCloud;
	QLineEdit* m_cloudPath;
	QCheckBox* m_together = nullptr;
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
	explicit TreeExportDialog(QWidget* parent = nullptr, const std::vector<ccPointCloud*>& groundCandidates = {});
	DxfOptionsWidget* dxf() const { return m_dxf; }
	QString csvPath() const;
	QString pdfPath() const;
	bool lasClassification() const;
	//! terrain for the drawing from a classified cloud (nullptr = ground points of the cloud itself)
	ccPointCloud* groundCloud() const;
	QString groundField() const;
	int groundClass() const;
	bool alignGroundHeight() const;
	void setCloudCount(int count);
	bool processTogether() const;
	void saveSettings() const;

private:
	DxfOptionsWidget* m_dxf;
	QCheckBox* m_together = nullptr;
	std::vector<ccPointCloud*> m_groundCandidates;
	QComboBox* m_groundCloud;
	QLineEdit* m_groundField;
	QSpinBox* m_groundClass;
	QCheckBox* m_groundAlign;
	QCheckBox* m_lasClass;
	QCheckBox* m_saveCsv;
	QLineEdit* m_csvPath;
	QCheckBox* m_savePdf;
	QLineEdit* m_pdfPath;
};

class QListWidget;
class QLabel;

//! Batch processing of several files
class TreeBatchDialog : public QDialog
{
	Q_OBJECT

public:
	explicit TreeBatchDialog(QWidget* parent = nullptr);

	QStringList files() const;
	QString outputFolder() const;
	bool saveCloud() const;
	QString cloudFormat() const; // "bin" or "laz"
	bool csv() const;
	bool dxf() const;
	bool pdf() const;
	bool together() const;
	void saveSettings() const;

signals:
	void editSettingsRequested();

private:
	QListWidget* m_list;
	QCheckBox* m_together;
	QLineEdit* m_out;
	QCheckBox* m_saveCloud;
	QComboBox* m_format;
	QCheckBox* m_csv;
	QCheckBox* m_dxf;
	QCheckBox* m_pdf;
	QLabel* m_presetInfo;
};
