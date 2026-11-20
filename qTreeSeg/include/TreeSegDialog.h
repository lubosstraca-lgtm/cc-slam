#pragma once

#include "TreeSegCore.h"
#include "TreeSegDxf.h"

#include <QDialog>
#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QRadioButton;
class QSpinBox;
class QStackedWidget;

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
	QDoubleSpinBox* m_minBranch;
	QSpinBox* m_branchOrder;
	QCheckBox* m_contours;
	QDoubleSpinBox* m_contourStep;
	QSpinBox* m_majorEvery;
	QCheckBox* m_spots;
	QDoubleSpinBox* m_spotStep;
	QCheckBox* m_understory;
	QDoubleSpinBox* m_textH;
	QWidget* m_body;
};

//! Segmentation dialog: tab 'Segmentácia' + tab 'DXF export'
class TreeSegDialog : public QDialog
{
	Q_OBJECT

public:
	explicit TreeSegDialog(QWidget* parent = nullptr);

	treeseg::Params params() const;
	bool addHeightField() const;
	bool splitTrees() const;
	bool exportUnderstory() const;
	QString csvPath() const;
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
	QSpinBox* m_firstNumber;
	DxfOptionsWidget* m_dxf;
};

//! Export DXF / CSV from an already segmented cloud (TreeID)
class TreeExportDialog : public QDialog
{
	Q_OBJECT

public:
	explicit TreeExportDialog(QWidget* parent = nullptr);
	DxfOptionsWidget* dxf() const { return m_dxf; }
	QString csvPath() const;
	void saveSettings() const;

private:
	DxfOptionsWidget* m_dxf;
	QCheckBox* m_saveCsv;
	QLineEdit* m_csvPath;
};

//! Manual corrections of TreeID
class TreeEditDialog : public QDialog
{
	Q_OBJECT

public:
	enum Op
	{
		Merge = 0,
		Split = 1,
		ToUnderstory = 2,
		Renumber = 3
	};
	explicit TreeEditDialog(QWidget* parent = nullptr);

	Op operation() const;
	QList<int> mergeIds() const; // first = target
	int splitId() const;
	int splitParts() const;      // 0 = automatic
	QList<int> understoryIds() const;
	int renumberStart() const;
	bool renumberByPosition() const;

	static QList<int> parseIds(const QString& s);

private:
	QComboBox* m_op;
	QStackedWidget* m_pages;
	QLineEdit* m_mergeIds;
	QSpinBox* m_splitId;
	QSpinBox* m_splitParts;
	QLineEdit* m_underIds;
	QSpinBox* m_renStart;
	QCheckBox* m_renByPos;
};
