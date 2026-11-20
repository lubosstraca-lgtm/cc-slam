#pragma once

#include "TreeSegCore.h"

#include <QDialog>

class QCheckBox;
class QDoubleSpinBox;
class QLineEdit;
class QSpinBox;

//! Parameter dialog (built in code, no .ui file)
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
};
