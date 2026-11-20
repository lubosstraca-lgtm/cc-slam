#include "TreeSegDialog.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

namespace
{
QDoubleSpinBox* spin(double minV, double maxV, double step, int decimals, const QString& suffix, const QString& tip)
{
	auto* s = new QDoubleSpinBox;
	s->setRange(minV, maxV);
	s->setSingleStep(step);
	s->setDecimals(decimals);
	if (!suffix.isEmpty())
		s->setSuffix(" " + suffix);
	s->setToolTip(tip);
	return s;
}
} // namespace

TreeSegDialog::TreeSegDialog(QWidget* parent)
    : QDialog(parent)
{
	setWindowTitle("TreeSeg - individual tree segmentation");

	m_voxel = spin(0.02, 0.5, 0.01, 3, "m", "Working resolution of the growing graph. 5 cm for dense SLAM/TLS, 8-10 cm for very large clouds.");
	m_groundTol = spin(0.0, 1.0, 0.05, 2, "m", "Points lower than this above the terrain model are labelled ground.");

	m_stemMinH = spin(0.0, 5.0, 0.1, 2, "m", "Lower limit of the stem search band (height above ground).");
	m_stemMaxH = spin(1.0, 20.0, 0.5, 2, "m", "Upper limit of the stem search band.");
	m_verticality = spin(0.5, 0.99, 0.01, 2, "", "Minimal verticality (1-|nz|) of stem surface points. Lower = more stems, more false positives.");
	m_minStemLength = spin(0.3, 10.0, 0.1, 2, "m", "Minimal visible vertical extent of a stem. Lower values find more stems in occluded stands.");
	m_maxStemBase = spin(0.3, 10.0, 0.1, 2, "m", "A stem must be visible below this height above ground.");
	m_maxStemWidth = spin(0.1, 3.0, 0.05, 2, "m", "Maximal stem diameter (also limits fragment width).");

	m_graphRadius = spin(0.05, 1.0, 0.01, 2, "m", "Max. edge length of the graph = largest gap that can be bridged inside a tree.");
	m_gapPenalty = spin(1.0, 4.0, 0.1, 1, "", "Edge cost = length^p. Higher values make crossing gaps between crowns more expensive (better separation of touching crowns).");

	m_underH = spin(0.0, 10.0, 0.1, 2, "m", "Vegetation lower than this ... (for solitary trees with low branches use e.g. 0.5 m)");
	m_underDist = spin(0.0, 10.0, 0.1, 2, "m", "... and farther than this from a stem is understory. It also cannot connect a stem to the trunk of a neighbouring tree.");
	m_descent = spin(0.0, 20.0, 0.5, 1, "m", "Hidden stem recovery: low vegetation reached only by descending at least this much from a crown is treated as the trunk of a tree whose stem was not detected. 0 = off.");
	m_minTreeH = spin(0.5, 50.0, 0.5, 2, "m", "Trees lower than this are relabelled as understory.");
	m_stemless = new QCheckBox("Create trees from tall clusters without a detected stem");

	m_addHag = new QCheckBox("Add 'Height above ground' scalar field");
	m_split = new QCheckBox("Export each tree as a separate cloud");
	m_splitUnder = new QCheckBox("Export ground / understory as separate clouds");
	m_saveCsv = new QCheckBox("Save tree table (CSV)");
	m_csvPath = new QLineEdit;
	auto* browse = new QPushButton("...");
	browse->setMaximumWidth(30);
	connect(browse, &QPushButton::clicked, this, [this]() {
		QString f = QFileDialog::getSaveFileName(this, "Tree table", m_csvPath->text(), "CSV (*.csv)");
		if (!f.isEmpty())
		{
			m_csvPath->setText(f);
			m_saveCsv->setChecked(true);
		}
	});

	auto* gGen = new QGroupBox("General");
	auto* fGen = new QFormLayout(gGen);
	fGen->addRow("Voxel size", m_voxel);
	fGen->addRow("Ground tolerance", m_groundTol);

	auto* gStem = new QGroupBox("Stem detection");
	auto* fStem = new QFormLayout(gStem);
	fStem->addRow("Search band from", m_stemMinH);
	fStem->addRow("Search band to", m_stemMaxH);
	fStem->addRow("Min. verticality", m_verticality);
	fStem->addRow("Min. stem length", m_minStemLength);
	fStem->addRow("Max. stem base height", m_maxStemBase);
	fStem->addRow("Max. stem diameter", m_maxStemWidth);

	auto* gGrow = new QGroupBox("Crown growing");
	auto* fGrow = new QFormLayout(gGrow);
	fGrow->addRow("Gap tolerance", m_graphRadius);
	fGrow->addRow("Gap penalty", m_gapPenalty);
	fGrow->addRow("Hidden stem descent", m_descent);

	auto* gUnd = new QGroupBox("Understory");
	auto* fUnd = new QFormLayout(gUnd);
	fUnd->addRow("Understory height", m_underH);
	fUnd->addRow("Min. distance from stem", m_underDist);
	fUnd->addRow("Min. tree height", m_minTreeH);
	fUnd->addRow(m_stemless);

	auto* gOut = new QGroupBox("Output");
	auto* vOut = new QVBoxLayout(gOut);
	vOut->addWidget(m_addHag);
	vOut->addWidget(m_split);
	vOut->addWidget(m_splitUnder);
	auto* hCsv = new QHBoxLayout;
	hCsv->addWidget(m_saveCsv);
	hCsv->addWidget(m_csvPath, 1);
	hCsv->addWidget(browse);
	vOut->addLayout(hCsv);

	auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults);
	connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
	connect(buttons->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked, this, &TreeSegDialog::resetDefaults);

	auto* cols = new QHBoxLayout;
	auto* left = new QVBoxLayout;
	left->addWidget(gGen);
	left->addWidget(gStem);
	left->addStretch();
	auto* right = new QVBoxLayout;
	right->addWidget(gGrow);
	right->addWidget(gUnd);
	right->addStretch();
	cols->addLayout(left);
	cols->addLayout(right);

	auto* main = new QVBoxLayout(this);
	main->addLayout(cols);
	main->addWidget(gOut);
	main->addWidget(buttons);

	resetDefaults();
	loadSettings();
}

void TreeSegDialog::resetDefaults()
{
	treeseg::Params p;
	m_voxel->setValue(p.voxelSize);
	m_groundTol->setValue(p.groundTolerance);
	m_stemMinH->setValue(p.stemMinH);
	m_stemMaxH->setValue(p.stemMaxH);
	m_verticality->setValue(p.minVerticality);
	m_minStemLength->setValue(p.minStemLength);
	m_maxStemBase->setValue(p.maxStemBaseH);
	m_maxStemWidth->setValue(p.maxStemWidth);
	m_graphRadius->setValue(p.graphRadius);
	m_gapPenalty->setValue(p.gapPenalty);
	m_descent->setValue(p.descentRounds > 0 ? p.descentMin : 0.0);
	m_underH->setValue(p.understoryHeight);
	m_underDist->setValue(p.understoryDist);
	m_minTreeH->setValue(p.minTreeHeight);
	m_stemless->setChecked(p.detectStemlessTrees);
	m_addHag->setChecked(true);
	m_split->setChecked(false);
	m_splitUnder->setChecked(false);
	m_saveCsv->setChecked(false);
}

treeseg::Params TreeSegDialog::params() const
{
	treeseg::Params p;
	p.voxelSize = m_voxel->value();
	p.groundTolerance = m_groundTol->value();
	p.stemMinH = m_stemMinH->value();
	p.stemMaxH = m_stemMaxH->value();
	p.minVerticality = m_verticality->value();
	p.minStemLength = m_minStemLength->value();
	p.maxStemBaseH = m_maxStemBase->value();
	p.maxStemWidth = m_maxStemWidth->value();
	p.graphRadius = m_graphRadius->value();
	p.gapPenalty = m_gapPenalty->value();
	p.descentMin = m_descent->value();
	p.descentRounds = (m_descent->value() > 0) ? 2 : 0;
	p.understoryHeight = m_underH->value();
	p.understoryDist = m_underDist->value();
	p.minTreeHeight = m_minTreeH->value();
	p.detectStemlessTrees = m_stemless->isChecked();
	// keep the graph resolution consistent with the voxel size
	p.graphRadius = std::max(p.graphRadius, 2.0 * p.voxelSize);
	return p;
}

bool TreeSegDialog::addHeightField() const { return m_addHag->isChecked(); }
bool TreeSegDialog::splitTrees() const { return m_split->isChecked(); }
bool TreeSegDialog::exportUnderstory() const { return m_splitUnder->isChecked(); }
QString TreeSegDialog::csvPath() const { return m_saveCsv->isChecked() ? m_csvPath->text() : QString(); }

void TreeSegDialog::loadSettings()
{
	QSettings s;
	s.beginGroup("qTreeSeg2");
	auto ld = [&](QDoubleSpinBox* w, const char* k) { w->setValue(s.value(k, w->value()).toDouble()); };
	ld(m_voxel, "voxel");
	ld(m_groundTol, "groundTol");
	ld(m_stemMinH, "stemMinH");
	ld(m_stemMaxH, "stemMaxH");
	ld(m_verticality, "verticality");
	ld(m_minStemLength, "minStemLength");
	ld(m_maxStemBase, "maxStemBase");
	ld(m_maxStemWidth, "maxStemWidth");
	ld(m_graphRadius, "graphRadius");
	ld(m_gapPenalty, "gapPenalty");
	ld(m_descent, "descent");
	ld(m_underH, "underH");
	ld(m_underDist, "underDist");
	ld(m_minTreeH, "minTreeH");
	m_stemless->setChecked(s.value("stemless", m_stemless->isChecked()).toBool());
	m_addHag->setChecked(s.value("addHag", m_addHag->isChecked()).toBool());
	m_split->setChecked(s.value("split", m_split->isChecked()).toBool());
	m_splitUnder->setChecked(s.value("splitUnder", m_splitUnder->isChecked()).toBool());
	m_saveCsv->setChecked(s.value("saveCsv", m_saveCsv->isChecked()).toBool());
	m_csvPath->setText(s.value("csvPath", m_csvPath->text()).toString());
	s.endGroup();
}

void TreeSegDialog::saveSettings() const
{
	QSettings s;
	s.beginGroup("qTreeSeg2");
	s.setValue("voxel", m_voxel->value());
	s.setValue("groundTol", m_groundTol->value());
	s.setValue("stemMinH", m_stemMinH->value());
	s.setValue("stemMaxH", m_stemMaxH->value());
	s.setValue("verticality", m_verticality->value());
	s.setValue("minStemLength", m_minStemLength->value());
	s.setValue("maxStemBase", m_maxStemBase->value());
	s.setValue("maxStemWidth", m_maxStemWidth->value());
	s.setValue("graphRadius", m_graphRadius->value());
	s.setValue("gapPenalty", m_gapPenalty->value());
	s.setValue("descent", m_descent->value());
	s.setValue("underH", m_underH->value());
	s.setValue("underDist", m_underDist->value());
	s.setValue("minTreeH", m_minTreeH->value());
	s.setValue("stemless", m_stemless->isChecked());
	s.setValue("addHag", m_addHag->isChecked());
	s.setValue("split", m_split->isChecked());
	s.setValue("splitUnder", m_splitUnder->isChecked());
	s.setValue("saveCsv", m_saveCsv->isChecked());
	s.setValue("csvPath", m_csvPath->text());
	s.endGroup();
}
