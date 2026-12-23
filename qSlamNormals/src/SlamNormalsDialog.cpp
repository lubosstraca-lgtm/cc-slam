#include "SlamNormalsDialog.h"
#include "CloudUtil.h"

#include <ccPointCloud.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
const char* kGroup = "qSlamNormals";

QString sfName(const ccPointCloud* pc, unsigned i)
{
	return QString::fromStdString(pc->getScalarFieldName(int(i)));
}
} // namespace

QString SlamNormalsDialog::guessTimeField(const ccPointCloud* pc)
{
	return slamkit::guessTimeField(pc);
}

SlamNormalsDialog::SlamNormalsDialog(QWidget* parent, ccPointCloud* firstCloud, const std::vector<ccPointCloud*>& trajectoryCandidates)
    : QDialog(parent)
    , m_trajCandidates(trajectoryCandidates)
{
	setWindowTitle("SLAM normály");
	auto* main = new QVBoxLayout(this);

	// ---- input
	auto* gIn = new QGroupBox("Vstup");
	auto* fIn = new QFormLayout(gIn);
	m_traj = new QComboBox;
	m_traj->addItem("— bez trajektórie —");
	m_traj->setItemData(0, "Poloha skenera sa odhadne z bodov: body nasnímané v tú istú chvíľu (GPS čas) obklopujú skener.\n"
	                       "Bez poľa GPS času sa normály orientujú podľa geometrie (menej spoľahlivo).",
	                    Qt::ToolTipRole);
	int pick = -1;
	for (size_t i = 0; i < m_trajCandidates.size(); ++i)
	{
		ccPointCloud* t = m_trajCandidates[i];
		m_traj->addItem(QString("%1 (%2 bodov)").arg(t->getName()).arg(t->size()));
		if (pick < 0 && t->getName().contains("traj", Qt::CaseInsensitive))
			pick = int(i) + 1;
	}
	m_traj->setCurrentIndex(pick >= 0 ? pick : (m_trajCandidates.empty() ? 0 : 1));
	fIn->addRow("Trajektória:", m_traj);

	m_cloudTime = new QComboBox;
	m_cloudTime->addItem("— žiadny —");
	if (firstCloud)
		for (unsigned i = 0; i < firstCloud->getNumberOfScalarFields(); ++i)
			m_cloudTime->addItem(sfName(firstCloud, i));
	const QString g = guessTimeField(firstCloud);
	if (!g.isEmpty())
		m_cloudTime->setCurrentText(g);
	fIn->addRow("GPS čas v mračne:", m_cloudTime);

	m_trajTime = new QComboBox;
	fIn->addRow("GPS čas v trajektórii:", m_trajTime);
	connect(m_traj, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { fillTrajectoryFields(); });
	fillTrajectoryFields();
	main->addWidget(gIn);

	// ---- estimation
	auto* gEst = new QGroupBox("Výpočet");
	auto* vEst = new QVBoxLayout(gEst);
	auto* fEst = new QFormLayout;
	vEst->addLayout(fEst);
	m_quality = new QComboBox;
	m_quality->addItem("Jemné (voxel 1 cm)");
	m_quality->addItem("Bežné (voxel 2 cm)");
	m_quality->addItem("Rýchle (voxel 4 cm)");
	m_quality->addItem("Vlastné");
	m_quality->setItemData(0, "Zárubne, okenné rámy, koľajnice a iné profily široké niekoľko centimetrov. Trvá asi dvakrát dlhšie ako Bežné.", Qt::ToolTipRole);
	m_quality->setItemData(1, "Cesty, steny, fasády, terén, stĺpy.", Qt::ToolTipRole);
	m_quality->setItemData(2, "Rýchly náhľad; do 4 cm od hrán sú normály menej presné.", Qt::ToolTipRole);
	m_quality->setItemData(3, "Podľa rozšírených nastavení.", Qt::ToolTipRole);
	fEst->addRow("Kvalita:", m_quality);
	m_skipNoise = new QCheckBox("Vynechať šum (triedy 7 a 18 – odrazy z Ghostov)");
	m_skipNoise->setToolTip("Body označené v poli Classification ako šum neovplyvnia normály ostatných bodov. Samy normálu dostanú.");
	fEst->addRow(m_skipNoise);
	m_border = new QCheckBox("Na okraji použiť aj body susedných dlaždíc");
	m_border->setToolTip("Pás 25 cm z ostatných zapnutých mračien v strome sa použije pri výpočte normál na okraji tohto mračna.\n"
	                     "Mračná, ktoré sa s ním prekrývajú (iný sken toho istého miesta, kópia), sa nepoužijú.");
	fEst->addRow(m_border);

	m_advToggle = new QToolButton;
	m_advToggle->setText("Rozšírené nastavenia");
	m_advToggle->setCheckable(true);
	m_advToggle->setAutoRaise(true);
	m_advToggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
	m_advToggle->setArrowType(Qt::RightArrow);
	vEst->addWidget(m_advToggle);
	auto* adv = new QWidget;
	auto* vAdv = new QVBoxLayout(adv);
	vAdv->setContentsMargins(12, 0, 0, 0);
	vEst->addWidget(adv);
	adv->setVisible(false);
	connect(m_advToggle, &QToolButton::toggled, this, [this, adv](bool on) {
		m_advToggle->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
		adv->setVisible(on);
		adjustSize();
	});
	auto* fMethod = new QFormLayout;
	vAdv->addLayout(fMethod);
	m_method = new QComboBox;
	m_method->addItem("Nová (voxely viacerých veľkostí)");
	m_method->addItem("Pôvodná (najbližší susedia)");
	m_method->setToolTip("Pôvodná metóda ostáva na porovnanie. Je niekoľkonásobne pomalšia a na rovných plochách menej presná.");
	fMethod->addRow("Metóda:", m_method);

	m_newBox = new QWidget;
	auto* fNew = new QFormLayout(m_newBox);
	fNew->setContentsMargins(0, 0, 0, 0);
	m_cell = new QDoubleSpinBox;
	m_cell->setRange(0.3, 10.0);
	m_cell->setDecimals(1);
	m_cell->setSingleStep(0.5);
	m_cell->setSuffix(" cm");
	m_cell->setToolTip("Rovina sa počíta z 3 × 3 × 3 voxelov. Pre SLAM je 2 cm overené optimum, 1 cm zachová úzke profily.\n"
	                   "Menej ako 1 cm má zmysel len pri presnom statickom skeneri a zníženej hrúbke povrchu.");
	fNew->addRow("Najmenší voxel:", m_cell);
	m_maxCell = new QDoubleSpinBox;
	m_maxCell->setRange(0.3, 40.0);
	m_maxCell->setDecimals(1);
	m_maxCell->setSingleStep(1.0);
	m_maxCell->setSuffix(" cm");
	m_maxCell->setToolTip("Voxely sa zdvojnásobujú od najmenšieho po tento. Na rovných plochách sa použije najväčší, v ktorom povrch nehrubne.\n"
	                      "Väčší než 8 cm už skresľuje obrubníky a schody.");
	fNew->addRow("Najväčší voxel:", m_maxCell);
	m_noise = new QDoubleSpinBox;
	m_noise->setRange(0.5, 50.0);
	m_noise->setDecimals(1);
	m_noise->setSingleStep(1.0);
	m_noise->setSuffix(" mm");
	m_noise->setToolTip("Čo je tenšie, považuje sa za jeden povrch so šumom. 10 mm pre SLAM skener (šum okolo 5 mm), 2 až 3 mm pre statický.");
	fNew->addRow("Hrúbka povrchu (šum):", m_noise);
	m_cyl = new QCheckBox("Rozpoznať stĺpy a rúry (polomer 1 až 28 cm)");
	m_cyl->setToolTip("Stĺpom, rúram a kmeňom sa preloží valec a normála bodu mieri kolmo od jeho osi.");
	fNew->addRow(m_cyl);
	vAdv->addWidget(m_newBox);

	m_oldBox = new QWidget;
	auto* fOld = new QFormLayout(m_oldBox);
	fOld->setContentsMargins(0, 0, 0, 0);
	m_voxel = new QDoubleSpinBox;
	m_voxel->setRange(0.0, 10.0);
	m_voxel->setDecimals(2);
	m_voxel->setSingleStep(0.25);
	m_voxel->setSuffix(" cm");
	m_voxel->setSpecialValueText("všetky body");
	m_voxel->setToolTip("Normály sa počítajú na pracovnom mračne (jeden bod na voxel) a prenesú sa na všetky body\n"
	                    "podľa roviny, na ktorej bod leží.");
	fOld->addRow("Pracovný voxel:", m_voxel);
	m_k = new QSpinBox;
	m_k->setRange(10, 300);
	m_k->setToolTip("Počet susedov pre odhad roviny (PCA)");
	fOld->addRow("Susedia (k):", m_k);
	m_curv = new QDoubleSpinBox;
	m_curv->setRange(0.0005, 0.1);
	m_curv->setDecimals(4);
	m_curv->setSingleStep(0.001);
	m_curv->setToolTip("Body s vyššou krivosťou sa považujú za hranové a dostanú normálu suseda,\n"
	                   "ktorého celé okolie leží na tej istej ploche (ostré hrany)");
	fOld->addRow("Prah krivosti hrany:", m_curv);
	m_cand = new QSpinBox;
	m_cand->setRange(20, 500);
	m_cand->setToolTip("Koľko okolitých bodov sa preskúma pri hľadaní normály pre hranový bod");
	fOld->addRow("Kandidáti pri hrane:", m_cand);
	vAdv->addWidget(m_oldBox);
	m_consensus = new QCheckBox("Zjednotiť znamienko so susedmi na tej istej rovine");
	m_consensus->setToolTip("Opraví ojedinelé zle orientované body (zmiešané odrazy na hranách, šikmé pohľady)");
	vAdv->addWidget(m_consensus);
	main->addWidget(gEst);

	connect(m_quality, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { applyQuality(); });
	const auto own = [this](double) { matchQuality(); };
	connect(m_cell, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, own);
	connect(m_maxCell, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, own);
	connect(m_method, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateMethod(); });

	// ---- output
	auto* gOut = new QGroupBox("Výstup");
	auto* vOut = new QVBoxLayout(gOut);
	vOut->addWidget(new QLabel("Normály sa zapíšu do mračna (existujúce sa prepíšu)."));
	m_sfCurv = new QCheckBox("Scalar field „SN Curvature“ (krivosť – ukazovateľ hrán)");
	m_sfCos = new QCheckBox("Scalar field „SN View Cos“ (|cos| uhla medzi normálou a lúčom skenera)");
	m_sfRel = new QCheckBox("Scalar field „SN Reliability“ (spoľahlivosť normály 0 až 1)");
	m_sfRel->setToolTip("Blízko 1: čistá rovná plocha, stĺp alebo rúra. Okolo 0,4: tesne pri hrane a v úzkych profiloch.\n"
	                    "Blízko 0: zeleň, šum a osamelé body, tam normála nič nehovorí.");
	vOut->addWidget(m_sfRel);
	vOut->addWidget(m_sfCurv);
	vOut->addWidget(m_sfCos);
	main->addWidget(gOut);

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults);
	connect(bb, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, this, &QDialog::reject);
	connect(bb->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked, this, [this]() { restoreDefaults(); });
	main->addWidget(bb);
	auto* note = new QLabel;
	note->setWordWrap(true);
	main->addWidget(note);
	auto check = [this, bb, note]() {
		const bool noTraj = trajectory() == nullptr;
		const bool hasTime = m_cloudTime->currentIndex() > 0;
		m_trajTime->setEnabled(!noTraj);
		bb->button(QDialogButtonBox::Ok)->setEnabled(noTraj || hasTime);
		if (noTraj && hasTime)
			note->setText("Bez trajektórie: poloha skenera sa odhadne z GPS času bodov (body z tej istej chvíle obklopujú skener). "
			              "Na skúšobných výrezoch ulice a trate súhlasilo na rovných plochách 91 až 98 % znamienok s výpočtom s trajektóriou.");
		else if (noTraj)
			note->setText("<font color='#c06000'>Bez trajektórie aj bez GPS času sa normály orientujú len podľa geometrie (smer do prázdneho priestoru) – "
			              "znamienka budú miestami opačné. Smer (rovina) normál je v poriadku.</font>");
		else if (!hasTime)
			note->setText("<font color='red'>S trajektóriou treba aj pole GPS času v mračne.</font>");
		else
			note->setText(QString());
	};
	connect(m_traj, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [check](int) { check(); });
	connect(m_cloudTime, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [check](int) { check(); });
	check();

	// stored settings
	restoreDefaults();
	QSettings st;
	st.beginGroup(kGroup);
	m_quality->setCurrentIndex(std::min(3, std::max(0, st.value("quality", m_quality->currentIndex()).toInt())));
	if (m_quality->currentIndex() == 3)
	{
		const double cell = st.value("cellCm", m_cell->value()).toDouble(), maxCell = st.value("maxCellCm", m_maxCell->value()).toDouble();
		m_cell->setValue(cell);
		m_maxCell->setValue(maxCell);
	}
	m_noise->setValue(st.value("surfaceMm", m_noise->value()).toDouble());
	m_cyl->setChecked(st.value("cylinders", m_cyl->isChecked()).toBool());
	m_skipNoise->setChecked(st.value("skipNoise", m_skipNoise->isChecked()).toBool());
	m_border->setChecked(st.value("border", m_border->isChecked()).toBool());
	m_method->setCurrentIndex(st.value("oldMethod", false).toBool() ? 1 : 0);
	m_sfRel->setChecked(st.value("sfRel", m_sfRel->isChecked()).toBool());
	m_advToggle->setChecked(st.value("advanced", false).toBool());
	m_voxel->setValue(st.value("voxelCm", m_voxel->value()).toDouble());
	m_k->setValue(st.value("k", m_k->value()).toInt());
	m_curv->setValue(st.value("curv", m_curv->value()).toDouble());
	m_cand->setValue(st.value("cand", m_cand->value()).toInt());
	m_consensus->setChecked(st.value("consensus", m_consensus->isChecked()).toBool());
	m_sfCurv->setChecked(st.value("sfCurv", m_sfCurv->isChecked()).toBool());
	m_sfCos->setChecked(st.value("sfCos", m_sfCos->isChecked()).toBool());
	st.endGroup();
	updateMethod();
}

void SlamNormalsDialog::applyQuality()
{
	const int q = m_quality->currentIndex();
	if (q < 0 || q > 2)
		return;
	slamnrm::Params p;
	slamnrm::setQuality(p, slamnrm::Quality(q));
	// both values first, then the match: a half-set pair would switch the choice to the custom one
	const bool a = m_cell->blockSignals(true), b = m_maxCell->blockSignals(true);
	m_cell->setValue(double(p.cell) * 100.0);
	m_maxCell->setValue(double(p.maxCell) * 100.0);
	m_cell->blockSignals(a);
	m_maxCell->blockSignals(b);
}

void SlamNormalsDialog::matchQuality()
{
	int found = 3;
	for (int q = 0; q < 3; ++q)
	{
		slamnrm::Params p;
		slamnrm::setQuality(p, slamnrm::Quality(q));
		if (std::fabs(double(p.cell) * 100.0 - m_cell->value()) < 0.01 && std::fabs(double(p.maxCell) * 100.0 - m_maxCell->value()) < 0.01)
			found = q;
	}
	m_quality->setCurrentIndex(found);
}

void SlamNormalsDialog::updateMethod()
{
	const bool old = m_method->currentIndex() == 1;
	m_oldBox->setVisible(old);
	m_newBox->setVisible(!old);
	for (QWidget* w : {static_cast<QWidget*>(m_quality), static_cast<QWidget*>(m_skipNoise), static_cast<QWidget*>(m_border), static_cast<QWidget*>(m_sfRel)})
		w->setEnabled(!old);
	adjustSize();
}

void SlamNormalsDialog::restoreDefaults()
{
	const slamnrm::Params d;
	m_method->setCurrentIndex(0);
	m_quality->setCurrentIndex(int(slamnrm::Quality::Normal));
	applyQuality();
	m_noise->setValue(double(d.maxNoise) * 1000.0);
	m_cyl->setChecked(d.cylinders);
	m_skipNoise->setChecked(true);
	m_border->setChecked(true);
	m_sfRel->setChecked(true);
	m_voxel->setValue(double(d.workSpacing) * 100.0);
	m_k->setValue(d.k);
	m_curv->setValue(double(d.curvThresh));
	m_cand->setValue(d.candK);
	m_consensus->setChecked(d.consensus);
	m_sfCurv->setChecked(true);
	m_sfCos->setChecked(false);
}

void SlamNormalsDialog::fillTrajectoryFields()
{
	m_trajTime->clear();
	ccPointCloud* t = trajectory();
	if (!t)
		return;
	for (unsigned i = 0; i < t->getNumberOfScalarFields(); ++i)
		m_trajTime->addItem(sfName(t, i));
	const QString g = guessTimeField(t);
	if (!g.isEmpty())
		m_trajTime->setCurrentText(g);
}

ccPointCloud* SlamNormalsDialog::trajectory() const
{
	const int i = m_traj->currentIndex() - 1; // item 0 = without a trajectory
	return (i >= 0 && size_t(i) < m_trajCandidates.size()) ? m_trajCandidates[size_t(i)] : nullptr;
}

QString SlamNormalsDialog::cloudTimeField() const
{
	return m_cloudTime->currentIndex() > 0 ? m_cloudTime->currentText() : QString();
}

QString SlamNormalsDialog::trajectoryTimeField() const
{
	return m_trajTime->currentText();
}

slamnrm::Params SlamNormalsDialog::params() const
{
	slamnrm::Params p;
	p.method = m_method->currentIndex() == 1 ? slamnrm::Method::Neighbours : slamnrm::Method::Pyramid;
	const int q = m_quality->currentIndex();
	if (q >= 0 && q < 3)
		slamnrm::setQuality(p, slamnrm::Quality(q));
	else
	{
		p.cell = float(m_cell->value() / 100.0);
		p.maxCell = float(std::max(m_cell->value(), m_maxCell->value()) / 100.0);
		p.growth = p.cell < 0.015f ? 2.0f : 2.5f; // small voxels are chosen for the details
	}
	p.maxNoise = float(m_noise->value() / 1000.0);
	p.cylinders = m_cyl->isChecked();
	p.workSpacing = float(m_voxel->value() / 100.0);
	p.k = m_k->value();
	p.curvThresh = float(m_curv->value());
	p.candK = std::max(m_cand->value(), m_k->value());
	p.consensus = m_consensus->isChecked();
	return p;
}

bool SlamNormalsDialog::skipNoise() const
{
	return m_skipNoise->isChecked() && m_method->currentIndex() == 0;
}

bool SlamNormalsDialog::useNeighbourTiles() const
{
	return m_border->isChecked() && m_method->currentIndex() == 0;
}

bool SlamNormalsDialog::saveReliability() const
{
	return m_sfRel->isChecked() && m_method->currentIndex() == 0;
}

bool SlamNormalsDialog::saveCurvature() const
{
	return m_sfCurv->isChecked();
}

bool SlamNormalsDialog::saveViewCos() const
{
	return m_sfCos->isChecked();
}

void SlamNormalsDialog::saveSettings() const
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("quality", m_quality->currentIndex());
	st.setValue("cellCm", m_cell->value());
	st.setValue("maxCellCm", m_maxCell->value());
	st.setValue("surfaceMm", m_noise->value());
	st.setValue("cylinders", m_cyl->isChecked());
	st.setValue("skipNoise", m_skipNoise->isChecked());
	st.setValue("border", m_border->isChecked());
	st.setValue("oldMethod", m_method->currentIndex() == 1);
	st.setValue("sfRel", m_sfRel->isChecked());
	st.setValue("advanced", m_advToggle->isChecked());
	st.setValue("voxelCm", m_voxel->value());
	st.setValue("k", m_k->value());
	st.setValue("curv", m_curv->value());
	st.setValue("cand", m_cand->value());
	st.setValue("consensus", m_consensus->isChecked());
	st.setValue("sfCurv", m_sfCurv->isChecked());
	st.setValue("sfCos", m_sfCos->isChecked());
	st.endGroup();
}
