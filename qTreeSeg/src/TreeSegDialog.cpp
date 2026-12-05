#include "TreeSegDialog.h"
#include "JobProfile.h"

#include <algorithm>

#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QSettings>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QListWidget>
#include <QFileInfo>
#include <QInputDialog>
#include <QMessageBox>
#include <QScrollArea>
#include <QScreen>
#include <QGuiApplication>
#include <QFrame>

#include <ccPointCloud.h>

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

QSpinBox* ispin(int minV, int maxV, const QString& tip)
{
	auto* s = new QSpinBox;
	s->setRange(minV, maxV);
	s->setToolTip(tip);
	return s;
}

QHBoxLayout* fileRow(QWidget* parent, QLineEdit* edit, QWidget* lead, const QString& title, const QString& filter, QCheckBox* toCheck)
{
	auto* h = new QHBoxLayout;
	if (lead)
		h->addWidget(lead);
	h->addWidget(edit, 1);
	auto* b = new QPushButton("...");
	b->setMaximumWidth(30);
	QObject::connect(b, &QPushButton::clicked, parent, [=]() {
		QString f = QFileDialog::getSaveFileName(parent, title, edit->text(), filter);
		if (!f.isEmpty())
		{
			edit->setText(f);
			if (toCheck)
				toCheck->setChecked(true);
		}
	});
	h->addWidget(b);
	return h;
}

// checkbox + value in one row
QWidget* withValue(QCheckBox* c, QWidget* v, QWidget* v2 = nullptr, const QString& l2 = QString())
{
	auto* w = new QWidget;
	auto* h = new QHBoxLayout(w);
	h->setContentsMargins(0, 0, 0, 0);
	h->addWidget(c);
	h->addStretch();
	h->addWidget(v);
	if (v2)
	{
		if (!l2.isEmpty())
			h->addWidget(new QLabel(l2));
		h->addWidget(v2);
	}
	QObject::connect(c, &QCheckBox::toggled, v, &QWidget::setEnabled);
	if (v2)
		QObject::connect(c, &QCheckBox::toggled, v2, &QWidget::setEnabled);
	return w;
}
} // namespace

// =====================================================================================
// DXF options

DxfOptionsWidget::DxfOptionsWidget(bool withEnableSwitch, QWidget* parent)
    : QWidget(parent)
{
	auto* main = new QVBoxLayout(this);
	m_path = new QLineEdit;
	if (withEnableSwitch)
	{
		m_enable = new QCheckBox("Exportovať DXF");
		main->addLayout(fileRow(this, m_path, m_enable, "DXF", "DXF (*.dxf)", m_enable));
	}
	else
	{
		main->addLayout(fileRow(this, m_path, new QLabel("Súbor DXF:"), "DXF", "DXF (*.dxf)", nullptr));
	}

	m_body = new QWidget;
	auto* cols = new QHBoxLayout(m_body);
	cols->setContentsMargins(0, 0, 0, 0);
	main->addWidget(m_body);

	// --- trees (2D)
	auto* gTree = new QGroupBox("Stromy – pôdorys");
	auto* vTree = new QVBoxLayout(gTree);
	m_crowns = new QCheckBox("Priemet koruny (vrstva KORUNY)");
	m_crownHull = new QRadioButton("konvexný obal");
	m_crownCircle = new QRadioButton("kružnica (priemer z plochy koruny)");
	m_crownAtHeight = new QRadioButton("vo výške najširšieho miesta koruny");
	m_crownOnTerrain = new QRadioButton("na teréne");
	auto* bgShape = new QButtonGroup(this);
	bgShape->addButton(m_crownHull);
	bgShape->addButton(m_crownCircle);
	auto* bgZ = new QButtonGroup(this);
	bgZ->addButton(m_crownAtHeight);
	bgZ->addButton(m_crownOnTerrain);
	auto* crownOpts = new QWidget;
	auto* gl = new QGridLayout(crownOpts);
	gl->setContentsMargins(20, 0, 0, 0);
	gl->addWidget(new QLabel("Tvar:"), 0, 0);
	gl->addWidget(m_crownHull, 0, 1);
	gl->addWidget(m_crownCircle, 1, 1);
	gl->addWidget(new QLabel("Výška:"), 2, 0);
	gl->addWidget(m_crownAtHeight, 2, 1);
	gl->addWidget(m_crownOnTerrain, 3, 1);
	connect(m_crowns, &QCheckBox::toggled, crownOpts, &QWidget::setEnabled);
	m_stemPoints = new QCheckBox("Poloha kmeňa – bod pri zemi (KMENE)");
	m_dbh = new QCheckBox("Kruh DBH vo výške 1,3 m (KMENE_DBH)");
	m_labels = new QCheckBox("Textový popis: číslo, výška, DBH (POPIS)");
	m_blocks = new QCheckBox("Blok STROM s atribútmi (STROMY)");
	m_blocks->setToolTip("Atribúty: CISLO, VYSKA, DBH_CM, KORUNA_PRIEMER, KORUNA_PLOCHA, KMEN_NAJDENY");
	m_textH = spin(0.05, 5.0, 0.05, 2, "m", "Výška textu popisov");
	m_zone = new QCheckBox("Ochranné pásmo (OCHRANNE_PASMO)");
	m_zone->setToolTip("Priemet koruny zväčšený o zadanú vzdialenosť (STN 83 7010: 1,5 m), na teréne");
	m_zoneDist = spin(0.0, 20.0, 0.5, 2, "m", "Rozšírenie priemetu koruny");
	m_qc = new QCheckBox("Označiť stromy na kontrolu (QC_KONTROLA)");
	m_qc->setToolTip("Červený kruh a kód problému pri stromoch, ktoré kontrola kvality označila");
	m_circlesAsPoly = new QCheckBox("Kružnice ako polylínie (pre CloudCompare)");
	m_circlesAsPoly->setToolTip("CloudCompare nenačíta z DXF kružnice (CIRCLE). Zapnuté: kružnice sa zapíšu ako uzavreté 3D polylínie, ktoré otvorí CC aj CAD.\nVypnuté: skutočné kružnice pre CAD (Bentley, AutoCAD).");
	vTree->addWidget(m_crowns);
	vTree->addWidget(crownOpts);
	vTree->addWidget(m_stemPoints);
	vTree->addWidget(m_dbh);
	vTree->addWidget(m_labels);
	vTree->addWidget(m_blocks);
	vTree->addWidget(withValue(m_zone, m_zoneDist));
	vTree->addWidget(m_qc);
	auto* th = new QHBoxLayout;
	th->addWidget(new QLabel("Výška textu"));
	th->addStretch();
	th->addWidget(m_textH);
	vTree->addLayout(th);
	vTree->addWidget(m_circlesAsPoly);
	vTree->addStretch();

	// --- trees (3D)
	auto* g3 = new QGroupBox("Stromy – 3D tvar");
	auto* v3 = new QVBoxLayout(g3);
	m_axis = new QCheckBox("Os kmeňa (KMENE_OS)");
	m_axisMode = new QComboBox;
	m_axisMode->addItems({"lomená čiara cez rezy", "zjednodušená lomená čiara", "priamka päta – vrch kmeňa"});
	m_axisMode->setToolTip("Typ čiary osi kmeňa");
	m_skelSmooth = new QCheckBox("vyhladiť");
	m_skelSmooth->setToolTip("Vypnuté: lomené čiary cez uzly kostry. Zapnuté: vyhladené čiary.");
	m_sections = new QCheckBox("Rezy kmeňa po (KMENE_REZY)");
	m_sectionStep = spin(0.1, 10.0, 0.5, 2, "m", "Interval priečnych rezov kmeňa (kružnice)");
	m_layers = new QCheckBox("Rezy korunou po (KORUNY_REZY)");
	m_layerStep = spin(0.25, 20.0, 0.5, 2, "m", "Interval vodorovných obrysov koruny");
	m_skeleton = new QCheckBox("Kostra: konáre a vedľajšie kmene (KOSTRA)");
	m_minBranch = spin(0.2, 20.0, 0.5, 1, "m", "Kratšie bočné konáre sa vynechajú");
	m_branchOrder = ispin(0, 5, "0 = len hlavná os, 1 = + konáre, 2 = + ich konáre ...");
	v3->addWidget(withValue(m_axis, m_axisMode));
	v3->addWidget(withValue(m_sections, m_sectionStep));
	v3->addWidget(withValue(m_layers, m_layerStep));
	v3->addWidget(m_skeleton);
	auto* skOpts = new QWidget;
	auto* sk = new QFormLayout(skOpts);
	sk->setContentsMargins(20, 0, 0, 0);
	sk->addRow("Min. dĺžka konára", m_minBranch);
	sk->addRow("Úroveň vetvenia", m_branchOrder);
	sk->addRow("Čiary kostry", m_skelSmooth);
	connect(m_skeleton, &QCheckBox::toggled, skOpts, &QWidget::setEnabled);
	v3->addWidget(skOpts);
	v3->addStretch();

	// --- terrain
	auto* gT = new QGroupBox("Terén a podrast");
	auto* vT = new QVBoxLayout(gT);
	m_contours = new QCheckBox("Vrstevnice po");
	m_contourStep = spin(0.05, 50.0, 0.25, 2, "m", "Interval vrstevníc (VRSTEVNICE)");
	m_majorEvery = ispin(1, 50, "Každá n-tá vrstevnica je hlavná (VRSTEVNICE_HLAVNE)");
	m_spots = new QCheckBox("Body terénu s kótami po");
	m_spotStep = spin(0.5, 200.0, 1.0, 1, "m", "Rozostup bodov terénu (TEREN_BODY, TEREN_KOTY)");
	m_understory = new QCheckBox("Kroviny a husto zarastené plochy (PODRAST)");
	m_understory->setToolTip("Plochy podrastu (vegetácia pod výškou podrastu, ktorá nepatrí stromu) zakreslené na teréne");
	m_underMode = new QComboBox;
	m_underMode->addItems({"konvexný obal plochy", "detailný obrys"});
	m_underMode->setToolTip("Konvexný obal: jedna uzavretá čiara okolo každej plochy krovín, priemet na terén (DTM, prípadne z leteckého lidaru)");
	m_underLabels = new QCheckBox("Popis: max. výška a plocha (PODRAST_POPIS)");
	m_shrubMinH = spin(0.0, 5.0, 0.1, 2, "m", "Nižšia vegetácia (tráva, byliny) sa ignoruje");
	m_shrubMerge = spin(0.0, 20.0, 0.5, 1, "m", "Plochy krovín bližšie ako táto vzdialenosť sa spoja do jednej");
	m_shrubMinArea = spin(0.0, 1000.0, 1.0, 1, "m²", "Menšie plochy sa nekreslia");
	auto* undOpts = new QWidget;
	auto* fu = new QFormLayout(undOpts);
	fu->setContentsMargins(20, 0, 0, 0);
	fu->addRow("Tvar", m_underMode);
	fu->addRow("Min. výška", m_shrubMinH);
	fu->addRow("Spojiť do", m_shrubMerge);
	fu->addRow("Min. plocha", m_shrubMinArea);
	fu->addRow(m_underLabels);
	connect(m_understory, &QCheckBox::toggled, undOpts, &QWidget::setEnabled);
	vT->addWidget(withValue(m_contours, m_contourStep, m_majorEvery, "hlavná každá"));
	vT->addWidget(withValue(m_spots, m_spotStep));
	vT->addWidget(m_understory);
	vT->addWidget(undOpts);
	vT->addStretch();

	auto* right = new QVBoxLayout;
	right->addWidget(g3);
	right->addWidget(gT);
	cols->addWidget(gTree);
	cols->addLayout(right);

	if (m_enable)
		connect(m_enable, &QCheckBox::toggled, this, &DxfOptionsWidget::updateEnabled);
	resetDefaults();
	loadSettings();
}

void DxfOptionsWidget::updateEnabled()
{
	bool on = !m_enable || m_enable->isChecked();
	m_body->setEnabled(on);
	m_path->setEnabled(on);
}

void DxfOptionsWidget::resetDefaults()
{
	treeseg::DxfOptions o;
	treeseg::AnalysisParams ap;
	if (m_enable)
		m_enable->setChecked(false);
	m_crowns->setChecked(o.crowns);
	(o.crownAsCircle ? m_crownCircle : m_crownHull)->setChecked(true);
	(o.crownAtWidestHeight ? m_crownAtHeight : m_crownOnTerrain)->setChecked(true);
	m_stemPoints->setChecked(o.stemPoints);
	m_dbh->setChecked(o.dbhCircles);
	m_labels->setChecked(o.labels);
	m_blocks->setChecked(o.blocks);
	m_qc->setChecked(o.qcMarkers);
	m_zone->setChecked(o.protectionZone);
	m_zoneDist->setValue(o.protectionDist);
	m_axis->setChecked(o.stemAxis);
	m_axisMode->setCurrentIndex(o.axisMode);
	m_skelSmooth->setChecked(ap.skeletonSmooth);
	m_sections->setChecked(o.stemSections);
	m_sectionStep->setValue(ap.stemSectionStep);
	m_layers->setChecked(o.crownLayers);
	m_layerStep->setValue(ap.crownLayerStep);
	m_skeleton->setChecked(o.skeleton);
	m_minBranch->setValue(ap.minBranchLength);
	m_branchOrder->setValue(ap.skeletonMaxOrder);
	m_contours->setChecked(o.contours);
	m_contourStep->setValue(o.contourStep);
	m_majorEvery->setValue(o.majorEvery);
	m_spots->setChecked(o.spotHeights);
	m_spotStep->setValue(o.spotSpacing);
	m_understory->setChecked(o.understory);
	m_underMode->setCurrentIndex(o.understoryMode == 1 ? 0 : 1);
	m_underLabels->setChecked(o.understoryLabels);
	m_shrubMinH->setValue(ap.shrubMinHeight);
	m_shrubMerge->setValue(ap.shrubMergeDist);
	m_shrubMinArea->setValue(ap.shrubMinArea);
	m_textH->setValue(o.textHeight);
	m_circlesAsPoly->setChecked(o.circlesAsPolylines);
	updateEnabled();
}

bool DxfOptionsWidget::exportEnabled() const { return (!m_enable || m_enable->isChecked()) && !m_path->text().trimmed().isEmpty(); }
QString DxfOptionsWidget::path() const { return m_path->text().trimmed(); }

treeseg::DxfOptions DxfOptionsWidget::options() const
{
	treeseg::DxfOptions o;
	o.crowns = m_crowns->isChecked();
	o.crownAsCircle = m_crownCircle->isChecked();
	o.crownAtWidestHeight = m_crownAtHeight->isChecked();
	o.stemPoints = m_stemPoints->isChecked();
	o.dbhCircles = m_dbh->isChecked();
	o.labels = m_labels->isChecked();
	o.blocks = m_blocks->isChecked();
	o.qcMarkers = m_qc->isChecked();
	o.protectionZone = m_zone->isChecked();
	o.protectionDist = m_zoneDist->value();
	o.stemAxis = m_axis->isChecked();
	o.axisMode = m_axisMode->currentIndex();
	o.stemSections = m_sections->isChecked();
	o.crownLayers = m_layers->isChecked();
	o.skeleton = m_skeleton->isChecked();
	o.contours = m_contours->isChecked();
	o.contourStep = m_contourStep->value();
	o.majorEvery = m_majorEvery->value();
	o.spotHeights = m_spots->isChecked();
	o.spotSpacing = m_spotStep->value();
	o.understory = m_understory->isChecked();
	o.understoryMode = m_underMode->currentIndex() == 0 ? 1 : 0;
	o.understoryLabels = m_underLabels->isChecked();
	o.understoryMinArea = m_shrubMinArea->value();
	o.textHeight = m_textH->value();
	o.circlesAsPolylines = m_circlesAsPoly->isChecked();
	return o;
}

void DxfOptionsWidget::applyTo(treeseg::AnalysisParams& ap) const
{
	ap.stemSectionStep = m_sectionStep->value();
	ap.crownLayerStep = m_layers->isChecked() ? m_layerStep->value() : 0.0;
	ap.computeSkeleton = m_skeleton->isChecked();
	ap.minBranchLength = m_minBranch->value();
	ap.skeletonMaxOrder = m_branchOrder->value();
	ap.skeletonSmooth = m_skelSmooth->isChecked();
	ap.shrubMinHeight = m_shrubMinH->value();
	ap.shrubMergeDist = m_shrubMerge->value();
	ap.shrubMinArea = m_shrubMinArea->value();
}

void DxfOptionsWidget::loadSettings(const QString& group)
{
	QSettings s;
	s.beginGroup(group);
	auto b = [&](QCheckBox* w, const char* k) { w->setChecked(s.value(k, w->isChecked()).toBool()); };
	auto d = [&](QDoubleSpinBox* w, const char* k) { w->setValue(s.value(k, w->value()).toDouble()); };
	auto i = [&](QSpinBox* w, const char* k) { w->setValue(s.value(k, w->value()).toInt()); };
	if (m_enable)
		b(m_enable, "enable");
	m_path->setText(s.value("path", m_path->text()).toString());
	b(m_crowns, "crowns");
	(s.value("crownCircle", m_crownCircle->isChecked()).toBool() ? m_crownCircle : m_crownHull)->setChecked(true);
	(s.value("crownAtHeight", m_crownAtHeight->isChecked()).toBool() ? m_crownAtHeight : m_crownOnTerrain)->setChecked(true);
	b(m_stemPoints, "stemPoints");
	b(m_dbh, "dbh");
	b(m_labels, "labels");
	b(m_blocks, "blocks");
	b(m_qc, "qc");
	b(m_zone, "zone");
	d(m_zoneDist, "zoneDist");
	b(m_axis, "axis");
	m_axisMode->setCurrentIndex(s.value("axisMode", m_axisMode->currentIndex()).toInt());
	b(m_skelSmooth, "skelSmooth");
	b(m_sections, "sections");
	d(m_sectionStep, "sectionStep");
	b(m_layers, "layers");
	d(m_layerStep, "layerStep");
	b(m_skeleton, "skeleton");
	d(m_minBranch, "minBranch");
	i(m_branchOrder, "branchOrder");
	b(m_contours, "contours");
	d(m_contourStep, "contourStep");
	i(m_majorEvery, "majorEvery");
	b(m_spots, "spots");
	d(m_spotStep, "spotStep");
	b(m_understory, "understory");
	m_underMode->setCurrentIndex(s.value("underMode", m_underMode->currentIndex()).toInt());
	b(m_underLabels, "underLabels");
	d(m_shrubMinH, "shrubMinH");
	d(m_shrubMerge, "shrubMerge");
	d(m_shrubMinArea, "shrubMinArea");
	d(m_textH, "textH");
	b(m_circlesAsPoly, "circlesAsPoly");
	s.endGroup();
	updateEnabled();
}

void DxfOptionsWidget::saveSettings(const QString& group) const
{
	QSettings s;
	s.beginGroup(group);
	if (m_enable)
		s.setValue("enable", m_enable->isChecked());
	s.setValue("path", m_path->text());
	s.setValue("crowns", m_crowns->isChecked());
	s.setValue("crownCircle", m_crownCircle->isChecked());
	s.setValue("crownAtHeight", m_crownAtHeight->isChecked());
	s.setValue("stemPoints", m_stemPoints->isChecked());
	s.setValue("dbh", m_dbh->isChecked());
	s.setValue("labels", m_labels->isChecked());
	s.setValue("blocks", m_blocks->isChecked());
	s.setValue("qc", m_qc->isChecked());
	s.setValue("zone", m_zone->isChecked());
	s.setValue("zoneDist", m_zoneDist->value());
	s.setValue("axis", m_axis->isChecked());
	s.setValue("axisMode", m_axisMode->currentIndex());
	s.setValue("skelSmooth", m_skelSmooth->isChecked());
	s.setValue("sections", m_sections->isChecked());
	s.setValue("sectionStep", m_sectionStep->value());
	s.setValue("layers", m_layers->isChecked());
	s.setValue("layerStep", m_layerStep->value());
	s.setValue("skeleton", m_skeleton->isChecked());
	s.setValue("minBranch", m_minBranch->value());
	s.setValue("branchOrder", m_branchOrder->value());
	s.setValue("contours", m_contours->isChecked());
	s.setValue("contourStep", m_contourStep->value());
	s.setValue("majorEvery", m_majorEvery->value());
	s.setValue("spots", m_spots->isChecked());
	s.setValue("spotStep", m_spotStep->value());
	s.setValue("understory", m_understory->isChecked());
	s.setValue("underMode", m_underMode->currentIndex());
	s.setValue("underLabels", m_underLabels->isChecked());
	s.setValue("shrubMinH", m_shrubMinH->value());
	s.setValue("shrubMerge", m_shrubMerge->value());
	s.setValue("shrubMinArea", m_shrubMinArea->value());
	s.setValue("textH", m_textH->value());
	s.setValue("circlesAsPoly", m_circlesAsPoly->isChecked());
	s.endGroup();
}

// =====================================================================================
// segmentation dialog

TreeSegDialog::TreeSegDialog(QWidget* parent, const std::vector<ccPointCloud*>& groundCandidates)
    : QDialog(parent)
    , m_groundCandidates(groundCandidates)
{
	setWindowTitle("TreeSeg – segmentácia stromov");

	m_voxel = spin(0.02, 0.5, 0.01, 3, "m", "Pracovné rozlíšenie grafu. 5 cm pre husté SLAM/TLS, 8–10 cm pre veľmi veľké mračná, 15 cm pre dron.");
	m_dataType = new QComboBox;
	m_dataType->addItems({"Pozemný sken (SLAM, TLS)", "Letecký sken zhora (dron, ALS)"});
	m_dataType->setToolTip("Pozemný sken: stromy rastú od nájdených kmeňov.\n"
	                       "Letecký sken: stromy rastú od vrcholov korún (z mapy výšok porastu); kmene, ktoré sú zhora vidieť, sa k nim pripoja.\n"
	                       "Pri zmene sa nastaví vhodná veľkosť voxelu, medzera grafu a vzdialenosť podrastu.");
	m_useIntensity = new QCheckBox("Použiť intenzitu pri hľadaní kmeňov (pole Intensity)");
	m_useIntensity->setToolTip("Letecký sken: kmene a hrubé konáre odrážajú výrazne viac ako konáriky a kríky. Kmene sa hľadajú len z jasných bodov "
	                           "(prah sa určí automaticky z intenzity vegetácie), falošné kmene v krovinách odpadnú.");
	connect(m_dataType, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
		treeseg::Params d;
		m_voxel->setValue(i == 1 ? 0.15 : d.voxelSize);
		m_graphRadius->setValue(i == 1 ? 0.6 : d.graphRadius);
		m_underDist->setValue(i == 1 ? 3.0 : d.understoryDist);
	});
	m_groundTol = spin(0.0, 1.0, 0.05, 2, "m", "Body nižšie nad DTM sú terén.");
	m_stemMinH = spin(0.0, 5.0, 0.1, 2, "m", "Spodná hranica pásma hľadania kmeňov (výška nad terénom).");
	m_stemMaxH = spin(1.0, 20.0, 0.5, 2, "m", "Horná hranica pásma hľadania kmeňov.");
	m_verticality = spin(0.5, 0.99, 0.01, 2, "", "Min. zvislosť povrchu kmeňa (1-|nz|). Nižšia = viac kmeňov, aj falošných.");
	m_minStemLength = spin(0.3, 10.0, 0.1, 2, "m", "Min. viditeľná výška kmeňa. Nižšia hodnota nájde viac kmeňov v zakrytých porastoch.");
	m_maxStemBase = spin(0.3, 10.0, 0.1, 2, "m", "Kmeň musí byť viditeľný pod touto výškou.");
	m_maxStemWidth = spin(0.1, 3.0, 0.05, 2, "m", "Max. priemer kmeňa.");
	m_graphRadius = spin(0.05, 1.0, 0.01, 2, "m", "Najväčšia medzera, ktorú môže strom preklenúť.");
	m_gapPenalty = spin(1.0, 4.0, 0.1, 1, "", "Cena hrany = dĺžka^p. Vyššia hodnota lepšie oddelí dotýkajúce sa koruny.");
	m_descent = spin(0.0, 20.0, 0.5, 1, "m", "Obnova skrytých kmeňov: nízka vegetácia dosiahnuteľná len zostupom aspoň o túto hodnotu z koruny je kmeň nenájdeného stromu. 0 = vypnuté.");
	m_underH = spin(0.0, 10.0, 0.1, 2, "m", "Vegetácia nižšie ako táto výška ... (pri solitéroch s nízkymi konármi napr. 0,5 m)");
	m_underDist = spin(0.0, 10.0, 0.1, 2, "m", "... a ďalej od kmeňa je podrast. Cez podrast sa susedné stromy nespájajú.");
	m_minTreeH = spin(0.5, 50.0, 0.5, 2, "m", "Nižšie stromy sa preradia do podrastu.");
	m_stemless = new QCheckBox("Vytvoriť stromy aj z vysokých zhlukov bez nájdeného kmeňa");
	m_structFilter = new QCheckBox("Vyradiť stavby (ploty, prístrešky, fasády)");
	m_structFilter->setToolTip("Objekt, ktorý vyrástol z kmeňa (stĺpik, rám dverí, tyč), ale jeho „koruna“ je z veľkej časti rovinná\n"
	                           "(plot, pergola, prístrešok, fasáda s oknami), nie je strom – body ostanú nezaradené.\n"
	                           "Skutočné koruny (s lístím aj bez) majú rovinných miest najviac ~8 %, hranica je 12 %.");
	m_hedgeFilter = new QCheckBox("Živé ploty a tyče nie sú stromy");
	m_hedgeFilter->setToolTip("Vegetácia bez nájdeného kmeňa, aspoň 3× dlhšia ako široká a najviac 2,5 m široká, je živý plot → podrast.\n"
	                          "Objekt bez kmeňa užší ako 0,5 m (tyč, rúra, stĺp) nie je strom.");
	m_wallFilter = new QCheckBox("Vylúčiť rovné plochy (steny, ploty, strechy)");
	m_wallFilter->setToolTip("Plocha, ktorá je na šírke väčšej ako kmeň rovná (stena, betónový plot, bok auta), nemôže byť kmeň.\n"
	                         "Jej body nebudú kmeňom ani súčasťou stromu, ostanú nezaradené.");
	m_wallWidth = spin(0.5, 10.0, 0.1, 1, "m", "Min. vodorovná šírka rovnej plochy. Menej ako ~1,2 m môže zachytiť aj veľmi hrubé kmene.");
	m_wallHeight = spin(0.3, 10.0, 0.1, 1, "m", "Min. výška rovnej plochy.");
	m_wallTol = spin(0.005, 0.2, 0.005, 3, "m", "Max. odchýlka od roviny (RMS). Šum SLAM, zdvojené steny po drifte → väčšia hodnota.");
	connect(m_wallFilter, &QCheckBox::toggled, m_wallWidth, &QWidget::setEnabled);
	connect(m_wallFilter, &QCheckBox::toggled, m_wallHeight, &QWidget::setEnabled);
	connect(m_wallFilter, &QCheckBox::toggled, m_wallTol, &QWidget::setEnabled);
	m_firstNumber = ispin(1, 999999, "Číslo prvého stromu (napr. pokračovanie existujúcej inventarizácie)");

	m_addHag = new QCheckBox("Pridať scalar field 'HeightAboveGround'");
	m_split = new QCheckBox("Každý strom ako samostatné mračno");
	m_splitUnder = new QCheckBox("Terén a podrast ako samostatné mračná");
	m_saveCsv = new QCheckBox("Uložiť tabuľku stromov (CSV)");
	m_csvPath = new QLineEdit;
	m_savePdf = new QCheckBox("PDF report");
	m_savePdf->setToolTip("Súhrn, histogramy, situácia stromov, zoznam stromov a kontrola kvality");
	m_pdfPath = new QLineEdit;
	m_lasClass = new QCheckBox("Zapísať LAS klasifikáciu (pole Classification: 2 terén, 3 nízka / 4 stredná vegetácia = podrast, 5 stromy)");
	m_lasClass->setToolTip("Výsledok sa zapíše aj do štandardnej LAS klasifikácie. Iné triedy, ktoré mračno už má (6 a vyššie, napr. budovy), ostanú zachované.");
	m_saveCloud = new QCheckBox("Uložiť klasifikované mračno");
	m_cloudPath = new QLineEdit;

	auto* gGen = new QGroupBox("Všeobecné");
	auto* fGen = new QFormLayout(gGen);
	fGen->addRow("Typ dát", m_dataType);
	fGen->addRow(m_useIntensity);
	fGen->addRow("Veľkosť voxelu", m_voxel);
	fGen->addRow("Tolerancia terénu", m_groundTol);
	fGen->addRow("Číslovať od", m_firstNumber);
	m_tileMillions = spin(0, 500, 5, 0, "mil. bodov", "Mračná väčšie ako tento počet bodov sa spracujú po dlaždiciach (menej pamäte). Dlaždice majú nepravidelný tvar: z mapy výšok porastu (CHM) sa nájdu koruny a hranice dlaždíc vedú cez najnižšie miesta medzi nimi, takže nerozdelia strom. 0 = vypnuté.");
	m_tileOverlap = spin(2, 50, 1, 1, "m", "Okolie dlaždice, ktoré sa spracuje navyše, aby stromy pri hranici mali celý kontext (kmene a koruny susedov).");
	fGen->addRow("Dlaždice nad", m_tileMillions);
	fGen->addRow("Presah dlaždíc", m_tileOverlap);

	// --- terrain source
	auto* gTer = new QGroupBox("Terén");
	auto* vTer = new QVBoxLayout(gTer);
	m_terrainSlam = new QRadioButton("Vypočítať z mračna");
	m_terrainExt = new QRadioButton("Z klasifikovaného mračna (letecký lidar, alebo trieda terénu priamo v tomto mračne)");
	m_terrainExt->setToolTip("Terén sa vytvorí z bodov danej triedy iného mračna načítaného v CloudCompare (napr. LAZ z leteckého laserového skenovania s triedou 2 = terén).\n"
	                         "Body SLAM mračna blízko tohto terénu dostanú triedu terén.");
	m_groundCloud = new QComboBox;
	for (ccPointCloud* c : m_groundCandidates)
		m_groundCloud->addItem(c->getName());
	m_groundField = new QComboBox;
	m_groundField->setEditable(true);
	m_groundClass = ispin(0, 255, "Kód triedy terénu (ASPRS: 2)");
	m_groundAlign = new QCheckBox("Vyrovnať výškový posun automaticky");
	m_groundAlign->setToolTip("Odhadne systematický výškový rozdiel medzi SLAM mračnom a lidarom (vypíše sa do konzoly) a odstráni ho.");
	auto* extW = new QWidget;
	auto* fExt = new QFormLayout(extW);
	fExt->setContentsMargins(20, 0, 0, 0);
	fExt->addRow("Mračno", m_groundCloud);
	fExt->addRow("Scalar field", m_groundField);
	fExt->addRow("Trieda terénu", m_groundClass);
	fExt->addRow(m_groundAlign);
	vTer->addWidget(m_terrainSlam);
	vTer->addWidget(m_terrainExt);
	vTer->addWidget(extW);
	auto* bgT = new QButtonGroup(this);
	bgT->addButton(m_terrainSlam);
	bgT->addButton(m_terrainExt);
	auto fillFields = [this]() {
		QString cur = m_groundField->currentText();
		m_groundField->clear();
		int k = m_groundCloud->currentIndex();
		if (k >= 0 && k < int(m_groundCandidates.size()))
		{
			ccPointCloud* c = m_groundCandidates[k];
			for (unsigned i = 0; i < c->getNumberOfScalarFields(); ++i)
				m_groundField->addItem(QString::fromStdString(c->getScalarFieldName(int(i))));
		}
		int idx = m_groundField->findText(cur.isEmpty() ? QString("Classification") : cur);
		if (idx < 0)
			idx = m_groundField->findText("Classification");
		if (idx >= 0)
			m_groundField->setCurrentIndex(idx);
		else
			m_groundField->setEditText(cur.isEmpty() ? QString("Classification") : cur);
	};
	connect(m_groundCloud, QOverload<int>::of(&QComboBox::currentIndexChanged), this, fillFields);
	fillFields();
	connect(m_terrainExt, &QRadioButton::toggled, extW, &QWidget::setEnabled);
	m_groundExtWidget = extW;
	if (m_groundCandidates.empty())
	{
		m_terrainExt->setEnabled(false);
		m_terrainExt->setToolTip("Najprv načítaj klasifikované mračno (napr. LAZ z leteckého lidaru) do CloudCompare.");
	}

	auto* gStem = new QGroupBox("Detekcia kmeňov");
	auto* fStem = new QFormLayout(gStem);
	fStem->addRow("Pásmo od", m_stemMinH);
	fStem->addRow("Pásmo do", m_stemMaxH);
	fStem->addRow("Min. zvislosť", m_verticality);
	fStem->addRow("Min. dĺžka kmeňa", m_minStemLength);
	fStem->addRow("Max. výška päty kmeňa", m_maxStemBase);
	fStem->addRow("Max. priemer kmeňa", m_maxStemWidth);

	auto* gGrow = new QGroupBox("Rast korún");
	auto* fGrow = new QFormLayout(gGrow);
	fGrow->addRow("Tolerancia medzier", m_graphRadius);
	fGrow->addRow("Penalizácia medzier", m_gapPenalty);
	fGrow->addRow("Zostup skrytého kmeňa", m_descent);

	auto* gUnd = new QGroupBox("Podrast");
	auto* fUnd = new QFormLayout(gUnd);
	fUnd->addRow("Výška podrastu", m_underH);
	fUnd->addRow("Min. vzdialenosť od kmeňa", m_underDist);
	fUnd->addRow("Min. výška stromu", m_minTreeH);
	fUnd->addRow(m_stemless);

	auto* gWall = new QGroupBox("Steny a ploty");
	auto* fWall = new QFormLayout(gWall);
	fWall->addRow(m_structFilter);
	fWall->addRow(m_hedgeFilter);
	fWall->addRow(m_wallFilter);
	fWall->addRow("Min. šírka", m_wallWidth);
	fWall->addRow("Min. výška", m_wallHeight);
	fWall->addRow("Tolerancia roviny", m_wallTol);

	auto* gOut = new QGroupBox("Výstup");
	auto* vOut = new QVBoxLayout(gOut);
	vOut->addWidget(m_addHag);
	vOut->addWidget(m_split);
	vOut->addWidget(m_splitUnder);
	vOut->addLayout(fileRow(this, m_csvPath, m_saveCsv, "Tabuľka stromov", "CSV (*.csv)", m_saveCsv));
	vOut->addLayout(fileRow(this, m_pdfPath, m_savePdf, "PDF report", "PDF (*.pdf)", m_savePdf));
	vOut->addWidget(m_lasClass);
	vOut->addLayout(fileRow(this, m_cloudPath, m_saveCloud, "Klasifikované mračno", "LAZ (*.laz);;LAS (*.las);;BIN (*.bin)", m_saveCloud));
	m_together = new QCheckBox("Spracovať vybrané mračná spolu (dlaždice jedného územia)");
	m_together->setToolTip("Mračná sú časti (dlaždice) jedného územia: spoja sa pred segmentáciou, takže stromy na hranici medzi nimi sa nerozdelia a čísla stromov sú jedinečné. Výsledky sa zapíšu späť do každého mračna, CSV / DXF / PDF bude spoločné.");
	m_together->setChecked(true);
	m_together->setVisible(false);
	vOut->insertWidget(0, m_together);

	auto* segTab = new QWidget;
	auto* cols = new QHBoxLayout;
	auto* left = new QVBoxLayout;
	left->addWidget(gGen);
	left->addWidget(gTer);
	left->addWidget(gStem);
	left->addStretch();
	auto* right = new QVBoxLayout;
	right->addWidget(gGrow);
	right->addWidget(gUnd);
	right->addWidget(gWall);
	right->addStretch();
	cols->addLayout(left);
	cols->addLayout(right);
	auto* segL = new QVBoxLayout(segTab);
	segL->addLayout(cols);
	segL->addWidget(gOut);

	m_dxf = new DxfOptionsWidget(true);

	// scrollable tabs for small screens
	auto scroll = [](QWidget* w) {
		auto* sa = new QScrollArea;
		sa->setWidget(w);
		sa->setWidgetResizable(true);
		sa->setFrameShape(QFrame::NoFrame);
		return sa;
	};
	auto* tabs = new QTabWidget;
	tabs->addTab(scroll(segTab), "Segmentácia");
	tabs->addTab(scroll(m_dxf), "DXF export");
	m_tabs = tabs;
	m_outGroup = gOut;
	m_terGroup = gTer;

	auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults);
	buttons->button(QDialogButtonBox::RestoreDefaults)->setText("Predvolené");
	buttons->button(QDialogButtonBox::Cancel)->setText("Zrušiť");
	connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
	connect(buttons->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked, this, [this, tabs]() {
		if (tabs->currentIndex() == 0)
			resetDefaults();
		else
			m_dxf->resetDefaults();
	});

	// named presets
	m_preset = new QComboBox;
	m_preset->setMinimumWidth(220);
	m_preset->setToolTip("Uložené sady nastavení segmentácie aj DXF exportu");
	auto* bLoad = new QPushButton("Načítať");
	auto* bSave = new QPushButton("Uložiť ako…");
	auto* bDel = new QPushButton("Zmazať");
	for (QPushButton* b : {bLoad, bSave, bDel})
		b->setAutoDefault(false);
	connect(bLoad, &QPushButton::clicked, this, [this]() { applyPreset(m_preset->currentText()); });
	connect(bSave, &QPushButton::clicked, this, &TreeSegDialog::savePreset);
	connect(bDel, &QPushButton::clicked, this, &TreeSegDialog::deletePreset);
	auto* presetRow = new QHBoxLayout;
	presetRow->addWidget(new QLabel("Predvoľba:"));
	presetRow->addWidget(m_preset, 1);
	presetRow->addWidget(bLoad);
	presetRow->addWidget(bSave);
	presetRow->addWidget(bDel);

	m_profileRow = new QHBoxLayout;
	auto* main = new QVBoxLayout(this);
	main->addLayout(m_profileRow);
	main->addLayout(presetRow);
	main->addWidget(tabs);
	main->addWidget(buttons);

	resetDefaults();
	loadSettings();
	refreshPresets(QSettings().value("qTreeSegPresets/last").toString());
	m_groundExtWidget->setEnabled(m_terrainExt->isChecked());
	// fit the screen
	QSize hint = segTab->sizeHint().expandedTo(m_dxf->sizeHint()) + QSize(40, 110);
	if (QScreen* scr = QGuiApplication::primaryScreen())
	{
		QRect av = scr->availableGeometry();
		resize(std::min(hint.width() + 30, av.width() - 40), std::min(hint.height() + 30, av.height() - 60));
	}
}

void TreeSegDialog::resetDefaults()
{
	treeseg::Params p;
	m_dataType->setCurrentIndex(0);
	m_useIntensity->setChecked(true);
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
	m_wallFilter->setChecked(p.wallFilter);
	m_structFilter->setChecked(p.structureFilter);
	m_hedgeFilter->setChecked(p.hedgeFilter);
	m_wallWidth->setValue(p.wallMinWidth);
	m_wallHeight->setValue(p.wallMinHeight);
	m_wallTol->setValue(p.wallTolerance);
	m_firstNumber->setValue(1);
	m_tileMillions->setValue(20);
	m_tileOverlap->setValue(12);
	m_terrainSlam->setChecked(true);
	m_groundClass->setValue(2);
	m_groundAlign->setChecked(true);
	m_addHag->setChecked(true);
	m_split->setChecked(false);
	m_splitUnder->setChecked(false);
	m_saveCsv->setChecked(false);
	m_savePdf->setChecked(false);
	m_lasClass->setChecked(true);
	m_saveCloud->setChecked(false);
}

namespace
{
const char* kBuiltinDense = "Hustý les (predvolené)";
const char* kBuiltinSolitary = "Solitéry / park";
const char* kBuiltinAerial = "Dron / letecký sken zhora";
bool isBuiltin(const QString& n) { return n == kBuiltinDense || n == kBuiltinSolitary || n == kBuiltinAerial; }
QString presetGroup(const QString& name) { return "qTreeSegPresets/user/" + QString(name).replace('/', '_').replace('\\', '_'); }
} // namespace

void TreeSegDialog::refreshPresets(const QString& select)
{
	m_preset->blockSignals(true);
	m_preset->clear();
	m_preset->addItem(kBuiltinDense);
	m_preset->addItem(kBuiltinSolitary);
	m_preset->addItem(kBuiltinAerial);
	QSettings s;
	s.beginGroup("qTreeSegPresets/user");
	for (const QString& g : s.childGroups())
		m_preset->addItem(s.value(g + "/name", g).toString());
	s.endGroup();
	int i = m_preset->findText(select);
	m_preset->setCurrentIndex(i >= 0 ? i : 0);
	m_preset->blockSignals(false);
}

void TreeSegDialog::applyPreset(const QString& name)
{
	if (isBuiltin(name))
	{
		resetDefaults();
		m_dxf->resetDefaults();
		if (name == kBuiltinAerial)
		{
			// seen from above: trees from their tops, coarser graph, sparse lower crowns
			m_dataType->setCurrentIndex(1);
			m_voxel->setValue(0.15);
			m_graphRadius->setValue(0.6);
			m_underDist->setValue(3.0);
		}
		if (name == kBuiltinSolitary)
		{
			// open-grown trees: low branches belong to the tree, little understory
			m_underH->setValue(0.5);
			m_underDist->setValue(2.0);
			m_minStemLength->setValue(1.0);
			m_gapPenalty->setValue(2.0);
			m_minTreeH->setValue(2.0);
		}
		return;
	}
	QString g = presetGroup(name);
	if (!QSettings().childGroups().contains("qTreeSegPresets"))
		return;
	loadSettings(g + "/seg");
	m_dxf->loadSettings(g + "/dxf");
}

void TreeSegDialog::savePreset()
{
	bool ok = false;
	QString cur = m_preset->currentText();
	if (isBuiltin(cur))
		cur.clear();
	QString name = QInputDialog::getText(this, "Uložiť predvoľbu", "Názov predvoľby:", QLineEdit::Normal, cur, &ok).trimmed();
	if (!ok || name.isEmpty())
		return;
	if (isBuiltin(name))
	{
		QMessageBox::warning(this, "TreeSeg", "Vstavanú predvoľbu nemožno prepísať, zvoľ iný názov.");
		return;
	}
	QString g = presetGroup(name);
	saveSettings(g + "/seg");
	m_dxf->saveSettings(g + "/dxf");
	QSettings().setValue(g + "/name", name);
	refreshPresets(name);
}

void TreeSegDialog::deletePreset()
{
	QString name = m_preset->currentText();
	if (isBuiltin(name))
		return;
	if (QMessageBox::question(this, "TreeSeg", QString("Zmazať predvoľbu '%1'?").arg(name)) != QMessageBox::Yes)
		return;
	QSettings().remove(presetGroup(name));
	refreshPresets();
}

void TreeSegDialog::setRegionMode(const QString& title)
{
	// only the segmentation parameters: no outputs, no DXF, terrain = the ground of the edited cloud
	setWindowTitle(title);
	m_outGroup->setVisible(false);
	m_terGroup->setVisible(false);
	m_tabs->setTabVisible(1, false);
	for (QWidget* w : {static_cast<QWidget*>(m_firstNumber), static_cast<QWidget*>(m_tileMillions), static_cast<QWidget*>(m_tileOverlap)})
	{
		w->setVisible(false);
		if (auto* form = qobject_cast<QFormLayout*>(w->parentWidget() ? w->parentWidget()->layout() : nullptr))
			if (QWidget* label = form->labelForField(w))
				label->setVisible(false);
	}
	m_regionMode = true;
	if (QSettings().childGroups().contains(kRegionGroup))
		loadSettings(kRegionGroup);
}

void TreeSegDialog::accept()
{
	if (m_regionMode)
		saveSettings(kRegionGroup);
	QDialog::accept();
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
	p.wallFilter = m_wallFilter->isChecked();
	p.structureFilter = m_structFilter->isChecked();
	p.hedgeFilter = m_hedgeFilter->isChecked();
	p.wallMinWidth = m_wallWidth->value();
	p.wallMinHeight = m_wallHeight->value();
	p.wallTolerance = m_wallTol->value();
	p.graphRadius = std::max(p.graphRadius, 2.0 * p.voxelSize);
	p.aerial = m_dataType->currentIndex() == 1;
	return p;
}

bool TreeSegDialog::useIntensity() const { return m_useIntensity->isChecked(); }

bool TreeSegDialog::addHeightField() const { return m_addHag->isChecked(); }

void TreeSegDialog::setupProfile(ccPointCloud* pc)
{
	// job profile shared by the SLAM plugins: Forest -> dense forest, Garden -> solitary trees
	auto apply = [this](int prof) {
		if (prof == slamkit::PROFILE_FOREST)
			applyPreset(kBuiltinDense);
		else if (prof == slamkit::PROFILE_GARDEN)
			applyPreset(kBuiltinSolitary);
	};
	m_profileRow->addWidget(new QLabel(QString::fromUtf8("Profil zákazky:")));
	m_profileRow->addWidget(slamkit::profileCombo(pc, apply), 1);
	if (slamkit::profileChangedFor("qTreeSeg", pc))
		apply(slamkit::jobProfile(pc));
}

void TreeSegDialog::preferClassifiedGround(ccPointCloud* pc)
{
	const auto it = std::find(m_groundCandidates.begin(), m_groundCandidates.end(), pc);
	if (!pc || it == m_groundCandidates.end())
		return;
	m_terrainExt->setChecked(true);
	m_groundCloud->setCurrentIndex(int(it - m_groundCandidates.begin()));
	const int f = m_groundField->findText("Classification");
	if (f >= 0)
		m_groundField->setCurrentIndex(f);
	else
		m_groundField->setEditText("Classification");
	m_groundClass->setValue(2);
	m_groundAlign->setChecked(false); // the same cloud: no vertical offset
	m_terrainExt->setToolTip(m_terrainExt->toolTip() + QString::fromUtf8("\n\nMračno má terén z pluginu SLAM terén (Classification = 2) – predvolene sa použije on."));
}

ccPointCloud* TreeSegDialog::groundCloud() const
{
	if (!m_terrainExt->isChecked())
		return nullptr;
	int k = m_groundCloud->currentIndex();
	return (k >= 0 && k < int(m_groundCandidates.size())) ? m_groundCandidates[k] : nullptr;
}
QString TreeSegDialog::groundField() const { return m_groundField->currentText().trimmed(); }
int TreeSegDialog::groundClass() const { return m_groundClass->value(); }
bool TreeSegDialog::alignGroundHeight() const { return m_groundAlign->isChecked(); }
bool TreeSegDialog::splitTrees() const { return m_split->isChecked(); }
bool TreeSegDialog::exportUnderstory() const { return m_splitUnder->isChecked(); }
QString TreeSegDialog::csvPath() const { return m_saveCsv->isChecked() ? m_csvPath->text() : QString(); }
QString TreeSegDialog::pdfPath() const { return m_savePdf->isChecked() ? m_pdfPath->text().trimmed() : QString(); }
int TreeSegDialog::firstNumber() const { return m_firstNumber->value(); }
size_t TreeSegDialog::tilePoints() const { return size_t(m_tileMillions->value() * 1e6); }
double TreeSegDialog::tileOverlap() const { return m_tileOverlap->value(); }
bool TreeSegDialog::lasClassification() const { return m_lasClass->isChecked(); }
void TreeSegDialog::setCloudCount(int count)
{
	m_together->setVisible(count > 1);
	m_together->setText(QString("Spracovať %1 vybrané mračná spolu (dlaždice jedného územia)").arg(count));
}
bool TreeSegDialog::processTogether() const { return m_together && !m_together->isHidden() && m_together->isChecked(); }
QString TreeSegDialog::classifiedCloudPath() const { return m_saveCloud->isChecked() ? m_cloudPath->text().trimmed() : QString(); }

void TreeSegDialog::loadSettings(const QString& group)
{
	QSettings s;
	s.beginGroup(group);
	auto ld = [&](QDoubleSpinBox* w, const char* k) { w->setValue(s.value(k, w->value()).toDouble()); };
	m_dataType->setCurrentIndex(s.value("dataType", m_dataType->currentIndex()).toInt());
	m_useIntensity->setChecked(s.value("useIntensity", m_useIntensity->isChecked()).toBool());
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
	ld(m_wallWidth, "wallWidth");
	ld(m_wallHeight, "wallHeight");
	ld(m_wallTol, "wallTol");
	m_wallFilter->setChecked(s.value("wallFilter", m_wallFilter->isChecked()).toBool());
	m_structFilter->setChecked(s.value("structFilter", m_structFilter->isChecked()).toBool());
	m_hedgeFilter->setChecked(s.value("hedgeFilter", m_hedgeFilter->isChecked()).toBool());
	ld(m_tileMillions, "tileMillions");
	ld(m_tileOverlap, "tileOverlap");
	m_stemless->setChecked(s.value("stemless", m_stemless->isChecked()).toBool());
	m_firstNumber->setValue(s.value("firstNumber", m_firstNumber->value()).toInt());
	if (s.value("terrainExt", false).toBool() && m_terrainExt->isEnabled())
		m_terrainExt->setChecked(true);
	else
		m_terrainSlam->setChecked(true);
	{
		QString gc = s.value("groundCloud").toString();
		int gi = m_groundCloud->findText(gc);
		if (gi >= 0)
			m_groundCloud->setCurrentIndex(gi);
		QString gf = s.value("groundField", "Classification").toString();
		int fi = m_groundField->findText(gf);
		if (fi >= 0)
			m_groundField->setCurrentIndex(fi);
		else
			m_groundField->setEditText(gf);
	}
	m_groundClass->setValue(s.value("groundClass", m_groundClass->value()).toInt());
	m_groundAlign->setChecked(s.value("groundAlign", m_groundAlign->isChecked()).toBool());
	m_addHag->setChecked(s.value("addHag", m_addHag->isChecked()).toBool());
	m_split->setChecked(s.value("split", m_split->isChecked()).toBool());
	m_splitUnder->setChecked(s.value("splitUnder", m_splitUnder->isChecked()).toBool());
	m_saveCsv->setChecked(s.value("saveCsv", m_saveCsv->isChecked()).toBool());
	m_csvPath->setText(s.value("csvPath", m_csvPath->text()).toString());
	m_savePdf->setChecked(s.value("savePdf", m_savePdf->isChecked()).toBool());
	m_pdfPath->setText(s.value("pdfPath", m_pdfPath->text()).toString());
	m_lasClass->setChecked(s.value("lasClass", m_lasClass->isChecked()).toBool());
	m_saveCloud->setChecked(s.value("saveCloud", m_saveCloud->isChecked()).toBool());
	m_cloudPath->setText(s.value("cloudPath", m_cloudPath->text()).toString());
	s.endGroup();
}

void TreeSegDialog::saveSettings(const QString& group) const
{
	QSettings s;
	s.beginGroup(group);
	s.setValue("dataType", m_dataType->currentIndex());
	s.setValue("useIntensity", m_useIntensity->isChecked());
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
	s.setValue("wallFilter", m_wallFilter->isChecked());
	s.setValue("structFilter", m_structFilter->isChecked());
	s.setValue("hedgeFilter", m_hedgeFilter->isChecked());
	s.setValue("wallWidth", m_wallWidth->value());
	s.setValue("wallHeight", m_wallHeight->value());
	s.setValue("wallTol", m_wallTol->value());
	s.setValue("tileMillions", m_tileMillions->value());
	s.setValue("tileOverlap", m_tileOverlap->value());
	s.setValue("stemless", m_stemless->isChecked());
	s.setValue("firstNumber", m_firstNumber->value());
	s.setValue("terrainExt", m_terrainExt->isChecked());
	s.setValue("groundCloud", m_groundCloud->currentText());
	s.setValue("groundField", m_groundField->currentText());
	s.setValue("groundClass", m_groundClass->value());
	s.setValue("groundAlign", m_groundAlign->isChecked());
	s.setValue("addHag", m_addHag->isChecked());
	s.setValue("split", m_split->isChecked());
	s.setValue("splitUnder", m_splitUnder->isChecked());
	s.setValue("saveCsv", m_saveCsv->isChecked());
	s.setValue("csvPath", m_csvPath->text());
	s.setValue("savePdf", m_savePdf->isChecked());
	s.setValue("pdfPath", m_pdfPath->text());
	s.setValue("lasClass", m_lasClass->isChecked());
	s.setValue("saveCloud", m_saveCloud->isChecked());
	s.setValue("cloudPath", m_cloudPath->text());
	s.endGroup();
	if (group == "qTreeSeg2")
	{
		m_dxf->saveSettings();
		QSettings ps;
		ps.setValue("qTreeSegPresets/last", m_preset->currentText());
	}
}

// =====================================================================================
// export dialog

TreeExportDialog::TreeExportDialog(QWidget* parent, const std::vector<ccPointCloud*>& groundCandidates)
    : QDialog(parent)
    , m_groundCandidates(groundCandidates)
{
	setWindowTitle("TreeSeg – export DXF / CSV z TreeID");
	m_dxf = new DxfOptionsWidget(false);
	m_saveCsv = new QCheckBox("Uložiť tabuľku stromov (CSV)");
	m_csvPath = new QLineEdit;
	m_savePdf = new QCheckBox("PDF report");
	m_pdfPath = new QLineEdit;
	auto* info = new QLabel("Použije scalar fieldy TreeID a TreeClass vybraného mračna (aj po ručných úpravách). Segmentácia sa nespúšťa.");
	info->setWordWrap(true);
	// terrain for the drawing
	m_groundCloud = new QComboBox;
	m_groundCloud->addItem("body terénu tohto mračna (TreeClass = 1)");
	for (ccPointCloud* c : m_groundCandidates)
		m_groundCloud->addItem("klasifikované mračno: " + c->getName());
	m_groundCloud->setToolTip("Terén pre priemet do výkresu (kroviny, koruny na teréne, vrstevnice, päty kmeňov).\n"
	                          "Klasifikované mračno (napr. letecký lidar) treba mať načítané v CloudCompare.");
	m_groundField = new QLineEdit("Classification");
	m_groundClass = new QSpinBox;
	m_groundClass->setRange(0, 255);
	m_groundClass->setValue(2);
	m_groundAlign = new QCheckBox("Vyrovnať výškový posun");
	auto* terRow = new QHBoxLayout;
	terRow->addWidget(new QLabel("Terén:"));
	terRow->addWidget(m_groundCloud, 1);
	terRow->addWidget(new QLabel("pole"));
	terRow->addWidget(m_groundField);
	terRow->addWidget(new QLabel("trieda"));
	terRow->addWidget(m_groundClass);
	terRow->addWidget(m_groundAlign);
	auto updTer = [this]() {
		bool ext = m_groundCloud->currentIndex() > 0;
		m_groundField->setEnabled(ext);
		m_groundClass->setEnabled(ext);
		m_groundAlign->setEnabled(ext);
	};
	connect(m_groundCloud, QOverload<int>::of(&QComboBox::currentIndexChanged), this, updTer);
	m_lasClass = new QCheckBox("Aktualizovať LAS klasifikáciu (pole Classification) podľa TreeID / TreeClass");
	m_together = new QCheckBox("Vybrané mračná spolu: jeden výkres, tabuľka a report");
	m_together->setToolTip("Pre mračná segmentované spolu (dlaždice jedného územia). Stromy na hranici mračien sa vyhodnotia celé.");
	m_together->setChecked(true);
	m_together->setVisible(false);
	auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	buttons->button(QDialogButtonBox::Cancel)->setText("Zrušiť");
	connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
	auto* main = new QVBoxLayout(this);
	main->addWidget(info);
	main->addWidget(m_dxf);
	main->addLayout(fileRow(this, m_csvPath, m_saveCsv, "Tabuľka stromov", "CSV (*.csv)", m_saveCsv));
	main->addLayout(fileRow(this, m_pdfPath, m_savePdf, "PDF report", "PDF (*.pdf)", m_savePdf));
	main->addLayout(terRow);
	main->addWidget(m_lasClass);
	main->addWidget(m_together);
	main->addWidget(buttons);
	QSettings s;
	s.beginGroup("qTreeSegExport");
	{
		int gi = m_groundCloud->findText(s.value("groundCloud").toString());
		if (gi >= 0)
			m_groundCloud->setCurrentIndex(gi);
		m_groundField->setText(s.value("groundField", "Classification").toString());
		m_groundClass->setValue(s.value("groundClass", 2).toInt());
		m_groundAlign->setChecked(s.value("groundAlign", true).toBool());
		m_lasClass->setChecked(s.value("lasClass", true).toBool());
	}
	updTer();
	m_saveCsv->setChecked(s.value("saveCsv", false).toBool());
	m_csvPath->setText(s.value("csvPath", "").toString());
	m_savePdf->setChecked(s.value("savePdf", false).toBool());
	m_pdfPath->setText(s.value("pdfPath", "").toString());
	s.endGroup();
}

QString TreeExportDialog::pdfPath() const { return m_savePdf->isChecked() ? m_pdfPath->text().trimmed() : QString(); }

QString TreeExportDialog::csvPath() const { return m_saveCsv->isChecked() ? m_csvPath->text().trimmed() : QString(); }

void TreeExportDialog::saveSettings() const
{
	m_dxf->saveSettings();
	QSettings s;
	s.beginGroup("qTreeSegExport");
	s.setValue("saveCsv", m_saveCsv->isChecked());
	s.setValue("csvPath", m_csvPath->text());
	s.setValue("savePdf", m_savePdf->isChecked());
	s.setValue("pdfPath", m_pdfPath->text());
	s.setValue("groundCloud", m_groundCloud->currentText());
	s.setValue("groundField", m_groundField->text());
	s.setValue("groundClass", m_groundClass->value());
	s.setValue("groundAlign", m_groundAlign->isChecked());
	s.setValue("lasClass", m_lasClass->isChecked());
	s.endGroup();
}

bool TreeExportDialog::lasClassification() const { return m_lasClass->isChecked(); }
void TreeExportDialog::setCloudCount(int count) { m_together->setVisible(count > 1); }
bool TreeExportDialog::processTogether() const { return !m_together->isHidden() && m_together->isChecked(); }
ccPointCloud* TreeExportDialog::groundCloud() const
{
	int k = m_groundCloud->currentIndex() - 1;
	return (k >= 0 && k < int(m_groundCandidates.size())) ? m_groundCandidates[k] : nullptr;
}
QString TreeExportDialog::groundField() const { return m_groundField->text().trimmed(); }
int TreeExportDialog::groundClass() const { return m_groundClass->value(); }
bool TreeExportDialog::alignGroundHeight() const { return m_groundAlign->isChecked(); }

// =====================================================================================
// batch dialog

TreeBatchDialog::TreeBatchDialog(QWidget* parent)
    : QDialog(parent)
{
	setWindowTitle("TreeSeg – dávkové spracovanie");
	m_list = new QListWidget;
	m_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
	m_list->setMinimumHeight(160);
	auto* add = new QPushButton("Pridať súbory…");
	auto* rem = new QPushButton("Odobrať");
	auto* clr = new QPushButton("Vyčistiť");
	for (QPushButton* b : {add, rem, clr})
		b->setAutoDefault(false);
	connect(add, &QPushButton::clicked, this, [this]() {
		QSettings s;
		QStringList f = QFileDialog::getOpenFileNames(this, "Mračná bodov", s.value("qTreeSegBatch/lastDir").toString(),
		                                              "Mračná (*.las *.laz *.ply *.bin *.e57 *.txt *.asc *.xyz *.pts);;Všetky súbory (*.*)");
		if (f.isEmpty())
			return;
		s.setValue("qTreeSegBatch/lastDir", QFileInfo(f.front()).absolutePath());
		for (const QString& x : f)
			if (m_list->findItems(x, Qt::MatchExactly).isEmpty())
				m_list->addItem(x);
	});
	connect(rem, &QPushButton::clicked, this, [this]() { qDeleteAll(m_list->selectedItems()); });
	connect(clr, &QPushButton::clicked, m_list, &QListWidget::clear);
	auto* fileBtns = new QVBoxLayout;
	fileBtns->addWidget(add);
	fileBtns->addWidget(rem);
	fileBtns->addWidget(clr);
	fileBtns->addStretch();
	auto* files = new QHBoxLayout;
	files->addWidget(m_list, 1);
	files->addLayout(fileBtns);

	m_out = new QLineEdit;
	auto* outBtn = new QPushButton("...");
	outBtn->setMaximumWidth(30);
	connect(outBtn, &QPushButton::clicked, this, [this]() {
		QString d = QFileDialog::getExistingDirectory(this, "Výstupný priečinok", m_out->text());
		if (!d.isEmpty())
			m_out->setText(d);
	});
	auto* outRow = new QHBoxLayout;
	outRow->addWidget(new QLabel("Výstupný priečinok:"));
	outRow->addWidget(m_out, 1);
	outRow->addWidget(outBtn);

	m_saveCloud = new QCheckBox("Segmentované mračno (TreeID, TreeClass, TreeQC)");
	m_format = new QComboBox;
	m_format->addItem("BIN (CloudCompare)", "bin");
	m_format->addItem("LAZ", "laz");
	m_csv = new QCheckBox("Tabuľka stromov (CSV)");
	m_dxf = new QCheckBox("Výkres (DXF) – podľa nastavení na záložke DXF export");
	m_pdf = new QCheckBox("PDF report");
	auto* gOut = new QGroupBox("Výstupy (názov = názov vstupného súboru)");
	auto* vOut = new QVBoxLayout(gOut);
	auto* cloudRow = new QHBoxLayout;
	cloudRow->addWidget(m_saveCloud);
	cloudRow->addWidget(m_format);
	cloudRow->addStretch();
	vOut->addLayout(cloudRow);
	vOut->addWidget(m_csv);
	vOut->addWidget(m_dxf);
	vOut->addWidget(m_pdf);
	m_together = new QCheckBox("Súbory sú dlaždice jedného územia – spracovať spolu");
	m_together->setToolTip("Súbory sú časti (dlaždice) jedného územia: spoja sa pred segmentáciou, takže stromy na hranici sa nerozdelia. Všetky súbory sa načítajú naraz (potrebuje viac pamäte). Každé mračno sa uloží samostatne, CSV / DXF / PDF budú spoločné (názov podľa prvého súboru + _spolu).");

	m_presetInfo = new QLabel("Použijú sa naposledy použité nastavenia segmentácie a DXF exportu.");
	m_presetInfo->setWordWrap(true);
	auto* edit = new QPushButton("Nastavenia segmentácie…");
	edit->setAutoDefault(false);
	connect(edit, &QPushButton::clicked, this, &TreeBatchDialog::editSettingsRequested);
	auto* setRow = new QHBoxLayout;
	setRow->addWidget(m_presetInfo, 1);
	setRow->addWidget(edit);

	auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	buttons->button(QDialogButtonBox::Ok)->setText("Spustiť");
	buttons->button(QDialogButtonBox::Cancel)->setText("Zrušiť");
	connect(buttons, &QDialogButtonBox::accepted, this, [this]() {
		if (m_list->count() == 0 || m_out->text().trimmed().isEmpty())
		{
			QMessageBox::warning(this, "TreeSeg", "Pridaj aspoň jeden súbor a zadaj výstupný priečinok.");
			return;
		}
		accept();
	});
	connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

	auto* main = new QVBoxLayout(this);
	main->addWidget(new QLabel("Vstupné súbory:"));
	main->addLayout(files);
	main->addWidget(m_together);
	main->addLayout(outRow);
	main->addWidget(gOut);
	main->addLayout(setRow);
	main->addWidget(buttons);
	resize(640, 520);

	QSettings s;
	s.beginGroup("qTreeSegBatch");
	m_out->setText(s.value("out").toString());
	m_saveCloud->setChecked(s.value("saveCloud", true).toBool());
	m_format->setCurrentIndex(std::max(0, m_format->findData(s.value("format", "bin"))));
	m_csv->setChecked(s.value("csv", true).toBool());
	m_dxf->setChecked(s.value("dxf", false).toBool());
	m_pdf->setChecked(s.value("pdf", true).toBool());
	m_together->setChecked(s.value("together", false).toBool());
	s.endGroup();
}

QStringList TreeBatchDialog::files() const
{
	QStringList r;
	for (int i = 0; i < m_list->count(); ++i)
		r << m_list->item(i)->text();
	return r;
}
QString TreeBatchDialog::outputFolder() const { return m_out->text().trimmed(); }
bool TreeBatchDialog::saveCloud() const { return m_saveCloud->isChecked(); }
QString TreeBatchDialog::cloudFormat() const { return m_format->currentData().toString(); }
bool TreeBatchDialog::csv() const { return m_csv->isChecked(); }
bool TreeBatchDialog::dxf() const { return m_dxf->isChecked(); }
bool TreeBatchDialog::pdf() const { return m_pdf->isChecked(); }
bool TreeBatchDialog::together() const { return m_together->isChecked(); }

void TreeBatchDialog::saveSettings() const
{
	QSettings s;
	s.beginGroup("qTreeSegBatch");
	s.setValue("out", m_out->text());
	s.setValue("saveCloud", m_saveCloud->isChecked());
	s.setValue("format", m_format->currentData());
	s.setValue("csv", m_csv->isChecked());
	s.setValue("dxf", m_dxf->isChecked());
	s.setValue("pdf", m_pdf->isChecked());
	s.setValue("together", m_together->isChecked());
	s.endGroup();
}
