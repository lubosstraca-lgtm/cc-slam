#include "SlamNormalsDialog.h"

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
#include <QVBoxLayout>

#include <algorithm>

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
	if (!pc)
		return {};
	QString best;
	int bestScore = 0;
	for (unsigned i = 0; i < pc->getNumberOfScalarFields(); ++i)
	{
		const QString name = sfName(pc, i);
		QString s = name.toLower();
		s.remove(' ').remove('_').remove('-');
		int score = 0;
		if (s == "gpstime")
			score = 3;
		else if (s.contains("gps") && s.contains("time"))
			score = 2;
		else if (s == "time" || s == "timestamp" || s.contains("gps"))
			score = 1;
		if (score > bestScore)
		{
			bestScore = score;
			best = name;
		}
	}
	return best;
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
	auto* fEst = new QFormLayout(gEst);
	m_voxel = new QDoubleSpinBox;
	m_voxel->setRange(0.0, 10.0);
	m_voxel->setDecimals(2);
	m_voxel->setSingleStep(0.25);
	m_voxel->setSuffix(" cm");
	m_voxel->setSpecialValueText("všetky body");
	m_voxel->setToolTip("Normály sa počítajú na pracovnom mračne (jeden bod na voxel) a prenesú sa na všetky body\n"
	                    "podľa roviny, na ktorej bod leží. 1 cm je overené optimum pre SLAM interiéry.");
	fEst->addRow("Pracovný voxel:", m_voxel);
	m_k = new QSpinBox;
	m_k->setRange(10, 300);
	m_k->setToolTip("Počet susedov pre odhad roviny (PCA)");
	fEst->addRow("Susedia (k):", m_k);
	m_curv = new QDoubleSpinBox;
	m_curv->setRange(0.0005, 0.1);
	m_curv->setDecimals(4);
	m_curv->setSingleStep(0.001);
	m_curv->setToolTip("Body s vyššou krivosťou sa považujú za hranové a dostanú normálu suseda,\n"
	                   "ktorého celé okolie leží na tej istej ploche (ostré hrany)");
	fEst->addRow("Prah krivosti hrany:", m_curv);
	m_cand = new QSpinBox;
	m_cand->setRange(20, 500);
	m_cand->setToolTip("Koľko okolitých bodov sa preskúma pri hľadaní normály pre hranový bod");
	fEst->addRow("Kandidáti pri hrane:", m_cand);
	m_consensus = new QCheckBox("Zjednotiť znamienko so susedmi na tej istej rovine");
	m_consensus->setToolTip("Opraví ojedinelé zle orientované body (zmiešané odrazy na hranách, šikmé pohľady)");
	fEst->addRow(m_consensus);
	main->addWidget(gEst);

	// ---- output
	auto* gOut = new QGroupBox("Výstup");
	auto* vOut = new QVBoxLayout(gOut);
	vOut->addWidget(new QLabel("Normály sa zapíšu do mračna (existujúce sa prepíšu)."));
	m_sfCurv = new QCheckBox("Scalar field „SN Curvature“ (krivosť – ukazovateľ hrán)");
	m_sfCos = new QCheckBox("Scalar field „SN View Cos“ (|cos| uhla medzi normálou a lúčom skenera)");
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
			              "Na overovacích dátach súhlasí 97 % znamienok s výpočtom s trajektóriou.");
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
	m_voxel->setValue(st.value("voxelCm", m_voxel->value()).toDouble());
	m_k->setValue(st.value("k", m_k->value()).toInt());
	m_curv->setValue(st.value("curv", m_curv->value()).toDouble());
	m_cand->setValue(st.value("cand", m_cand->value()).toInt());
	m_consensus->setChecked(st.value("consensus", m_consensus->isChecked()).toBool());
	m_sfCurv->setChecked(st.value("sfCurv", m_sfCurv->isChecked()).toBool());
	m_sfCos->setChecked(st.value("sfCos", m_sfCos->isChecked()).toBool());
	st.endGroup();
}

void SlamNormalsDialog::restoreDefaults()
{
	const slamnrm::Params d;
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
	p.workSpacing = float(m_voxel->value() / 100.0);
	p.k = m_k->value();
	p.curvThresh = float(m_curv->value());
	p.candK = std::max(m_cand->value(), m_k->value());
	p.consensus = m_consensus->isChecked();
	return p;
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
	st.setValue("voxelCm", m_voxel->value());
	st.setValue("k", m_k->value());
	st.setValue("curv", m_curv->value());
	st.setValue("cand", m_cand->value());
	st.setValue("consensus", m_consensus->isChecked());
	st.setValue("sfCurv", m_sfCurv->isChecked());
	st.setValue("sfCos", m_sfCos->isChecked());
	st.endGroup();
}
