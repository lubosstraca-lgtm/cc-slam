#include "NormalsWindow.h"

#include "CloudUtil.h"

// CloudCompare
#include <ccPointCloud.h>

// Qt
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>

namespace win = slamkit::win;

namespace
{
const char* kGroup = "qSlamNormals";

void fillFields(QComboBox* c, const ccPointCloud* pc)
{
	for (unsigned i = 0; pc && i < pc->getNumberOfScalarFields(); ++i)
		c->addItem(QString::fromStdString(pc->getScalarFieldName(int(i))));
	const QString g = pc ? slamkit::guessTimeField(pc) : QString();
	if (!g.isEmpty())
		c->setCurrentText(g);
}
} // namespace

NormalsWindow::NormalsWindow(ccMainAppInterface* app)
    : RunWindow(app, "SLAM normály", "Voxely, stĺpy, triedy šumu, polia času a výstupu, pôvodná metóda. Bežne ich netreba meniť.")
{
	auto check = [](const QString& text, const QString& tip = QString()) {
		auto* c = new QCheckBox(text);
		c->setToolTip(tip);
		return c;
	};

	// ---- the settings
	{
		auto* f = m_settings->page("Výpočet");
		m_method = new QComboBox;
		m_method->addItem("Nová (voxely viacerých veľkostí)");
		m_method->addItem("Pôvodná (najbližší susedia)");
		m_method->setToolTip("Pôvodná metóda ostáva na porovnanie. Je niekoľkonásobne pomalšia a na rovných plochách menej presná.");
		f->addRow("Metóda:", m_method);
		m_cell = win::spin(0.3, 10.0, 1, 0.5, " cm",
		                   "Rovina sa počíta z 3 × 3 × 3 voxelov. Pre SLAM je 2 cm overené optimum, 1 cm zachová úzke profily.\n"
		                   "Menej ako 1 cm má zmysel len pri presnom statickom skeneri a zníženej hrúbke povrchu.\n"
		                   "Iná hodnota ako pri Jemné, Bežné a Rýchle prepne kvalitu na Vlastné.");
		f->addRow("Najmenší voxel:", m_cell);
		m_maxCell = win::spin(0.3, 40.0, 1, 1.0, " cm",
		                      "Voxely sa zdvojnásobujú od najmenšieho po tento. Na rovných plochách sa použije najväčší, v ktorom povrch nehrubne.\n"
		                      "Väčší než 8 cm už skresľuje obrubníky a schody.");
		f->addRow("Najväčší voxel:", m_maxCell);
		m_noise = win::spin(0.5, 50.0, 1, 1.0, " mm",
		                    "Čo je tenšie, považuje sa za jeden povrch so šumom. 10 mm pre SLAM skener (šum okolo 5 mm), 2 až 3 mm pre statický.");
		m_cyl = check("Rozpoznať stĺpy a rúry (polomer 1 až 28 cm)", "Stĺpom, rúram a kmeňom sa preloží valec a normála bodu mieri kolmo od jeho osi.");
		f->addRow(m_cyl);
		m_skipNoise = check("Vynechať šum (triedy 7 a 18 – odrazy z Ghostov)",
		                    "Body označené v poli Classification ako šum neovplyvnia normály ostatných bodov. Samy normálu dostanú.");
		f->addRow(m_skipNoise);
		m_border = check("Na okraji použiť aj body susedných dlaždíc",
		                 "Pás 25 cm z ostatných zapnutých mračien v strome sa použije pri výpočte normál na okraji tohto mračna.\n"
		                 "Mračná, ktoré sa s ním prekrývajú (iný sken toho istého miesta, kópia), sa nepoužijú.");
		m_consensus = check("Zjednotiť znamienko so susedmi na tej istej rovine", "Opraví ojedinelé zle orientované body (zmiešané odrazy na hranách, šikmé pohľady)");
		f->addRow(m_consensus);
	}
	{
		auto* f = m_settings->page("Vstup a výstup");
		m_cloudTime = new QComboBox;
		win::narrow(m_cloudTime);
		m_cloudTime->setToolTip("Nájde sa samo, meniť ho treba len pri nezvyčajnom názve poľa.");
		f->addRow("GPS čas v mračne:", m_cloudTime);
		m_trajTime = new QComboBox;
		win::narrow(m_trajTime);
		m_trajTime->setToolTip(m_cloudTime->toolTip());
		f->addRow("GPS čas v trajektórii:", m_trajTime);
		m_sfNormals = check("Zapísať normály aj do polí Nx, Ny, Nz",
		                    "Zložky normály ako skalárne polia: dajú sa podľa nich body filtrovať a uložia sa aj do LAS.\n"
		                    "Zaberú 12 bajtov na bod (100 mil. bodov = 1,2 GB pamäte).");
		f->addRow(m_sfNormals);
		m_sfRel = check("Zapísať „SN Reliability“ (spoľahlivosť normály 0 až 1)",
		                "Blízko 1: čistá rovná plocha, stĺp alebo rúra. Okolo 0,4: tesne pri hrane a v úzkych profiloch.\n"
		                "Blízko 0: zeleň, šum a osamelé body, tam normála nič nehovorí.");
		f->addRow(m_sfRel);
		m_sfCurv = check("Zapísať „SN Curvature“ (krivosť, ukazovateľ hrán)");
		f->addRow(m_sfCurv);
		m_sfCos = check("Zapísať „SN View Cos“ (uhol normály a lúča skenera)", "|cos| uhla medzi normálou a lúčom skenera, len s trajektóriou");
		f->addRow(m_sfCos);
	}
	{
		auto* f = m_settings->page("Pôvodná metóda");
		m_voxel = win::spin(0.0, 10.0, 2, 0.25, " cm",
		                    "Normály sa počítajú na pracovnom mračne (jeden bod na voxel) a prenesú sa na všetky body\n"
		                    "podľa roviny, na ktorej bod leží.");
		m_voxel->setSpecialValueText("všetky body");
		f->addRow("Pracovný voxel:", m_voxel);
		m_k = new QSpinBox;
		m_k->setRange(10, 300);
		m_k->setToolTip("Počet susedov pre odhad roviny (PCA)");
		f->addRow("Susedia (k):", m_k);
		m_curv = win::spin(0.0005, 0.1, 4, 0.001, QString(),
		                   "Body s vyššou krivosťou sa považujú za hranové a dostanú normálu suseda,\n"
		                   "ktorého celé okolie leží na tej istej ploche (ostré hrany)");
		f->addRow("Prah krivosti hrany:", m_curv);
		m_cand = new QSpinBox;
		m_cand->setRange(20, 500);
		m_cand->setToolTip("Koľko okolitých bodov sa preskúma pri hľadaní normály pre hranový bod");
		f->addRow("Kandidáti pri hrane:", m_cand);
	}

	// ---- the choices of every run
	auto* form = new QFormLayout;
	form->setContentsMargins(0, 0, 0, 0);
	m_traj = new win::TrajectoryCombo(app, true);
	m_traj->setToolTip("Dráha skenera s GPS časom. Podľa nej sa určí, na ktorú stranu normály mieria.\n"
	                   "Bez nej sa poloha skenera odhadne z GPS času bodov, bez času podľa geometrie.");
	form->addRow("Trajektória:", m_traj);
	auto* row = new QHBoxLayout;
	row->setSpacing(4);
	const char* names[4] = {"Jemné", "Bežné", "Rýchle", "Vlastné"};
	const char* tips[4] = {"Voxel 1 cm. Zárubne, okenné rámy, koľajnice a iné profily široké niekoľko centimetrov.",
	                       "Voxel 2 cm. Cesty, steny, fasády, terén, stĺpy.",
	                       "Voxel 4 cm. Rýchly náhľad.",
	                       "Voxely sú zmenené v nastaveniach."};
	for (int i = 0; i < 4; ++i)
	{
		m_quality[i] = win::toggle(names[i], tips[i]);
		row->addWidget(m_quality[i], 1);
		connect(m_quality[i], &QToolButton::clicked, this, [this, i](bool) {
			if (i < 3)
				setQuality(i);
			changed();
		});
	}
	form->addRow("Kvalita:", row);
	m_qualityInfo = new win::Hint(QString());
	form->addRow(m_qualityInfo);
	form->addRow("Hrúbka povrchu (šum):", m_noise);
	m_body->addLayout(form);
	m_body->addWidget(m_border);

	connect(m_traj, QOverload<int>::of(&QComboBox::activated), this, [this](int) {
		fillTrajectoryFields();
		changed();
	});
	connect(m_noise, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { changed(); });
	connect(m_border, &QCheckBox::clicked, this, [this](bool) { changed(); });
	connect(m_method, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateMethod(); });

	loadSettings(false);
	updateMethod();
}

void NormalsWindow::cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other)
{
	if (other)
		m_traj->forget();
	m_cloudTime->clear();
	m_cloudTime->addItem("— žiadny —");
	fillFields(m_cloudTime, clouds.front());
}

void NormalsWindow::refreshLists()
{
	const unsigned before = m_traj->currentData().toUInt();
	m_traj->refresh(clouds(), QString(), true, true);
	if (m_traj->currentData().toUInt() != before || m_trajTime->count() == 0)
		fillTrajectoryFields();
}

void NormalsWindow::fillTrajectoryFields()
{
	m_trajTime->clear();
	fillFields(m_trajTime, m_traj->cloud());
	m_trajTime->setEnabled(m_trajTime->count() > 0);
}

bool NormalsWindow::oldMethod() const
{
	return m_method->currentIndex() == 1;
}

int NormalsWindow::quality() const
{
	for (int q = 0; q < 3; ++q)
	{
		slamnrm::Params p;
		slamnrm::setQuality(p, slamnrm::Quality(q));
		if (std::fabs(double(p.cell) * 100.0 - m_cell->value()) < 0.01 && std::fabs(double(p.maxCell) * 100.0 - m_maxCell->value()) < 0.01)
			return q;
	}
	return 3;
}

void NormalsWindow::setQuality(int q)
{
	slamnrm::Params p;
	slamnrm::setQuality(p, slamnrm::Quality(q));
	m_cell->setValue(double(p.cell) * 100.0);
	m_maxCell->setValue(double(p.maxCell) * 100.0);
}

void NormalsWindow::updateMethod()
{
	const bool old = oldMethod();
	for (QWidget* w : std::initializer_list<QWidget*>{m_cell, m_maxCell, m_noise, m_cyl, m_skipNoise, m_border, m_sfRel})
		w->setEnabled(!old);
	for (QWidget* w : std::initializer_list<QWidget*>{m_voxel, m_k, m_curv, m_cand})
		w->setEnabled(old);
}

void NormalsWindow::updateInfo()
{
	// ---- quality
	const bool old = oldMethod();
	const int q = quality();
	for (int i = 0; i < 4; ++i)
	{
		m_quality[i]->setChecked(!old && i == q);
		m_quality[i]->setEnabled(!old);
	}
	m_quality[3]->setVisible(q == 3);
	const QString cell = QString::number(m_cell->value(), 'g', 3);
	m_qualityInfo->setText(old      ? QString("Zapnutá je pôvodná metóda (Nastavenia…), kvalita sa pri nej nevolí.")
	                       : q == 0 ? QString("Voxel 1 cm: aj zárubne, okenné rámy, koľajnice. Trvá asi dvakrát dlhšie.")
	                       : q == 1 ? QString("Voxel 2 cm: cesty, steny, fasády, terén, stĺpy.")
	                       : q == 2 ? QString("Voxel 4 cm: rýchly náhľad, do 4 cm od hrán menej presné.")
	                                : QString("Voxel %1 cm podľa nastavení.").arg(cell));

	// ---- state
	const std::vector<ccPointCloud*> own = clouds();
	const ccPointCloud* traj = m_traj->cloud();
	const bool hasTime = m_cloudTime->currentIndex() > 0;
	bool ok = false;
	QString t;
	if (own.empty())
		t = win::red("Mračno už nie je otvorené.") + " Vyber iné a spusti nástroj znova.";
	else if (traj && !hasTime)
		t = win::red("Mračno nemá GPS čas") + ", podľa trajektórie sa normály nedajú orientovať. Zvoľ „bez trajektórie“.";
	else if (traj && m_trajTime->count() == 0)
		t = win::red("Trajektória nemá pole GPS času.");
	else
	{
		ok = true;
		if (!m_result.isEmpty())
			t = m_result;
		else if (traj)
			t = own.front()->hasNormals() ? "Mračno už normály má, výpočet ich prepíše." : "Normály sa zapíšu do mračna, otočené budú ku skeneru.";
		else if (hasTime)
			t = "Bez trajektórie sa poloha skenera odhadne z GPS času bodov, v zeleni menej spoľahlivo. Ak trajektóriu máš, otvor ju, okno ju nájde.";
		else
			t = win::orange("Mračno nemá GPS čas") + ", normály budú miestami otočené opačne. Sklon plôch bude správny.";
	}
	setState(ok, t);
}

NormalsSettings NormalsWindow::settings() const
{
	NormalsSettings s;
	s.trajectory = m_traj->cloud();
	s.cloudTime = m_cloudTime->currentIndex() > 0 ? m_cloudTime->currentText() : QString();
	s.trajectoryTime = m_trajTime->currentText();
	const bool old = oldMethod();
	slamnrm::Params& p = s.p;
	p.method = old ? slamnrm::Method::Neighbours : slamnrm::Method::Pyramid;
	const int q = quality();
	if (q < 3)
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
	s.skipNoise = m_skipNoise->isChecked() && !old;
	s.neighbours = m_border->isChecked() && !old;
	s.normalFields = m_sfNormals->isChecked();
	s.reliability = m_sfRel->isChecked() && !old;
	s.curvature = m_sfCurv->isChecked();
	s.viewCos = m_sfCos->isChecked();
	return s;
}

QString NormalsWindow::runNow(const std::vector<ccPointCloud*>& clouds)
{
	return compute ? compute(clouds, settings()) : QString();
}

void NormalsWindow::loadSettings(bool defaults)
{
	const slamnrm::Params d;
	QSettings st;
	// the defaults: a group nothing is ever written to
	st.beginGroup(defaults ? QString("qSlamNormalsDefaults") : QString(kGroup));
	setQuality(int(slamnrm::Quality::Normal));
	const int q = st.value("quality", int(slamnrm::Quality::Normal)).toInt();
	if (q >= 0 && q < 3)
		setQuality(q);
	else
	{
		m_cell->setValue(st.value("cellCm", m_cell->value()).toDouble());
		m_maxCell->setValue(st.value("maxCellCm", m_maxCell->value()).toDouble());
	}
	m_method->setCurrentIndex(st.value("oldMethod", false).toBool() ? 1 : 0);
	m_noise->setValue(st.value("surfaceMm", double(d.maxNoise) * 1000.0).toDouble());
	m_cyl->setChecked(st.value("cylinders", d.cylinders).toBool());
	m_skipNoise->setChecked(st.value("skipNoise", true).toBool());
	m_border->setChecked(st.value("border", true).toBool());
	m_consensus->setChecked(st.value("consensus", d.consensus).toBool());
	m_voxel->setValue(st.value("voxelCm", double(d.workSpacing) * 100.0).toDouble());
	m_k->setValue(st.value("k", d.k).toInt());
	m_curv->setValue(st.value("curv", double(d.curvThresh)).toDouble());
	m_cand->setValue(st.value("cand", d.candK).toInt());
	m_sfNormals->setChecked(st.value("sfNormals", true).toBool());
	m_sfRel->setChecked(st.value("sfRel", true).toBool());
	m_sfCurv->setChecked(st.value("sfCurv", true).toBool());
	m_sfCos->setChecked(st.value("sfCos", false).toBool());
}

void NormalsWindow::saveSettings() const
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("quality", quality());
	st.setValue("cellCm", m_cell->value());
	st.setValue("maxCellCm", m_maxCell->value());
	st.setValue("surfaceMm", m_noise->value());
	st.setValue("cylinders", m_cyl->isChecked());
	st.setValue("skipNoise", m_skipNoise->isChecked());
	st.setValue("border", m_border->isChecked());
	st.setValue("oldMethod", oldMethod());
	st.setValue("sfNormals", m_sfNormals->isChecked());
	st.setValue("sfRel", m_sfRel->isChecked());
	st.setValue("voxelCm", m_voxel->value());
	st.setValue("k", m_k->value());
	st.setValue("curv", m_curv->value());
	st.setValue("cand", m_cand->value());
	st.setValue("consensus", m_consensus->isChecked());
	st.setValue("sfCurv", m_sfCurv->isChecked());
	st.setValue("sfCos", m_sfCos->isChecked());
}
