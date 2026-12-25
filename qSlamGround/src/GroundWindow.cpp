#include "GroundWindow.h"
#include "CloudUtil.h"
#include "JobProfile.h"

#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSettings>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>

namespace win = slamkit::win;

namespace
{
const char* kGroup = "qSlamGround/Classify";
const char* kModelGroup = "qSlamGround/Model";

struct Preset
{
	const char* name;
	double cell, window, maxStep, maxDrop, tolerance, below, slope, minArea;
	int method; //!< -1 = keeps the chosen one
};

// keep in sync with tests/ground/run_scenes.cpp
const Preset kPresets[] = {
    {"Zástavba – exteriér", 0.25, 6.0, 0.30, 1.0, 0.08, 0.20, 60.0, 25.0, -1},
    {"Interiér budovy", 0.25, 6.0, 0.25, 1.0, 0.06, 0.15, 40.0, 25.0, -1},
    {"Les / vegetácia", 0.25, 4.0, 0.50, 1.0, 0.15, 0.30, 60.0, 25.0, -1},
    {"Les (ako TreeSeg)", 0.50, 3.5, 0.50, 1.0, 0.15, 0.20, 50.0, 2000.0, METHOD_TREESEG},
};
const int kPresetCount = int(sizeof(kPresets) / sizeof(kPresets[0]));
const char* kCustom = "Vlastné";


QCheckBox* check(const QString& text, const QString& tip = QString())
{
	auto* c = new QCheckBox(text);
	c->setToolTip(tip);
	return c;
}

QWidget* rowOf(std::initializer_list<QWidget*> ws)
{
	auto* w = new QWidget;
	auto* h = new QHBoxLayout(w);
	h->setContentsMargins(0, 0, 0, 0);
	for (QWidget* x : ws)
		h->addWidget(x);
	h->addStretch();
	return w;
}

//! the fields of a cloud with "Classification" chosen
void fillFields(QComboBox* c, const ccPointCloud* pc)
{
	for (unsigned k = 0; pc && k < pc->getNumberOfScalarFields(); ++k)
	{
		const QString name = QString::fromStdString(pc->getScalarFieldName(int(k)));
		c->addItem(name);
		if (name.compare("Classification", Qt::CaseInsensitive) == 0)
			c->setCurrentIndex(c->count() - 1);
	}
}
} // namespace

// =====================================================================================
// outputs

FileChoice::FileChoice(const QString& text, const QString& caption, const QString& filter, const QString& tip, std::function<void()> changed)
    : m_caption(caption)
    , m_filter(filter)
    , m_changed(std::move(changed))
{
	auto* v = new QVBoxLayout(this);
	v->setContentsMargins(0, 0, 0, 0);
	v->setSpacing(4);
	m_on = check(text, tip);
	v->addWidget(m_on);
	m_row = new QWidget;
	auto* h = new QHBoxLayout(m_row);
	h->setContentsMargins(18, 0, 0, 0);
	h->setSpacing(4);
	m_path = new QLineEdit;
	m_path->setToolTip(tip);
	auto* b = new QPushButton("…");
	b->setFixedWidth(32);
	b->setAutoDefault(false);
	h->addWidget(m_path, 1);
	h->addWidget(b);
	v->addWidget(m_row);
	m_row->setVisible(false);
	connect(b, &QPushButton::clicked, this, [this]() { browse(); });
	connect(m_path, &QLineEdit::textEdited, this, [this](const QString&) { m_changed(); });
	connect(m_on, &QCheckBox::clicked, this, [this](bool on) {
		if (on && path().isEmpty())
			browse();
		if (path().isEmpty())
			m_on->setChecked(false);
		m_row->setVisible(m_on->isChecked());
		m_changed();
	});
}

void FileChoice::browse()
{
	const QString f = QFileDialog::getSaveFileName(this, m_caption, m_path->text(), m_filter);
	if (!f.isEmpty())
		m_path->setText(QDir::toNativeSeparators(f));
	m_changed();
}

bool FileChoice::isOn() const
{
	return m_on->isChecked();
}

QString FileChoice::path() const
{
	return QDir::fromNativeSeparators(m_path->text().trimmed());
}

void FileChoice::set(bool on, const QString& path)
{
	m_path->setText(QDir::toNativeSeparators(path));
	m_on->setChecked(on);
	m_row->setVisible(on);
}

void FileChoice::setText(const QString& text)
{
	m_on->setText(text);
}

DtmChoice::DtmChoice(const QString& settingsGroup, bool meshDefault)
    : m_group(settingsGroup)
    , m_meshDefault(meshDefault)
{
}

QWidget* DtmChoice::outputs(std::function<void()> changed)
{
	auto* w = new QWidget;
	auto* v = new QVBoxLayout(w);
	v->setContentsMargins(0, 0, 0, 0);
	v->setSpacing(4);
	m_mesh = check("Model terénu ako mesh v CloudCompare",
	               "Trojuholníková sieť modelu terénu (len tam, kde bol terén nameraný) ako nový objekt pod mračnom");
	QObject::connect(m_mesh, &QCheckBox::clicked, w, [changed](bool) { changed(); });
	v->addWidget(m_mesh);
	m_files = new FileChoice("Model terénu do súborov", "Model terénu", "Všetky súbory (*)",
	                         "Cesta a názov bez prípony, pridá sa .dxf / .xml / .asc.\nPri viacerých mračnách sa pridá aj názov mračna.\n"
	                         "Kóty, TIN a vzdialenosť od nameraného: Nastavenia… → Export modelu",
	                         changed);
	v->addWidget(m_files);
	m_dxf = check("DXF", "Vrstevnice (VRSTEVNICE, VRSTEVNICE_HLAVNE), body a kóty terénu (TEREN_BODY, TEREN_KOTY), voliteľne TIN (TEREN_TIN)");
	m_xml = check("LandXML", "TIN povrch (LandXML 1.2), import ako terénny model napr. do OpenSite Designer");
	m_asc = check("ASCII grid", "Pravidelná mriežka (ESRI .asc), bez dát = -9999");
	for (QCheckBox* c : {m_dxf, m_xml, m_asc})
		QObject::connect(c, &QCheckBox::clicked, w, [changed](bool) { changed(); });
	m_formats = rowOf({m_dxf, m_xml, m_asc});
	m_formats->layout()->setContentsMargins(18, 0, 0, 0);
	v->addWidget(m_formats);
	m_step = win::spin(0.05, 50, 2, 0.25, " m", "Rozostup bodov exportovaného modelu a meshu (na okrúhlych súradniciach)");
	m_contour = win::spin(0, 10, 2, 0.1, " m", "Interval vrstevníc v DXF (0 = bez vrstevníc)");
	m_grid = rowOf({new QLabel("Krok mriežky:"), m_step, new QLabel("Vrstevnice po:"), m_contour});
	v->addWidget(m_grid);
	return w;
}

//! after outputs()
void DtmChoice::addDetails(QFormLayout* f)
{
	m_maxDist = win::spin(0, 50, 2, 0.5, " m",
	                      "Body modelu ďalej ako toto od nameraného terénu sa vynechajú\n(pod autami, budovami, krovím je model len doplnený)");
	f->addRow("Max. od nameraného:", m_maxDist);
	m_major = new QSpinBox;
	m_major->setRange(0, 20);
	m_major->setToolTip("Každá n-tá vrstevnica je hlavná (0 = žiadne hlavné)");
	f->addRow("Hlavná vrstevnica každá:", m_major);
	m_spots = check("body s kótou každých");
	m_spotSpacing = win::spin(0.1, 100, 1, 1, " m", "Body terénu s kótou v pravidelnej sieti (násobok kroku mriežky)");
	f->addRow("DXF:", rowOf({m_spots, m_spotSpacing}));
	m_tin = check("TIN ako 3DFACE");
	f->addRow("", m_tin);
}

DtmOutput DtmChoice::options() const
{
	DtmOutput o;
	o.mesh = m_mesh->isChecked();
	o.files = m_files->isOn() && !m_files->path().isEmpty();
	o.base = m_files->path();
	// a chosen file with an extension: the extension is dropped
	const QString suf = QFileInfo(o.base).suffix().toLower();
	if (suf == "dxf" || suf == "xml" || suf == "asc")
		o.base.chop(suf.size() + 1);
	o.dxf = m_dxf->isChecked();
	o.xml = m_xml->isChecked();
	o.asc = m_asc->isChecked();
	o.step = m_step->value();
	o.maxDist = m_maxDist->value();
	o.contour = m_contour->value();
	o.majorEvery = m_major->value();
	o.spots = m_spots->isChecked();
	o.spotSpacing = m_spotSpacing->value();
	o.tin = m_tin->isChecked();
	return o;
}

QString DtmChoice::missing() const
{
	if (!m_files->isOn())
		return {};
	if (m_files->path().isEmpty())
		return "Chýba názov súboru modelu terénu.";
	if (!m_dxf->isChecked() && !m_xml->isChecked() && !m_asc->isChecked())
		return "Nie je zvolený žiadny formát modelu terénu.";
	return {};
}

QString DtmChoice::summary() const
{
	QStringList l;
	if (m_mesh->isChecked())
		l << "mesh";
	if (m_files->isOn())
		l << "súbory";
	return l.join(", ");
}

void DtmChoice::updateRows()
{
	const bool files = m_files->isOn();
	m_formats->setVisible(files);
	m_grid->setVisible(files || m_mesh->isChecked());
	m_contour->setEnabled(files && m_dxf->isChecked());
}

void DtmChoice::load(bool defaults)
{
	QSettings st;
	if (!defaults)
	{
		st.beginGroup(m_group);
		m_mesh->setChecked(st.value("mesh", m_meshDefault).toBool());
		m_files->set(m_files->isOn(), m_files->isOn() ? m_files->path() : st.value("base").toString());
		st.endGroup();
	}
	st.beginGroup(defaults ? m_group + "Defaults" : m_group); // the defaults: a group nothing is ever written to
	m_dxf->setChecked(st.value("dxf", true).toBool());
	m_xml->setChecked(st.value("xml", true).toBool());
	m_asc->setChecked(st.value("asc", false).toBool());
	m_step->setValue(st.value("step", 1.0).toDouble());
	m_maxDist->setValue(st.value("maxDist", 1.0).toDouble());
	m_contour->setValue(st.value("contour", 0.5).toDouble());
	m_major->setValue(st.value("major", 5).toInt());
	m_spots->setChecked(st.value("spots", true).toBool());
	m_spotSpacing->setValue(st.value("spotSpacing", 5.0).toDouble());
	m_tin->setChecked(st.value("tin", false).toBool());
}

void DtmChoice::save() const
{
	QSettings st;
	st.beginGroup(m_group);
	st.setValue("mesh", m_mesh->isChecked());
	st.setValue("base", m_files->path());
	st.setValue("dxf", m_dxf->isChecked());
	st.setValue("xml", m_xml->isChecked());
	st.setValue("asc", m_asc->isChecked());
	st.setValue("step", m_step->value());
	st.setValue("maxDist", m_maxDist->value());
	st.setValue("contour", m_contour->value());
	st.setValue("major", m_major->value());
	st.setValue("spots", m_spots->isChecked());
	st.setValue("spotSpacing", m_spotSpacing->value());
	st.setValue("tin", m_tin->isChecked());
}

void DtmChoice::filesOff()
{
	m_files->set(false, m_files->path());
}

// =====================================================================================
// classification

QStringList GroundWindow::presetNames()
{
	QStringList l;
	for (const Preset& p : kPresets)
		l << QString::fromUtf8(p.name);
	return l;
}

int GroundWindow::presetMethod(const QString& name)
{
	for (const Preset& q : kPresets)
		if (QString::fromUtf8(q.name) == name)
			return q.method;
	return -1;
}

terrainlayers::Params GroundWindow::layerParams(const groundcore::Params& p)
{
	terrainlayers::Params q;
	q.maxSlopeDeg = p.maxSlopeDeg;
	q.minLevelArea = p.minLevelArea;
	q.tolUp = p.tolerance;
	q.softStep = p.maxStep * 2.0 / 3.0; // 0.30 -> 0.20 (built-up), 0.50 -> 0.33 (forest)
	q.threads = p.threads;
	q.trajectory = p.trajectory;
	q.exclude = p.exclude;
	return q;
}

bool GroundWindow::presetParams(const QString& name, groundcore::Params& p)
{
	for (const Preset& q : kPresets)
		if (QString::fromUtf8(q.name) == name)
		{
			p.cell = q.cell;
			p.window = q.window;
			p.maxStep = q.maxStep;
			p.maxDrop = q.maxDrop;
			p.tolerance = q.tolerance;
			p.below = q.below;
			p.maxSlopeDeg = q.slope;
			p.minLevelArea = q.minArea;
			p.coarseWindow = 0;
			return true;
		}
	return false;
}

GroundWindow::GroundWindow(ccMainAppInterface* app)
    : RunWindow(app, "Klasifikácia terénu", "Podrobné parametre, šum, polia, kóty a TIN. Bežne stačí vybrať územie a metódu.")
    , m_dtm("qSlamGround/ClassifyDtm", false)
{
	// ---- the settings
	{
		auto* f = m_settings->page("Parametre");
		m_profile = new QComboBox;
		m_profile->addItems(slamkit::profileNames());
		m_profile->setToolTip("Profil zákazky je spoločný pre všetky SLAM pluginy a uloží sa do mračna (BIN). Tu nastaví územie.");
		f->addRow("Profil zákazky:", m_profile);
		m_cell = win::spin(0.05, 5, 2, 0.05, " m", "Bunka modelu terénu");
		m_window = win::spin(1, 50, 1, 0.5, " m",
		                     "Okno robustného filtra. Objekty na teréne (autá, stánky, kry) menšie ako asi polovica okna sa odstránia.\n"
		                     "Väčšie okno = odolnejšie, ale menej kopíruje ostré tvary terénu.");
		m_step = win::spin(0.05, 3, 2, 0.05, " m", "Bunka vyššia ako toto nad svojím okolím nie je terén (autá, lavičky, sokle)");
		m_drop = win::spin(0.1, 10, 2, 0.1, " m", "Bunka nižšia ako toto pod svojím okolím je šum (odrazy, ghosty pod terénom)");
		m_tol = win::spin(0.01, 1, 2, 0.01, " m", "Body najviac takto nad modelom terénu sú terén");
		m_below = win::spin(0.01, 2, 2, 0.05, " m", "Body najviac takto pod modelom terénu sú terén");
		m_slope = win::spin(5, 85, 0, 5, "°", "Strmšie plochy (podľa normály) nie sú terén: steny, čelá obrubníkov a schodov");
		m_minArea = win::spin(1, 10000, 0, 5, " m²",
		                      "Terén môže mať viac úrovní (oporné múry, terasy). Samostatná plocha terénu sa ponechá, ak je aspoň takto veľká\n"
		                      "alebo sa po nej chodilo so skenerom (trajektória). Menšie vyvýšené plochy (strechy áut, stánky) nie sú terén.");
		f->addRow("Bunka modelu:", m_cell);
		f->addRow("Okno filtra:", m_window);
		f->addRow("Max. pokles (šum):", m_drop);
		f->addRow("Tolerancia pod:", m_below);
		f->addRow("Max. sklon terénu:", m_slope);
		f->addRow("Min. plocha úrovne:", m_minArea);
		m_coarse = win::spin(0, 100, 0, 2, " m",
		                     "Hrubý filter s veľkým oknom pred bežným (0 = vypnutý): odstráni veľké objekty bez ostrej hrany\n"
		                     "(rozsiahle kroviny, kopy materiálu). Pozor, môže orezať aj vrcholy násypov a hrebene.");
		f->addRow("Hrubý filter:", m_coarse);
		m_useN = check("Použiť normály (vylúčiť strmé plochy)");
		f->addRow(m_useN);
		m_anchors = check("Plochy pod trajektóriou sú vždy terén");
		f->addRow(m_anchors);
		m_refine = check("Spresniť model na povrch terénu",
		                 "Model sa posunie z najnižších bodov na stredný povrch terénu v každej bunke:\n"
		                 "presnejšie svahy, obrubníky aj drsný terén (vypnuté = správanie starších pluginov)");
		f->addRow(m_refine);
		m_second = check("Druhá šanca: rampy a svahy napojené plynulo",
		                 "Bunky, ktoré filter vyradil, ale na prijatý terén nadväzujú plynulo (bez schodu medzi susednými\n"
		                 "bunkami), sa vrátia do terénu: rampa do garáže, strmý vjazd, okraj svahu. Autá, sokle a lavice nie\n"
		                 "(majú na okraji schod).");
		f->addRow(m_second);
	}
	{
		auto* f = m_settings->page("Šum a polia");
		m_noise = check("Vynechať body tried (pole Classification):",
		                "Body týchto tried (napr. ghosty z Ghost filtra: 7 low noise, 18 high noise) nevstupujú do výpočtu\n"
		                "a ich trieda sa nemení");
		m_noiseClasses = new QLineEdit;
		f->addRow(m_noise);
		f->addRow("Triedy:", m_noiseClasses);
		m_hag = check("Zapísať výšku nad terénom (HeightAboveGround)");
		f->addRow(m_hag);
		m_snGround = check("Zapísať aj „SN Ground“ a „SN HAG“", "Pre staršie verzie SLAM normál");
		f->addRow(m_snGround);
		f->addRow(new win::Hint("Do Classification sa zapíše terén = 2. Bod, ktorý mal 2 a už nie je terén, dostane 1. "
		                        "Triedy 6 a vyššie (budovy, šum) a vynechané body sa nemenia."));
	}
	{
		auto* f = m_settings->page("Terén z iného mračna");
		m_ext = check("Použiť terén z iného mračna", "Napríklad letecký lidar. Zapnuté ostane len pre mračno, na ktorom pracuješ.");
		m_extCloud = new QComboBox;
		win::narrow(m_extCloud);
		m_extField = new QComboBox;
		win::narrow(m_extField);
		m_extClass = new QSpinBox;
		m_extClass->setRange(-100000, 100000);
		m_extAlign = check("Dorovnať výšku na SLAM terén", "O medián rozdielu na miestach, kde terén vidia obe mračná");
		m_extReplace = check("Nahradiť terén zo SLAM", "Vypnuté: len doplní miesta, kde SLAM terén nevidí");
		f->addRow("Pole:", m_extField);
		f->addRow("Trieda terénu:", m_extClass);
		f->addRow(m_extAlign);
		f->addRow(m_extReplace);
	}

	// ---- in the window
	auto* form = new QFormLayout;
	form->setContentsMargins(0, 0, 0, 0);
	m_preset = new QComboBox;
	m_preset->addItems(presetNames());
	m_preset->addItem(kCustom);
	win::narrow(m_preset);
	m_preset->setToolTip("Prednastavené hodnoty pre typ územia. Zmena ktoréhokoľvek parametra v nastaveniach prepne na „Vlastné“.");
	form->addRow("Územie:", m_preset);
	auto* row = new QHBoxLayout;
	row->setSpacing(4);
	const char* names[3] = {"Najnižší povrch", "Vrstvy", "Les (TreeSeg)"};
	const char* tips[3] = {"Doterajšia metóda: jedna výška na bunku, filter oknom, normály, trajektória.",
	                       "Nová metóda. V bunke si pamätá všetky vodorovné povrchy nad sebou a rozhoduje o celých plochách.\n"
	                       "Lepšia pri vyvýšených záhradách za múrom, okrajoch terás, podjazdoch, strmých svahoch a strechách.\n"
	                       "Pomôže jej trajektória s GPS časom.",
	                       "Rovnaký algoritmus a výsledok ako terén v TreeSeg (bez úrovní, trajektórie a normál)."};
	for (int i = 0; i < 3; ++i)
	{
		m_methods[i] = win::toggle(names[i], tips[i]);
		row->addWidget(m_methods[i], 1);
		connect(m_methods[i], &QToolButton::clicked, this, [this, i](bool) {
			setMethod(i);
			// the TreeSeg method belongs to its preset
			const int k = m_preset->currentIndex();
			if (i == METHOD_TREESEG && k < 3)
				m_preset->setCurrentIndex(3), applyPreset(3);
			else if (i != METHOD_TREESEG && k == 3)
				m_preset->setCurrentIndex(2), applyPreset(2), setMethod(i);
			changed();
		});
	}
	form->addRow("Metóda:", row);
	m_traj = new win::TrajectoryCombo(app, true);
	m_traj->setToolTip("Mračno polôh skenera. Plochy, po ktorých sa chodilo, sú vždy terén (aj malé terasy a schody)\n"
	                   "a filter ich nikdy neodstráni ako objekt.");
	form->addRow("Trajektória:", m_traj);
	form->addRow("Max. schod:", m_step);
	form->addRow("Tolerancia:", m_tol);
	m_body->addLayout(form);
	m_body->addWidget(m_ext);
	m_body->addWidget(m_extCloud);
	// these belong to the area: "Predvolené hodnoty" of the settings set them with it
	for (QWidget* w : std::initializer_list<QWidget*>{m_preset, m_step, m_tol})
		w->setProperty("slamkit_skip", true);
	auto* out = new QWidget;
	auto* vo = new QVBoxLayout(out);
	vo->setContentsMargins(4, 0, 0, 0);
	vo->setSpacing(4);
	vo->addWidget(m_dtm.outputs([this]() { changed(); }));
	m_save = new FileChoice("Uložiť klasifikované mračno", "Uložiť mračno", "LAS / LAZ (*.las *.laz);;CloudCompare BIN (*.bin);;Všetky súbory (*)",
	                        "Formát podľa prípony: .las / .laz (Classification ako trieda bodu), .bin, …\nPri viacerých mračnách sa pridá názov mračna.",
	                        [this]() { changed(); });
	vo->addWidget(m_save);
	m_dtm.addDetails(m_settings->page("Export modelu"));
	m_outputs = new win::Section("Model terénu a uloženie", out, "qSlamGround/outputsOpen", false, [this]() { fitPanel(); });
	m_body->addWidget(m_outputs);

	// ---- behaviour
	connect(m_preset, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
		applyPreset(i);
		changed();
	});
	connect(m_profile, QOverload<int>::of(&QComboBox::activated), this, [this](int k) { applyProfile(k); });
	connect(m_traj, QOverload<int>::of(&QComboBox::activated), this, [this](int) { changed(); });
	for (QDoubleSpinBox* sb : {m_cell, m_window, m_step, m_drop, m_tol, m_below, m_slope, m_minArea})
		connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { markCustom(); });
	for (QDoubleSpinBox* sb : {m_step, m_tol})
		connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {
			if (!m_loading)
				changed();
		});
	connect(m_extCloud, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { fillExtFields(); });
	connect(m_extCloud, QOverload<int>::of(&QComboBox::activated), this, [this](int) { changed(); });
	connect(m_ext, &QCheckBox::toggled, this, [this](bool) { updateMethod(); });
	connect(m_ext, &QCheckBox::clicked, this, [this](bool) { changed(); });
	connect(m_noise, &QCheckBox::toggled, m_noiseClasses, &QWidget::setEnabled);

	m_save->set(false, QSettings().value(QString(kGroup) + "/savePath").toString());
	loadSettings(false);
	updateMethod();
}

void GroundWindow::cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other)
{
	if (other)
	{
		// what belongs to one cloud: another one must not overwrite its files
		m_traj->forget();
		m_ext->setChecked(false);
		m_dtm.filesOff();
		m_save->set(false, m_save->path());
	}
	m_profile->setCurrentIndex(slamkit::jobProfile(clouds.front()));
	if (slamkit::profileChangedFor(kGroup, clouds.front()))
		applyProfile(m_profile->currentIndex());
}

void GroundWindow::refreshLists()
{
	const std::vector<ccPointCloud*> own = clouds();
	m_allNormals = std::all_of(own.begin(), own.end(), [](const ccPointCloud* pc) { return pc->hasNormals(); });
	QSettings st;
	st.beginGroup(kGroup);
	m_traj->refresh(own, st.value("trajectory").toString(), false, false);

	const unsigned keep = m_extCloud->currentData().toUInt();
	const QString last = st.value("external").toString(), field = m_extField->currentText();
	m_extCloud->blockSignals(true);
	m_extCloud->clear();
	int kept = -1, byName = -1;
	ccHObject::Container all;
	if (ccHObject* root = m_app->dbRootObject())
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
	for (ccHObject* e : all)
	{
		ccPointCloud* o = ccHObjectCaster::ToPointCloud(e);
		if (!o || o->size() < 2 || std::find(own.begin(), own.end(), o) != own.end())
			continue;
		if (o->getUniqueID() == keep)
			kept = m_extCloud->count();
		if (byName < 0 && !last.isEmpty() && o->getName() == last)
			byName = m_extCloud->count();
		m_extCloud->addItem(QString("%1 (%2 bodov)").arg(o->getName()).arg(o->size()), o->getUniqueID());
	}
	m_extCloud->setCurrentIndex(kept >= 0 ? kept : (byName >= 0 ? byName : (m_extCloud->count() ? 0 : -1)));
	m_extCloud->blockSignals(false);
	fillExtFields();
	if (kept >= 0 && m_extField->findText(field) >= 0)
		m_extField->setCurrentText(field);
	else if (kept < 0)
		m_ext->setChecked(false); // the chosen cloud was closed
	updateMethod();
}

bool GroundWindow::inputClosed() const
{
	return (method() != METHOD_TREESEG && m_traj->closed()) || (m_ext->isChecked() && !external());
}

ccPointCloud* GroundWindow::external() const
{
	return find(m_extCloud->currentData().toUInt());
}

int GroundWindow::method() const
{
	return m_methods[METHOD_LAYERS]->isChecked() ? METHOD_LAYERS : (m_methods[METHOD_TREESEG]->isChecked() ? METHOD_TREESEG : METHOD_SURFACE);
}

void GroundWindow::setMethod(int method)
{
	for (int i = 0; i < 3; ++i)
		m_methods[i]->setChecked(i == method);
	updateMethod();
}

void GroundWindow::applyProfile(int profile)
{
	const int k = profile == slamkit::PROFILE_INTERIOR ? 1 : (profile == slamkit::PROFILE_FOREST ? 3 : 0);
	m_preset->setCurrentIndex(k);
	applyPreset(k);
}

//! only the parameters the chosen method uses are enabled
void GroundWindow::updateMethod()
{
	const int m = method();
	const bool surface = m == METHOD_SURFACE, layers = m == METHOD_LAYERS, tree = m == METHOD_TREESEG;
	for (QWidget* w : std::initializer_list<QWidget*>{m_drop, m_below, m_refine, m_coarse, m_second, m_anchors})
		w->setEnabled(surface);
	for (QWidget* w : {m_cell, m_window})
		w->setEnabled(!layers);
	m_slope->setEnabled(!tree);
	m_minArea->setEnabled(!tree);
	m_traj->setEnabled(!tree);
	m_useN->setEnabled(m_allNormals && !tree);
	m_ext->setEnabled(m_extCloud->count() > 0);
	const bool ext = m_ext->isChecked() && m_ext->isEnabled();
	m_extCloud->setVisible(ext);
	for (QWidget* w : std::initializer_list<QWidget*>{m_extField, m_extClass, m_extAlign})
		w->setEnabled(ext);
	m_extReplace->setEnabled(ext && !tree);
}

void GroundWindow::fillExtFields()
{
	m_extField->clear();
	m_extField->addItem("— všetky body —");
	fillFields(m_extField, external());
}

void GroundWindow::applyPreset(int index)
{
	if (index < 0 || index >= kPresetCount)
		return;
	const Preset& p = kPresets[index];
	const bool was = m_loading;
	m_loading = true;
	m_cell->setValue(p.cell);
	m_window->setValue(p.window);
	m_step->setValue(p.maxStep);
	m_drop->setValue(p.maxDrop);
	m_tol->setValue(p.tolerance);
	m_below->setValue(p.below);
	m_slope->setValue(p.slope);
	m_minArea->setValue(p.minArea);
	// the TreeSeg preset brings its method; the other presets leave the TreeSeg method again
	if (p.method >= 0)
		setMethod(p.method);
	else if (!was && method() == METHOD_TREESEG)
		setMethod(METHOD_SURFACE);
	m_loading = was;
}

void GroundWindow::markCustom()
{
	if (!m_loading)
		m_preset->setCurrentIndex(m_preset->findText(kCustom));
}

void GroundWindow::updateInfo()
{
	m_dtm.updateRows();
	QStringList outs;
	if (!m_dtm.summary().isEmpty())
		outs << m_dtm.summary();
	if (m_save->isOn())
		outs << "mračno";
	m_outputs->setTitle("Model terénu a uloženie" + (outs.isEmpty() ? QString() : ": " + outs.join(", ")));

	const int m = method();
	bool ok = false;
	QString t;
	if (clouds().empty())
		t = win::red("Mračno už nie je otvorené.") + " Vyber iné a spusti nástroj znova.";
	else if (!m_dtm.missing().isEmpty())
		t = win::red(m_dtm.missing());
	else if (m_save->isOn() && m_save->path().isEmpty())
		t = win::red("Chýba názov súboru pre klasifikované mračno.");
	else
	{
		ok = true;
		if (!m_result.isEmpty())
			t = m_result;
		else
		{
			QStringList l;
			l << (m == METHOD_LAYERS    ? QString("<b>Nová metóda na vyskúšanie:</b> záhrady za múrom, terasy, podjazdy, strmé svahy.")
			      : m == METHOD_TREESEG ? QString("Terén bude rovnaký ako v TreeSeg.")
			                            : QString("Terén sa zapíše do poľa Classification ako trieda 2."));
			if (m == METHOD_LAYERS && !m_traj->cloud())
				l << "Vyber aj trajektóriu, s GPS časom rozozná strop od podlahy.";
			if (!m_allNormals && m == METHOD_SURFACE)
				l << win::orange("Mračno nemá normály,") + " steny a obrubníky sa vylúčia len podľa výšky. Lepšie je spustiť najprv SLAM normály.";
			if (const ccPointCloud* e = m_ext->isChecked() ? external() : nullptr)
				l << QString(m_extReplace->isChecked() && m != METHOD_TREESEG ? "Terén sa nahradí z mračna %1." : "Terén sa doplní z mračna %1.").arg(e->getName().toHtmlEscaped());
			t = l.join("<br>");
		}
	}
	setState(ok, t);
}

GroundSettings GroundWindow::settings() const
{
	GroundSettings s;
	s.preset = m_preset->currentText();
	s.method = method();
	s.p.cell = m_cell->value();
	s.p.window = m_window->value();
	s.p.maxStep = m_step->value();
	s.p.maxDrop = m_drop->value();
	s.p.tolerance = m_tol->value();
	s.p.below = m_below->value();
	s.p.maxSlopeDeg = m_slope->value();
	s.p.minLevelArea = m_minArea->value();
	s.p.useNormals = m_useN->isChecked() && m_allNormals;
	s.p.secondChance = m_second->isChecked();
	s.p.refineIterations = m_refine->isChecked() ? 2 : 0;
	s.p.coarseWindow = m_coarse->value();
	s.p.trajectoryAnchors = m_anchors->isChecked();
	s.excludeNoise = m_noise->isChecked();
	s.noiseClasses.clear();
	for (const QString& t : m_noiseClasses->text().split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts))
	{
		bool ok = false;
		const int c = t.toInt(&ok);
		if (ok)
			s.noiseClasses.insert(c);
	}
	if (s.noiseClasses.empty())
		s.excludeNoise = false;
	s.trajectory = m_traj->cloud();
	if (m_ext->isChecked() && external())
	{
		s.external = external();
		s.extField = m_extField->currentIndex() > 0 ? m_extField->currentText() : QString();
		s.extClass = m_extClass->value();
		s.extAlign = m_extAlign->isChecked();
		s.extReplace = m_extReplace->isChecked();
	}
	s.writeHag = m_hag->isChecked();
	s.writeSnGround = m_snGround->isChecked();
	s.savePath = m_save->isOn() ? m_save->path() : QString();
	s.dtm = m_dtm.options();
	return s;
}

QString GroundWindow::runNow(const std::vector<ccPointCloud*>& clouds)
{
	return classify ? classify(clouds, settings()) : QString();
}

void GroundWindow::openSettings()
{
	const int preset = m_preset->currentIndex(), m = method();
	const std::vector<ccPointCloud*> own = clouds();
	const int profile = own.empty() ? 0 : slamkit::jobProfile(own.front());
	m_profile->setCurrentIndex(profile);
	saveSettings();
	const auto back = win::snapshot(m_settings, true);
	if (m_settings->run())
	{
		if (m_profile->currentIndex() != profile)
		{
			for (ccPointCloud* pc : clouds())
				slamkit::setJobProfile(pc, m_profile->currentIndex());
			if (!own.empty())
				slamkit::profileChangedFor(kGroup, own.front()); // applied already
		}
		saveSettings();
		m_result.clear();
	}
	else
	{
		m_loading = true;
		loadSettings(false);
		back();
		m_preset->setCurrentIndex(preset);
		setMethod(m);
		m_loading = false;
	}
	updateInfo();
}

void GroundWindow::loadSettings(bool defaults)
{
	const bool was = m_loading;
	m_loading = true;
	QSettings st;
	st.beginGroup(defaults ? QString(kGroup) + "Defaults" : QString(kGroup)); // the defaults: a group nothing is ever written to
	if (!defaults)
	{
		m_cell->setValue(st.value("cell", 0.25).toDouble());
		m_window->setValue(st.value("window", 6.0).toDouble());
		m_step->setValue(st.value("maxStep", 0.30).toDouble());
		m_drop->setValue(st.value("maxDrop", 1.0).toDouble());
		m_tol->setValue(st.value("tolerance", 0.08).toDouble());
		m_below->setValue(st.value("below", 0.20).toDouble());
		m_slope->setValue(st.value("maxSlope", 60.0).toDouble());
		m_minArea->setValue(st.value("minLevelArea", 25.0).toDouble());
		const int k = m_preset->findText(st.value("preset", QString(kPresets[0].name)).toString());
		m_preset->setCurrentIndex(k >= 0 ? k : 0);
		if (k >= 0)
			applyPreset(k);
		setMethod(qBound(0, st.value("method", int(METHOD_SURFACE)).toInt(), int(METHOD_TREESEG)));
	}
	else
	{
		// of the chosen area; own values: of the first one
		if (m_preset->currentIndex() >= kPresetCount)
			m_preset->setCurrentIndex(method() == METHOD_TREESEG ? 3 : 0);
		applyPreset(m_preset->currentIndex());
	}
	m_second->setChecked(st.value("secondChance", true).toBool());
	m_useN->setChecked(st.value("useNormals", true).toBool());
	m_refine->setChecked(st.value("refine", true).toBool());
	m_coarse->setValue(st.value("coarseWindow", 0.0).toDouble());
	m_anchors->setChecked(st.value("anchors", true).toBool());
	m_noise->setChecked(st.value("excludeNoise", true).toBool());
	m_noiseClasses->setText(st.value("noiseClasses", "7, 18").toString());
	m_noiseClasses->setEnabled(m_noise->isChecked());
	m_extClass->setValue(st.value("extClass", 2).toInt());
	m_extAlign->setChecked(st.value("extAlign", true).toBool());
	m_extReplace->setChecked(st.value("extReplace", false).toBool());
	m_hag->setChecked(st.value("hag", true).toBool());
	m_snGround->setChecked(st.value("snGround", false).toBool());
	m_dtm.load(defaults);
	m_loading = was;
}

void GroundWindow::saveSettings() const
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("preset", m_preset->currentText());
	st.setValue("method", method());
	st.setValue("secondChance", m_second->isChecked());
	st.setValue("cell", m_cell->value());
	st.setValue("window", m_window->value());
	st.setValue("maxStep", m_step->value());
	st.setValue("maxDrop", m_drop->value());
	st.setValue("tolerance", m_tol->value());
	st.setValue("below", m_below->value());
	st.setValue("maxSlope", m_slope->value());
	st.setValue("minLevelArea", m_minArea->value());
	st.setValue("useNormals", m_useN->isChecked());
	st.setValue("refine", m_refine->isChecked());
	st.setValue("coarseWindow", m_coarse->value());
	st.setValue("anchors", m_anchors->isChecked());
	st.setValue("excludeNoise", m_noise->isChecked());
	st.setValue("noiseClasses", m_noiseClasses->text());
	if (const ccPointCloud* t = m_traj->cloud())
		st.setValue("trajectory", t->getName());
	else if (!m_traj->closed())
		st.remove("trajectory");
	if (const ccPointCloud* e = m_ext->isChecked() ? external() : nullptr)
		st.setValue("external", e->getName());
	st.setValue("extClass", m_extClass->value());
	st.setValue("extAlign", m_extAlign->isChecked());
	st.setValue("extReplace", m_extReplace->isChecked());
	st.setValue("hag", m_hag->isChecked());
	st.setValue("snGround", m_snGround->isChecked());
	st.setValue("savePath", m_save->path());
	st.endGroup();
	m_dtm.save();
}

// =====================================================================================
// terrain model from a classified cloud

ModelWindow::ModelWindow(ccMainAppInterface* app)
    : RunWindow(app, "Model terénu z klasifikácie", "Bunka modelu, kóty, TIN")
    , m_dtm("qSlamGround/ModelDtm", true)
{
	{
		auto* f = m_settings->page("Model");
		m_cell = win::spin(0.05, 5, 2, 0.05, " m", "Bunka modelu (priemer bodov terénu v bunke)");
		m_gap = win::spin(0, 100, 1, 0.5, " m", "Medzery v teréne do tejto šírky sa doplnia");
		f->addRow("Bunka modelu:", m_cell);
	}

	auto* form = new QFormLayout;
	form->setContentsMargins(0, 0, 0, 0);
	m_field = new QComboBox;
	win::narrow(m_field);
	m_value = new QSpinBox;
	m_value->setRange(-100000, 100000);
	m_value->setToolTip("Body s touto hodnotou poľa sú terén (Classification: 2)");
	form->addRow("Pole:", m_field);
	form->addRow("Hodnota terénu:", m_value);
	form->addRow("Doplniť medzery do:", m_gap);
	m_body->addLayout(form);
	m_body->addWidget(m_dtm.outputs([this]() { changed(); }));
	m_dtm.addDetails(m_settings->page("Export modelu"));

	connect(m_field, QOverload<int>::of(&QComboBox::activated), this, [this](int) { changed(); });
	connect(m_value, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) { changed(); });
	connect(m_gap, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { changed(); });
	loadSettings(false);
}

void ModelWindow::cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other)
{
	if (other)
		m_dtm.filesOff(); // another cloud must not overwrite the files of the last one
	m_field->clear();
	fillFields(m_field, clouds.front());
}

void ModelWindow::updateInfo()
{
	m_dtm.updateRows();
	const DtmOutput o = m_dtm.options();
	const std::vector<ccPointCloud*> own = clouds();
	bool ok = false;
	QString t;
	if (own.empty())
		t = win::red("Mračno už nie je otvorené.") + " Vyber iné a spusti nástroj znova.";
	else if (!m_dtm.missing().isEmpty())
		t = win::red(m_dtm.missing());
	else if (!o.mesh && !o.files)
		t = "Vyber, čo má vzniknúť: mesh alebo súbory.";
	else
	{
		ok = true;
		t = !m_result.isEmpty() ? m_result : QString("Model sa vytvorí z bodov terénu, napríklad po ručnej úprave klasifikácie.");
	}
	setState(ok, t);
}

QString ModelWindow::runNow(const std::vector<ccPointCloud*>& clouds)
{
	ModelSettings s;
	s.field = m_field->currentText();
	s.value = m_value->value();
	s.cell = m_cell->value();
	s.maxGap = m_gap->value();
	s.dtm = m_dtm.options();
	return make ? make(clouds, s) : QString();
}

void ModelWindow::loadSettings(bool defaults)
{
	QSettings st;
	st.beginGroup(defaults ? QString(kModelGroup) + "Defaults" : QString(kModelGroup));
	if (!defaults)
		m_value->setValue(st.value("value", 2).toInt());
	m_cell->setValue(st.value("cell", 0.25).toDouble());
	m_gap->setValue(st.value("maxGap", 2.0).toDouble());
	st.endGroup();
	m_dtm.load(defaults);
}

void ModelWindow::saveSettings() const
{
	QSettings st;
	st.beginGroup(kModelGroup);
	st.setValue("value", m_value->value());
	st.setValue("cell", m_cell->value());
	st.setValue("maxGap", m_gap->value());
	st.endGroup();
	m_dtm.save();
}
