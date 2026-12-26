#include "ShowInView.h"
#include "ToolWindow.h"
#include "TraceV2Tool.h"

#include "CCCompat.h"
#include "EdgeCore.h"
#include "EdgeExport.h"
#include "HandFit.h"
#include "ArcMeta.h"
#include "ProfileEditor.h"
#include "ProfilePresets.h"
#include "ProfileView.h"
#include "RunProgress.h"
#include "SlamClip.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccMainAppInterface.h>
#include <ccMesh.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QButtonGroup>
#include <QDialog>
#include <QDialogButtonBox>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QDir>
#include <QFileInfo>
#include <QFileDialog>
#include <QInputDialog>
#include <QMessageBox>
#include <QGroupBox>
#include <QHeaderView>
#include <QTableWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMap>
#include <QMainWindow>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QTabWidget>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <thread>

using edgecore::Vertex;

namespace
{
QString tag()
{
	return QStringLiteral("[Línie V2] ");
}

Vertex vadd(const Vertex& a, const Vertex& b)
{
	return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vertex vsub(const Vertex& a, const Vertex& b)
{
	return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
double vdist(const Vertex& a, const Vertex& b)
{
	const Vertex d = vsub(a, b);
	return std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
}
Vertex vneg(const Vertex& a)
{
	return {-a[0], -a[1], -a[2]};
}

ccPolyline* makePolyline(const std::vector<Vertex>& L, bool closed, const QString& name, const ccColor::Rgba& color, const QString& layer, const ccPointCloud& ref)
{
	if (L.size() < 2)
		return nullptr;
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(unsigned(L.size())))
	{
		delete vert;
		return nullptr;
	}
	for (const auto& p : L)
		vert->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
	vert->copyGlobalShiftAndScale(ref);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	if (!pl->reserve(unsigned(L.size())))
	{
		delete pl;
		return nullptr;
	}
	pl->addPointIndex(0, unsigned(L.size()));
	pl->setClosed(closed);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(ref);
	pl->setColor(color);
	pl->showColors(true);
	pl->setWidth(2);
	pl->setName(name);
	if (!layer.isEmpty())
		pl->setMetaData("SN_layer", layer);
	return pl;
}

double polyLength(const std::vector<Vertex>& L)
{
	double s = 0;
	for (size_t k = 1; k < L.size(); ++k)
		s += vdist(L[k], L[k - 1]);
	return s;
}

//! colours of the cues (preview stations by the property that led there)
const ccColor::Rgb kCueColor[v2::CUE_COUNT] = {ccColor::Rgb(255, 140, 0), ccColor::Rgb(60, 200, 60), ccColor::Rgb(220, 60, 220), ccColor::Rgb(0, 190, 255)};

//! the stations of a line split into pieces (a dashed marking with "gaps = pieces")
std::vector<std::vector<Vertex>> piecesOf(const std::vector<v2::Station>& st)
{
	std::vector<std::vector<Vertex>> out;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k == 0 || st[k].piece != st[k - 1].piece)
			out.emplace_back();
		out.back().push_back(st[k].pos);
	}
	return out;
}
//! per piece: which stations must stay in a simplified output (placed by hand)
std::vector<std::vector<char>> fixedOf(const std::vector<v2::Station>& st)
{
	std::vector<std::vector<char>> out;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k == 0 || st[k].piece != st[k - 1].piece)
			out.emplace_back();
		out.back().push_back(st[k].manual ? 1 : 0);
	}
	return out;
}

//! the stations of a line split into pieces, as stations
std::vector<std::vector<v2::Station>> stationPieces(const std::vector<v2::Station>& st)
{
	std::vector<std::vector<v2::Station>> out;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (k == 0 || st[k].piece != st[k - 1].piece)
			out.emplace_back();
		out.back().push_back(st[k]);
	}
	return out;
}
} // namespace

namespace
{
QString netKindName(v2::NetKind k)
{
	switch (k)
	{
	case v2::NetKind::CONTACT:
		return QString::fromUtf8("Trolej");
	case v2::NetKind::MESSENGER:
		return QString::fromUtf8("Nosné lano");
	case v2::NetKind::STITCH:
		return QString::fromUtf8("Pomocné lano");
	default:
		return QString::fromUtf8("Vodič");
	}
}
QString netLayer(v2::NetKind k)
{
	switch (k)
	{
	case v2::NetKind::CONTACT:
		return QStringLiteral("TROLEJ");
	case v2::NetKind::MESSENGER:
		return QStringLiteral("NOSNE_LANO");
	case v2::NetKind::STITCH:
		return QStringLiteral("POMOCNE_LANO");
	default:
		return QStringLiteral("VEDENIE");
	}
}
ccColor::Rgba netColor(v2::NetKind k)
{
	switch (k)
	{
	case v2::NetKind::CONTACT:
		return ccColor::Rgba(255, 140, 0, 255);
	case v2::NetKind::MESSENGER:
		return ccColor::Rgba(60, 170, 255, 255);
	case v2::NetKind::STITCH:
		return ccColor::Rgba(210, 90, 230, 255);
	default:
		return ccColor::Rgba(250, 220, 40, 255);
	}
}
} // namespace

// ------------------------------------------------------------------------------------------- panel

TraceV2Tool::TraceV2Tool(ccMainAppInterface* app, QWidget* parent, Kind kind)
    : ccOverlayDialog(parent)
    , m_kind(kind)
    , m_app(app)
{
	const bool marking = kind == K_MARKING;
	const bool wire = kind == K_WIRE;
	setWindowTitle(marking ? QString::fromUtf8("Vodorovné značenie V2") : wire ? QString::fromUtf8("Vedenie V2") : QString::fromUtf8("Sledovanie línií V2"));
	auto spin = [](double lo, double hi, double val, int dec, double st, const QString& suffix, const QString& tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi);
		s->setDecimals(dec);
		s->setSingleStep(st);
		s->setValue(val);
		s->setSuffix(suffix);
		s->setToolTip(tip);
		return s;
	};
	auto hint = [](const QString& text) { return new slamkit::win::Hint(text); };

	// a section that opens / closes by its title (the state is remembered)
	auto section = [this](const QString& title, QWidget* body, const QString& key, bool openDefault) {
		return new slamkit::win::Section(title, body, "qSlamTraceV2/open_" + key, openDefault, [this] { fitPanel(); });
	};

	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);

	// ---- the settings: everything that is set once, in a dialog of its own
	m_settings = new slamkit::win::SettingsDialog(windowTitle(), this, [this] {
		const std::function<void()> keep = slamkit::win::snapshot(m_content, false); // what is chosen in the panel itself stays
		loadSettings(true);
		keep();
	});
	auto page = [this](const QString& name) { return m_settings->page(name); };
	// a row of the settings; one this tool has no use for only keeps its value
	auto row = [this](QFormLayout* f, const QString& label, QWidget* w, bool used) {
		if (!used || !f)
		{
			w->setParent(m_settings);
			w->hide();
		}
		else if (label.isEmpty())
			f->addRow(w);
		else
			f->addRow(label, w);
	};
	QFormLayout* fTrace = page(QString::fromUtf8("Sledovanie"));
	QFormLayout* fNet = wire ? page(QString::fromUtf8("Hľadanie všetkých")) : nullptr;
	QFormLayout* fSave = page(QString::fromUtf8("Čo sa uloží"));

	// ---- head: the name, the settings
	v->addWidget(slamkit::win::head(windowTitle(), [this] { openSettings(); },
	                                QString::fromUtf8("Podrobné parametre sledovania a ukladania. Bežne ich netreba meniť."), [this] { stop(true); },
	                                QString::fromUtf8("Ukončí nástroj, rozpracovaná línia sa uloží.")));

	// ---- what to trace and how (hidden while all the found wires are being looked over)
	m_traceBox = new QWidget;
	auto* tv = new QVBoxLayout(m_traceBox);
	tv->setContentsMargins(0, 0, 0, 0);
	tv->setSpacing(6);
	v->addWidget(m_traceBox);

	m_whatRow = new QWidget;
	{
		auto* form = new QFormLayout(m_whatRow);
		form->setContentsMargins(0, 0, 0, 0);
		form->setLabelAlignment(Qt::AlignRight);
		m_what = new QComboBox;
		if (marking)
			m_what->addItem(QString::fromUtf8("Vodorovné značenie"), int(W_MARKING));
		else if (wire)
			m_what->addItem(QString::fromUtf8("Vodič"), int(W_WIRE));
		else
		{
			m_what->addItem(QString::fromUtf8("Automaticky (hrana / rozhranie)"), int(W_AUTO));
			m_what->addItem(QString::fromUtf8("Hrana povrchov (obrubník, päta steny)"), int(W_EDGE));
			m_what->addItem(QString::fromUtf8("Rozhranie (asfalt / tráva, švy)"), int(W_BOUNDARY));
			m_what->addItem(QString::fromUtf8("Celý prvok (koľajnica, zvodidlo, obrubník…)"), int(W_PROFILE));
		}
		m_what->setToolTip(QString::fromUtf8("Automaticky: v kliknutých bodoch sa zistí, či je tam schod povrchu alebo stena (hrana), inak sa sleduje\n"
		                                     "rozhranie (asfalt / tráva). Vodorovné značenie má vlastný nástroj „Vodorovné značenie V2“."));
		form->addRow(QString::fromUtf8("Sledovať:"), m_what);
		m_whatRow->setVisible(!marking && !wire);
	}
	tv->addWidget(m_whatRow);

	m_profileBox = new QWidget;
	{
		auto* f = new QFormLayout(m_profileBox);
		f->setContentsMargins(0, 0, 0, 0);
		f->setLabelAlignment(Qt::AlignRight);
		auto* prow = new QHBoxLayout;
		m_profile = new QComboBox;
		m_profile->setMinimumWidth(150);
		m_profile->setMaxVisibleItems(26);
		m_profile->setToolTip(QString::fromUtf8("Hotové prvky s bežnými rozmermi a tvoje vlastné profily z Editora. Oranžové bodky = línie, ktoré vzniknú."));
		auto* ed = new QPushButton(QString::fromUtf8("Editor…"));
		ed->setToolTip(QString::fromUtf8("Nakresliť vlastný profil alebo upraviť hotový prvok (spoločná knižnica s pôvodnou vektorizáciou)"));
		prow->addWidget(m_profile, 1);
		prow->addWidget(ed);
		f->addRow(QString::fromUtf8("Prvok:"), prow);
		m_profileNote = new QLabel;
		m_profileNote->setWordWrap(true);
		f->addRow(m_profileNote);
		m_handFit = new QCheckBox(QString::fromUtf8("Po druhom kliku napasovať ručne v reze"));
		m_handFit->setToolTip(QString::fromUtf8("Otvorí sa rez mračna s profilom, ktorý posunieš a natočíš presne na body, a sleduje sa odtiaľ.\n"
		                                        "Hodí sa na úzke prvky (koľajnica), ktoré skener odfiltroval alebo vidno len z jednej strany.\n"
		                                        "To isté sa dá aj neskôr klávesom G."));
		m_handFit->setFocusPolicy(Qt::NoFocus);
		f->addRow(m_handFit);
		m_profileOut = new QComboBox;
		m_profileOut->addItem(QString::fromUtf8("Len označené body profilu"));
		m_profileOut->addItem(QString::fromUtf8("Celý profil (línia v každom vrchole)"));
		m_profileOut->addItem(QString::fromUtf8("Celý profil + plocha (mesh)"));
		m_profileOut->setCurrentIndex(1);
		m_profileOut->setToolTip(QString::fromUtf8("Profil sa vždy sleduje celý (všetky jeho vrcholy naraz). Tu sa volí, čo sa uloží:\n"
		                                           " • len línie bodov označených na sledovanie\n • línie všetkých vrcholov\n • aj plochu (mesh) natiahnutú po profile"));
		f->addRow(QString::fromUtf8("Uložiť:"), m_profileOut);
		connect(ed, &QPushButton::clicked, this, &TraceV2Tool::editProfile);
		connect(m_profile, QOverload<int>::of(&QComboBox::activated), this, [this](int) { profilePicked(); });
	}
	tv->addWidget(m_profileBox);

	m_markBox = new QWidget;
	{
		auto* f = new QFormLayout(m_markBox);
		f->setContentsMargins(0, 0, 0, 0);
		m_markOut = new QComboBox;
		m_markOut->addItem(QString::fromUtf8("Os čiary"));
		m_markOut->addItem(QString::fromUtf8("Obrys čiary"));
		m_markOut->addItem(QString::fromUtf8("Os + obrys"));
		m_markOut->setCurrentIndex(2);
		f->addRow(QString::fromUtf8("Uložiť:"), m_markOut);
	}
	tv->addWidget(m_markBox);

	m_seedSec = new QCheckBox(QString::fromUtf8("Spresniť kliky v priečnych rezoch"));
	m_seedSec->setToolTip(QString::fromUtf8("Po druhom kliku sa otvoria priečne rezy pri oboch klikoch vedľa seba; v každom klikni presne\n"
	                                        "sledovaný bod (päta / vrch obrubníka, jedna z dvoch súbežných čiar...)."));
	m_seedSec->setFocusPolicy(Qt::NoFocus);
	m_seedSec->setVisible(!wire);
	tv->addWidget(m_seedSec);

	if (wire)
	{
		auto* all = new QPushButton(QString::fromUtf8("Nájsť všetky vodiče"));
		all->setMinimumHeight(34);
		all->setStyleSheet("font-weight: bold;");
		all->setToolTip(QString::fromUtf8("V celom mračne sa nájdu všetky vodiče naraz a rozlíšia sa: trolej, nosné lano, pomocné lano pri podpere, vodič.\n"
		                                  "Potom ich prezrieš, opravíš a uložíš naraz."));
		all->setFocusPolicy(Qt::NoFocus);
		connect(all, &QPushButton::clicked, this, [this] { findAllWires(); });
		tv->addWidget(all);
		m_netMin = spin(3.0, 200.0, 10.0, 0, 1.0, " m", QString::fromUtf8("Kratšie kusy sa vynechajú (hrany konštrukcií, brány). Pomocné laná pri podperách stačia o pätinu kratšie.\n"
		                                                                  "Ak sa medzi vodičmi objavia hrany konštrukcií, zvýš dĺžku. Ak chýbajú krátke kusy, zníž ju."));
		auto* nf = new QFormLayout;
		nf->setContentsMargins(0, 0, 0, 0);
		nf->addRow(QString::fromUtf8("Najkratší vodič:"), m_netMin);
		tv->addLayout(nf);
		tv->addWidget(hint(QString::fromUtf8("alebo po jednom, klikom na vodič:")));
	}
	{
		auto* mrow = new QHBoxLayout;
		mrow->setSpacing(4);
		m_modeGroup = new QButtonGroup(this);
		const char* names[] = {"Auto (A)", "Poloauto (K)", "Manuál (M)", "Úpravy (U)"};
		const char* tips[] = {"Sleduje sa celá línia; klik za koncom = pokračovať, klik na zlé miesto = oprava, ↑ = sleduj ďalej.",
		                      "Krokovanie šípkami: sleduje sa len kliknutý úsek; ↑ = ďalších pár staníc, ↓ = vráť posledný vrchol,\n"
		                      "Tab = druhý koniec.",
		                      "Klik len vloží vrchol (nič sa nesleduje) – tam, kde sa automatika stratí. Potom Auto / Poloauto a ↑ pokračuje.",
		                      "Klik na vrchol = vyber, ďalší klik = presuň ho tam (susedia do 30 cm sa posunú plynulo).\n"
		                      "← → = susedný vrchol, Delete = zmaž vrchol, S = rozdeľ líniu vo vrchole, X = zmaž celý kus,\n"
		                      "N = ďalší neistý úsek, V = úsek je v poriadku, Esc = zruš výber."};
		for (int k = 0; k < 4; ++k)
		{
			auto* b = slamkit::win::toggle(QString::fromUtf8(names[k]), QString::fromUtf8(tips[k]));
			m_modeGroup->addButton(b, k);
			mrow->addWidget(b, 1);
		}
		m_modeGroup->button(0)->setChecked(true);
		connect(m_modeGroup, &QButtonGroup::idClicked, this, [this](int id) { setEditMode(id); });
		tv->addLayout(mrow);
	}
	{
		// stepping: how much one arrow adds (no keyboard focus, the arrows belong to the tracing)
		m_stepRow = new QWidget;
		auto* srow = new QHBoxLayout(m_stepRow);
		srow->setContentsMargins(0, 0, 0, 0);
		srow->addWidget(new QLabel(QString::fromUtf8("Jedna šípka ↑ pridá:")));
		m_stepCount = spin(1, 50, 3, 0, 1, QString::fromUtf8(" staníc"), QString::fromUtf8("Koľko staníc pridá jedna šípka ↑ v režime Poloauto."));
		m_stepCount->setFocusPolicy(Qt::NoFocus);
		if (auto* e = m_stepCount->findChild<QLineEdit*>())
		{
			e->setReadOnly(true);
			e->setFocusPolicy(Qt::NoFocus);
		}
		srow->addWidget(m_stepCount);
		srow->addStretch();
		m_stepRow->setVisible(false);
		tv->addWidget(m_stepRow);
	}
	m_wForks = new QComboBox;
	m_wForks->addItem(QString::fromUtf8("Prejsť samo, opýtať sa pri neistote (nové)"));
	m_wForks->addItem(QString::fromUtf8("Vždy zastaviť a dať na výber (doterajšie)"));
	m_wForks->addItem(QString::fromUtf8("Nikdy nezastavovať (doterajšie)"));
	m_wForks->setToolTip(QString::fromUtf8("Čo robiť, keď sa k vodiču priblíži iný vodič (do 0,6 m): kríženie, prekrytie, odbočenie k ukotveniu.\n"
	                                       " • Prejsť samo: smer sa určuje z posledných 8 m vodiča, preto ho iný vodič neodtiahne. Pýta sa len tam,\n"
	                                       "   kde sa vodič láme a dve pokračovania sú približne rovnako dobré.\n"
	                                       " • Vždy zastaviť: doterajšie sledovanie krok po kroku, pri každom inom vodiči sa zastaví a ponúkne vetvy.\n"
	                                       " • Nikdy nezastavovať: doterajšie sledovanie bez zastavenia (pri podpere môže prejsť na pomocné lano).\n"
	                                       "Miesto, kde sa pýtalo, sa uloží do vrstvy KRIZENIE a do CSV."));
	m_wForks->setFocusPolicy(Qt::NoFocus);
	if (wire)
	{
		auto* f = new QFormLayout;
		f->setContentsMargins(0, 0, 0, 0);
		f->addRow(QString::fromUtf8("Pri krížení:"), m_wForks);
		tv->addLayout(f);
	}
	else
		row(nullptr, QString(), m_wForks, false);
	m_gap = spin(0.0, 30.0, 3.0, 1, 0.5, " m",
	             QString::fromUtf8("Prekážky a medzery do tejto dĺžky sa preskočia (auto pri obrubníku, medzera prerušovanej čiary).\n"
	                               "Pokračuje sa len tam, kde línia za medzerou spoľahlivo sedí."));
	m_both = new QCheckBox(QString::fromUtf8("oboma smermi"));
	m_both->setToolTip(QString::fromUtf8("Sleduje sa na obe strany od kliku. Vypnuté = len ďalej v smere klikania."));
	m_both->setChecked(true);
	m_both->setFocusPolicy(Qt::NoFocus);
	{
		auto* grow = new QHBoxLayout;
		grow->addWidget(new QLabel(QString::fromUtf8("Preklenúť medzery do:")));
		grow->addWidget(m_gap);
		grow->addStretch();
		grow->addWidget(m_both);
		tv->addLayout(grow);
	}
	// ---- what is saved: visible also while all the found wires are being looked over
	auto* out = new QVBoxLayout;
	out->setSpacing(4);
	v->addLayout(out);

	// ---- what is going on, and the buttons for what can be done now
	m_info = new slamkit::win::InfoBox;
	v->addWidget(m_info);
	m_actBox = new QWidget;
	m_actGrid = new QGridLayout(m_actBox);
	m_actGrid->setContentsMargins(0, 0, 0, 0);
	m_actGrid->setSpacing(4);
	v->addWidget(m_actBox);
	{
		m_saveRow = new QWidget;
		auto* r = new QHBoxLayout(m_saveRow);
		r->setContentsMargins(0, 0, 0, 0);
		auto* b = new QPushButton(QString::fromUtf8("Uložiť profil do knižnice…"));
		b->setToolTip(QString::fromUtf8("Profil sledovaného objektu (napr. z bodov vybraných v reze) uložiť do knižnice profilov.\n"
		                                "Nabudúce: Sledovať = Celý prvok, vybrať ho a stačia 2 hrubé kliky pozdĺž objektu.\n"
		                                "V Editore profilov sa dá ďalej upraviť (napr. premenlivá výška obrubníka pri vjazde)."));
		connect(b, &QPushButton::clicked, this, [this] { saveProfile(); });
		r->addWidget(b);
		v->addWidget(m_saveRow);
		m_saveRow->setVisible(false);
	}

	// ---- save, back, discard
	{
		v->addWidget(slamkit::win::line());
		auto* br = new QHBoxLayout;
		m_bSave = slamkit::win::primary(QString::fromUtf8("Uložiť (Enter)"));
		m_bUndo = new QPushButton(QString::fromUtf8("Späť (⌫)"));
		m_bUndo->setToolTip(QString::fromUtf8("Vráti poslednú zmenu; keď nie je nič rozpracované, odstráni naposledy uložené."));
		m_bDrop = new QPushButton(QString::fromUtf8("Zahodiť (Esc)"));
		v->addWidget(m_bSave);
		br->addWidget(m_bUndo), br->addWidget(m_bDrop);
		m_bPause = new QPushButton(QString::fromUtf8("Pauza (medzerník)"));
		m_bPause->setToolTip(QString::fromUtf8("Kliky do mračna nič nesledujú – dá sa voľne otáčať a dvojklikom meniť stred otáčania."));
		br->addWidget(m_bPause), br->addStretch();
		v->addLayout(br);
		for (QPushButton* b : {m_bSave, m_bUndo, m_bDrop, m_bPause})
			b->setFocusPolicy(Qt::NoFocus);
		connect(m_bSave, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Return); });
		connect(m_bDrop, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Escape); });
		connect(m_bUndo, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Backspace); });
		connect(m_bPause, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Space); });
	}

	// ---- measurements of the wires (closed until wanted)
	auto* meas = new QWidget;
	{
		auto* f = new QVBoxLayout(meas);
		f->setContentsMargins(0, 0, 0, 0);
		m_wSummary = new QLabel(QString::fromUtf8("<i>Tabuľka sa vyplní po uložení vodiča.</i>"));
		m_wSummary->setWordWrap(true);
		f->addWidget(m_wSummary);
		m_wTable = new QTableWidget(0, 7);
		m_wTable->setHorizontalHeaderLabels({QString::fromUtf8("Miesto"), QString::fromUtf8("Staničenie [m]"), QString::fromUtf8("Výška nad terénom [m]"),
		                                     QString::fromUtf8("Dĺžka poľa [m]"), QString::fromUtf8("Previs [m]"), QString::fromUtf8("Stĺp / brána"),
		                                     QString::fromUtf8("Pozn.")});
		m_wTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
		m_wTable->setSelectionBehavior(QAbstractItemView::SelectRows);
		m_wTable->setSelectionMode(QAbstractItemView::SingleSelection);
		m_wTable->verticalHeader()->setVisible(false);
		m_wTable->horizontalHeader()->setStretchLastSection(true);
		m_wTable->setMinimumHeight(220);
		m_wTable->setFocusPolicy(Qt::NoFocus);
		m_wTable->setToolTip(QString::fromUtf8("Posledný uložený vodič po poradí od začiatku: podpera – pole – podpera – …\n"
		                                       "Podpera: výška vodiča nad terénom v nej a stĺp / brána, ktorá ho drží.\n"
		                                       "Pole (kurzívou): jeho najnižší bod – výška nad terénom, dĺžka poľa a previs.\n"
		                                       "Staničenie = vzdialenosť od začiatku vodiča. Klik na riadok = priblíž pohľad na to miesto."));
		connect(m_wTable, &QTableWidget::cellClicked, this, [this](int r, int) {
			if (r >= 0 && size_t(r) < m_wTableAt.size())
				zoomAt(m_wTableAt[size_t(r)]);
		});
		f->addWidget(m_wTable);
		auto* csv = new QPushButton(QString::fromUtf8("Merania do CSV…"));
		csv->setFocusPolicy(Qt::NoFocus);
		csv->setToolTip(QString::fromUtf8("Podpery a polia všetkých vodičov uložených v tomto nástroji: súradnice, výška nad terénom, dĺžka poľa,\n"
		                                  "previs, najnižší bod, stĺp (päta, výška)."));
		connect(csv, &QPushButton::clicked, this, [this] { exportWireCsv(); });
		f->addWidget(csv);
	}
	m_measBox = section(QString::fromUtf8("Merania (podpery, previsy, CSV)"), meas, "wireMeasures", false);
	v->addWidget(m_measBox);
	m_measBox->setVisible(wire);

	// ---- settings: tracing
	m_turn = spin(5, 90, 30, 0, 5, QString::fromUtf8(" °"), QString::fromUtf8("Ostrejšie zalomenie medzi krokmi = roh / iný prvok: línia tam končí."));
	row(fTrace, QString::fromUtf8("Max. zalomenie:"), m_turn, true);
	m_wRadius = spin(0.0, 0.2, 0.0, 3, 0.005, " m", QString::fromUtf8("Body vodiča sú najviac takto od jeho stredu. 0 = zistí sa pri kliku."));
	m_wRadius->setSpecialValueText(QString::fromUtf8("z kliku"));
	row(fTrace, QString::fromUtf8("Hrúbka vodiča ±:"), m_wRadius, wire);
	m_half = spin(0.05, 2.0, 0.30, 2, 0.05, " m", QString::fromUtf8("Polovičná šírka rezu naprieč líniou (okolie, ktoré sa porovnáva)."));
	row(fTrace, QString::fromUtf8("Šírka okolia ±:"), m_half, !wire);
	m_search = spin(0.01, 0.5, 0.06, 2, 0.01, " m", QString::fromUtf8("O koľko sa môže línia posunúť do strany na jeden krok (po dlhom kroku / medzere viac)."));
	row(fTrace, QString::fromUtf8("Posun do strany:"), m_search, !wire);
	m_stepMax = spin(0.05, 5.0, 0.5, 2, 0.05, " m",
	                 QString::fromUtf8("Najdlhší krok. Na rovnej, čistej línii sa krok predlžuje až po túto hodnotu,\n"
	                                   "pri strate línie sa skracuje (polovičkuje) – koniec sa nájde presne aj pri 1 m.") +
	                     (wire ? QString::fromUtf8("\nPlatí len pre doterajšie sledovanie (Pri krížení).") : QString()));
	row(fTrace, wire ? QString::fromUtf8("Krok (max), len doterajšie:") : QString::fromUtf8("Krok (max):"), m_stepMax, true);
	m_stepMin = spin(0.005, 0.20, 0.02, 3, 0.005, " m", QString::fromUtf8("Presnosť konca: krok sa pri hľadaní konca skracuje až po túto hodnotu."));
	row(fTrace, QString::fromUtf8("Presnosť konca:"), m_stepMin, !wire);
	m_conf = spin(0.30, 0.95, 0.55, 2, 0.05, "", QString::fromUtf8("Potrebná zhoda (0–1). Vyššia = opatrnejšie, skôr zastaví.") +
	                                                 (wire ? QString::fromUtf8("\nPlatí len pre doterajšie sledovanie (Pri krížení).") : QString()));
	row(fTrace, wire ? QString::fromUtf8("Min. zhoda, len doterajšie:") : QString::fromUtf8("Min. zhoda:"), m_conf, true);
	m_tol = spin(0.005, 0.10, 0.015, 3, 0.005, " m", QString::fromUtf8("Profil: body bližšie ako toto k profilu naň sedia."));
	row(fTrace, QString::fromUtf8("Tolerancia profilu:"), m_tol, m_kind == K_LINES);
	m_smooth = new QCheckBox(QString::fromUtf8("Vyhladiť (šum riedkeho mračna)"));
	m_smooth->setChecked(true);
	m_smooth->setToolTip(QString::fromUtf8("Stanice sa vyrovnajú krivkou cez susedov (do ±1 m) – odstráni rozptyl bodov ďaleko od trajektórie.\n"
	                                       "Poloha pozdĺž línie, konce a medzery ostanú."));
	row(fTrace, QString(), m_smooth, true);
	m_followEnd = new QCheckBox(QString::fromUtf8("Pri krokovaní šípkami obraz sleduje koniec línie"));
	m_followEnd->setChecked(true);
	m_followEnd->setToolTip(QString::fromUtf8("Po každom kroku (↑) sa pohľad posunie tak, aby bol aktívny koniec línie v strede obrazu.\n"
	                                          "Natočenie a priblíženie ostanú; koniec je aj stredom otáčania."));
	row(fTrace, QString(), m_followEnd, true);

	// ---- settings: all the wires at once
	if (!wire)
	{
		m_netMin = spin(3.0, 200.0, 10.0, 0, 1.0, " m", QString());
		row(nullptr, QString(), m_netMin, false);
	}
	m_netHeight = spin(1.0, 30.0, 3.5, 1, 0.5, " m", QString::fromUtf8("Hľadá sa len od tejto výšky nad terénom."));
	row(fNet, QString::fromUtf8("Od výšky nad terénom:"), m_netHeight, wire);

	// ---- settings: what is saved
	m_wAbove = new QCheckBox(QString::fromUtf8("nosné lano"));
	m_wAbove->setToolTip(QString::fromUtf8("Nad kliknutým vodičom (0,3–2,5 m) sa hľadá ďalší vodič – nosné lano reťazovky.\n"
	                                       "Ak sa nájde, kliknutý vodič sa uloží ako TROLEJ a lano ako NOSNE_LANO.\n"
	                                       "Lano môže byť aj bokom (do 1,5 m); z viacerých vodičov nad ním sa vyberie ten s vešiakmi.\n"
	                                       "Kláves L a klik na lano = nosné lano určené ručne."));
	m_wDroppers = new QCheckBox(QString::fromUtf8("vešiaky"));
	m_wDroppers->setToolTip(QString::fromUtf8("Vešiaky medzi trolejom a nosným lanom (vrstva VESIAKY) – zvislé aj šikmé, ako sú v mračne;\n"
	                                          "dĺžka a sklon idú aj do CSV."));
	connect(m_wAbove, &QCheckBox::toggled, m_wDroppers, &QWidget::setEnabled);
	m_wPoles = new QCheckBox(QString::fromUtf8("stĺpy"));
	m_wPoles->setToolTip(QString::fromUtf8("V každej podpere vodiča (zlom v pôdoryse – cik-cak troleja, rohový stĺp – alebo najvyššie miesto\n"
	                                       "medzi dvoma previsami) sa hľadá stĺp / noha portálu: zvislá konštrukcia od terénu takmer po vodič.\n"
	                                       "Uloží sa ako zvislá čiara päta → vrch (vrstva STLPY) s výškou a šírkou; ten istý stĺp len raz."));
	for (QCheckBox* c : {m_wAbove, m_wDroppers, m_wPoles})
		c->setFocusPolicy(Qt::NoFocus);
	if (wire)
	{
		auto* r = new QHBoxLayout;
		r->addWidget(new QLabel(QString::fromUtf8("K vodiču uložiť aj:")));
		r->addWidget(m_wAbove), r->addWidget(m_wDroppers), r->addWidget(m_wPoles), r->addStretch();
		out->addLayout(r);
	}
	else
		for (QCheckBox* c : {m_wAbove, m_wDroppers, m_wPoles})
			row(nullptr, QString(), c, false);
	m_wReach = spin(2, 30, 12, 1, 1, " m", QString::fromUtf8("Ako ďaleko od vodiča (v pôdoryse) môže stáť jeho stĺp (pri viacerých koľajach aj 10 m a viac)."));
	row(fSave, QString::fromUtf8("Stĺp najďalej od vodiča:"), m_wReach, wire);
	connect(m_wPoles, &QCheckBox::toggled, m_wReach, &QWidget::setEnabled);
	m_wHeight = new QCheckBox(QString::fromUtf8("Výška nad terénom (podpery, najnižšie body polí)"));
	m_wHeight->setToolTip(QString::fromUtf8("Pod vodičom sa nájde najnižší bod (stĺpec ±25 cm) – výška vodiča nad terénom / koľajou."));
	row(fSave, QString(), m_wHeight, wire);
	m_wOut = new QComboBox;
	m_wOut->addItem(QString::fromUtf8("Zjednodušená (čo najmenej vrcholov)"));
	m_wOut->addItem(QString::fromUtf8("Vrchol každých …"));
	m_wOut->addItem(QString::fromUtf8("Všetky stanice (bez zjednodušenia)"));
	m_wOut->setToolTip(QString::fromUtf8("Ako sa vodič uloží (3D okno, DXF, DGN).\n"
	                                     "Zjednodušená: zo staníc sa odstráni šum a vrchol ostane len tam, kde by čiara inak ušla zo skutočného tvaru\n"
	                                     "vodiča o viac ako toleranciu – v polohe aj vo výške. Pri 1 cm je to typicky vrchol na 4 až 12 m.\n"
	                                     "Podpery, ručné vrcholy a najnižší bod poľa ostanú vždy."));
	m_wTol = spin(0.002, 0.20, 0.01, 3, 0.005, " m", QString::fromUtf8("O koľko sa smie uložená čiara líšiť od skutočného tvaru vodiča. Väčšia = menej vrcholov."));
	m_wSpacing = spin(0.5, 50.0, 5.0, 1, 0.5, " m", QString::fromUtf8("Vzdialenosť vrcholov vodiča pri „Vrchol každých …“."));
	// one row: how the line is saved and the number that belongs to the choice
	auto saveAs = [out, wire](const QString& label, QComboBox* c, std::initializer_list<QWidget*> numbers) {
		c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
		c->setMinimumContentsLength(12);
		auto* r = new QHBoxLayout;
		r->addWidget(new QLabel(label));
		r->addWidget(c, 1);
		for (QWidget* n : numbers)
			r->addWidget(n);
		out->addLayout(r);
	};
	if (wire)
		saveAs(QString::fromUtf8("Čiara vodiča:"), m_wOut, {m_wTol, m_wSpacing});
	else
		for (QWidget* w : std::initializer_list<QWidget*>{m_wOut, m_wTol, m_wSpacing})
			row(nullptr, QString(), w, false);
	connect(m_wOut, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateUi(); });
	m_align = new QComboBox;
	m_align->addItem(QString::fromUtf8("Všetky stanice"));
	m_align->addItem(QString::fromUtf8("Zjednodušiť (tolerancia v polohe / výške)"));
	m_align->addItem(QString::fromUtf8("Priamky (vrcholy len na zlomoch)"));
	m_align->addItem(QString::fromUtf8("Priamky a oblúky"));
	m_align->setCurrentIndex(3);
	m_align->setToolTip(QString::fromUtf8("Ako sa línia uloží:\n"
	                                      "Všetky stanice – každý nameraný bod.\n"
	                                      "Zjednodušiť – vrchol ostane len tam, kde by línia inak ušla o viac ako toleranciu v polohe alebo vo výške;\n"
	                                      "ručné vrcholy a konce kusov ostanú vždy.\n"
	                                      "Priamky – vrcholy len na zlomoch; Priamky a oblúky – krivky ako oblúky (v DXF ARC / bulge)."));
	m_simplify = spin(0.002, 0.10, 0.02, 3, 0.005, " m", QString::fromUtf8("Ako ďaleko (v pôdoryse) môže byť stanica od uloženej línie."));
	if (!wire)
		saveAs(QString::fromUtf8("Uložiť ako:"), m_align, {m_simplify});
	else
		for (QWidget* w : std::initializer_list<QWidget*>{m_align, m_simplify})
			row(nullptr, QString(), w, false);
	connect(m_align, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateUi(); });
	m_simplifyV = spin(0.002, 0.10, 0.01, 3, 0.005, " m", QString::fromUtf8("Ako ďaleko (vo výške) môže byť stanica od uloženej línie – pri „Zjednodušiť“."));
	row(fSave, QString::fromUtf8("Tolerancia vo výške:"), m_simplifyV, !wire);
	m_pieces = new QCheckBox(QString::fromUtf8("Medzery = samostatné kusy (prerušovaná čiara)"));
	m_pieces->setToolTip(QString::fromUtf8("Zapnuté: za medzerou začne nový kus (čiarky prerušovanej čiary).\nVypnuté: medzera sa premostí rovnou čiarou."));
	m_pieces->setFocusPolicy(Qt::NoFocus);
	if (!wire)
		out->addWidget(m_pieces);
	else
		row(nullptr, QString(), m_pieces, false);
	m_keepSt = new QCheckBox(QString::fromUtf8("Uložiť aj všetky namerané stanice (skrytá čiara)"));
	m_keepSt->setToolTip(QString::fromUtf8("Stanice sa uložia vedľa výsledku ako skrytý objekt vo vrstve STANICE. Export pluginov ich vynechá,\n"
	                                       "ale uloženie celej skupiny priamo z CloudCompare ich môže zapísať tiež."));
	row(fSave, QString(), m_keepSt, true);

	// ---- settings: the properties of the cloud
	auto* gc = new QWidget;
	{
		auto* cl = new QVBoxLayout(gc);
		auto* crow = new QHBoxLayout;
		const char* cueLabels[v2::CUE_COUNT] = {"tvar", "sklon (normály)", "intenzita", "farba"};
		for (int c = 0; c < v2::CUE_COUNT; ++c)
		{
			m_cue[c] = new QCheckBox(QString::fromUtf8(cueLabels[c]));
			m_cue[c]->setChecked(true);
			const ccColor::Rgb& k = kCueColor[c];
			m_cue[c]->setStyleSheet(QString("QCheckBox { color: rgb(%1,%2,%3); font-weight: bold; }").arg(int(k.r) * 3 / 4).arg(int(k.g) * 3 / 4).arg(int(k.b) * 3 / 4));
			crow->addWidget(m_cue[c]);
			if (marking && (c == v2::CUE_SHAPE || c == v2::CUE_SLOPE))
				m_cue[c]->setVisible(false); // paint has no shape
		}
		crow->addStretch();
		cl->addLayout(crow);
		auto* irow = new QHBoxLayout;
		irow->addWidget(new QLabel(QString::fromUtf8("Intenzita z poľa:")));
		m_intField = new QComboBox;
		irow->addWidget(m_intField, 1);
		cl->addLayout(irow);
		cl->addWidget(hint(QString::fromUtf8("V každom bode sa váži, ktorá vlastnosť líniu najlepšie určuje (výrazné maximum, zhoda s ostatnými, "
		                                     "šum pri učení). Body náhľadu sú zafarbené podľa vlastnosti, ktorá tam viedla.")));
		cl->addStretch();
	}
	if (wire)
	{
		gc->setParent(m_settings);
		gc->hide();
	}
	else
		m_settings->addPage(gc, QString::fromUtf8("Vlastnosti mračna"));

	m_content->setMinimumWidth(slamkit::win::kWidth);
	m_scroll = slamkit::win::wrap(this, m_content);

	connect(m_wForks, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { updateUi(); });

	connect(m_what, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		updateUi();
		if (m_cloud && !m_cur.active && m_stage == 0)
			setInfo(startHint());
		fitPanel();
	});

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Return);
	addOverriddenShortcut(Qt::Key_Enter);
	addOverriddenShortcut(Qt::Key_Backspace);
	for (int k : {int(Qt::Key_Up), int(Qt::Key_Down), int(Qt::Key_Tab), int(Qt::Key_A), int(Qt::Key_K), int(Qt::Key_M), int(Qt::Key_U), int(Qt::Key_Left),
	              int(Qt::Key_Right), int(Qt::Key_Delete), int(Qt::Key_S), int(Qt::Key_X), int(Qt::Key_N), int(Qt::Key_V), int(Qt::Key_R), int(Qt::Key_G), int(Qt::Key_1),
	              int(Qt::Key_2), int(Qt::Key_3), int(Qt::Key_4), int(Qt::Key_5), int(Qt::Key_L), int(Qt::Key_P), int(Qt::Key_T), int(Qt::Key_J)})
		addOverriddenShortcut(Qt::Key(k));
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &TraceV2Tool::onShortcut);
	// CloudCompare passes the overridden keys only when they reach a top-level window: the arrows never do
	// when the focus is in the DB tree or on a button of the panel (they move the selection / the buttons)
	m_keyCatch = new slamkit::KeyCatcher(this);

	m_clicker = new slamkit::ClickDetector(this);
	m_clicker->onClick = [this](int x, int y) { onClick(x, y); };
	loadSettings();
	updateUi();
}

TraceV2Tool::~TraceV2Tool()
{
	if (m_clicker)
		m_clicker->attach(nullptr);
	clearPreview();
	delete m_prevMarks;
}

void TraceV2Tool::fitPanel()
{
	slamkit::win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void TraceV2Tool::updateUi()
{
	const int w = what();
	m_profileBox->setVisible(w == W_PROFILE);
	m_markBox->setVisible(m_kind == K_MARKING);
	// a wire followed with the long memory has no step and no agreement of its own
	const bool stepped = m_kind != K_WIRE || m_wForks->currentIndex() != 0;
	m_stepMax->setEnabled(stepped);
	m_conf->setEnabled(stepped);
	m_wDroppers->setEnabled(m_wAbove->isChecked());
	if (m_kind == K_WIRE)
	{
		m_wTol->setVisible(m_wOut->currentIndex() == 0);
		m_wSpacing->setVisible(m_wOut->currentIndex() == 1);
	}
	else
		m_simplify->setEnabled(m_align->currentIndex() != 0);
	m_wReach->setEnabled(m_wPoles->isChecked());
	m_seedSec->setVisible(m_kind != K_WIRE && w != W_PROFILE);
	m_tol->setEnabled(w == W_PROFILE);
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		m_cue[c]->setEnabled(w != W_PROFILE);
	m_intField->setEnabled(w != W_PROFILE);
}

void TraceV2Tool::openSettings()
{
	// modal: the keys of the tool do not take the digits and the Enter typed here
	saveSettings();
	if (m_settings->run())
		saveSettings();
	else
		loadSettings();
	updateUi();
	setInfo(m_info->text());
}

void TraceV2Tool::loadSettings(bool defaults)
{
	QSettings s;
	// the defaults: a group nothing is ever written to
	s.beginGroup(defaults ? QStringLiteral("qSlamTraceV2Defaults") : settingsGroup());
	const bool marking = m_kind == K_MARKING;
	const bool wire = m_kind == K_WIRE;
	const int wi = m_what->findData(s.value("what", marking ? int(W_MARKING) : wire ? int(W_WIRE) : int(W_AUTO)).toInt());
	m_what->setCurrentIndex(wi >= 0 ? wi : 0);
	m_stepMax->setValue(s.value("stepMax", marking || wire ? 1.0 : 0.5).toDouble());
	m_stepMin->setValue(s.value("stepMin", 0.02).toDouble());
	m_half->setValue(s.value("half", 0.30).toDouble());
	m_search->setValue(s.value("search", 0.06).toDouble());
	m_gap->setValue(s.value("gap", marking ? 15.0 : wire ? 20.0 : 3.0).toDouble());
	m_conf->setValue(s.value("conf", wire ? 0.5 : 0.55).toDouble());
	m_turn->setValue(s.value("turn", wire ? 25.0 : 30.0).toDouble());
	m_wAbove->setChecked(s.value("wireAbove", true).toBool());
	m_wDroppers->setChecked(s.value("wireDroppers", true).toBool());
	m_wPoles->setChecked(s.value("wirePoles", true).toBool());
	m_wReach->setValue(s.value("wireReach", 12.0).toDouble());
	m_wHeight->setChecked(s.value("wireHeight", true).toBool());
	m_wRadius->setValue(s.value("wireRadius", 0.0).toDouble());
	m_wForks->setCurrentIndex(std::clamp(s.value("wireCrossing", 0).toInt(), 0, 2));
	m_netMin->setValue(s.value("netMinLength", 10.0).toDouble());
	m_netHeight->setValue(s.value("netMinHeight", 3.5).toDouble());
	// a new key: all the stations chosen earlier (to get round the noise) would keep the many vertices
	m_wOut->setCurrentIndex(std::clamp(s.value("wireLine", 0).toInt(), 0, 2));
	m_wTol->setValue(s.value("wireTol", 0.01).toDouble());
	m_keepSt->setChecked(s.value("keepStations", false).toBool());
	m_wSpacing->setValue(s.value("wireSpacing", 5.0).toDouble());
	m_tol->setValue(s.value("tol", 0.015).toDouble());
	m_simplify->setValue(s.value("alignTol", 0.02).toDouble());
	// the choice grew from 3 to 4 (Zjednodušiť as the second): a new key
	m_align->setCurrentIndex(std::clamp(s.value("align2", s.contains("align") ? s.value("align").toInt() + (s.value("align").toInt() > 0 ? 1 : 0) : 3).toInt(), 0, 3));
	m_simplifyV->setValue(s.value("alignTolV", 0.01).toDouble());
	m_both->setChecked(s.value("both", true).toBool());
	m_pieces->setChecked(s.value("pieces", marking).toBool());
	m_smooth->setChecked(s.value("smooth", true).toBool());
	m_seedSec->setChecked(s.value("seedSections", false).toBool());
	m_handFit->setChecked(s.value("handFit", false).toBool());
	m_stepCount->setValue(s.value("stepCount", 3).toInt());
	m_followEnd->setChecked(s.value("followEnd", true).toBool());
	m_profileOut->setCurrentIndex(s.value("profileOut", 1).toInt());
	m_markOut->setCurrentIndex(s.value("markOut", 2).toInt());
	const int cues = s.value("cues", 0xF).toInt();
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		m_cue[c]->setChecked(cues & (1 << c));
}

void TraceV2Tool::saveSettings() const
{
	QSettings s;
	s.beginGroup(settingsGroup());
	s.setValue("what", what());
	s.setValue("stepMax", m_stepMax->value());
	s.setValue("stepMin", m_stepMin->value());
	s.setValue("half", m_half->value());
	s.setValue("search", m_search->value());
	s.setValue("gap", m_gap->value());
	s.setValue("conf", m_conf->value());
	s.setValue("turn", m_turn->value());
	s.setValue("wireAbove", m_wAbove->isChecked());
	s.setValue("wireDroppers", m_wDroppers->isChecked());
	s.setValue("wirePoles", m_wPoles->isChecked());
	s.setValue("wireReach", m_wReach->value());
	s.setValue("wireHeight", m_wHeight->isChecked());
	s.setValue("wireRadius", m_wRadius->value());
	s.setValue("wireCrossing", m_wForks->currentIndex());
	s.setValue("netMinLength", m_netMin->value());
	s.setValue("netMinHeight", m_netHeight->value());
	s.setValue("wireLine", m_wOut->currentIndex());
	s.setValue("wireTol", m_wTol->value());
	s.setValue("keepStations", m_keepSt->isChecked());
	s.setValue("wireSpacing", m_wSpacing->value());
	s.setValue("tol", m_tol->value());
	s.setValue("alignTol", m_simplify->value());
	s.setValue("align2", m_align->currentIndex());
	s.setValue("alignTolV", m_simplifyV->value());
	s.setValue("both", m_both->isChecked());
	s.setValue("pieces", m_pieces->isChecked());
	s.setValue("smooth", m_smooth->isChecked());
	s.setValue("seedSections", m_seedSec->isChecked());
	s.setValue("handFit", m_handFit->isChecked());
	s.setValue("stepCount", int(m_stepCount->value()));
	s.setValue("followEnd", m_followEnd->isChecked());
	s.setValue("profileOut", m_profileOut->currentIndex());
	s.setValue("markOut", m_markOut->currentIndex());
	int cues = 0;
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		cues |= m_cue[c]->isChecked() ? (1 << c) : 0;
	s.setValue("cues", cues);
	s.setValue("profile", m_profile->currentData().toString());
}

int TraceV2Tool::what() const
{
	return m_what && m_what->currentIndex() >= 0 ? m_what->currentData().toInt() : int(W_AUTO);
}

v2::Params TraceV2Tool::params() const
{
	v2::Params p;
	const int w = what();
	p.mode = w == W_EDGE ? v2::MODE_EDGE : w == W_MARKING ? v2::MODE_MARKING : w == W_BOUNDARY ? v2::MODE_BOUNDARY : v2::MODE_AUTO;
	p.stepMax = m_stepMax->value();
	p.stepMin = std::min(m_stepMin->value(), p.stepMax);
	p.halfWidth = m_half->value();
	p.search = m_search->value();
	p.maxGap = m_gap->value();
	p.minConf = m_conf->value();
	p.maxTurnDeg = m_turn->value();
	p.both = m_both->isChecked();
	p.keepGaps = m_pieces->isChecked();
	p.smooth = m_smooth->isChecked();
	p.maxStations = m_editMode == 1 ? int(m_stepCount->value()) : -1;
	p.useCues = 0;
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		p.useCues |= m_cue[c]->isChecked() ? (1 << c) : 0;
	if (w == W_PROFILE || (m_cur.active && m_cur.profile))
		p.minConf = std::min(p.minConf, 0.45); // profile: the share of the profile seen
	return p;
}

void TraceV2Tool::fillFields()
{
	const QString prev = m_intField->currentText();
	m_intField->blockSignals(true);
	m_intField->clear();
	m_intField->addItem(QString::fromUtf8("— žiadne —"));
	int sel = 0;
	if (m_cloud)
		for (unsigned i = 0; i < m_cloud->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(std::string(m_cloud->getScalarFieldName(int(i))));
			m_intField->addItem(name);
			if (name == prev || (sel == 0 && name.contains("intens", Qt::CaseInsensitive)))
				sel = m_intField->count() - 1;
		}
	m_intField->setCurrentIndex(sel);
	m_intField->blockSignals(false);
}

void TraceV2Tool::fillProfiles(const QString& select)
{
	QSettings s;
	QString want = !select.isEmpty() ? select : m_profile->count() ? m_profile->currentData().toString() : s.value("qSlamTraceV2/profile").toString();
	m_profile->clear();
	ProfileEditor::fillList(m_profile, true);
	int i = m_profile->findData(want);
	if (i < 0 && !want.isEmpty())
		i = m_profile->findData("own:" + want); // (saved by an older version: the name alone)
	for (int k = 0; k < m_profile->count() && i < 0; ++k)
		if (!m_profile->itemData(k).toString().isEmpty()) // (not a heading)
			i = k;
	m_profile->setCurrentIndex(i);
	if (want.isEmpty())
		profilePicked(); // (the first one, never chosen before)
	noteProfile();
}

void TraceV2Tool::noteProfile()
{
	const QString key = m_profile->currentData().toString();
	const edgecore::ProfilePreset* q = key.startsWith("preset:") ? edgecore::findPreset(key.mid(7).toStdString()) : nullptr;
	m_profileNote->setText(q ? QString::fromStdString(q->note) : QString());
	m_profileNote->setVisible(q != nullptr);
}

//! another profile chosen in the list
void TraceV2Tool::profilePicked()
{
	noteProfile();
	// a ready-made one has the lines that matter marked (the top of a rail, not each of its corners)
	if (m_profile->currentData().toString().startsWith("preset:"))
		m_profileOut->setCurrentIndex(0);
	fitPanel();
}

void TraceV2Tool::editProfile()
{
	ProfileEditor dlg(this, true);
	edgecore::VecProfile P;
	const QString key = m_profile->currentData().toString();
	if (ProfileEditor::loadKey(key, P))
	{
		dlg.setProfile(P);
		if (key.startsWith("own:"))
			dlg.selectName(key.mid(4));
		else
			dlg.selectPreset(key.mid(7));
	}
	// the section across the current line (or across the two clicks) in the background
	dlg.captureSection = [this](QString& info) {
		std::vector<edgecore::SectionPt> pts;
		edgecore::PointSource* src = source();
		const auto& st = stations();
		if (!src || st.size() < 2)
		{
			info = QString::fromUtf8("Najprv sleduj líniu (2 kliky), rez sa vezme v jej strede.");
			return pts;
		}
		const v2::Station& m = st[st.size() / 2];
		pts = edgecore::sectionPoints(*src, m.pos, m.dir, std::max(0.5, 2 * m_half->value()), 0.05);
		info = QString::fromUtf8("Rez v strede línie: %1 bodov").arg(pts.size());
		return pts;
	};
	const bool use = dlg.exec() == QDialog::Accepted;
	QString n = dlg.currentName();
	if (use && n.isEmpty())
	{
		// drawn or changed from a ready-made one, not saved yet
		const edgecore::VecProfile E = dlg.profile();
		if (E.v.size() >= 2 && edgecore::vecProfileToText(E) != edgecore::vecProfileToText(P))
		{
			bool ok = false;
			n = QInputDialog::getText(this, QString::fromUtf8("Uložiť profil"), QString::fromUtf8("Názov, pod ktorým sa upravený profil uloží medzi moje profily:"),
			                          QLineEdit::Normal, key.startsWith("preset:") ? m_profile->currentText() + QString::fromUtf8(" – môj") : QString::fromUtf8("Môj profil"), &ok)
			        .trimmed();
			if (!ok)
				n.clear();
			if (!n.isEmpty() && ProfileEditor::libraryNames().contains(n) &&
			    QMessageBox::question(this, QString::fromUtf8("Uložiť profil"), QString::fromUtf8("Profil „%1“ už v knižnici je. Prepísať?").arg(n)) != QMessageBox::Yes)
				n.clear();
			if (!n.isEmpty())
				ProfileEditor::librarySave(n, E);
		}
	}
	fillProfiles(n.isEmpty() ? QString() : "own:" + n);
}

// ------------------------------------------------------------------------------------------- start / stop

void TraceV2Tool::setCloud(ccPointCloud* pc)
{
	if (pc != m_cloud)
	{
		m_net = Net();
		m_netUndo.clear();
		m_netSel = -1;
		discard();
		m_groupID = 0;
		m_done.clear();
	}
	m_cloud = pc;
	fillFields();
}

bool TraceV2Tool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
	{
		clearPreview();
		if (m_prevMarks)
			m_associatedWin->removeFromOwnDB(m_prevMarks);
	}
	return ccOverlayDialog::linkWith(win);
}

bool TraceV2Tool::start()
{
	if (!m_associatedWin || !m_cloud)
		return false;
	m_clicker->attach(m_associatedWin);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
	if (!m_prevMarks)
	{
		m_prevMarks = new ccPointCloud("V2 stations");
		m_prevMarks->setPointSize(6);
		m_prevMarks->showColors(true);
	}
	m_prevMarks->copyGlobalShiftAndScale(*m_cloud);
	m_associatedWin->addToOwnDB(m_prevMarks);
	m_delGuard.engage(m_app ? m_app->getMainWindow() : nullptr);
	fillProfiles();
	m_stage = m_cur.active ? 2 : 0;
	const bool hasI = m_intField->currentIndex() > 0, hasC = m_cloud->hasColors();
	QString from;
	if (m_kind != K_WIRE)
		from = QString::fromUtf8("<br><span style='color:#606060'>Mračno: %1, %2.</span>")
		           .arg(hasI ? QString::fromUtf8("intenzita „%1“").arg(m_intField->currentText()) : QString::fromUtf8("bez intenzity"))
		           .arg(hasC ? QString::fromUtf8("farby") : QString::fromUtf8("bez farieb"));
	setInfo(startHint() + from);
	showPreview();
	const bool ok = ccOverlayDialog::start();
	{
		QSet<int> keys{int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter), int(Qt::Key_Backspace), int(Qt::Key_Space)};
		for (int k : {int(Qt::Key_Up), int(Qt::Key_Down), int(Qt::Key_Tab), int(Qt::Key_A), int(Qt::Key_K), int(Qt::Key_M), int(Qt::Key_U), int(Qt::Key_Left),
		              int(Qt::Key_Right), int(Qt::Key_Delete), int(Qt::Key_S), int(Qt::Key_X), int(Qt::Key_N), int(Qt::Key_V), int(Qt::Key_R), int(Qt::Key_G), int(Qt::Key_1),
		              int(Qt::Key_2), int(Qt::Key_3), int(Qt::Key_4), int(Qt::Key_5), int(Qt::Key_L), int(Qt::Key_P), int(Qt::Key_T), int(Qt::Key_J)})
			keys.insert(k);
		m_keyCatch->engage(keys, [this](int k) { onShortcut(k); });
	}
	fitPanel();
	return ok;
}

void TraceV2Tool::stop(bool accepted)
{
	m_keyCatch->release();
	if (m_paused)
		setPaused(false);
	saveSettings();
	m_delGuard.release();
	if (m_net.active)
	{
		m_net = Net();
		m_netUndo.clear();
		m_netSel = -1;
	}
	if (m_cur.active)
		commit(); // closing keeps the line being traced (as Enter)
	clearPreview();
	m_clicker->attach(nullptr);
	if (m_associatedWin)
	{
		if (m_prevMarks)
			m_associatedWin->removeFromOwnDB(m_prevMarks);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->redraw(false, false);
	}
	m_stage = 0;
	ccOverlayDialog::stop(accepted);
}

edgecore::PointSource* TraceV2Tool::source()
{
	if (!m_cloud)
		return nullptr;
	const QString intName = m_intField->currentIndex() > 0 ? m_intField->currentText() : QString();
	const QString key = QString("%1|%2|%3|%4").arg(m_cloud->getUniqueID()).arg(m_cloud->size()).arg(intName).arg(m_cloud->hasColors());
	if (m_src && key == m_srcKey)
		return m_src.get();
	// the full-resolution cloud, tiled on demand (1 cm)
	edgecore::TileSource::Access a;
	a.xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	a.n = m_cloud->size();
	const int sfIdx = intName.isEmpty() ? -1 : m_cloud->getScalarFieldIndexByName(intName.toStdString());
	if (sfIdx >= 0)
		if (CCCoreLib::ScalarField* sf = cccompat::rawPtr(m_cloud->getScalarField(sfIdx)))
			a.intensity = [sf](size_t i) { return float(sf->getValue(unsigned(i))); };
	if (m_cloud->hasColors())
	{
		ccPointCloud* pc = m_cloud;
		a.color = [pc](size_t i, uint8_t c[3]) {
			const ccColor::Rgba& q = pc->getPointColor(unsigned(i));
			c[0] = q.r, c[1] = q.g, c[2] = q.b;
		};
	}
	m_src = std::make_shared<edgecore::TileSource>(a, 0.01, 6.0, 40);
	m_srcKey = key;
	return m_src.get();
}

// ------------------------------------------------------------------------------------------- clicks

void TraceV2Tool::setPaused(bool paused)
{
	if (paused && !m_paused)
		m_infoBeforePause = m_info->text();
	m_paused = paused;
	slamkit::pauseMessage(m_associatedWin, paused);
	setInfo(paused ? QString::fromUtf8("<b>Pauza</b> – kliky do mračna nič nesledujú. Otáčaj, posúvaj, dvojklik = stred otáčania.")
	               : m_infoBeforePause);
}

void TraceV2Tool::onClick(int x, int y)
{
	if (!m_associatedWin || !m_cloud || m_paused)
		return;
	if (slamclip::pendingPick()) // the click belongs to the toolbar "Orez výšky"
		return;
	CCVector3d P;
	if (!slamkit::depthPick(m_associatedWin, x, y, P))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Pod kliknutím nie je bod mračna</font> – klikni priamo na mračno."));
		return;
	}
	handlePoint({P.x, P.y, P.z});
}

void TraceV2Tool::handlePoint(const Vertex& P)
{
	if (m_busy)
		return; // the cloud is being read by the search
	if (m_net.active)
	{
		netClick(P);
		return;
	}
	const bool profile = what() == W_PROFILE;
	m_corners.clear();
	m_forkOn = false;
	if (m_editMode == 3 && m_cur.active)
	{
		editClick(P);
		return;
	}
	if (m_editMode == 1 && m_cur.active && stations().size() >= 2)
	{
		// stepping: a click at an end makes it the active one (stepping on from there, against the flow too)
		const auto& st = stations();
		const double dF = vdist(markPos(st.size() - 1), P), dB = vdist(markPos(0), P);
		if (std::min(dF, dB) <= 1.0)
		{
			m_activeFront = dF <= dB;
			showPreview();
			setInfo(summary() + QString::fromUtf8("<br>Aktívny koniec: <b>%1</b> – <b>↑</b> = krokuj od neho.").arg(m_activeFront ? QString::fromUtf8("predný") : QString::fromUtf8("zadný")));
			return;
		}
	}
	if (m_kind == K_WIRE)
	{
		wireClick(P);
		return;
	}
	if (m_editMode == 2 && m_cur.active && m_cur.profile)
	{
		addProfileStationAt(P);
		return;
	}
	if (!profile && (m_editMode == 2 || (m_stage == 2 && !m_cur.profile && stations().size() < 2)))
	{
		addManualVertex(P);
		return;
	}
	if (m_stage == 0)
	{
		m_first = P;
		m_missed = false;
		m_stage = 1;
		showPreview();
		setInfo(QString::fromUtf8("Klikni <b>druhý bod</b> na tej istej línii (smer sledovania = od prvého k druhému, 20 cm až pár metrov)."));
		return;
	}
	if (m_stage == 1)
	{
		if (vdist(P, m_first) < 0.08)
		{
			setInfo(QString::fromUtf8("<font color='#c03030'>Druhý bod je príliš blízko prvého</font> – klikni aspoň 10 cm ďalej po línii."));
			return;
		}
		Vertex a = m_first, b = P;
		if (!profile && m_seedSec->isChecked())
		{
			SeedProfile sp;
			if (!pickSeedInSections(a, b, &sp))
			{
				m_stage = 0;
				showPreview();
				setInfo(QString::fromUtf8("Seed zrušený. Klikni <b>prvý bod</b> na línii."));
				return;
			}
			traceNew(a, b, true, sp.on ? &sp : nullptr);
			return;
		}
		if (profile && m_handFit->isChecked())
		{
			traceByHand(a, b);
			return;
		}
		traceNew(a, b);
		return;
	}
	bool handled = false;
	if (correctNear(P, handled))
		return;
	if (handled)
		return;
	continueAt(P);
}

void TraceV2Tool::onShortcut(int key)
{
	if (m_busy)
		return;
	if (key == Qt::Key_Space)
	{
		setPaused(!m_paused);
		return;
	}
	if (m_net.active)
	{
		netKey(key);
		return;
	}
	if (m_forkOn && key >= Qt::Key_1 && key <= Qt::Key_5)
	{
		takeFork(key - Qt::Key_1);
		return;
	}
	if (key == Qt::Key_Escape && (m_sel >= 0 || !m_corners.empty() || m_forkOn || m_pickUp))
	{
		m_sel = -1;
		m_corners.clear();
		m_forkOn = false;
		m_pickUp = false;
		showPreview();
		setInfo(summary() + "<br>" + modeHint());
		return;
	}
	if (key >= Qt::Key_1 && key <= Qt::Key_3)
	{
		takeCornerOption(key - Qt::Key_1);
		return;
	}
	if (key != Qt::Key_R)
		m_corners.clear();
	if (key != Qt::Key_Left && key != Qt::Key_Right)
		m_forkOn = false;
	if (key == Qt::Key_Escape)
	{
		if (m_cur.active || m_stage == 1)
		{
			discard();
			setInfo(QString::fromUtf8("Zahodené. ") + startHint());
		}
		else
			stop(true);
	}
	else if (key == Qt::Key_Return || key == Qt::Key_Enter)
		commit();
	else if (key == Qt::Key_Backspace)
		undo();
	else if (key == Qt::Key_Up)
		stepOn();
	else if (key == Qt::Key_Down)
		dropLastVertex();
	else if (key == Qt::Key_Tab)
	{
		m_activeFront = !m_activeFront;
		showPreview();
		setInfo(summary() + QString::fromUtf8("<br>Aktívny koniec: <b>%1</b>").arg(m_activeFront ? QString::fromUtf8("predný") : QString::fromUtf8("zadný")));
	}
	else if (key == Qt::Key_A)
		setEditMode(0);
	else if (key == Qt::Key_K)
		setEditMode(1);
	else if (key == Qt::Key_M)
		setEditMode(2);
	else if (key == Qt::Key_U)
		setEditMode(3);
	else if (key == Qt::Key_Left || key == Qt::Key_Right)
	{
		if (m_cur.active && !m_cur.profile && !stations().empty())
		{
			const int n = int(stations().size());
			const int k = m_sel < 0 ? (key == Qt::Key_Left ? n - 1 : 0) : std::clamp(m_sel + (key == Qt::Key_Left ? -1 : 1), 0, n - 1);
			selectVertex(k);
		}
	}
	else if (key == Qt::Key_Delete)
		deleteSelected();
	else if (key == Qt::Key_S)
		splitSelected();
	else if (key == Qt::Key_X)
		deleteSelectedPiece();
	else if (key == Qt::Key_N)
		nextDoubt();
	else if (key == Qt::Key_V)
		acceptDoubt();
	else if (key == Qt::Key_R)
		showCorners();
	else if (key == Qt::Key_G)
		fitByHand();
	else if (key == Qt::Key_L && m_cur.active && m_cur.wire)
	{
		m_pickUp = true;
		setInfo(summary() + QString::fromUtf8("<br>Klikni na <b>nosné lano</b> tohto troleja (Esc = nie)."));
	}
	else if (key == Qt::Key_P)
		toggleSupport();
}

// ------------------------------------------------------------------------------------------- tracing

namespace
{
bool guessPlaces(const edgecore::PointSource& src, const edgecore::VecProfile& P, const Vertex& a, const Vertex& b, Vertex& A, Vertex& B, edgecore::VecFit& shape);
}

void TraceV2Tool::traceNew(const Vertex& a, const Vertex& b, bool fixedAnchor, const SeedProfile* sp)
{
	edgecore::PointSource* src = source();
	if (!src)
		return;
	v2::Params p = params();
	p.fixedAnchor = fixedAnchor;
	if (m_editMode == 1)
		p.maxStations = 0; // stepping: only the clicked stretch, then the arrow
	QApplication::setOverrideCursor(Qt::WaitCursor);
	Current C;
	C.profile = what() == W_PROFILE || sp;
	bool missed = false, guessed = false;
	QString err;
	if (sp)
	{
		// points picked in the section: the outline through them followed as one object
		C.fromSection = true;
		C.profileName = QString::fromUtf8("z rezu (%1 bodov)").arg(sp->P.followed().size());
		p.minConf = std::min(p.minConf, 0.45);
		C.prof = v2::traceProfile(*src, sp->P, sp->oa, sp->ob, p, m_tol->value(), 0.03, false);
		if (!C.prof.ok)
			err = QString::fromUtf8("Body z rezu sa nedajú sledovať (%1). Skús ich vybrať znova, alebo po jednom.").arg(whyText(C.prof.error));
	}
	else if (C.profile)
	{
		edgecore::VecProfile P;
		if (!ProfileEditor::loadKey(m_profile->currentData().toString(), P))
			err = QString::fromUtf8("Nie je vybraný prvok.");
		else
		{
			C.profileName = m_profile->currentText();
			C.prof = v2::traceProfile(*src, P, a, b, p, m_tol->value());
			if (!P.ghost.empty())
			{
				// a rail: often only a part of it is in the cloud, and its foot or the ballast then passes for its
				// head. Where the whole rail (head, web, foot) lies otherwise than that, it is followed by its look
				v2::HandPlace H[2];
				edgecore::VecFit shape;
				if (guessPlaces(*src, P, a, b, H[0].pos, H[1].pos, shape))
				{
					H[0].shape = H[1].shape = shape;
					double off = 0; // the head found, from the rail
					if (C.prof.ok)
						for (const v2::HandPlace& h : H)
						{
							double best = 1e300;
							for (const auto& sec : C.prof.section) // (of a track: any of its two rails)
								for (const size_t f : C.prof.followed)
									best = std::min(best, vdist(sec[f], h.pos));
							off = std::max(off, best);
						}
					if (!C.prof.ok || off > 0.02)
					{
						const Vertex d = vsub(H[1].pos, H[0].pos);
						const double n = std::max(1e-9, std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]));
						H[0].dir = H[1].dir = {d[0] / n, d[1] / n, d[2] / n};
						v2::ProfileResult R = v2::traceProfileByHand(*src, P, {H[0], H[1]}, p, m_tol->value());
						if (R.ok && R.st.size() > 2)
						{
							for (v2::Station& q : R.st) // (not placed by the user)
								q.hand = q.manual = false;
							C.prof = R;
							guessed = true;
						}
					}
				}
			}
			if (!C.prof.ok)
			{
				err = QString::fromUtf8("„%1“ sa pri kliknutiach nenašlo (%2).").arg(C.profileName, whyText(C.prof.error));
				if (C.prof.error != "clicks too close" && C.prof.error != "no points")
					missed = true;
			}
		}
	}
	else
	{
		C.tpl = v2::learn(*src, a, b, p);
		if (!C.tpl.ok)
			err = QString::fromUtf8("Línia sa pri kliknutiach nedá naučiť: %1.").arg(whyText(C.tpl.error));
		else
		{
			C.mode = C.tpl.mode;
			C.line = v2::trace(*src, C.tpl, a, b, p);
			if (!C.line.ok)
				err = QString::fromUtf8("Línia sa nenašla: %1.").arg(whyText(C.line.error));
		}
	}
	QApplication::restoreOverrideCursor();
	if (!err.isEmpty())
	{
		m_stage = 0;
		m_missed = missed, m_missA = a, m_missB = b;
		showPreview();
		setInfo("<font color='#c03030'>" + err + "</font><br>" +
		        (missed ? QString::fromUtf8("<b>G</b> = položiť profil v reze ručne. Alebo klikni znova dvakrát na ten istý prvok, prípadne skús iný typ či rozmer.")
		                : QString::fromUtf8("Klikni <b>prvý bod</b> znova.")));
		return;
	}
	C.active = true;
	// the station of the clicked stretch nearest the first click (corrections run away from it)
	{
		const auto& st = C.profile ? C.prof.st : C.line.st;
		double best = 1e300;
		for (size_t k = 0; k < st.size(); ++k)
			if (vdist(st[k].pos, a) < best)
				best = vdist(st[k].pos, a), C.seedIdx = int(k);
	}
	m_undo.clear();
	m_cur = C;
	m_activeFront = true;
	updateExtras();
	m_stage = 2;
	showPreview();
	setInfo(summary() + (guessed ? QString::fromUtf8("<br><font color='#c03030'><b>Prvok vidno len sčasti</b></font>, jeho poloha je odhad. Skontroluj ju v reze: <b>G</b>.") : QString()));
	m_app->dispToConsole(tag() + QString(summary()).replace("<br>", " | ").remove(QRegularExpression("<[^>]*>")).replace("&nbsp;", " "));
}

namespace
{
//! a rail seen only in part: where its middle probably is at the clicks a, b (A, B stay as they are when nothing
//! like it is there); true = the two agree
bool guessPlaces(const edgecore::PointSource& src, const edgecore::VecProfile& P, const Vertex& a, const Vertex& b, Vertex& A, Vertex& B, edgecore::VecFit& shape)
{
	Vertex dir = vsub(b, a);
	dir[2] = 0;
	const double n = std::hypot(dir[0], dir[1]);
	if (n < 1e-6)
		return false;
	dir = {dir[0] / n, dir[1] / n, 0};
	Vertex h, up;
	edgecore::sectionFrame(dir, h, up);
	const Vertex at[2] = {a, b};
	Vertex* to[2] = {&A, &B};
	edgecore::VecFit f[2];
	bool ok[2];
	for (int k = 0; k < 2; ++k)
		ok[k] = edgecore::guessPlace(edgecore::sectionPoints(src, at[k], dir, 2 * P.extent() + 0.5, 0.05), P, f[k]);
	if (ok[0] || ok[1])
	{
		shape = ok[0] ? f[0] : f[1];
		if (ok[0] && ok[1])
			shape.rot = 0.5 * (f[0].rot + f[1].rot);
		shape.da = shape.db = 0;
	}
	auto put = [&](int k, const edgecore::VecFit& g) {
		for (size_t i = 0; i < 3; ++i)
			(*to[k])[i] = at[k][i] + h[i] * g.da + up[i] * g.db;
	};
	if (ok[0] && ok[1])
	{
		// (the clicks may be on different parts of the rail; its middle runs level to about 5 %)
		put(0, f[0]), put(1, f[1]);
		const Vertex d = vsub(B, A);
		const double across = d[0] * h[0] + d[1] * h[1];
		if (std::fabs(d[2]) < 0.02 + 0.05 * n && std::fabs(across) < 0.10)
			return true;
	}
	if (ok[0] || ok[1])
		put(0, ok[0] ? f[0] : f[1]), put(1, ok[0] ? f[0] : f[1]);
	return false;
}
} // namespace

void TraceV2Tool::traceByHand(const Vertex& a, const Vertex& b)
{
	edgecore::PointSource* src = source();
	edgecore::VecProfile P;
	if (!src || !ProfileEditor::loadKey(m_profile->currentData().toString(), P))
	{
		m_stage = 0;
		setInfo(QString::fromUtf8("<font color='#c03030'>Nie je vybraný prvok.</font>"));
		return;
	}
	v2::Params p = params();
	// where the profile lies at the clicks: as found, else the clicks themselves
	handfit::Input in;
	Vertex A = a, B = b;
	edgecore::VecFit shape;
	guessPlaces(*src, P, a, b, A, B, shape); // (a rail)
	if (P.ghost.empty())
	{
		v2::Params q = p;
		q.maxStations = 0;
		QApplication::setOverrideCursor(Qt::WaitCursor);
		const v2::ProfileResult R = v2::traceProfile(*src, P, a, b, q, m_tol->value());
		QApplication::restoreOverrideCursor();
		if (R.ok && vdist(R.st.front().pos, R.st.back().pos) > 0.1)
		{
			P = R.used;
			A = R.st.front().pos, B = R.st.back().pos;
			const size_t n = P.groups.size();
			const auto& e = R.st.front().extra; // dx..., dy..., rotation
			if (e.size() == 2 * n + 1)
			{
				shape.gx.assign(e.begin(), e.begin() + std::ptrdiff_t(n));
				shape.gy.assign(e.begin() + std::ptrdiff_t(n), e.end() - 1);
				shape.rot = e.back();
			}
		}
	}
	P.unseen.clear();
	P.expect = 1;
	Vertex d = vsub(B, A);
	const double L = std::hypot(d[0], d[1]);
	if (L < 0.05)
	{
		m_stage = 0;
		setInfo(QString::fromUtf8("<font color='#c03030'>Druhý bod je príliš blízko prvého.</font> Klikni <b>prvý bod</b> znova."));
		return;
	}
	const double rise = std::fabs(d[2]) < 0.15 * L ? d[2] / L : 0; // (one click high on the object, the other one low)
	const double zero = (a[0] - A[0]) * d[0] / L + (a[1] - A[1]) * d[1] / L;
	in.src = src;
	in.P = P;
	in.name = m_profile->currentText();
	in.path = [=](double s) {
		v2::HandPlace H;
		const double t = s + zero;
		H.pos = {A[0] + d[0] / L * t, A[1] + d[1] / L * t, A[2] + rise * t};
		const double n = std::sqrt(1 + rise * rise);
		H.dir = {d[0] / L / n, d[1] / L / n, rise / n};
		H.shape = shape;
		return H;
	};
	const double span = std::hypot(b[0] - a[0], b[1] - a[1]);
	in.from = -5, in.to = span + 5;
	in.zero = QString::fromUtf8("od 1. kliku");
	handfit::Output out;
	if (!handfit::run(m_app->getMainWindow(), in, out))
	{
		m_stage = 0;
		m_missed = true, m_missA = a, m_missB = b;
		showPreview();
		setInfo(QString::fromUtf8("Napasovanie zrušené. <b>G</b> = znova otvoriť rez, alebo klikni nový <b>prvý bod</b>."));
		return;
	}
	if (m_editMode == 1)
		p.maxStations = out.places.size() > 1 ? 0 : 1; // stepping: only what was placed, then the arrow
	Current C;
	C.profile = true;
	C.profileName = m_profile->currentText();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	C.prof = v2::traceProfileByHand(*src, out.turned ? P.mirrored() : P, out.places, p, m_tol->value());
	QApplication::restoreOverrideCursor();
	if (!C.prof.ok || C.prof.st.size() < 2)
	{
		m_stage = 0;
		m_missed = true, m_missA = a, m_missB = b;
		showPreview();
		setInfo(QString::fromUtf8("<font color='#c03030'>Od položeného profilu sa nedá sledovať (%1).</font><br><b>G</b> = znova otvoriť rez a položiť ho presnejšie alebo na viacerých miestach.")
		            .arg(C.prof.error.empty() ? QString::fromUtf8("vedľa rezu už nie je nič podobné") : whyText(C.prof.error)));
		return;
	}
	C.active = true;
	for (size_t k = 0; k < C.prof.st.size(); ++k)
		if (C.prof.st[k].hand)
		{
			C.seedIdx = int(k);
			break;
		}
	m_missed = false;
	m_undo.clear();
	m_cur = C;
	m_activeFront = true;
	updateExtras();
	m_stage = 2;
	showPreview();
	setInfo(summary() + QString::fromUtf8("<br>Sleduje sa podľa ručne položeného profilu. <b>G</b> = upraviť ho v ktoromkoľvek reze."));
	m_app->dispToConsole(tag() + QString(summary()).replace("<br>", " | ").remove(QRegularExpression("<[^>]*>")).replace("&nbsp;", " "));
}

void TraceV2Tool::fitByHand()
{
	if (!m_cur.active && m_missed && m_stage == 0 && what() == W_PROFILE)
	{
		traceByHand(m_missA, m_missB);
		return;
	}
	edgecore::PointSource* src = source();
	if (!src || !m_cur.active || !m_cur.profile || m_cur.prof.st.size() < 2)
		return;
	const std::vector<v2::Station> st = m_cur.prof.st;
	std::vector<double> s(st.size(), 0.0);
	for (size_t k = 1; k < st.size(); ++k)
		s[k] = s[k - 1] + vdist(st[k].pos, st[k - 1].pos);
	const size_t n = m_cur.prof.used.groups.size();
	auto shapeOf = [n](const v2::Station& q) {
		edgecore::VecFit f;
		f.gx.assign(n, 0.0), f.gy.assign(n, 0.0);
		if (q.extra.size() == 2 * n + 1)
		{
			f.gx.assign(q.extra.begin(), q.extra.begin() + std::ptrdiff_t(n));
			f.gy.assign(q.extra.begin() + std::ptrdiff_t(n), q.extra.end() - 1);
			f.rot = q.extra.back();
		}
		return f;
	};
	handfit::Input in;
	in.src = src;
	in.P = m_cur.prof.used;
	in.P.ref.reset();
	in.P.hand = {0, 0, 0};
	in.P.unseen.clear();
	in.P.expect = 1;
	in.name = m_cur.profileName;
	in.path = [=](double x) {
		v2::HandPlace H;
		size_t k = 0;
		while (k + 2 < s.size() && s[k + 1] <= x)
			++k;
		const double len = std::max(1e-6, s[k + 1] - s[k]), t = std::clamp((x - s[k]) / len, 0.0, 1.0);
		const edgecore::VecFit a = shapeOf(st[k]), b = shapeOf(st[k + 1]);
		H.shape = a;
		double q = 0;
		for (size_t i = 0; i < 3; ++i)
		{
			H.pos[i] = st[k].pos[i] + t * (st[k + 1].pos[i] - st[k].pos[i]);
			H.dir[i] = st[k].dir[i] + t * (st[k + 1].dir[i] - st[k].dir[i]);
			q += H.dir[i] * H.dir[i];
		}
		for (double& c : H.dir)
			c /= std::max(1e-9, std::sqrt(q));
		for (size_t g = 0; g < n; ++g)
			H.shape.gx[g] += t * (b.gx[g] - a.gx[g]), H.shape.gy[g] += t * (b.gy[g] - a.gy[g]);
		H.shape.rot += t * (b.rot - a.rot);
		return H;
	};
	in.from = 0, in.to = s.back();
	const int at = m_sel >= 0 && size_t(m_sel) < s.size() ? m_sel : std::clamp(m_cur.seedIdx, 0, int(s.size()) - 1);
	in.start = s[size_t(at)];
	for (size_t k = 0; k < st.size(); ++k)
		if (st[k].hand)
			in.marks.push_back(s[k]);
	in.zero = QString::fromUtf8("z %1 m").arg(s.back(), 0, 'f', 1);
	in.mayTurn = false;
	handfit::Output out;
	if (!handfit::run(m_app->getMainWindow(), in, out))
		return;
	const v2::Params p = params();
	pushUndo();
	std::string why;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const bool ok = v2::refitProfileByHand(*src, m_cur.prof, out.places, p, m_tol->value(), why);
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		m_undo.pop_back();
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'><b>Od položeného profilu sa nedá sledovať</b> (%1).</font> Zostalo to, čo bolo.").arg(whyText(why)));
		return;
	}
	m_sel = -1;
	m_corners.clear();
	double best = 1e300;
	for (size_t k = 0; k < m_cur.prof.st.size(); ++k)
		if (const double d = vdist(m_cur.prof.st[k].pos, out.places.front().pos); d < best)
			best = d, m_cur.seedIdx = int(k);
	updateExtras();
	showPreview();
	setInfo(summary() + QString::fromUtf8("<br>Znova sledované od ručne položeného profilu (miest: %1). Backspace = vrátiť.").arg(std::count_if(m_cur.prof.st.begin(), m_cur.prof.st.end(), [](const v2::Station& q) { return q.hand; })));
}

void TraceV2Tool::continueAt(const Vertex& P)
{
	edgecore::PointSource* src = source();
	const auto& st = stations();
	if (!src || st.size() < 2)
		return;
	const v2::Params p = params();
	const bool atFront = vdist(P, st.back().pos) <= vdist(P, st.front().pos);
	const v2::Station& E = atFront ? st.back() : st.front();
	const double farLimit = std::max(25.0, 3 * p.maxGap);
	if (vdist(P, E.pos) > farLimit)
	{
		setInfo(QString::fromUtf8("Klik je ďaleko od koncov línie (%1 m). <b>Enter</b> uloží túto líniu, potom klikni novú.").arg(vdist(P, E.pos), 0, 'f', 1));
		return;
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	Current next = m_cur;
	std::string why;
	bool ok = false;
	if (m_cur.profile)
	{
		v2::ProfileResult R = v2::extendProfile(*src, m_cur.prof, P, atFront, p, m_tol->value(), why);
		if (R.ok)
		{
			next.prof = R;
			ok = true;
		}
	}
	else
	{
		const Vertex outDir = atFront ? E.dir : vneg(E.dir);
		const v2::ClickCheck chk = v2::checkClick(*src, m_cur.tpl, E.pos, outDir, P, atFront, p);
		if (!chk.ok)
			why = chk.why;
		else
		{
			std::vector<Vertex> hist;
			if (atFront)
				for (const auto& s : st)
					hist.push_back(s.pos);
			else
				for (auto it = st.rbegin(); it != st.rend(); ++it)
					hist.push_back(it->pos);
			hist.pop_back(); // the end itself is added by extend()
			const v2::Result X = v2::extend(*src, next.tpl, E.pos, chk.snapped, atFront, p, hist);
			if (X.ok)
			{
				int lastPiece = 0;
				for (const auto& s : st)
					lastPiece = std::max(lastPiece, s.piece);
				auto& S = next.line.st;
				const int add = p.keepGaps ? 1 : 0; // the stretch end -> click was not measured
				if (atFront)
				{
					for (v2::Station s : X.st)
					{
						s.piece += lastPiece + add;
						S.push_back(s);
					}
					next.line.stopFront = X.stopFront;
				}
				else
				{
					int newPieces = 0;
					for (const auto& s : X.st)
						newPieces = std::max(newPieces, s.piece);
					std::vector<v2::Station> T;
					bool gapBefore = false;
					for (auto it = X.st.rbegin(); it != X.st.rend(); ++it)
					{
						v2::Station s = *it;
						const bool g = s.bridged;
						s.dir = vneg(s.dir);
						s.piece = newPieces - s.piece;
						s.bridged = gapBefore;
						gapBefore = g;
						T.push_back(s);
					}
					for (size_t k = 0; k < S.size(); ++k)
					{
						v2::Station s = S[k];
						s.piece += newPieces + add;
						if (k == 0)
							s.bridged = gapBefore;
						T.push_back(s);
					}
					S.swap(T);
					next.line.stopBack = X.stopFront;
				}
				if (p.smooth)
					v2::smoothStations(S);
				next.line.length = 0;
				for (size_t k = 1; k < S.size(); ++k)
					next.line.length += vdist(S[k].pos, S[k - 1].pos);
				int mp = 0;
				for (const auto& s : S)
					mp = std::max(mp, s.piece);
				next.line.pieces = mp + 1;
				next.line.probes += X.probes;
				ok = true;
			}
			else
				why = X.error;
		}
	}
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'><b>Klik nesedí s líniou</b> (%1)</font> – línia sa nepredĺžila. "
		                                       "Klikni presne na pokračovanie línie (pred ňou, nie bokom).")
		                        .arg(whyText(why)));
		return;
	}
	m_undo.push_back(m_cur);
	m_cur = next;
	updateExtras();
	showPreview();
	setInfo(summary());
}

namespace
{
//! length and pieces of a line after an edit
void refreshLine(v2::Result& R)
{
	R.length = 0;
	int mp = 0;
	for (size_t k = 0; k < R.st.size(); ++k)
	{
		if (k)
			R.length += vdist(R.st[k].pos, R.st[k - 1].pos);
		mp = std::max(mp, R.st[k].piece);
	}
	R.pieces = mp + 1;
	R.ok = R.st.size() >= 2;
}
} // namespace

QString TraceV2Tool::startHint() const
{
	return m_kind == K_WIRE ? QString::fromUtf8("Klikni na <b>vodič</b> v mračne, alebo nechaj <b>Nájsť všetky vodiče</b>.")
	       : what() == W_PROFILE
	           ? QString::fromUtf8("Klikni <b>na prvok</b>, potom ešte raz ďalej po ňom. Netreba trafiť hranu.")
	           : QString::fromUtf8("Klikni <b>prvý bod</b> na línii, potom druhý v smere sledovania.");
}

QString TraceV2Tool::modeHint() const
{
	switch (m_editMode)
	{
	case 1:
		return QString::fromUtf8("<b>Poloauto</b>, %1 koniec: <b>↑</b> = krok ďalej, <b>↓</b> = krok späť, klik na správne miesto = oprava.")
		    .arg(m_activeFront ? QString::fromUtf8("predný") : QString::fromUtf8("zadný"));
	case 2:
		return QString::fromUtf8("<b>Manuál</b>: každý klik pridá bod, nič sa nesleduje.");
	case 3:
		return m_sel < 0 ? QString::fromUtf8("<b>Úpravy</b>: klikni na vrchol, ktorý chceš zmeniť.")
		                 : QString::fromUtf8("<b>Úpravy</b>, vrchol %1: klik do mračna = presunúť ho tam.").arg(m_sel + 1);
	default:
		return QString::fromUtf8("<b>Auto</b>: klik za koncom = pokračovať, klik na správne miesto = oprava.");
	}
}

void TraceV2Tool::setEditMode(int m)
{
	m_editMode = std::clamp(m, 0, 3);
	if (m_editMode != 3 && m_editMode != 0)
		m_sel = -1;
	if (m_modeGroup && m_modeGroup->button(m_editMode))
		m_modeGroup->button(m_editMode)->setChecked(true);
	m_stepRow->setVisible(m_editMode == 1);
	setInfo((m_cur.active ? summary() : startHint()) + "<br>" + modeHint());
}

void TraceV2Tool::addManualVertex(const Vertex& P)
{
	v2::Station s;
	s.pos = P;
	s.manual = true;
	s.conf = 1;
	if (!m_cur.active)
	{
		Current C;
		C.active = true;
		C.mode = params().mode;
		C.line.st.push_back(s);
		m_undo.clear();
		m_cur = C;
		m_stage = 2;
		m_activeFront = true;
		showPreview();
		setInfo(QString::fromUtf8("Ručná línia: klikaj ďalšie vrcholy. ") + modeHint());
		return;
	}
	if (m_cur.profile)
		return;
	pushUndo();
	auto& st = m_cur.line.st;
	// the vertex goes to the nearer end (that one becomes the active end)
	if (st.size() >= 2)
		m_activeFront = vdist(P, st.back().pos) <= vdist(P, st.front().pos);
	const v2::Station& E = m_activeFront ? st.back() : st.front();
	s.piece = E.piece;
	Vertex d = m_activeFront ? vsub(P, E.pos) : vsub(E.pos, P);
	const double n = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
	s.dir = n > 1e-9 ? Vertex{d[0] / n, d[1] / n, d[2] / n} : E.dir;
	if (st.size() == 1)
		st.front().dir = s.dir;
	if (m_activeFront)
		st.push_back(s);
	else
	{
		st.insert(st.begin(), s);
		++m_cur.seedIdx;
	}
	refreshLine(m_cur.line);
	updateExtras();
	showPreview();
	setInfo(summary() + "<br>" + modeHint());
}

void TraceV2Tool::addProfileStationAt(const Vertex& P)
{
	edgecore::PointSource* src = source();
	auto& st = stRef();
	if (!src || st.empty())
		return;
	// to the nearer end
	if (st.size() >= 2)
		m_activeFront = vdist(P, markPos(st.size() - 1)) <= vdist(P, markPos(0));
	// the click is on a vertex of the profile: the origin is then where that vertex is at the end
	Vertex O = P;
	{
		const size_t e = m_activeFront ? st.size() - 1 : 0;
		const auto& sec = m_cur.prof.section[e];
		size_t vi = 0;
		double bd = 1e300;
		// the click seen from the end, across the line (of two rails the one clicked)
		const Vertex& D = st[e].dir;
		const double al = (P[0] - st[e].pos[0]) * D[0] + (P[1] - st[e].pos[1]) * D[1];
		const Vertex c{P[0] - al * D[0], P[1] - al * D[1], P[2]};
		for (size_t j = 0; j < sec.size(); ++j)
		{
			const double d = std::fabs(sec[j][2] - c[2]) + 0.2 * std::hypot(sec[j][0] - c[0], sec[j][1] - c[1]);
			if (d < bd)
				bd = d, vi = j;
		}
		if (vi < sec.size())
			O = vadd(P, vsub(st[e].pos, sec[vi]));
	}
	pushUndo();
	std::string why;
	const size_t before = st.size();
	if (!v2::addProfileStation(*src, m_cur.prof, O, m_activeFront, params(), m_tol->value(), why))
	{
		m_undo.pop_back();
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Profil sa pri kliku nedá umiestniť</font> (%1).<br>").arg(whyText(why)) + modeHint());
		return;
	}
	if (!m_activeFront)
		m_cur.seedIdx += int(st.size() - before);
	afterEdit(QString::fromUtf8("Stanica profilu vložená pri kliku (nesleduje sa)."));
}

void TraceV2Tool::stepOn()
{
	if (!m_cur.active)
		return;
	edgecore::PointSource* src = source();
	if (!src)
		return;
	v2::Params p = params();
	pushUndo();
	auto& st = stRef();
	const size_t before = st.size();
	std::string why;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const bool ok = m_cur.profile ? v2::advanceProfile(*src, m_cur.prof, m_activeFront, p, m_tol->value(), why)
	                : m_cur.wire  ? v2::advanceWire(*src, m_cur.wtpl, st, m_activeFront, wireParams(), why)
	                              : v2::advance(*src, m_cur.tpl, st, m_activeFront, p, why);
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		m_undo.pop_back();
		if (m_cur.wire && why == "fork")
		{
			showFork(m_activeFront);
			return;
		}
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Ďalej sa nedá: %1</font>").arg(stopText(why) == QString::fromStdString(why) ? whyText(why) : stopText(why)));
		return;
	}
	if (!m_activeFront)
		m_cur.seedIdx += int(st.size() - before);
	if (m_cur.profile)
	{
		v2::rebuildProfile(m_cur.prof);
		updateExtras();
		showPreview();
		setInfo(summary() + "<br>" + modeHint());
		return;
	}
	if (m_cur.mode == v2::MODE_AUTO && m_cur.tpl.ok)
		m_cur.mode = m_cur.tpl.mode;
	if (p.smooth)
		v2::smoothStations(st);
	(m_activeFront ? m_cur.line.stopFront : m_cur.line.stopBack) = why;
	refreshLine(m_cur.line);
	updateExtras();
	showPreview();
	if (m_cur.wire && why == "fork")
	{
		showFork(m_activeFront);
		return;
	}
	setInfo(summary() + "<br>" + modeHint());
}

void TraceV2Tool::dropLastVertex()
{
	if (!m_cur.active)
		return;
	auto& st = stRef();
	if (st.empty())
		return;
	pushUndo();
	if (m_activeFront)
		st.pop_back();
	else
	{
		st.erase(st.begin());
		m_cur.seedIdx = std::max(0, m_cur.seedIdx - 1);
	}
	if (st.empty())
	{
		discard();
		setInfo(QString::fromUtf8("Línia zrušená. Klikni <b>prvý bod</b>."));
		return;
	}
	rebuildCur();
	updateExtras();
	showPreview();
	setInfo(summary() + "<br>" + modeHint());
}

bool TraceV2Tool::correctNear(const Vertex& P, bool& handled)
{
	handled = false;
	auto& st = stRef();
	if (st.size() < 3)
		return false;
	// nearest point of the line (a profile: of its cross-sections) in plan; at an end (or beyond it) it is a
	// continuation, not a correction
	double best = 1e300;
	const int kk = nearestStation(P, best);
	if (kk < 0)
		return false;
	const size_t k = size_t(kk);
	if (best > 0.6 || k == 0 || k + 1 == st.size())
		return false;
	edgecore::PointSource* src = source();
	if (!src)
		return false;
	handled = true;
	const bool towardFront = int(k) >= m_cur.seedIdx;
	v2::Params p = params();
	pushUndo();
	const size_t before = st.size();
	std::string why;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const bool ok = m_cur.profile ? v2::correctProfileAt(*src, m_cur.prof, originAt(P), towardFront, p, m_tol->value(), why)
	                : m_cur.wire  ? v2::correctWireAt(*src, m_cur.wtpl, st, P, towardFront, wireParams(), why)
	                              : v2::correctAt(*src, m_cur.tpl, st, P, towardFront, p, why);
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		m_undo.pop_back();
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'><b>Oprava sa nedá</b> (%1)</font> – klikni presne na správnu líniu.").arg(whyText(why)));
		return true;
	}
	if (!towardFront)
		m_cur.seedIdx = std::max(0, m_cur.seedIdx + int(st.size()) - int(before));
	if (p.smooth && !m_cur.profile)
		v2::smoothStations(st);
	rebuildCur();
	updateExtras();
	showPreview();
	setInfo(summary() + QString::fromUtf8("<br>Opravené od kliku smerom k %1 koncu%2. Backspace = vrátiť opravu.")
	                        .arg(towardFront ? QString::fromUtf8("prednému") : QString::fromUtf8("zadnému"))
	                        .arg(why == "rejoined" ? QString::fromUtf8(", línia sa napojila na pôvodnú") : QString()));
	return true;
}

// ------------------------------------------------------------------------------------- overhead wires

v2::WireParams TraceV2Tool::wireParams() const
{
	v2::WireParams wp;
	wp.stepMax = m_stepMax->value();
	wp.maxGap = m_gap->value();
	wp.minConf = m_conf->value();
	wp.maxTurnDeg = m_turn->value();
	wp.radius = m_wRadius->value();
	wp.both = m_both->isChecked();
	wp.smooth = m_smooth->isChecked();
	wp.maxStations = m_editMode == 1 ? int(m_stepCount->value()) : -1;
	return wp;
}

void TraceV2Tool::setFollowing(v2::WireTpl& T) const
{
	T.memory = m_wForks->currentIndex() == 0;
	T.forks = m_wForks->currentIndex() == 1;
}

void TraceV2Tool::startWire(const Vertex& P)
{
	edgecore::PointSource* src = source();
	if (!src)
		return;
	v2::WireParams wp = wireParams();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	v2::WireTpl T = v2::learnWire(*src, P, wp);
	setFollowing(T);
	v2::Result R;
	if (T.ok)
	{
		if (m_editMode == 1)
			wp.maxStations = 0; // stepping: only the clicked place, then the arrow
		R = v2::traceWire(*src, T, wp);
	}
	QApplication::restoreOverrideCursor();
	if (!T.ok || R.st.empty())
	{
		const std::string e = T.ok ? R.error : T.error;
		setInfo(QString::fromUtf8("<font color='#c03030'><b>Tu nie je vodič</b></font> (%1). Klikni presne na vodič – nie na stĺp, výložník či strom.")
		            .arg(e == "not a wire" ? QString::fromUtf8("body pri kliku netvoria tenkú čiaru") : whyText(e)));
		return;
	}
	Current C;
	C.active = true;
	C.wire = true;
	C.wtpl = T;
	C.line = R;
	C.mode = v2::MODE_EDGE;
	double best = 1e300;
	for (size_t k = 0; k < R.st.size(); ++k)
		if (vdist(R.st[k].pos, T.at) < best)
			best = vdist(R.st[k].pos, T.at), C.seedIdx = int(k);
	m_cur = C;
	m_undo.clear();
	m_stage = 2;
	m_sel = -1;
	m_activeFront = true;
	m_forkOn = false;
	m_pickUp = false;
	updateExtras();
	showPreview();
	if (R.stopFront == "fork" || R.stopBack == "fork")
	{
		showFork(R.stopFront == "fork");
		return;
	}
	setInfo(summary() + "<br>" + modeHint());
}

bool TraceV2Tool::extendWire(const Vertex& P)
{
	auto& st = m_cur.line.st;
	if (st.size() < 2)
		return false;
	// ahead of one of the ends, near the line it would continue
	int end = -1;
	for (int e = 0; e < 2 && end < 0; ++e)
	{
		const size_t k = e ? st.size() - 1 : 0, k2 = e ? std::max<size_t>(0, st.size() - 2) : 1;
		Vertex d = vsub(st[k].pos, st[k2].pos);
		d[2] = 0;
		const double n = std::hypot(d[0], d[1]);
		if (n < 1e-6)
			continue;
		const double ux = d[0] / n, uy = d[1] / n;
		const double dx = P[0] - st[k].pos[0], dy = P[1] - st[k].pos[1];
		const double along = dx * ux + dy * uy, across = std::fabs(-dx * uy + dy * ux);
		if (along > 0.3 && along < 150 && across < 0.6 + 0.05 * along && std::fabs(P[2] - st[k].pos[2]) < 1.0 + 0.05 * along)
			end = e;
	}
	if (end < 0)
		return false;
	edgecore::PointSource* src = source();
	if (!src)
		return false;
	const bool front = end == 1;
	v2::WireParams wp = wireParams();
	wp.both = true;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	v2::WireTpl T = v2::learnWire(*src, P, wp);
	setFollowing(T);
	v2::Result N;
	if (T.ok)
		N = v2::traceWire(*src, T, wp);
	QApplication::restoreOverrideCursor();
	if (!T.ok || N.st.size() < 2)
		return false;
	const Vertex E = front ? st.back().pos : st.front().pos;
	// the new stations in the order away from the end
	std::vector<v2::Station> add = N.st;
	if (vdist(add.back().pos, E) < vdist(add.front().pos, E))
	{
		std::reverse(add.begin(), add.end());
		for (auto& s : add)
			s.dir = vneg(s.dir);
	}
	Vertex u = vsub(add.back().pos, E);
	u[2] = 0;
	const double un = std::max(1e-9, std::hypot(u[0], u[1]));
	std::vector<v2::Station> beyond;
	for (const auto& s : add)
		if (((s.pos[0] - E[0]) * u[0] + (s.pos[1] - E[1]) * u[1]) / un > 0.3)
			beyond.push_back(s);
	if (beyond.empty())
		return false;
	pushUndo();
	const int piece = front ? st.back().piece : st.front().piece;
	for (auto& s : beyond)
		s.piece = piece, s.bridged = false;
	if (front)
	{
		beyond.front().bridged = true;
		st.insert(st.end(), beyond.begin(), beyond.end());
		m_cur.line.stopFront = N.stopFront;
	}
	else
	{
		std::reverse(beyond.begin(), beyond.end());
		for (auto& s : beyond)
			s.dir = vneg(s.dir);
		st.front().bridged = true;
		m_cur.seedIdx += int(beyond.size());
		st.insert(st.begin(), beyond.begin(), beyond.end());
	}
	m_cur.wtpl.expect = 0.5 * (m_cur.wtpl.expect + T.expect);
	afterEdit(QString::fromUtf8("Vodič pokračuje od kliku (+%1 m).").arg(polyLength([&] {
		std::vector<Vertex> L;
		for (const auto& s : beyond)
			L.push_back(s.pos);
		return L;
	}()), 0, 'f', 1));
	return true;
}

void TraceV2Tool::wireClick(const Vertex& P)
{
	if (!m_cur.active)
	{
		startWire(P);
		return;
	}
	if (m_pickUp)
	{
		m_pickUp = false;
		m_cur.upSeed = P;
		m_cur.upManual = true;
		setInfo(summary() + QString::fromUtf8("<br>Nosné lano: od kliku (použije sa pri uložení – <b>Enter</b>)."));
		return;
	}
	if (m_editMode == 2)
	{
		addManualVertex(P);
		return;
	}
	bool handled = false;
	if (correctNear(P, handled))
		return;
	if (extendWire(P))
		return;
	// another wire: this one is saved
	commit();
	startWire(P);
}

v2::WireShape TraceV2Tool::wireShapeCur(const std::vector<v2::Station>& st, const std::vector<v2::WireMast>* masts) const
{
	v2::WireShape W = masts && !masts->empty() ? v2::wireShapeMasts(st, *masts) : v2::wireShape(st);
	if (st.size() < 2 || (m_cur.supAdd.empty() && m_cur.supDel.empty()))
		return W;
	std::vector<size_t> sup;
	for (size_t k : W.supports)
	{
		bool del = false;
		for (const Vertex& q : m_cur.supDel)
			del = del || std::hypot(st[k].pos[0] - q[0], st[k].pos[1] - q[1]) < 1.0;
		if (!del)
			sup.push_back(k);
	}
	for (const Vertex& q : m_cur.supAdd)
	{
		size_t best = 0;
		double bd = 1e300;
		for (size_t k = 0; k < st.size(); ++k)
		{
			const double d = std::hypot(st[k].pos[0] - q[0], st[k].pos[1] - q[1]);
			if (d < bd)
				bd = d, best = k;
		}
		if (bd < 1.0)
			sup.push_back(best);
	}
	return v2::wireShapeWith(st, sup);
}

std::vector<Vertex> TraceV2Tool::wireDrawnOf(const std::vector<v2::Station>& st) const
{
	std::vector<Vertex> L;
	if (m_wOut->currentIndex() == 2 || st.size() < 3)
	{
		for (const auto& s : st)
			L.push_back(s.pos);
		return L;
	}
	return v2::wireDrawn(st, wireShapeCur(st), m_wOut->currentIndex(), m_wTol->value(), m_wSpacing->value());
}

void TraceV2Tool::zoomAt(const Vertex& P, double m)
{
	if (!m_associatedWin)
		return;
	ccBBox box(CCVector3(float(P[0] - m), float(P[1] - m), float(P[2] - m)), CCVector3(float(P[0] + m), float(P[1] + m), float(P[2] + m)), true);
	m_associatedWin->updateConstellationCenterAndZoom(&box);
	m_associatedWin->redraw();
}

void TraceV2Tool::fillWireTable(const QList<QStringList>& rows, const std::vector<Vertex>& at)
{
	if (!m_wTable)
		return;
	m_wTable->setRowCount(0);
	m_wTableAt = at;
	for (const QStringList& r : rows)
	{
		const int i = m_wTable->rowCount();
		m_wTable->insertRow(i);
		const bool span = size_t(i) < m_wTableSpan.size() && m_wTableSpan[size_t(i)];
		for (int c = 0; c < m_wTable->columnCount() && c < r.size(); ++c)
		{
			auto* it = new QTableWidgetItem(r[c]);
			if (c >= 1 && c <= 4)
				it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
			if (span)
			{
				QFont fi = it->font();
				fi.setItalic(true);
				it->setFont(fi);
			}
			m_wTable->setItem(i, c, it);
		}
	}
	m_wTable->resizeColumnsToContents();
}

void TraceV2Tool::toggleSupport()
{
	if (!m_cur.active || !m_cur.wire || m_sel < 0 || m_sel >= int(m_cur.line.st.size()))
	{
		setInfo(summary() + QString::fromUtf8("<br>Podpera ručne: v <b>Úpravách</b> vyber vrchol vodiča, potom <b>P</b>."));
		return;
	}
	pushUndo();
	const auto& st = m_cur.line.st;
	const Vertex q = st[size_t(m_sel)].pos;
	const v2::WireShape W = wireShapeCur(st);
	bool isSup = false;
	for (size_t k : W.supports)
		isSup = isSup || std::hypot(st[k].pos[0] - q[0], st[k].pos[1] - q[1]) < 1.0;
	auto dropNear = [&](std::vector<Vertex>& v) {
		const size_t n0 = v.size();
		v.erase(std::remove_if(v.begin(), v.end(), [&](const Vertex& a) { return std::hypot(a[0] - q[0], a[1] - q[1]) < 1.0; }), v.end());
		return v.size() != n0;
	};
	QString msg;
	if (isSup)
	{
		if (!dropNear(m_cur.supAdd))
			m_cur.supDel.push_back(q);
		msg = QString::fromUtf8("Podpera pri vrchole %1 zrušená.").arg(m_sel + 1);
	}
	else
	{
		if (!dropNear(m_cur.supDel))
			m_cur.supAdd.push_back(q);
		msg = QString::fromUtf8("Podpera pridaná pri vrchole %1.").arg(m_sel + 1);
	}
	updateExtras();
	showPreview();
	setInfo(summary() + "<br>" + msg + "<br>" + modeHint());
}

void TraceV2Tool::showFork(bool atFront)
{
	edgecore::PointSource* src = source();
	if (!src || !m_cur.wire)
		return;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	m_fork = v2::wireFork(*src, m_cur.wtpl, m_cur.line.st, atFront);
	QApplication::restoreOverrideCursor();
	m_forkFront = atFront;
	m_activeFront = atFront;
	const QString kind = m_fork.crossing ? QString::fromUtf8("Kríženie") : QString::fromUtf8("Rozdvojenie / pripojenie");
	if (m_fork.branches.empty())
	{
		// nothing goes on from here: not a crossing but the end of the wire (the cloud's edge, an anchor)
		m_forkOn = false;
		(atFront ? m_cur.line.stopFront : m_cur.line.stopBack) = "wire end";
		if ((atFront ? m_cur.line.stopBack : m_cur.line.stopFront) == "fork")
		{
			showFork(!atFront);
			return;
		}
		showPreview();
		setInfo(summary() + QString::fromUtf8("<br>Vodič tu pravdepodobne končí (okraj mračna alebo ukotvenie). Ak pokračuje, klikni naň ďalej."));
		return;
	}
	m_forkOn = true;
	showPreview();
	setInfo(summary() + QString::fromUtf8("<br><b>%1</b>%2. <b>Kadiaľ ďalej?</b>")
	                        .arg(kind)
	                        .arg(m_fork.branches.size() >= 2 ? QString::fromUtf8(" pod uhlom %1°").arg(m_fork.angleDeg, 0, 'f', 1) : QString()));
}

void TraceV2Tool::takeFork(int i)
{
	edgecore::PointSource* src = source();
	if (!m_forkOn || !src || !m_cur.wire)
		return;
	const int nb = int(m_fork.branches.size());
	// 1, 2, 3 = branches (green, blue, purple); 4 = both (branch 2 as an offshoot); 5 = through the middle, then branch 1
	if (i <= 2 && i >= nb)
		return;
	if (i >= 3 && nb < 2)
		return;
	m_forkOn = false;
	pushUndo();
	auto& st = m_cur.line.st;
	const bool front = m_forkFront;
	const v2::WireParams wp = wireParams();
	m_cur.forks.push_back({m_fork.at, m_fork.crossing, m_fork.angleDeg});
	std::string why;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	if (i == 3)
	{
		// both: branch 2 on its own as a further wire (only its new stations), the line along branch 1
		std::vector<v2::Station> other = st;
		v2::WireTpl T2 = m_cur.wtpl;
		std::string w2;
		const size_t n0 = other.size();
		v2::takeWireBranch(*src, T2, other, front, m_fork, 1, false, wp, w2);
		std::vector<v2::Station> extra;
		if (other.size() > n0)
		{
			if (front)
				extra.assign(other.begin() + std::ptrdiff_t(n0) - 1, other.end());
			else
				extra.assign(other.begin(), other.begin() + std::ptrdiff_t(other.size() - n0) + 1);
		}
		if (extra.size() >= 2)
			m_cur.branches.push_back(extra);
		i = 0;
	}
	const size_t before = st.size();
	v2::takeWireBranch(*src, m_cur.wtpl, st, front, m_fork, i == 4 ? 0 : i, i == 4, wp, why);
	QApplication::restoreOverrideCursor();
	if (!front)
		m_cur.seedIdx += int(st.size() - before);
	(front ? m_cur.line.stopFront : m_cur.line.stopBack) = why;
	refreshLine(m_cur.line);
	updateExtras();
	showPreview();
	if (why == "fork")
	{
		showFork(front);
		return;
	}
	// the other end may be waiting at a crossing as well
	if ((front ? m_cur.line.stopBack : m_cur.line.stopFront) == "fork")
	{
		showFork(!front);
		return;
	}
	setInfo(summary() + "<br>" + modeHint());
}

// ------------------------------------------------------------------------------------- all the wires at once

void TraceV2Tool::findAllWires()
{
	if (!m_cloud || !m_cloud->size())
		return;
	if (m_cur.active)
		commit(); // the wire being followed is kept, as by a click on another one
	edgecore::PointSource* src = source();
	if (!src)
		return;
	v2::NetParams np;
	np.minHeight = m_netHeight->value();
	np.minLength = m_netMin->value();
	np.maxTurnDeg = m_turn->value();
	const float* xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	const size_t n = m_cloud->size();
	const bool smooth = m_smooth->isChecked();
	v2::WireNet found;
	QString error;
	if (m_busy)
		return;
	m_busy = true;
	const bool ok = slamkit::runWithProgress(
	    m_app ? m_app->getMainWindow() : nullptr, QString::fromUtf8("Hľadanie všetkých vodičov"),
	    [&](const slamkit::Progress& progress) {
		    found = v2::findWires(xyz, n, np, [&](const char* s, double f) { return progress(s, 0.5 * f); });
		    v2::classifyWires(*src, found.wires, [&](const char* s, double f) { return progress(s, 0.5 + 0.5 * f); });
		    if (smooth)
			    for (v2::NetWire& w : found.wires)
				    v2::smoothStations(w.st);
	    },
	    error);
	m_busy = false;
	if (!ok)
	{
		setInfo(error.isEmpty() ? QString::fromUtf8("Hľadanie zrušené.") : QString::fromUtf8("<font color='#c03030'>%1</font>").arg(error));
		return;
	}
	if (found.wires.empty())
	{
		setInfo(QString::fromUtf8("<b>Nenašiel sa žiadny vodič</b> dlhší ako %1 m vo výške nad %2 m. Zníž <b>Najkratší vodič</b> (výška je v Nastaveniach), alebo klikni na vodič.")
		            .arg(np.minLength, 0, 'f', 0)
		            .arg(np.minHeight, 0, 'f', 1));
		return;
	}
	discard();
	m_net = Net();
	m_net.active = true;
	m_net.wires = std::move(found.wires);
	m_net.on.assign(m_net.wires.size(), 1);
	m_netUndo.clear();
	m_netSel = -1;
	m_netJoin = m_netEsc = false;
	netChanged();
}

int TraceV2Tool::netNearest(const Vertex& P, double& dist, size_t* station) const
{
	int best = -1;
	dist = 1e300;
	for (size_t w = 0; w < m_net.wires.size(); ++w)
	{
		const auto& st = m_net.wires[w].st;
		for (size_t k = 0; k + 1 < st.size(); ++k)
		{
			const Vertex a = st[k].pos, u = vsub(st[k + 1].pos, a), r = vsub(P, a);
			const double L2 = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
			const double t = L2 > 1e-12 ? std::clamp((r[0] * u[0] + r[1] * u[1] + r[2] * u[2]) / L2, 0.0, 1.0) : 0.0;
			const double d = vdist(P, {a[0] + t * u[0], a[1] + t * u[1], a[2] + t * u[2]});
			if (d >= dist)
				continue;
			dist = d, best = int(w);
			if (station)
				*station = t < 0.5 ? k : k + 1;
		}
	}
	return best;
}

void TraceV2Tool::netClick(const Vertex& P)
{
	m_netEsc = false;
	double d = 0;
	const int w = netNearest(P, d);
	const bool hit = w >= 0 && d < 0.25;
	if (m_netJoin)
	{
		m_netJoin = false;
		if (hit && w != m_netSel && m_netSel >= 0)
			netJoin(w);
		else
			netChanged(QString::fromUtf8("Spojenie zrušené: klik nebol na inom vodiči."));
		return;
	}
	if (!hit)
	{
		netAdd(P);
		return;
	}
	m_netSel = w;
	m_netAt = P;
	netChanged();
}

void TraceV2Tool::netAdd(const Vertex& P)
{
	edgecore::PointSource* src = source();
	if (!src)
		return;
	v2::WireParams wp = wireParams();
	wp.maxStations = -1;
	wp.both = true;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	v2::WireTpl T = v2::learnWire(*src, P, wp);
	T.memory = true;
	v2::Result R;
	if (T.ok)
		R = v2::traceWire(*src, T, wp);
	QApplication::restoreOverrideCursor();
	if (!R.ok)
	{
		m_netSel = -1;
		netChanged(QString::fromUtf8("<font color='#c03030'>Tu nie je vodič</font>, nič sa nepridalo."));
		return;
	}
	m_netUndo.push_back(m_net);
	v2::NetWire w;
	w.st = R.st;
	w.length = R.length;
	m_net.wires.push_back(std::move(w));
	m_net.on.push_back(1);
	m_netSel = int(m_net.wires.size()) - 1;
	m_netAt = P;
	netChanged(QString::fromUtf8("Pridaný vodič od kliku."));
}

void TraceV2Tool::netSplit()
{
	double d = 0;
	size_t k = 0;
	{
		// the place clicked on the selected wire
		const auto& st = m_net.wires[size_t(m_netSel)].st;
		d = 1e300;
		for (size_t j = 0; j < st.size(); ++j)
			if (vdist(st[j].pos, m_netAt) < d)
				d = vdist(st[j].pos, m_netAt), k = j;
		if (k == 0 || k + 1 >= st.size())
		{
			netChanged(QString::fromUtf8("Rozdeliť sa dá len mimo konca vodiča: klikni naň tam, kde sa má rozdeliť, potom S."));
			return;
		}
	}
	m_netUndo.push_back(m_net);
	v2::NetWire& A = m_net.wires[size_t(m_netSel)];
	v2::NetWire B = A;
	B.st.erase(B.st.begin(), B.st.begin() + std::ptrdiff_t(k));
	B.st.front().bridged = false;
	A.st.resize(k + 1);
	// the droppers go with their part
	auto part = [](v2::NetWire& w, const v2::NetWire& other) {
		auto near = [](const v2::NetWire& q, const Vertex& p) {
			double b = 1e300;
			for (const auto& s : q.st)
				b = std::min(b, vdist(s.pos, p));
			return b;
		};
		const auto all = w.droppers;
		w.droppers.clear();
		for (const auto& D : all)
			if (near(w, D.bottom) <= near(other, D.bottom))
				w.droppers.push_back(D);
	};
	part(A, B);
	part(B, A);
	for (v2::NetWire* w : {&A, &B})
	{
		std::vector<Vertex> L;
		for (const auto& s : w->st)
			L.push_back(s.pos);
		w->length = polyLength(L);
	}
	const char on = m_net.on[size_t(m_netSel)];
	m_net.wires.push_back(std::move(B)); // A is not valid any more
	m_net.on.push_back(on);
	m_netSel = -1;
	netChanged(QString::fromUtf8("Vodič rozdelený na dva."));
}

void TraceV2Tool::netJoin(int other)
{
	m_netUndo.push_back(m_net);
	v2::NetWire &A = m_net.wires[size_t(m_netSel)], &B = m_net.wires[size_t(other)];
	// their nearest ends
	int best = 0;
	double bd = 1e300;
	for (int c = 0; c < 4; ++c)
	{
		const double d = vdist((c & 1 ? A.st.back() : A.st.front()).pos, (c & 2 ? B.st.back() : B.st.front()).pos);
		if (d < bd)
			bd = d, best = c;
	}
	if (!(best & 1))
		v2::reverseStations(A.st);
	if (best & 2)
		v2::reverseStations(B.st);
	A.st.back().kink = true;
	B.st.front().bridged = bd > 1.5;
	A.st.insert(A.st.end(), B.st.begin(), B.st.end());
	A.droppers.insert(A.droppers.end(), B.droppers.begin(), B.droppers.end());
	A.length += B.length + bd;
	if (A.partner < 0)
		A.partner = B.partner;
	B.st.clear();
	B.droppers.clear();
	m_net.on[size_t(m_netSel)] = 1;
	m_net.on[size_t(other)] = 0;
	for (v2::NetWire& w : m_net.wires)
		if (w.partner == other)
			w.partner = m_netSel;
	netChanged(QString::fromUtf8("Vodiče spojené (medzera %1 m).").arg(bd, 0, 'f', 1));
}

bool TraceV2Tool::netKey(int key)
{
	const bool esc = m_netEsc;
	m_netEsc = false;
	if (key == Qt::Key_Return || key == Qt::Key_Enter)
	{
		netSave();
		return true;
	}
	if (key == Qt::Key_Escape)
	{
		if (m_netSel >= 0 || m_netJoin)
		{
			m_netSel = -1;
			m_netJoin = false;
			netChanged();
		}
		else if (!esc)
		{
			m_netEsc = true;
			setInfo(netSummary() + QString::fromUtf8("<br><font color='#c03030'><b>Esc ešte raz</b> = zahodiť všetky nájdené vodiče.</font>"));
		}
		else
		{
			m_net = Net();
			m_netUndo.clear();
			showPreview();
			setInfo(QString::fromUtf8("Zahodené. ") + startHint());
		}
		return true;
	}
	if (key == Qt::Key_Backspace)
	{
		if (m_netUndo.empty())
		{
			netChanged(QString::fromUtf8("Nie je čo vrátiť."));
			return true;
		}
		m_net = m_netUndo.back();
		m_netUndo.pop_back();
		m_netSel = -1;
		netChanged(QString::fromUtf8("Vrátená posledná zmena."));
		return true;
	}
	if (key != Qt::Key_X && key != Qt::Key_Delete && key != Qt::Key_T && key != Qt::Key_S && key != Qt::Key_J)
		return false;
	if (m_netSel < 0)
	{
		netChanged(QString::fromUtf8("Najprv klikni na vodič."));
		return true;
	}
	const size_t w = size_t(m_netSel);
	if (key == Qt::Key_X || key == Qt::Key_Delete)
	{
		m_netUndo.push_back(m_net);
		m_net.on[w] = !m_net.on[w];
		netChanged();
	}
	else if (key == Qt::Key_T)
	{
		m_netUndo.push_back(m_net);
		m_net.wires[w].kind = v2::NetKind((int(m_net.wires[w].kind) + 1) % 4);
		netChanged();
	}
	else if (key == Qt::Key_S)
		netSplit();
	else
	{
		m_netJoin = true;
		netChanged(QString::fromUtf8("Klikni na vodič, s ktorým sa má <b>spojiť</b> (najbližšie konce, Esc = nie)."));
	}
	return true;
}

QString TraceV2Tool::netSummary() const
{
	std::array<int, 4> count{};
	std::array<double, 4> length{};
	int off = 0;
	for (size_t w = 0; w < m_net.wires.size(); ++w)
	{
		if (m_net.wires[w].st.empty())
			continue;
		if (!m_net.on[w])
		{
			++off;
			continue;
		}
		++count[size_t(m_net.wires[w].kind)];
		length[size_t(m_net.wires[w].kind)] += m_net.wires[w].length;
	}
	QString html = QString::fromUtf8("<b>Všetky vodiče</b>");
	for (int k = 0; k < 4; ++k)
	{
		if (!count[size_t(k)])
			continue;
		const ccColor::Rgba c = netColor(v2::NetKind(k));
		html += QString::fromUtf8("<br><span style='background-color: rgb(%1,%2,%3)'>&nbsp;&nbsp;&nbsp;</span> %4: <b>%5</b> (%6 m)")
		            .arg(int(c.r))
		            .arg(int(c.g))
		            .arg(int(c.b))
		            .arg(netKindName(v2::NetKind(k)))
		            .arg(count[size_t(k)])
		            .arg(length[size_t(k)], 0, 'f', 0);
	}
	if (off)
		html += QString::fromUtf8("<br>vynechané (sivé): %1").arg(off);
	return html;
}

void TraceV2Tool::netChanged(const QString& msg)
{
	showPreview();
	QString html = netSummary();
	if (m_netSel >= 0)
	{
		const v2::NetWire& w = m_net.wires[size_t(m_netSel)];
		html += QString::fromUtf8("<br>Vybraný: <b>%1</b>, %2 m%3%4")
		            .arg(netKindName(w.kind))
		            .arg(w.length, 0, 'f', 1)
		            .arg(w.droppers.empty() ? QString() : QString::fromUtf8(", vešiakov %1").arg(w.droppers.size()))
		            .arg(m_net.on[size_t(m_netSel)] ? QString() : QString::fromUtf8(" (vynechaný)"));
	}
	else
		html += QString::fromUtf8("<br>Klik na vodič = vybrať a upraviť, klik na nenájdený vodič = pridať.");
	if (!msg.isEmpty())
		html += "<br>" + msg;
	setInfo(html);
}

void TraceV2Tool::previewNet()
{
	for (size_t w = 0; w < m_net.wires.size(); ++w)
	{
		std::vector<Vertex> L;
		for (const auto& s : m_net.wires[w].st)
			L.push_back(s.pos);
		const bool sel = int(w) == m_netSel;
		const ccColor::Rgba col = sel ? ccColor::Rgba(255, 255, 255, 255) : m_net.on[w] ? netColor(m_net.wires[w].kind) : ccColor::Rgba(120, 120, 120, 255);
		if (ccPolyline* pl = makePolyline(L, false, "V2 net", col, QString(), *m_cloud))
		{
			pl->setWidth(sel ? 6 : m_net.on[w] ? 3 : 1);
			m_prevLines.push_back(pl);
		}
		if (m_net.on[w])
			for (const v2::Dropper& D : m_net.wires[w].droppers)
				if (ccPolyline* pl = makePolyline({D.bottom, D.top}, false, "V2 net", ccColor::Rgba(160, 160, 160, 255), QString(), *m_cloud))
				{
					pl->setWidth(1);
					m_prevLines.push_back(pl);
				}
	}
	if (!m_associatedWin)
		return;
	for (ccPolyline* pl : m_prevLines)
		m_associatedWin->addToOwnDB(pl);
	m_associatedWin->redraw(false, false);
}

void TraceV2Tool::netSave()
{
	std::vector<size_t> todo;
	for (size_t w = 0; w < m_net.wires.size(); ++w)
		if (m_net.on[w] && m_net.wires[w].st.size() >= 2)
			todo.push_back(w);
	if (todo.empty())
	{
		netChanged(QString::fromUtf8("Všetky vodiče sú vynechané, nie je čo uložiť."));
		return;
	}
	// contact wires first: the masts are named by them
	std::stable_sort(todo.begin(), todo.end(), [this](size_t a, size_t b) { return int(m_net.wires[a].kind) < int(m_net.wires[b].kind); });
	if (!source())
		return;
	std::vector<std::vector<v2::WireMast>> masts(m_net.wires.size());
	if (m_wPoles->isChecked())
	{
		// the slow part: the masts of every wire, in parallel (each thread reads the cloud by its own tiles)
		std::vector<size_t> want;
		for (size_t w : todo)
			if (m_net.wires[w].kind == v2::NetKind::CONTACT || m_net.wires[w].kind == v2::NetKind::CONDUCTOR)
				want.push_back(w);
		edgecore::TileSource::Access access;
		access.xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
		access.n = m_cloud->size();
		const double reach = m_wReach->value();
		QString error;
		m_busy = true;
		const bool ok = slamkit::runWithProgress(
		    m_app ? m_app->getMainWindow() : nullptr, QString::fromUtf8("Stĺpy a brány vodičov"),
		    [&](const slamkit::Progress& progress) {
			    std::atomic<size_t> next{0}, done{0};
			    std::atomic<bool> stop{false}, failed{false};
			    auto work = [&] {
				    try
				    {
					    const edgecore::TileSource src(access, 0.01, 6.0, 40);
					    for (size_t i = next++; i < want.size() && !stop; i = next++)
					    {
						    masts[want[i]] = v2::mastsAlong(src, m_net.wires[want[i]].st, reach);
						    ++done;
					    }
				    }
				    catch (...)
				    {
					    failed = stop = true;
				    }
			    };
			    std::vector<std::thread> pool;
			    const size_t threads = std::min<size_t>({want.size(), 4, std::max(1u, std::thread::hardware_concurrency())});
			    for (size_t t = 0; t < threads; ++t)
				    pool.emplace_back(work);
			    // this one only reports, so that a cancel is seen while the others work
			    while (done < want.size() && !stop)
			    {
				    if (!progress("Stĺpy a brány", double(done) / double(std::max<size_t>(1, want.size()))))
					    stop = true;
				    std::this_thread::sleep_for(std::chrono::milliseconds(100));
			    }
			    for (auto& t : pool)
				    t.join();
			    if (failed)
				    throw std::runtime_error("hľadanie stĺpov zlyhalo (málo pamäte?)");
			    if (stop)
				    throw slamkit::Cancelled{};
		    },
		    error);
		m_busy = false;
		if (!ok)
		{
			netChanged(error.isEmpty() ? QString::fromUtf8("Ukladanie zrušené, nič sa neuložilo.")
			                           : QString::fromUtf8("<font color='#c03030'>%1</font> Skús ukladať bez stĺpov.").arg(error));
			return;
		}
	}
	const QString report = netSummary();
	const Net net = std::move(m_net);
	m_net = Net();
	m_netUndo.clear();
	m_netSel = -1;
	Done all;
	all.poles = m_polesDone.size();
	all.rows = int(m_wireRows.size());
	const size_t before = m_done.size();
	int vertices = 0;
	setInfo(report + QString::fromUtf8("<br>Ukladám…"));
	m_info->repaint();
	for (size_t w : todo)
	{
		const v2::NetWire& N = net.wires[w];
		Current C;
		C.active = C.wire = C.fromNet = true;
		C.mode = v2::MODE_EDGE;
		C.kind = N.kind;
		C.line.ok = true;
		C.line.st = N.st;
		C.line.length = N.length;
		C.line.measured = N.st.size();
		if (N.kind == v2::NetKind::CONTACT && N.partner >= 0 && net.on[size_t(N.partner)])
		{
			C.upSt = v2::clipAlong(net.wires[size_t(N.partner)].st, N.st, 1.0, 2.0);
			C.drops = N.droppers;
		}
		C.masts = masts[w];
		m_cur = C;
		m_stage = 2;
		commit();
		vertices += m_outVerts;
	}
	for (size_t i = before; i < m_done.size(); ++i)
		all.ids.insert(all.ids.end(), m_done[i].ids.begin(), m_done[i].ids.end());
	m_done.resize(before);
	if (!all.ids.empty())
		m_done.push_back(all);
	setInfo(report + QString::fromUtf8("<br><b>Uložené</b>, spolu %1 vrcholov. Tabuľka a CSV sú dole v časti Merania.").arg(vertices));
}

ccHObject* TraceV2Tool::commitWire(QString& layer, QString& report)
{
	edgecore::PointSource* src = source();
	const v2::Result& R = m_cur.line;
	v2::WireParams wp = wireParams();
	wp.maxStations = -1;
	wp.both = true;
	++m_wireCount;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	// the messenger: the conductor above (also aside, up to 1.5 m) with the most droppers to the wire; or
	// the one clicked with L
	v2::Result up;
	bool hasUp = false;
	std::vector<v2::Dropper> drops;
	if (m_cur.fromNet)
	{
		hasUp = m_cur.kind == v2::NetKind::CONTACT && m_cur.upSt.size() >= 2;
		up.st = m_cur.upSt;
		drops = m_cur.drops;
	}
	else if (src && (m_wAbove->isChecked() || m_cur.upManual))
	{
		std::vector<Vertex> seeds;
		if (m_cur.upManual)
			seeds.push_back(m_cur.upSeed);
		else
			seeds = v2::wiresAbove(*src, m_cur.wtpl, R.st);
		int bestDrops = -1;
		for (size_t c = 0; c < seeds.size() && c < 3; ++c)
		{
			v2::WireTpl T2 = v2::learnWire(*src, seeds[c], wp);
			if (!T2.ok)
				continue;
			setFollowing(T2);
			T2.forks = false;
			v2::Result U = v2::traceWire(*src, T2, wp);
			// only along the contact wire: the messenger is followed on its own, often far beyond it
			U.st = v2::clipAlong(U.st, R.st, 1.0, 2.0);
			U.length = 0;
			for (size_t k = 1; k < U.st.size(); ++k)
				U.length += std::hypot(U.st[k].pos[0] - U.st[k - 1].pos[0], U.st[k].pos[1] - U.st[k - 1].pos[1]);
			U.ok = U.st.size() >= 2;
			if (!U.ok || (!m_cur.upManual && U.length < 0.3 * R.length))
				continue;
			const std::vector<v2::Dropper> D = v2::findDroppers(*src, R.st, U.st);
			if (int(D.size()) > bestDrops)
				bestDrops = int(D.size()), up = U, drops = D, hasUp = true;
		}
	}
	layer = hasUp ? "TROLEJ" : "VEDENIE";
	QString what = hasUp ? QString::fromUtf8("Trolej") : QString::fromUtf8("Vodič");
	// a messenger or a stitch wire: only drawn (the measurements belong to the contact wire)
	bool measured = true;
	ccColor::Rgba color(255, 140, 0, 255);
	if (m_cur.fromNet)
	{
		layer = netLayer(m_cur.kind);
		what = netKindName(m_cur.kind);
		color = netColor(m_cur.kind);
		measured = m_cur.kind == v2::NetKind::CONTACT || m_cur.kind == v2::NetKind::CONDUCTOR;
	}
	// the masts holding it (a cantilever to it, a portal over it): supports where they stand, their kinds
	std::vector<v2::WireMast> masts;
	if (m_cur.fromNet)
		masts = m_cur.masts;
	else if (src && m_wPoles->isChecked())
		masts = v2::mastsAlong(*src, R.st, m_wReach->value());
	const v2::WireShape W = wireShapeCur(R.st, &masts);
	std::vector<double> cum(R.st.size(), 0);
	for (size_t k = 1; k < R.st.size(); ++k)
		cum[k] = cum[k - 1] + std::hypot(R.st[k].pos[0] - R.st[k - 1].pos[0], R.st[k].pos[1] - R.st[k - 1].pos[1]);
	auto chainage = [&](const Vertex& q) {
		size_t b = 0;
		double bd = 1e300;
		for (size_t k = 0; k < R.st.size(); ++k)
		{
			const double d = std::hypot(R.st[k].pos[0] - q[0], R.st[k].pos[1] - q[1]);
			if (d < bd)
				bd = d, b = k;
		}
		return cum.empty() ? 0.0 : cum[b];
	};
	auto* holder = new ccHObject(QString::fromUtf8("%1 V2 %2  (%3 m, %4 polí)").arg(what).arg(m_counter).arg(R.length, 0, 'f', 1).arg(W.spans.size()));
	holder->setMetaData("SN_layer", layer);
	holder->setMetaData("SN_traceV2", true);
	for (auto it = m_cur.extraMeta.begin(); it != m_cur.extraMeta.end(); ++it)
		holder->setMetaData(it.key(), it.value());
	// the drawn wire (its real shape, simplified) and the stations hidden beside it
	auto addWire = [&](const std::vector<v2::Station>& stAll, const QString& base, const ccColor::Rgba& col, const QString& lay, ccHObject* parent) {
		const auto pieces = stationPieces(stAll);
		int n = 0;
		for (const auto& piece : pieces)
		{
			++n;
			if (piece.size() < 2)
				continue;
			std::vector<Vertex> raw;
			for (const auto& s : piece)
				raw.push_back(s.pos);
			const std::vector<Vertex> L = wireDrawnOf(piece);
			m_outVerts += int(L.size());
			const QString pname = pieces.size() > 1 ? QString::fromUtf8("%1 – kus %2 (%3 m)").arg(base).arg(n).arg(polyLength(raw), 0, 'f', 1)
			                                        : QString::fromUtf8("%1 (%2 m)").arg(base).arg(polyLength(raw), 0, 'f', 1);
			if (ccPolyline* pl = makePolyline(L, false, pname, col, lay, *m_cloud))
			{
				for (auto it = m_cur.extraMeta.begin(); it != m_cur.extraMeta.end(); ++it)
					pl->setMetaData(it.key(), it.value());
				parent->addChild(pl);
			}
			if (m_wOut->currentIndex() != 2 && m_keepSt->isChecked())
				if (ccPolyline* pl = makePolyline(raw, false, QString::fromUtf8("%1 – stanice (%2) – skryté, neexportujú sa").arg(base).arg(raw.size()),
				                                  ccColor::Rgba(150, 150, 150, 255), "STANICE", *m_cloud))
				{
					pl->setEnabled(false);
					pl->setMetaData("SN_stations", true);
					parent->addChild(pl);
				}
		}
	};
	addWire(R.st, what, color, layer, holder);
	for (size_t b = 0; b < m_cur.branches.size(); ++b)
		addWire(m_cur.branches[b], QString::fromUtf8("Odbočka %1").arg(b + 1), ccColor::Rgba(255, 190, 60, 255), layer, holder);
	QStringList txt;
	txt << QString::fromUtf8("%1 polí").arg(W.spans.size());
	auto glob = [this](const Vertex& v) { return m_cloud->toGlobal3d(CCVector3(float(v[0]), float(v[1]), float(v[2]))); };
	auto num = [](double v, int dec) { return QString::number(v, 'f', dec).replace('.', ','); };
	const QString id = QString::number(m_wireCount);
	// rows along the wire (sorted by chainage at the end): CSV
	// vodič;vrstva;bod;staničenie;X;Y;Z;výška;dĺžka poľa;previs;stĺp X;stĺp Y;stĺp päta Z;stĺp výška;stĺp sklon;dĺžka vešiaka;sklon vešiaka;typ / poznámka
	// and the table (Miesto | Staničenie | Výška n. t. | Pole | Previs | Stĺp / brána | Pozn.)
	struct Row
	{
		double s = 0;
		QString csv;
		QStringList cells;
		Vertex at{0, 0, 0};
		bool span = false;
	};
	std::vector<Row> rows;
	auto csvRow = [&](const QString& point, const Vertex& at, const QString& h, const QString& span, const QString& sag, const QStringList& pole, const QString& drop,
	                  const QString& dropTilt, const QString& note, const QStringList& cells = {}, bool isSpan = false) {
		const CCVector3d g = glob(at);
		Row r;
		r.s = chainage(at);
		QStringList f{id, layer, point, num(r.s, 2), num(g.x, 3), num(g.y, 3), num(g.z, 3), h, span, sag};
		for (int k = 0; k < 5; ++k)
			f << (k < pole.size() ? pole[k] : QString());
		f << drop << dropTilt << note;
		r.csv = f.join(';');
		r.cells = cells;
		if (!r.cells.isEmpty())
			r.cells.insert(1, QString::number(r.s, 'f', 1));
		r.at = at;
		r.span = isSpan;
		rows.push_back(r);
	};
	if (hasUp)
	{
		if (!m_cur.fromNet) // else saved as a wire of its own, whole
			addWire(up.st, QString::fromUtf8("Nosné lano"), ccColor::Rgba(60, 170, 255, 255), "NOSNE_LANO", holder);
		double dz = 0, dx = 0;
		int nd = 0;
		for (const auto& s : R.st)
		{
			double bd = 1e300, z = 0;
			for (const auto& u : up.st)
			{
				const double d = std::hypot(u.pos[0] - s.pos[0], u.pos[1] - s.pos[1]);
				if (d < bd)
					bd = d, z = u.pos[2];
			}
			if (bd < 1.6)
				dz += z - s.pos[2], dx += bd, ++nd;
		}
		txt << QString::fromUtf8("nosné lano %1 m nad ním%2 (priemer)")
		           .arg(nd ? dz / nd : 0.0, 0, 'f', 2)
		           .arg(nd && dx / nd > 0.15 ? QString::fromUtf8(", %1 m bokom").arg(dx / nd, 0, 'f', 2) : QString());
		if (m_wDroppers->isChecked() && !drops.empty())
		{
			auto* g = new ccHObject(QString::fromUtf8("Vešiaky (%1)").arg(drops.size()));
			g->setMetaData("SN_layer", "VESIAKY");
			double tiltMax = 0;
			for (size_t i = 0; i < drops.size(); ++i)
			{
				const v2::Dropper& D = drops[i];
				tiltMax = std::max(tiltMax, D.tiltDeg);
				if (ccPolyline* pl = makePolyline({D.bottom, D.top}, false, QString::fromUtf8("Vešiak %1 (%2 m, sklon %3°)").arg(i + 1).arg(D.length, 0, 'f', 2).arg(D.tiltDeg, 0, 'f', 1),
				                                  ccColor::Rgba(160, 160, 160, 255), "VESIAKY", *m_cloud))
				{
					pl->setMetaData("SN_dropperLength", D.length);
					pl->setMetaData("SN_dropperTilt", D.tiltDeg);
					g->addChild(pl);
				}
				csvRow(QString::fromUtf8("vešiak %1").arg(i + 1), D.bottom, QString(), QString(), QString(), {}, num(D.length, 3), num(D.tiltDeg, 1), QString());
			}
			holder->addChild(g);
			txt << QString::fromUtf8("%1 vešiakov%2").arg(drops.size()).arg(tiltMax > 3 ? QString::fromUtf8(" (sklon do %1°)").arg(tiltMax, 0, 'f', 0) : QString());
		}
	}
	// supports: heights above the ground, their masts / portals (numbered along the wire)
	double minH = 1e300;
	int poles = 0;
	ccHObject* poleGroup = nullptr;
	auto poleGroupGet = [&]() {
		if (!poleGroup)
		{
			poleGroup = new ccHObject(QString::fromUtf8("Podpery"));
			poleGroup->setMetaData("SN_layer", "STLPY");
		}
		return poleGroup;
	};
	auto known = [&](const Vertex& f) {
		for (const Vertex& q : m_polesDone)
			if (std::hypot(q[0] - f[0], q[1] - f[1]) < 0.6)
				return true;
		return false;
	};
	auto kindText = [&](const v2::Pole& P) {
		const QString k = QString::fromUtf8(v2::poleKindName(P.kind));
		switch (P.kind)
		{
		case v2::Pole::ROUND:
		case v2::Pole::DOUBLE_ROUND:
			return QString::fromUtf8("%1 ⌀ %2 m").arg(k).arg(P.diameter, 0, 'f', 2);
		case v2::Pole::LATTICE:
			return QString::fromUtf8("%1 %2 × %3 m").arg(k).arg(std::max(P.sizeA, P.sizeB), 0, 'f', 2).arg(std::min(P.sizeA, P.sizeB), 0, 'f', 2);
		default:
			return QString::fromUtf8("%1 %2 × %3 m").arg(k).arg(std::max(P.sizeA, P.sizeB), 0, 'f', 2).arg(std::min(P.sizeA, P.sizeB), 0, 'f', 2);
		}
	};
	auto addPoleLine = [&](const Vertex& foot, const Vertex& top, const QString& name, const v2::Pole* P) {
		if (ccPolyline* pl = makePolyline({foot, top}, false, name, ccColor::Rgba(255, 60, 60, 255), "STLPY", *m_cloud))
		{
			if (P)
			{
				pl->setMetaData("SN_poleHeight", P->height);
				pl->setMetaData("SN_poleWidth", P->width);
				pl->setMetaData("SN_poleKind", QString::fromUtf8(v2::poleKindName(P->kind)));
				pl->setMetaData("SN_poleDiameter", P->diameter);
				pl->setMetaData("SN_poleLattice", P->lattice);
				pl->setMetaData("SN_poleTilt", P->tilt);
				pl->setMetaData("SN_poleTiltDir", P->tiltDir * 180.0 / 3.14159265358979);
			}
			pl->setWidth(3);
			poleGroupGet()->addChild(pl);
		}
	};
	for (size_t i = 0; measured && i < W.supports.size(); ++i)
	{
		const size_t k = W.supports[i];
		const Vertex at = R.st[k].pos;
		double h = 0;
		Vertex g;
		const bool hasH = src && m_wHeight->isChecked() && v2::heightAboveGround(*src, at, h, g);
		if (hasH)
			minH = std::min(minH, h);
		QStringList poleCols;
		QString note, poleTxt;
		if (src && m_wPoles->isChecked())
		{
			// this support's masts: those holding the wire within 4 m along
			std::vector<const v2::WireMast*> here;
			bool portal = false;
			for (const v2::WireMast& M : masts)
				if (std::fabs(cum[M.station] - cum[k]) < 4.0)
					here.push_back(&M), portal = portal || M.portal;
			v2::Portal Pt;
			if (portal && v2::portalAt(*src, at, R.st[k].dir, Pt))
			{
				const QString kinds = QString::fromUtf8("%1 + %2").arg(QString::fromUtf8(v2::poleKindName(Pt.kindA)), QString::fromUtf8(v2::poleKindName(Pt.kindB)));
				const CCVector3d f = glob(Pt.footA);
				poleCols = QStringList{num(f.x, 3), num(f.y, 3), num(f.z, 3), num(Pt.height, 2), QString()};
				note = QString::fromUtf8("brána (%1), rozpätie %2 m").arg(kinds, num(Pt.span, 2));
				poleTxt = QString::fromUtf8("brána %1 m (%2)").arg(Pt.span, 0, 'f', 1).arg(kinds);
				if (!known(Pt.footA) && !known(Pt.footB))
				{
					m_polesDone.push_back(Pt.footA);
					m_polesDone.push_back(Pt.footB);
					if (ccPolyline* pl = makePolyline({Pt.footA, Pt.topA, Pt.topB, Pt.footB}, false,
					                                  QString::fromUtf8("Brána pri podpere %1 – %2 (rozpätie %3 m, v. %4 m)").arg(i + 1).arg(kinds).arg(Pt.span, 0, 'f', 2).arg(Pt.height, 0, 'f', 2),
					                                  ccColor::Rgba(255, 60, 60, 255), "STLPY", *m_cloud))
					{
						pl->setMetaData("SN_portalSpan", Pt.span);
						pl->setMetaData("SN_portalHeight", Pt.height);
						pl->setMetaData("SN_portalLegs", kinds);
						pl->setWidth(3);
						poleGroupGet()->addChild(pl);
						++poles;
					}
				}
			}
			else if (!here.empty())
			{
				// the nearest mast holding it
				const v2::WireMast* M = here.front();
				for (const v2::WireMast* q : here)
					if (q->lateral < M->lateral)
						M = q;
				const v2::Pole& pole = M->pole;
				const CCVector3d f = glob(pole.foot);
				poleCols = QStringList{num(f.x, 3), num(f.y, 3), num(f.z, 3), num(pole.height, 2), pole.tilt > 0 ? num(pole.tilt, 3) : QString()};
				note = kindText(pole);
				poleTxt = QString::fromUtf8("%1, v. %2 m").arg(kindText(pole)).arg(pole.height, 0, 'f', 1);
				if (pole.tilt >= 0.05)
					poleTxt += QString::fromUtf8(", sklon %1 cm").arg(100 * pole.tilt, 0, 'f', 0);
				if (!known(pole.foot))
				{
					m_polesDone.push_back(pole.foot);
					const QString name = QString::fromUtf8("Stĺp pri podpere %1 – %2 (v. %3 m%4)")
					                         .arg(i + 1)
					                         .arg(kindText(pole))
					                         .arg(pole.height, 0, 'f', 2)
					                         .arg(pole.tilt >= 0.02 ? QString::fromUtf8(", sklon %1 cm").arg(100 * pole.tilt, 0, 'f', 1) : QString());
					addPoleLine(pole.foot, pole.top, name, &pole);
					if (pole.kind == v2::Pole::DOUBLE_ROUND)
					{
						m_polesDone.push_back(pole.foot2);
						addPoleLine(pole.foot2, {pole.foot2[0], pole.foot2[1], pole.top[2]}, name + QString::fromUtf8(" – druhý"), &pole);
					}
					++poles;
				}
			}
			else if (i > 0 && i + 1 < W.supports.size())
				note = QString::fromUtf8("stĺp sa nenašiel");
		}
		// the wire's ends without a mast are where the tracing stopped, not supports
		const bool end = (i == 0 || i + 1 == W.supports.size()) && poleCols.isEmpty();
		const QString place = end ? (i == 0 ? QString::fromUtf8("začiatok vodiča") : QString::fromUtf8("koniec vodiča")) : QString::fromUtf8("podpera %1").arg(i + 1);
		csvRow(place, at, hasH ? num(h, 2) : QString(), QString(), QString(), poleCols, QString(), QString(), note,
		       {place, hasH ? QString::number(h, 'f', 2) : QString(), QString(), QString(), poleTxt.isEmpty() ? note : poleTxt, QString()});
	}
	if (poleGroup)
		holder->addChild(poleGroup);
	for (size_t i = 0; measured && i < W.spans.size(); ++i)
	{
		const v2::WireSpan& S = W.spans[i];
		double h = 0;
		Vertex g;
		const bool hasH = src && m_wHeight->isChecked() && v2::heightAboveGround(*src, S.lowest, h, g);
		if (hasH)
			minH = std::min(minH, h);
		csvRow(QString::fromUtf8("pole %1 (najnižší bod)").arg(i + 1), S.lowest, hasH ? num(h, 2) : QString(), num(S.length, 2), num(S.sag, 3), {}, QString(), QString(),
		       QString(),
		       {QString::fromUtf8("   pole %1 – najnižší bod").arg(i + 1), hasH ? QString::number(h, 'f', 2) : QString(), QString::number(S.length, 'f', 1),
		        QString::number(S.sag, 'f', 3), QString(), QString()},
		       true);
	}
	// forks met on the way: a small X (layer KRIZENIE) and a row
	if (!m_cur.forks.empty())
	{
		auto* g = new ccHObject(QString::fromUtf8("Kríženia / rozdvojenia (%1)").arg(m_cur.forks.size()));
		g->setMetaData("SN_layer", "KRIZENIE");
		for (size_t i = 0; i < m_cur.forks.size(); ++i)
		{
			const auto& F = m_cur.forks[i];
			const QString kind = F.crossing ? QString::fromUtf8("kríženie") : QString::fromUtf8("rozdvojenie");
			const double r = 0.25;
			for (int d = 0; d < 2; ++d)
			{
				const double sx = d ? 1 : -1;
				if (ccPolyline* pl = makePolyline({{F.at[0] - r, F.at[1] - sx * r, F.at[2]}, {F.at[0] + r, F.at[1] + sx * r, F.at[2]}}, false,
				                                  QString::fromUtf8("%1 %2 (%3°)").arg(kind).arg(i + 1).arg(F.angle, 0, 'f', 1), ccColor::Rgba(255, 255, 0, 255), "KRIZENIE",
				                                  *m_cloud))
				{
					pl->setMetaData("SN_forkAngle", F.angle);
					pl->setMetaData("SN_forkCrossing", F.crossing);
					g->addChild(pl);
				}
			}
			csvRow(QString::fromUtf8("%1 %2").arg(kind).arg(i + 1), F.at, QString(), QString(), QString(), {}, QString(), QString(),
			       QString::fromUtf8("uhol %1°").arg(num(F.angle, 1)),
			       {QString::fromUtf8("%1 %2").arg(kind).arg(i + 1), QString(), QString(), QString(), QString(), QString::fromUtf8("uhol %1°").arg(F.angle, 0, 'f', 1)});
		}
		holder->addChild(g);
		txt << QString::fromUtf8("%1 kríž./rozdv.").arg(m_cur.forks.size());
	}
	// along the wire: CSV rows and the table
	std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) { return a.s < b.s; });
	QList<QStringList> table;
	std::vector<Vertex> tableAt;
	std::vector<char> tableSpan;
	for (const Row& r : rows)
	{
		m_wireRows << r.csv;
		if (!r.cells.isEmpty())
			table << r.cells, tableAt.push_back(r.at), tableSpan.push_back(r.span);
	}
	{
		QString sum = QString::fromUtf8("<b>%1 %2</b>: %3 m, %4 polí").arg(what).arg(m_counter).arg(R.length, 0, 'f', 1).arg(W.spans.size());
		if (minH < 1e299)
			sum += QString::fromUtf8(", najnižšie <b>%1 m</b> nad terénom").arg(minH, 0, 'f', 2);
		if (!masts.empty())
			sum += QString::fromUtf8(", %1 stĺpov / brán").arg(masts.size());
		if (m_wSummary && measured)
			m_wSummary->setText(sum);
	}
	if (measured)
	{
		m_wTableSpan = tableSpan;
		fillWireTable(table, tableAt);
		m_wTableSpan.clear();
	}
	if (minH < 1e299)
	{
		txt << QString::fromUtf8("najnižšie %1 m nad terénom").arg(minH, 0, 'f', 2);
		holder->setMetaData("SN_wireMinHeight", minH);
	}
	if (poles)
		txt << QString::fromUtf8("%1 nových stĺpov / portálov").arg(poles);
	if (!m_cur.extraTxt.isEmpty())
		txt << m_cur.extraTxt;
	QApplication::restoreOverrideCursor();
	report = txt.join(", ") + QString::fromUtf8("");
	return holder;
}

void TraceV2Tool::exportWireCsv(QString path)
{
	if (m_wireRows.isEmpty())
	{
		setInfo(QString::fromUtf8("Zatiaľ nie je uložený žiadny vodič."));
		return;
	}
	if (path.isEmpty())
	{
		QSettings st;
		const QString dir = st.value("qSlamTraceV2Wire/csvDir", QDir::homePath()).toString();
		path = QFileDialog::getSaveFileName(this, QString::fromUtf8("Merania vedenia"), dir + "/vedenie.csv", "CSV (*.csv)");
		if (path.isEmpty())
			return;
		st.setValue("qSlamTraceV2Wire/csvDir", QFileInfo(path).absolutePath());
	}
	QFile f(path);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Súbor sa nedá zapísať</font>: %1").arg(path));
		return;
	}
	QTextStream ts(&f);
	ts << QString::fromUtf8("\xEF\xBB\xBF"); // BOM: Excel opens UTF-8
	ts << QString::fromUtf8("vodič;vrstva;bod;staničenie;X;Y;Z;výška nad terénom;dĺžka poľa;previs;stĺp X;stĺp Y;stĺp päta Z;stĺp výška;stĺp sklon;dĺžka vešiaka;sklon vešiaka °;typ / poznámka\n");
	for (const QString& r : m_wireRows)
		ts << r << "\n";
	setInfo(QString::fromUtf8("Merania uložené: %1 (%2 riadkov).").arg(path).arg(m_wireRows.size()));
}

// ------------------------------------------------------------------------------------- stage C: editing

std::vector<std::pair<size_t, size_t>> TraceV2Tool::doubts() const
{
	if (!m_cur.active)
		return {};
	return v2::doubtStretches(stations(), m_cur.profile ? std::min(m_conf->value(), 0.45) : m_conf->value());
}

void TraceV2Tool::afterEdit(const QString& msg)
{
	auto& st = stRef();
	m_cur.seedIdx = std::clamp(m_cur.seedIdx, 0, std::max(0, int(st.size()) - 1));
	if (m_sel >= int(st.size()))
		m_sel = int(st.size()) - 1;
	rebuildCur();
	updateExtras();
	showPreview();
	setInfo(summary() + (msg.isEmpty() ? QString() : "<br>" + msg) + "<br>" + modeHint());
}

void TraceV2Tool::zoomTo(size_t a, size_t b)
{
	const auto& st = stations();
	if (!m_associatedWin || st.empty())
		return;
	a = std::min(a, st.size() - 1), b = std::min(b, st.size() - 1);
	CCVector3 lo(1e30f, 1e30f, 1e30f), hi(-1e30f, -1e30f, -1e30f);
	for (size_t k = a; k <= b; ++k)
		for (int c = 0; c < 3; ++c)
		{
			lo.u[c] = std::min(lo.u[c], float(st[k].pos[size_t(c)]));
			hi.u[c] = std::max(hi.u[c], float(st[k].pos[size_t(c)]));
		}
	const float m = 1.5f; // the stretch with its surroundings
	ccBBox box(CCVector3(lo.x - m, lo.y - m, lo.z - 0.5f), CCVector3(hi.x + m, hi.y + m, hi.z + 0.5f), true);
	m_associatedWin->updateConstellationCenterAndZoom(&box);
}

void TraceV2Tool::selectVertex(int k, bool zoom)
{
	const auto& st = stations();
	if (!m_cur.active || k < 0 || k >= int(st.size()))
		return;
	m_sel = k;
	if (m_cur.profile && !m_cur.prof.followed.empty())
		m_selVi = int(m_cur.prof.followed[0]);
	if (zoom)
		zoomTo(size_t(k), size_t(k));
	showPreview();
	const v2::Station& s = st[size_t(k)];
	setInfo(summary() + QString::fromUtf8("<br>Vrchol %1 / %2%3%4, zhoda %5")
	                        .arg(k + 1)
	                        .arg(st.size())
	                        .arg(s.manual ? QString::fromUtf8(" (ručný)") : QString())
	                        .arg(s.bridged ? QString::fromUtf8(" (za medzerou)") : QString())
	                        .arg(s.manual ? QString::fromUtf8("–") : QString::number(double(s.conf), 'f', 2)) +
	        "<br>" + modeHint());
}

void TraceV2Tool::editClick(const Vertex& P)
{
	auto& st = stRef();
	if (st.empty())
		return;
	if (m_sel < 0)
	{
		double best = 1e300;
		int vi = -1;
		const int kk = nearestStation(P, best, &vi);
		const size_t k = size_t(std::max(0, kk));
		m_selVi = vi;
		if (kk < 0 || best > 0.5)
		{
			setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Pri kliku nie je vrchol línie</font> (do 50 cm).<br>") + modeHint());
			return;
		}
		selectVertex(int(k));
		m_selVi = vi;
		return;
	}
	pushUndo();
	const size_t k = size_t(m_sel);
	// a profile: the picked vertex of its cross-section goes to the click (the whole section moves)
	Vertex from = st[k].pos;
	if (m_cur.profile && m_selVi >= 0 && k < m_cur.prof.section.size() && size_t(m_selVi) < m_cur.prof.section[k].size())
		from = m_cur.prof.section[k][size_t(m_selVi)];
	const double d = vdist(P, from);
	v2::moveVertex(st, k, vadd(st[k].pos, vsub(P, from)), 0.3);
	m_sel = -1;
	afterEdit(QString::fromUtf8("Vrchol %1 presunutý o %2 cm. Backspace = vrátiť.").arg(k + 1).arg(100.0 * d, 0, 'f', 1));
}

void TraceV2Tool::deleteSelected()
{
	auto& st = stRef();
	if (!m_cur.active || m_sel < 0 || m_sel >= int(st.size()))
		return;
	if (st.size() <= 2)
	{
		setInfo(summary() + QString::fromUtf8("<br>Línia musí mať aspoň 2 vrcholy (Esc = zahodiť celú)."));
		return;
	}
	pushUndo();
	const int k = m_sel;
	v2::deleteVertex(st, size_t(k));
	if (k < m_cur.seedIdx)
		--m_cur.seedIdx;
	m_sel = std::min(k, int(st.size()) - 1);
	afterEdit(QString::fromUtf8("Vrchol %1 zmazaný.").arg(k + 1));
}

void TraceV2Tool::splitSelected()
{
	auto& st = stRef();
	if (!m_cur.active || m_sel < 0)
		return;
	pushUndo();
	const int k = m_sel;
	if (!v2::splitAt(st, size_t(k)))
	{
		m_undo.pop_back();
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Tu sa nedá rozdeliť</font> – vyber vrchol vnútri kusu (nie koniec).<br>") + modeHint());
		return;
	}
	if (k < m_cur.seedIdx)
		++m_cur.seedIdx;
	m_sel = -1;
	afterEdit(QString::fromUtf8("Línia rozdelená vo vrchole %1 – uloží sa ako %2 samostatné kusy.").arg(k + 1).arg(st.back().piece + 1));
}

void TraceV2Tool::deleteSelectedPiece()
{
	auto& st = stRef();
	if (!m_cur.active || m_sel < 0 || m_sel >= int(st.size()))
		return;
	int pieces = 0;
	for (const auto& s : st)
		pieces = std::max(pieces, s.piece + 1);
	if (pieces < 2)
	{
		setInfo(summary() + QString::fromUtf8("<br>Línia má jediný kus – najprv ju rozdeľ (S), alebo Esc = zahodiť celú.<br>") + modeHint());
		return;
	}
	pushUndo();
	const int piece = st[size_t(m_sel)].piece;
	int before = 0;
	for (int j = 0; j < m_cur.seedIdx && j < int(st.size()); ++j)
		before += st[size_t(j)].piece == piece ? 1 : 0;
	v2::deletePiece(st, size_t(m_sel));
	m_cur.seedIdx -= before;
	m_sel = -1;
	afterEdit(QString::fromUtf8("Kus %1 zmazaný.").arg(piece + 1));
}

void TraceV2Tool::nextDoubt()
{
	const auto d = doubts();
	if (d.empty())
	{
		setInfo(summary() + QString::fromUtf8("<br>Žiadne neisté úseky.<br>") + modeHint());
		return;
	}
	// the first stretch after the selected vertex (round)
	size_t i = 0;
	if (m_sel >= 0)
	{
		i = d.size();
		for (size_t j = 0; j < d.size(); ++j)
			if (int(d[j].first) > m_sel)
			{
				i = j;
				break;
			}
		if (i == d.size())
			i = 0;
	}
	m_sel = int(d[i].first);
	zoomTo(d[i].first, d[i].second);
	showPreview();
	const auto& st = stations();
	double len = 0;
	bool gap = false;
	for (size_t k = d[i].first + 1; k <= d[i].second; ++k)
		len += vdist(st[k].pos, st[k - 1].pos), gap = gap || st[k].bridged;
	setInfo(summary() + QString::fromUtf8("<br><b>Neistý úsek %1 / %2</b>: vrcholy %3–%4, %5 m%6.<br>"
	                                      "<b>V</b> = v poriadku, oprava: klik na správne miesto (Auto), presun vrcholu (Úpravy), <b>N</b> = ďalší.")
	                            .arg(i + 1)
	                            .arg(d.size())
	                            .arg(d[i].first + 1)
	                            .arg(d[i].second + 1)
	                            .arg(len, 0, 'f', 2)
	                            .arg(gap ? QString::fromUtf8(", premostená medzera") : QString()));
}

void TraceV2Tool::acceptDoubt()
{
	const auto d = doubts();
	auto& st = stRef();
	if (d.empty() || m_sel < 0)
		return;
	for (const auto& r : d)
		if (int(r.first) <= m_sel && m_sel <= int(r.second))
		{
			pushUndo();
			for (size_t k = r.first; k <= r.second; ++k)
				st[k].reviewed = true;
			m_sel = int(r.second);
			const size_t left = d.size() - 1;
			afterEdit(QString::fromUtf8("Úsek označený ako v poriadku. Zostáva %1 neistých%2.").arg(left).arg(left ? QString::fromUtf8(" (N = ďalší)") : QString()));
			return;
		}
}

void TraceV2Tool::showCorners()
{
	if (!m_cur.active || stations().size() < 2)
		return;
	edgecore::PointSource* src = source();
	if (!src)
		return;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	m_corners = m_cur.profile ? v2::profileCornerOptions(*src, m_cur.prof, m_activeFront, params(), m_tol->value())
	            : m_cur.wire  ? v2::wireCornerOptions(*src, m_cur.wtpl, m_cur.line.st, m_activeFront, wireParams())
	                          : v2::cornerOptions(*src, m_cur.tpl, m_cur.line.st, m_activeFront, params());
	QApplication::restoreOverrideCursor();
	showPreview();
	if (m_corners.empty())
	{
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Za rohom sa pri %1 konci pokračovanie nenašlo</font> – klikni za roh na líniu, "
		                                      "alebo pokračuj ručne (Manuál).")
		                        .arg(m_activeFront ? QString::fromUtf8("prednom") : QString::fromUtf8("zadnom")));
		return;
	}
	setInfo(summary() + QString::fromUtf8("<br><b>Za rohom.</b> Ktorým smerom ďalej?"));
}

void TraceV2Tool::takeCornerOption(int i)
{
	if (i < 0 || i >= int(m_corners.size()) || !m_cur.active)
		return;
	edgecore::PointSource* src = source();
	if (!src)
		return;
	const v2::CornerOption o = m_corners[size_t(i)];
	m_corners.clear();
	v2::Params p = params();
	pushUndo();
	auto& st = stRef();
	const size_t before = st.size();
	std::string why;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const bool ok = m_cur.profile ? v2::takeProfileCorner(*src, m_cur.prof, m_activeFront, o, p, m_tol->value(), why)
	                : m_cur.wire  ? v2::takeWireCorner(*src, m_cur.wtpl, st, m_activeFront, o, wireParams(), why)
	                              : v2::takeCorner(*src, m_cur.tpl, st, m_activeFront, o, p, why);
	QApplication::restoreOverrideCursor();
	if (!ok)
	{
		m_undo.pop_back();
		showPreview();
		setInfo(summary() + QString::fromUtf8("<br><font color='#c03030'>Za roh sa nedá: %1</font>").arg(whyText(why)));
		return;
	}
	if (!m_activeFront)
		m_cur.seedIdx += int(st.size() - before);
	if (p.smooth && !m_cur.profile)
		v2::smoothStations(st);
	(m_activeFront ? (m_cur.profile ? m_cur.prof.stopFront : m_cur.line.stopFront) : (m_cur.profile ? m_cur.prof.stopBack : m_cur.line.stopBack)) = why;
	afterEdit(QString::fromUtf8("Pokračované za rohom (%1 %2°). Backspace = vrátiť.")
	              .arg(o.turnDeg > 0 ? QString::fromUtf8("vľavo") : QString::fromUtf8("vpravo"))
	              .arg(std::fabs(o.turnDeg), 0, 'f', 0));
}

void TraceV2Tool::saveProfile(const QString& forcedName)
{
	if (!m_cur.active || !m_cur.profile || m_cur.prof.used.v.size() < 2)
		return;
	QString name = forcedName;
	if (name.isEmpty())
	{
		bool ok = false;
		const QString def = m_cur.fromSection ? QString::fromUtf8("Profil z rezu") : m_cur.profileName;
		name = QInputDialog::getText(this, QString::fromUtf8("Uložiť profil"),
		                             QString::fromUtf8("Názov profilu v knižnici (spoločná s pôvodnou vektorizáciou):"), QLineEdit::Normal, def, &ok)
		           .trimmed();
		if (!ok || name.isEmpty())
			return;
		if (ProfileEditor::libraryNames().contains(name) &&
		    QMessageBox::question(this, QString::fromUtf8("Uložiť profil"), QString::fromUtf8("Profil „%1“ už v knižnici je. Prepísať?").arg(name)) != QMessageBox::Yes)
			return;
	}
	edgecore::VecProfile P = m_cur.prof.used;
	P.name = name.toStdString();
	P.unseen.clear(), P.expect = 1; // (learned for this one object)
	ProfileEditor::librarySave(name, P);
	fillProfiles("own:" + name);
	m_cur.profileName = name;
	setInfo(summary() + QString::fromUtf8("<br>Profil <b>%1</b> uložený do knižnice (%2 vrcholov, %3 sledovaných). Nabudúce: Sledovať = "
	                                      "<b>Celý prvok</b> → „%1“ a stačia 2 hrubé kliky pozdĺž objektu.")
	                            .arg(name)
	                            .arg(P.v.size())
	                            .arg(P.followed().size()));
}

bool TraceV2Tool::pickSeedInSections(Vertex& a, Vertex& b, SeedProfile* sp)
{
	edgecore::PointSource* src = source();
	if (!src)
		return false;
	Vertex d = vsub(b, a);
	d[2] = 0;
	const double n = std::hypot(d[0], d[1]);
	if (n < 1e-6)
		return false;
	const Vertex dir = {d[0] / n, d[1] / n, 0};
	const double half = std::max(0.6, 2.0 * m_half->value());
	const std::vector<edgecore::SectionPt> S[2] = {edgecore::sectionPoints(*src, a, dir, half, 0.03), edgecore::sectionPoints(*src, b, dir, half, 0.03)};
	const bool multiOk = sp && m_kind != K_MARKING;
	QDialog dlg(this);
	dlg.setWindowTitle(QString::fromUtf8("Seed v reze – klikni sledované body"));
	dlg.resize(1200, 600);
	auto* v = new QVBoxLayout(&dlg);
	auto* opts = new QHBoxLayout;
	opts->addWidget(new QLabel(QString::fromUtf8("Farba bodov:")));
	auto* colorBy = new QComboBox;
	colorBy->addItem(QString::fromUtf8("výška"));
	colorBy->addItem(QString::fromUtf8("intenzita"));
	colorBy->addItem(QString::fromUtf8("RGB"));
	colorBy->setCurrentIndex(m_kind == K_MARKING ? 1 : 0);
	opts->addWidget(colorBy);
	auto* snapCorner = new QCheckBox(QString::fromUtf8("Prichytiť na roh (päta, hrana)"));
	snapCorner->setChecked(m_kind != K_MARKING);
	opts->addWidget(snapCorner);
	opts->addStretch();
	v->addLayout(opts);
	auto* row = new QHBoxLayout;
	ProfileView* views[2];
	QLabel* caps[2];
	// left: one or more points; right: the same point (one) or the object found there (more)
	std::vector<std::array<double, 2>> left;
	bool pickedR = false;
	std::array<double, 2> pickR{0, 0};
	edgecore::VecProfile prof;
	std::array<double, 2> origin{0, 0};
	bool profOk = false;
	std::string profWhy;
	edgecore::VecFit fitR;
	bool fitOk = false;
	auto fill = [&](int k) {
		std::vector<ProfileView::Pt> vp;
		vp.reserve(S[k].size());
		float lo = 1e30f, hi = -1e30f;
		for (const auto& q : S[k])
		{
			const float val = colorBy->currentIndex() == 1 ? q.i : q.b;
			lo = std::min(lo, val), hi = std::max(hi, val);
		}
		for (const auto& q : S[k])
		{
			unsigned c;
			if (colorBy->currentIndex() == 2)
				c = (unsigned(q.r) << 16) | (unsigned(q.g) << 8) | unsigned(q.b2);
			else
			{
				const float val = colorBy->currentIndex() == 1 ? q.i : q.b;
				const double t = hi > lo ? std::clamp(double(val - lo) / double(hi - lo), 0.0, 1.0) : 0.5;
				if (colorBy->currentIndex() == 1)
				{
					const int g = int(40 + 215 * t);
					c = (unsigned(g) << 16) | (unsigned(g) << 8) | unsigned(g);
				}
				else
				{
					const double r = std::clamp(1.5 - std::fabs(4 * t - 3), 0.0, 1.0), gg = std::clamp(1.5 - std::fabs(4 * t - 2), 0.0, 1.0),
					             bb = std::clamp(1.5 - std::fabs(4 * t - 1), 0.0, 1.0);
					c = (unsigned(r * 255) << 16) | (unsigned(gg * 255) << 8) | unsigned(bb * 255);
				}
			}
			vp.push_back({q.a, q.b, c});
		}
		views[k]->setPoints(std::move(vp), false);
	};
	auto snap = [&](int k, double u, double w) {
		QPointF q(u, w);
		std::array<double, 2> c{};
		if (snapCorner->isChecked() && edgecore::sectionCornerFit(S[k], u, w, 0.06, c))
			q = QPointF(c[0], c[1]);
		else
			views[k]->nearestPoint(u, w, 8.0, q);
		return std::array<double, 2>{q.x(), q.y()};
	};
	auto placed = [&]() {
		std::vector<QPointF> L;
		for (const auto& q : edgecore::vecApply(prof, fitR))
			L.push_back(QPointF(q[0], q[1]));
		return L;
	};
	auto refresh = [&]() {
		views[0]->markers.clear();
		for (const auto& q : left)
			views[0]->markers.push_back(QPointF(q[0], q[1]));
		views[0]->polylines.clear();
		views[1]->polylines.clear();
		views[1]->markers.clear();
		if (left.size() >= 2)
		{
			profOk = v2::profileFromSection(S[0], left, prof, origin, profWhy);
			if (profOk)
			{
				std::vector<QPointF> L;
				for (const auto& q : prof.v)
					L.push_back(QPointF(q.x + origin[0], q.y + origin[1]));
				views[0]->polylines.push_back(L);
				caps[0]->setText(QString::fromUtf8("<b>Rez pri 1. kliku</b> – %1 bodov → objekt (%2 vrcholov); pravý klik = odobrať bod").arg(left.size()).arg(prof.v.size()));
				if (!fitOk)
				{
					fitR = edgecore::fitVecProfile(S[1], prof, edgecore::VecFit{}, 0.3, 0.3, 0.015, true);
					fitOk = fitR.ok && fitR.coverage >= 0.4;
				}
				if (fitOk)
				{
					const auto L2 = placed();
					views[1]->polylines.push_back(L2);
					for (size_t f : prof.followed())
						views[1]->markers.push_back(L2[f]);
					caps[1]->setText(QString::fromUtf8("<b>Rez pri 2. kliku</b> – objekt nájdený (%1 % bodov na ňom); klik = posuň ho").arg(fitR.coverage * 100, 0, 'f', 0));
				}
				else
					caps[1]->setText(QString::fromUtf8("<b>Rez pri 2. kliku</b> – <font color='#c03030'>objekt sa tu nenašiel</font>; klikni, kde je prvý bod"));
			}
			else
			{
				caps[0]->setText(QString::fromUtf8("<b>Rez pri 1. kliku</b> – <font color='#c03030'>%1</font>")
				                     .arg(profWhy == "flat" ? QString::fromUtf8("rez medzi bodmi je rovný – nie je čoho sa držať (značenie: po jednom bode)")
				                                            : QString::fromUtf8("body sa nedajú spojiť po obryse rezu")));
				caps[1]->setText(QString::fromUtf8("<b>Rez pri 2. kliku</b>"));
			}
		}
		else
		{
			profOk = false;
			caps[0]->setText(left.empty() ? QString::fromUtf8("<b>Rez pri 1. kliku</b> – klikni sledovaný bod%1").arg(multiOk ? QString::fromUtf8(" (aj viac)") : QString())
			                              : QString::fromUtf8("<b>Rez pri 1. kliku</b> – bod %1 / %2 cm%3")
			                                    .arg(left[0][0] * 100, 0, 'f', 1)
			                                    .arg(left[0][1] * 100, 0, 'f', 1)
			                                    .arg(multiOk ? QString::fromUtf8(" (ďalší bod = viac línií naraz)") : QString()));
			if (pickedR)
			{
				views[1]->markers = {QPointF(pickR[0], pickR[1])};
				caps[1]->setText(QString::fromUtf8("<b>Rez pri 2. kliku</b> – bod %1 / %2 cm").arg(pickR[0] * 100, 0, 'f', 1).arg(pickR[1] * 100, 0, 'f', 1));
			}
			else
				caps[1]->setText(QString::fromUtf8("<b>Rez pri 2. kliku</b> – klikni ten istý bod"));
		}
		views[0]->update();
		views[1]->update();
	};
	for (int k = 0; k < 2; ++k)
	{
		auto* col = new QVBoxLayout;
		caps[k] = new QLabel;
		col->addWidget(caps[k]);
		views[k] = new ProfileView;
		views[k]->setMinimumSize(420, 380);
		col->addWidget(views[k], 1);
		row->addLayout(col, 1);
	}
	v->addLayout(row, 1);
	for (int k = 0; k < 2; ++k)
	{
		fill(k);
		views[k]->fit();
		views[k]->hud = QString::fromUtf8("vľavo / vpravo naprieč líniou, hore = výška; koliesko = zoom, ťahanie = posun");
	}
	views[0]->onClick = [&](double u, double w, Qt::MouseButton btn, Qt::KeyboardModifiers) {
		if (btn == Qt::RightButton)
		{
			// the nearest point away
			size_t best = left.size();
			double bd = 0.05;
			for (size_t k = 0; k < left.size(); ++k)
			{
				const double dd = std::hypot(left[k][0] - u, left[k][1] - w);
				if (dd < bd)
					bd = dd, best = k;
			}
			if (best < left.size())
				left.erase(left.begin() + std::ptrdiff_t(best));
		}
		else if (btn == Qt::LeftButton)
		{
			const auto q = snap(0, u, w);
			if (!multiOk)
				left.clear();
			left.push_back(q);
		}
		fitOk = false;
		refresh();
	};
	views[1]->onClick = [&](double u, double w, Qt::MouseButton btn, Qt::KeyboardModifiers) {
		if (btn != Qt::LeftButton)
			return;
		const auto q = snap(1, u, w);
		if (left.size() >= 2 && profOk)
		{
			if (!fitOk)
			{
				// not found: the first point of the object goes to the click
				fitR = edgecore::VecFit{};
				fitR.ok = true;
				fitR.da = q[0], fitR.db = q[1];
				fitOk = true;
			}
			else
			{
				// the nearest picked point of the object goes to the click (the whole object moves)
				const auto L = edgecore::vecApply(prof, fitR);
				size_t best = 0;
				double bd = 1e300;
				for (size_t f : prof.followed())
				{
					const double dd = std::hypot(L[f][0] - u, L[f][1] - w);
					if (dd < bd)
						bd = dd, best = f;
				}
				fitR.da += q[0] - L[best][0];
				fitR.db += q[1] - L[best][1];
			}
		}
		else
			pickR = q, pickedR = true;
		refresh();
	};
	connect(colorBy, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) {
		for (int k = 0; k < 2; ++k)
			fill(k), views[k]->update();
	});
	auto* help = new QLabel(multiOk ? QString::fromUtf8("Oba rezy sú kolmé na smer 1. → 2. klik, pohľad v smere sledovania. <b>Vľavo</b> klikni sledovaný bod "
	                                                    "(päta, hrana, vrch…); <b>viac bodov</b> = sledujú sa spolu ako jeden objekt (obrys rezu medzi nimi), "
	                                                    "výsledok je línia za každý bod; pravý klik = odobrať bod. <b>Vpravo</b>: pri jednom bode klikni ten istý "
	                                                    "bod (inak sa vezme poloha zľava), pri viacerých sa objekt nájde sám – klikom ho posunieš.")
	                                  : QString::fromUtf8("Oba rezy sú kolmé na smer 1. → 2. klik, pohľad v smere sledovania. Ak bod v jednom reze nevyberieš, "
	                                                      "použije sa rovnaká poloha ako v druhom."));
	help->setWordWrap(true);
	v->addWidget(help);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	bb->button(QDialogButtonBox::Ok)->setText(QString::fromUtf8("Sledovať"));
	bb->button(QDialogButtonBox::Cancel)->setText(QString::fromUtf8("Zrušiť"));
	auto tryAccept = [&]() {
		if (left.size() >= 2 && (!profOk || !fitOk))
		{
			QApplication::beep();
			return;
		}
		dlg.accept();
	};
	connect(bb, &QDialogButtonBox::accepted, &dlg, tryAccept);
	connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	refresh();
	// GUI test: picks given as "u,v|u,v;u,v" (cm; left points | ...; the right point) instead of clicks
	if (const char* tp = std::getenv("SLAMKIT_TRACEV2_TEST_SEEDPICK"))
	{
		const QStringList parts = QString(tp).split(';');
		for (int k = 0; k < 2 && k < parts.size(); ++k)
			for (const QString& one : parts[k].split('|', Qt::SkipEmptyParts))
			{
				const QStringList uv = one.split(',');
				if (uv.size() == 2)
					views[k]->onClick(uv[0].toDouble() / 100.0, uv[1].toDouble() / 100.0, Qt::LeftButton, Qt::NoModifier);
			}
		QTimer::singleShot(std::getenv("SLAMKIT_TRACEV2_TEST_SEEDWAIT") ? atoi(std::getenv("SLAMKIT_TRACEV2_TEST_SEEDWAIT")) : 1500, &dlg, tryAccept);
	}
	if (dlg.exec() != QDialog::Accepted || (left.empty() && !pickedR))
		return false;
	Vertex h, up;
	edgecore::sectionFrame(dir, h, up);
	auto at = [&](const Vertex& c, const std::array<double, 2>& q) {
		return Vertex{c[0] + h[0] * q[0] + up[0] * q[1], c[1] + h[1] * q[0] + up[1] * q[1], c[2] + h[2] * q[0] + up[2] * q[1]};
	};
	if (left.size() >= 2 && sp)
	{
		sp->on = true;
		sp->P = prof;
		sp->oa = at(a, origin);
		sp->ob = at(b, {fitR.da, fitR.db});
		return true;
	}
	std::array<double, 2> p0 = left.empty() ? pickR : left[0];
	std::array<double, 2> p1 = pickedR ? pickR : p0;
	a = at(a, p0);
	b = at(b, p1);
	return true;
}

const std::vector<v2::Station>& TraceV2Tool::stations() const
{
	return m_cur.profile ? m_cur.prof.st : m_cur.line.st;
}

std::vector<v2::Station>& TraceV2Tool::stRef()
{
	return m_cur.profile ? m_cur.prof.st : m_cur.line.st;
}

void TraceV2Tool::rebuildCur()
{
	if (m_cur.profile)
		v2::rebuildProfile(m_cur.prof);
	else
		refreshLine(m_cur.line);
}

Vertex TraceV2Tool::markPos(size_t k) const
{
	// a profile: its first followed vertex (the origin may be off the object)
	if (m_cur.profile && k < m_cur.prof.section.size() && !m_cur.prof.followed.empty() && m_cur.prof.followed[0] < m_cur.prof.section[k].size())
		return m_cur.prof.section[k][m_cur.prof.followed[0]];
	const auto& st = stations();
	return k < st.size() ? st[k].pos : Vertex{0, 0, 0};
}

int TraceV2Tool::nearestStation(const Vertex& P, double& dist, int* vertex) const
{
	// in plan; a profile: any vertex of its cross-sections
	const auto& st = stations();
	int best = -1;
	dist = 1e300;
	for (size_t k = 0; k < st.size(); ++k)
	{
		if (m_cur.profile && k < m_cur.prof.section.size())
		{
			const auto& sec = m_cur.prof.section[k];
			for (size_t vi = 0; vi < sec.size(); ++vi)
			{
				const double d = std::hypot(sec[vi][0] - P[0], sec[vi][1] - P[1]) + 0.3 * std::fabs(sec[vi][2] - P[2]);
				if (d < dist)
				{
					dist = d, best = int(k);
					if (vertex)
						*vertex = int(vi);
				}
			}
		}
		else
		{
			const double d = std::hypot(st[k].pos[0] - P[0], st[k].pos[1] - P[1]);
			if (d < dist)
				dist = d, best = int(k);
		}
	}
	return best;
}

Vertex TraceV2Tool::originAt(const Vertex& click) const
{
	// a click on a profile's vertex -> where the profile origin is then (the offset of that vertex at the
	// nearest station)
	if (!m_cur.profile)
		return click;
	double d;
	int vi = -1;
	const int k = nearestStation(click, d, &vi);
	if (k < 0 || vi < 0)
		return click;
	const auto& sec = m_cur.prof.section[size_t(k)];
	Vertex q = sec[size_t(vi)];
	if (vdist(q, click) > 0.12)
	{
		// between two far vertices (the face of a barrier): the nearest point of the outline
		const auto& U = m_cur.prof.used;
		double best = vdist(q, click);
		for (size_t j = 0; j < U.segments() && j < sec.size(); ++j)
		{
			if (U.segGap(j))
				continue;
			const Vertex &a = sec[j], &b = sec[(j + 1) % sec.size()], ab = vsub(b, a), ac = vsub(click, a);
			const double l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
			const double t = l2 > 0 ? std::clamp((ab[0] * ac[0] + ab[1] * ac[1] + ab[2] * ac[2]) / l2, 0.0, 1.0) : 0.0;
			const Vertex c{a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]};
			if (vdist(c, click) < best)
				best = vdist(c, click), q = c;
		}
	}
	const Vertex& o = m_cur.prof.st[size_t(k)].pos;
	return {click[0] + o[0] - q[0], click[1] + o[1] - q[1], click[2] + o[2] - q[2]};
}

void TraceV2Tool::discard()
{
	m_sel = -1;
	m_corners.clear();
	m_cur = Current();
	m_undo.clear();
	m_stage = 0;
	showPreview();
}

bool TraceV2Tool::undo()
{
	m_sel = -1;
	m_corners.clear();
	if (!m_undo.empty())
	{
		m_cur = m_undo.back();
		m_undo.pop_back();
		showPreview();
		setInfo(summary() + QString::fromUtf8("<br>Vrátené posledné pokračovanie."));
		return true;
	}
	if (m_cur.active || m_stage == 1)
	{
		discard();
		setInfo(QString::fromUtf8("Zahodené. ") + startHint());
		return true;
	}
	// the last stored result
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	while (root && !m_done.empty())
	{
		const Done D = m_done.back();
		m_done.pop_back();
		QStringList names;
		for (unsigned id : D.ids)
			if (ccHObject* o = root->find(id))
			{
				names << o->getName();
				m_app->removeFromDB(o);
			}
		// its masts and measurements go with it (the same wire saved again finds them again)
		m_polesDone.resize(std::min(m_polesDone.size(), D.poles));
		while (m_wireRows.size() > D.rows)
			m_wireRows.removeLast();
		if (names.isEmpty())
			continue;
		setInfo(names.size() == 1 ? QString::fromUtf8("Odstránené: %1").arg(names.front()) : QString::fromUtf8("Odstránené: %1 vodičov uložených naraz").arg(names.size()));
		return true;
	}
	return false;
}

// ------------------------------------------------------------------------------------------- results

void TraceV2Tool::commit()
{
	if (!m_cur.active || !m_cloud || !m_app)
		return;
	const auto& st = stations();
	if (st.size() < 2)
		return;
	if (!m_cur.profile)
	{
		// uncertain stretches left unchecked: kept with the result (to be looked at later)
		const size_t nd = doubts().size();
		if (nd)
			m_cur.extraMeta["SN_uncertain"] = int(nd);
		else
			m_cur.extraMeta.remove("SN_uncertain");
	}
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	const bool groupNew = !group;
	if (groupNew)
	{
		group = new ccHObject(QString::fromUtf8("SLAM – %1").arg(m_cloud->getName()));
		group->setMetaData("SN_results", true);
		m_groupID = group->getUniqueID();
	}
	++m_counter;
	const size_t polesBefore = m_polesDone.size();
	const int rowsBefore = int(m_wireRows.size());
	const double tol = m_simplify->value();
	auto simplify = [this, tol](const std::vector<Vertex>& L) { return m_align->currentIndex() > 0 ? edgecore::simplifyPolyline(L, tol) : L; };
	m_outVerts = 0;
	size_t nStations = 0;
	QString layer, wireReport;
	ccHObject* holder = nullptr;
	const double len = m_cur.profile ? m_cur.prof.length : m_cur.line.length;
	if (m_cur.profile)
	{
		const v2::ProfileResult& R = m_cur.prof;
		// points from the section are lines (one per point); a library profile is an object
		layer = m_cur.fromSection ? "LINIE" : "PROFILY";
		holder = new ccHObject(m_cur.fromSection ? QString::fromUtf8("Línie z rezu V2 %1  (%2 m)").arg(m_counter).arg(len, 0, 'f', 2)
		                                         : QString::fromUtf8("Profil V2 %1  %2  (%3 m)").arg(m_counter).arg(m_cur.profileName).arg(len, 0, 'f', 2));
		holder->setMetaData("SN_layer", layer);
		{
			const size_t nd = doubts().size();
			if (nd)
				holder->setMetaData("SN_uncertain", int(nd));
		}
		const int out = m_cur.fromSection ? 0 : m_profileOut->currentIndex();
		std::vector<size_t> verts;
		if (out == 0)
			verts = R.followed;
		else
			for (size_t k = 0; k < R.used.v.size(); ++k)
				verts.push_back(k);
		static const ccColor::Rgba cols[] = {ccColor::Rgba(255, 120, 0, 255), ccColor::Rgba(0, 200, 255, 255), ccColor::Rgba(255, 0, 200, 255),
		                                     ccColor::Rgba(120, 255, 0, 255)};
		// the name of the line of a vertex: what it is where the profile says so
		auto nameOf = [&R](size_t vi) {
			const auto& pv = R.used.v[vi];
			QString n = QString::fromStdString(pv.name);
			if (n.isEmpty())
				return QString::fromUtf8("Vrchol %1 (%2 / %3 cm)").arg(vi + 1).arg(pv.x * 100, 0, 'f', 1).arg(pv.y * 100, 0, 'f', 1);
			n[0] = n[0].toUpper();
			return R.used.vertexUnseen(vi) ? n + QString::fromUtf8(" (dopočítané z tvaru)") : n;
		};
		// one polyline per vertex and piece
		for (size_t f = 0; f < verts.size(); ++f)
		{
			const size_t vi = verts[f];
			std::vector<Vertex> L;
			for (size_t k = 0; k < R.st.size(); ++k)
			{
				if (k && R.st[k].piece != R.st[k - 1].piece)
				{
					if (ccPolyline* pl = outputPolyline(L, false, nameOf(vi), QColor(cols[f % 4].r, cols[f % 4].g, cols[f % 4].b), layer))
						holder->addChild(pl);
					L.clear();
				}
				if (vi < R.section[k].size())
					L.push_back(R.section[k][vi]);
			}
			if (ccPolyline* pl = outputPolyline(L, false, nameOf(vi), QColor(cols[f % 4].r, cols[f % 4].g, cols[f % 4].b), layer))
				holder->addChild(pl);
		}
		if (out == 2 && R.section.size() >= 2)
		{
			// the surface along the profile: quads between neighbouring stations of one piece
			const size_t nv = R.used.v.size();
			auto* vert = new ccPointCloud("vertices");
			vert->reserve(unsigned(R.section.size() * nv));
			for (const auto& sec : R.section)
				for (const Vertex& q : sec)
					vert->addPoint(CCVector3(PointCoordinateType(q[0]), PointCoordinateType(q[1]), PointCoordinateType(q[2])));
			vert->copyGlobalShiftAndScale(*m_cloud);
			vert->setEnabled(false);
			auto* mesh = new ccMesh(vert);
			const size_t segs = R.used.closed ? nv : nv - 1;
			mesh->reserve(2 * segs * (R.section.size() - 1));
			for (size_t k = 1; k < R.section.size(); ++k)
			{
				if (R.st[k].piece != R.st[k - 1].piece || R.section[k].size() != nv || R.section[k - 1].size() != nv)
					continue;
				for (size_t j = 0; j < segs; ++j)
				{
					if (R.used.segGap(j))
						continue;
					const unsigned a0 = unsigned((k - 1) * nv + j), a1 = unsigned((k - 1) * nv + (j + 1) % nv);
					const unsigned b0 = unsigned(k * nv + j), b1 = unsigned(k * nv + (j + 1) % nv);
					mesh->addTriangle(a0, b0, b1);
					mesh->addTriangle(a0, b1, a1);
				}
			}
			mesh->addChild(vert);
			mesh->copyGlobalShiftAndScale(*m_cloud);
			mesh->setName(QString::fromUtf8("Plocha profilu"));
			mesh->computeNormals(true);
			vert->setColor(ccColor::Rgba(200, 200, 210, 255));
			mesh->showColors(true);
			mesh->setMetaData("SN_layer", layer);
			holder->addChild(mesh);
		}
		holder->setMetaData("SN_traceV2", true);
	}
	else if (m_cur.wire)
	{
		holder = commitWire(layer, wireReport);
		nStations = m_cur.line.st.size();
	}
	else
	{
		const v2::Result& R = m_cur.line;
		const bool marking = m_kind == K_MARKING || m_cur.mode == v2::MODE_MARKING;
		const int markOut = marking ? m_markOut->currentIndex() : 0;
		layer = marking ? "ZNACENIE" : "LINIE";
		holder = new ccHObject(QString::fromUtf8("%1 V2 %2  (%3 m%4)%5")
		                           .arg(marking ? QString::fromUtf8("Značenie") : QString::fromUtf8("Línia"))
		                           .arg(m_counter)
		                           .arg(len, 0, 'f', 2)
		                           .arg(R.pieces > 1 ? QString::fromUtf8(", %1 kusov").arg(R.pieces) : QString())
		                           .arg(m_cur.extraTxt.isEmpty() ? QString() : "  " + m_cur.extraTxt));
		holder->setMetaData("SN_layer", layer);
		for (auto it = m_cur.extraMeta.begin(); it != m_cur.extraMeta.end(); ++it)
			holder->setMetaData(it.key(), it.value());
		QStringList cues;
		for (int c = 0; c < v2::CUE_COUNT; ++c)
			if (R.meanW[size_t(c)] > 0.005f)
				cues << QString("%1 %2 %").arg(QString::fromUtf8(v2::cueName(c))).arg(100.0 * R.meanW[size_t(c)], 0, 'f', 0);
		holder->setMetaData("SN_traceV2_cues", cues.join(", "));
		int n = 0;
		const auto fixedPieces = fixedOf(R.st);
		nStations = R.st.size();
		for (const auto& piece : piecesOf(R.st))
		{
			const std::vector<char>& fixedHere = fixedPieces[size_t(n)];
			++n;
			if (piece.size() < 2)
				continue;
			const QString pname = R.pieces > 1 ? QString::fromUtf8("Kus %1 (%2 m)").arg(n).arg(polyLength(piece), 0, 'f', 2)
			                                   : QString::fromUtf8("%1 (%2 m)").arg(marking ? QString::fromUtf8("Čiara") : QString::fromUtf8("Línia")).arg(polyLength(piece), 0, 'f', 2);
			if (markOut != 1)
				if (ccPolyline* pl = outputPolyline(piece, false, pname + (marking ? QString::fromUtf8(" – os") : QString()), QColor(255, 140, 0), layer, &fixedHere))
				{
					for (auto it = m_cur.extraMeta.begin(); it != m_cur.extraMeta.end(); ++it)
						pl->setMetaData(it.key(), it.value());
					holder->addChild(pl);
				}
			if (marking && markOut >= 1 && m_cur.tpl.width > 0)
			{
				// the outline of the paint: the axis moved by half of the learned width to both sides
				const double h = 0.5 * m_cur.tpl.width;
				std::vector<Vertex> left, right;
				for (size_t k = 0; k < piece.size(); ++k)
				{
					const Vertex& a = piece[k ? k - 1 : 0];
					const Vertex& b = piece[std::min(piece.size() - 1, k + 1)];
					double tx = b[0] - a[0], ty = b[1] - a[1];
					const double tl = std::hypot(tx, ty);
					if (tl < 1e-9)
						continue;
					tx /= tl, ty /= tl;
					left.push_back({piece[k][0] - ty * h, piece[k][1] + tx * h, piece[k][2]});
					right.push_back({piece[k][0] + ty * h, piece[k][1] - tx * h, piece[k][2]});
				}
				std::vector<Vertex> ring = simplify(left);
				const std::vector<Vertex> r2 = simplify(right);
				ring.insert(ring.end(), r2.rbegin(), r2.rend());
				if (ccPolyline* pl = makePolyline(ring, true, pname + QString::fromUtf8(" – obrys (š. %1 cm)").arg(100.0 * m_cur.tpl.width, 0, 'f', 1),
				                                  ccColor::Rgba(255, 220, 0, 255), "ZNACENIE", *m_cloud))
				{
					pl->setMetaData("SN_markingWidth", m_cur.tpl.width);
					holder->addChild(pl);
				}
			}
		}
		// the stations as they were measured: hidden, not exported (DXF takes only what is shown)
		if (m_align->currentIndex() > 0 && m_keepSt->isChecked() && R.st.size() >= 2)
		{
			std::vector<Vertex> all;
			for (const auto& st : R.st)
				all.push_back(st.pos);
			if (ccPolyline* pl = makePolyline(all, false, QString::fromUtf8("Stanice (%1) – skryté, neexportujú sa").arg(R.st.size()), ccColor::Rgba(150, 150, 150, 255), "STANICE",
			                                  *m_cloud))
			{
				pl->setEnabled(false);
				pl->setMetaData("SN_stations", true);
				holder->addChild(pl);
			}
		}
		holder->setMetaData("SN_traceV2", true);
	}
	if (!holder->getChildrenNumber())
	{
		delete holder;
		if (groupNew)
		{
			delete group;
			m_groupID = 0;
		}
		discard();
		return;
	}
	// into the sublayer of its DXF layer, so the layer panel and the DXF export see it
	bool subNew = false;
	ccHObject* sub = edgeexport::sublayer(group, layer, subNew);
	ccHObject* target = sub ? sub : group;
	target->addChild(holder);
	for (ccHObject* g = target; g && g != root; g = g->getParent())
		g->setEnabled(true);
	if (groupNew)
		slamkit::addToDBShown(m_app, group, m_cloud, m_associatedWin, false, true, false, true);
	else if (subNew)
		slamkit::addToDBShown(m_app, sub, m_cloud, m_associatedWin, false, true, false, true);
	else
		slamkit::addToDBShown(m_app, holder, m_cloud, m_associatedWin, false, true, false, true);
	m_done.push_back({{holder->getUniqueID()}, polesBefore, rowsBefore});
	QString msg = QString::fromUtf8("Uložené: %1").arg(holder->getName());
	if (nStations && m_outVerts)
		msg += QString::fromUtf8(" – stanice %1 → vrcholov %2").arg(nStations).arg(m_outVerts);
	m_app->dispToConsole(tag() + msg);
	discard();
	if (m_kind == K_WIRE)
		setInfo(msg + QString::fromUtf8(".<br>") + wireReport + QString::fromUtf8("<br>Klikni na ďalší <b>vodič</b>."));
	else
		setInfo(msg + QString::fromUtf8(". Klikni <b>prvý bod</b> ďalšej línie."));
	m_app->updateUI();
}

ccPolyline* TraceV2Tool::outputPolyline(const std::vector<Vertex>& L, bool closed, const QString& name, const QColor& color, const QString& layer,
                                        const std::vector<char>* fixed) const
{
	if (L.size() < 2 || !m_cloud)
		return nullptr;
	const double tol = m_simplify->value();
	const ccColor::Rgba col(static_cast<ColorCompType>(color.red()), static_cast<ColorCompType>(color.green()), static_cast<ColorCompType>(color.blue()), 255);
	switch (m_align->currentIndex())
	{
	case 1: // simplified: a vertex only where the line leaves the chord by more than the tolerance (plan / height)
	{
		std::vector<Vertex> out;
		for (size_t i : v2::simplify3(L, tol, m_simplifyV->value(), fixed ? *fixed : std::vector<char>{}))
			out.push_back(L[i]);
		m_outVerts += int(out.size());
		return makePolyline(out, closed, name, col, layer, *m_cloud);
	}
	case 2: // straight stretches: vertices only where the line bends more than the tolerance
	{
		const std::vector<Vertex> out = edgecore::simplifyPolyline(L, tol);
		m_outVerts += int(out.size());
		return makePolyline(out, closed, name, col, layer, *m_cloud);
	}
	case 3: // straight stretches and arcs (the DXF export writes the arcs, CloudCompare shows them densified)
	{
		const std::vector<edgecore::ArcVertex> A = edgecore::fitLinesArcs(L, tol);
		m_outVerts += int(A.size() >= 2 ? A.size() : L.size());
		if (A.size() < 2)
			return makePolyline(L, closed, name, col, layer, *m_cloud);
		std::vector<Vertex> shown;
		if (arcmeta::hasArcs(A))
			shown = edgecore::densifyArcs(A, closed, 0.003);
		else
			for (const auto& a : A)
				shown.push_back(a.p);
		ccPolyline* pl = makePolyline(shown, closed, name, col, layer, *m_cloud);
		if (pl && arcmeta::hasArcs(A))
			pl->setMetaData("SN_arcs", arcmeta::encode(A));
		return pl;
	}
	default:
		m_outVerts += int(L.size());
		return makePolyline(L, closed, name, col, layer, *m_cloud);
	}
}

void TraceV2Tool::updateExtras()
{
	m_cur.extraTxt.clear();
	m_cur.extraMeta.clear();
	if (!m_cur.active || m_cur.profile)
		return;
	if (m_cur.wire)
	{
		const v2::WireShape W = wireShapeCur(m_cur.line.st);
		if (W.spans.empty())
			return;
		double sag = 0, lo = 1e300, hi = 0, zLow = 1e300;
		for (const auto& S : W.spans)
		{
			sag = std::max(sag, S.sag);
			lo = std::min(lo, S.length), hi = std::max(hi, S.length);
			zLow = std::min(zLow, S.lowest[2]);
		}
		m_cur.extraTxt = QString::fromUtf8("%1 polí (%2–%3 m), previs do %4 cm")
		                     .arg(W.spans.size())
		                     .arg(lo, 0, 'f', 1)
		                     .arg(hi, 0, 'f', 1)
		                     .arg(100.0 * sag, 0, 'f', 1);
		m_cur.extraMeta["SN_wireSpans"] = int(W.spans.size());
		m_cur.extraMeta["SN_wireSagMax"] = sag;
		return;
	}
	const auto& st = m_cur.line.st;
	if (st.size() < 2)
		return;
	std::vector<Vertex> line;
	std::vector<double> ch(st.size(), 0.0);
	for (size_t k = 0; k < st.size(); ++k)
	{
		line.push_back(st[k].pos);
		if (k)
			ch[k] = ch[k - 1] + vdist(st[k].pos, st[k - 1].pos);
	}
	if (m_kind == K_MARKING || m_cur.mode == v2::MODE_MARKING)
	{
		// the kind of the marking: solid, or dashed with its rhythm (dash / gap), and the width
		const auto pieces = piecesOf(st);
		QString type = QString::fromUtf8("plná");
		if (pieces.size() >= 2)
		{
			std::vector<double> dash, gap;
			for (size_t k = 0; k < pieces.size(); ++k)
			{
				dash.push_back(polyLength(pieces[k]));
				if (k)
					gap.push_back(vdist(pieces[k].front(), pieces[k - 1].back()));
			}
			auto med = [](std::vector<double> v) {
				std::sort(v.begin(), v.end());
				return v[v.size() / 2];
			};
			// the end pieces may be cut by the cloud: the inner ones when there are enough
			std::vector<double> inner(dash.begin() + (dash.size() > 3 ? 1 : 0), dash.end() - (dash.size() > 3 ? 1 : 0));
			const double d = med(inner), g = med(gap);
			type = QString::fromUtf8("prerušovaná %1 / %2 m").arg(d, 0, 'f', 1).arg(g, 0, 'f', 1);
			m_cur.extraMeta["SN_markingDash"] = d;
			m_cur.extraMeta["SN_markingGap"] = g;
		}
		m_cur.extraTxt = type;
		if (m_cur.tpl.width > 0)
		{
			m_cur.extraTxt += QString::fromUtf8(", šírka %1 cm").arg(100.0 * m_cur.tpl.width, 0, 'f', 0);
			m_cur.extraMeta["SN_markingWidth"] = m_cur.tpl.width;
		}
		m_cur.extraMeta["SN_markingType"] = type;
		return;
	}
	if (m_cur.mode != v2::MODE_EDGE)
		return;
	// kerb / step height along the line, lowered stretches (driveways)
	edgecore::PointSource* src = source();
	if (!src)
		return;
	const std::vector<double> hs = edgecore::stepHeights(*src, line);
	std::vector<double> valid;
	for (double h : hs)
		if (!std::isnan(h))
			valid.push_back(h);
	if (valid.size() < 5)
		return;
	std::sort(valid.begin(), valid.end());
	const double med = valid[valid.size() / 2], lo = valid[valid.size() / 20], hi = valid[valid.size() - 1 - valid.size() / 20];
	if (med < 0.02 || med > 0.6)
		return;
	const double thr = std::max(0.06, 0.5 * med);
	QStringList low;
	for (size_t k = 0; k < hs.size();)
	{
		if (std::isnan(hs[k]) || hs[k] >= thr)
		{
			++k;
			continue;
		}
		size_t e = k;
		while (e + 1 < hs.size() && (std::isnan(hs[e + 1]) || hs[e + 1] < thr))
			++e;
		if (ch[e] - ch[k] >= 1.0)
			low << QString("%1–%2 m").arg(ch[k], 0, 'f', 1).arg(ch[e], 0, 'f', 1);
		k = e + 1;
	}
	m_cur.extraTxt = QString::fromUtf8("výška %1–%2 cm (typ. %3)").arg(lo * 100, 0, 'f', 0).arg(hi * 100, 0, 'f', 0).arg(med * 100, 0, 'f', 0);
	if (!low.isEmpty())
		m_cur.extraTxt += QString::fromUtf8(", znížené: ") + low.join(", ");
	m_cur.extraMeta["SN_stepHeight"] = med;
	m_cur.extraMeta["SN_stepHeightMin"] = lo;
	m_cur.extraMeta["SN_stepHeightMax"] = hi;
	if (!low.isEmpty())
		m_cur.extraMeta["SN_lowered"] = low.join("; ");
}

// ------------------------------------------------------------------------------------------- preview

void TraceV2Tool::clearPreview()
{
	for (ccPolyline* pl : m_prevLines)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(pl);
		delete pl;
	}
	m_prevLines.clear();
}

void TraceV2Tool::followEnd()
{
	if (m_editMode != 1 || !m_followEnd || !m_followEnd->isChecked() || !m_cur.active || !m_associatedWin || m_cur.profile)
		return;
	const auto& st = stations();
	if (st.empty())
		return;
	const Vertex e = markPos(m_activeFront ? st.size() - 1 : 0);
	if (vdist(e, m_followed) < 0.05)
		return;
	m_followed = e;
	slamkit::centerViewOn(m_associatedWin, CCVector3d(e[0], e[1], e[2]));
}

void TraceV2Tool::showPreview()
{
	if (m_saveRow)
		m_saveRow->setVisible(m_cur.active && m_cur.profile);
	clearPreview();
	if (!m_cloud)
		return;
	if (m_prevMarks)
		m_prevMarks->clear();
	if (m_net.active)
	{
		previewNet();
		return;
	}
	const auto& st = stations();
	if (m_cur.active)
	{
		if (m_cur.profile)
		{
			// every vertex of the profile along the object
			const auto& R = m_cur.prof;
			for (size_t vi = 0; vi < R.used.v.size(); ++vi)
			{
				std::vector<Vertex> L;
				for (size_t k = 0; k < R.section.size(); ++k)
				{
					if (k && R.st[k].piece != R.st[k - 1].piece)
					{
						if (ccPolyline* pl = makePolyline(L, false, "V2 preview", ccColor::Rgba(255, 140, 0, 255), QString(), *m_cloud))
							m_prevLines.push_back(pl);
						L.clear();
					}
					if (vi < R.section[k].size())
						L.push_back(R.section[k][vi]);
				}
				if (ccPolyline* pl = makePolyline(L, false, "V2 preview", ccColor::Rgba(255, 140, 0, 255), QString(), *m_cloud))
					m_prevLines.push_back(pl);
			}
			// cross-sections every ~1 m (the selected one magenta)
			double acc = 1e9;
			for (size_t k = 0; k < R.section.size(); ++k)
			{
				if (k)
					acc += vdist(R.st[k].pos, R.st[k - 1].pos);
				if (int(k) != m_sel && acc < 1.0 && k + 1 < R.section.size())
					continue;
				if (int(k) != m_sel)
					acc = 0;
				// (in parts where the profile has gaps: two rails)
				std::vector<Vertex> part;
				bool whole = true;
				for (size_t j = 0; j < R.section[k].size(); ++j)
				{
					part.push_back(R.section[k][j]);
					const bool last = j + 1 == R.section[k].size();
					if (!last && !R.used.segGap(j))
						continue;
					whole = whole && last;
					if (part.size() >= 2)
						if (ccPolyline* pl = makePolyline(part, R.used.closed && whole, "V2 section",
						                                  int(k) == m_sel ? ccColor::Rgba(255, 0, 255, 255) : ccColor::Rgba(255, 255, 255, 255), QString(), *m_cloud))
						{
							pl->setWidth(1);
							m_prevLines.push_back(pl);
						}
					part.clear();
				}
			}
		}
		{
			if (!m_cur.profile)
				for (const auto& piece : piecesOf(st))
					if (ccPolyline* pl = makePolyline(piece, false, "V2 preview", ccColor::Rgba(255, 140, 0, 255), QString(), *m_cloud))
						m_prevLines.push_back(pl);
			// uncertain stretches red over the line (with the vertices on both sides)
			for (const auto& r : doubts())
			{
				std::vector<Vertex> L;
				const size_t a = r.first > 0 && st[r.first - 1].piece == st[r.first].piece ? r.first - 1 : r.first;
				const size_t b = r.second + 1 < st.size() && st[r.second + 1].piece == st[r.second].piece ? r.second + 1 : r.second;
				for (size_t k = a; k <= b; ++k)
					L.push_back(markPos(k));
				if (L.size() >= 2)
					if (ccPolyline* pl = makePolyline(L, false, "V2 doubt", ccColor::Rgba(230, 30, 30, 255), QString(), *m_cloud))
						m_prevLines.push_back(pl);
			}
			// directions round the corner
			const ccColor::Rgba oc[] = {ccColor::Rgba(40, 200, 40, 255), ccColor::Rgba(40, 150, 230, 255), ccColor::Rgba(210, 70, 210, 255)};
			for (size_t i = 0; i < m_corners.size() && i < 3; ++i)
			{
				const auto& o = m_corners[i];
				// an arrow: corner -> start -> ahead, with a head
				Vertex h{-o.dir[1], o.dir[0], 0};
				const Vertex t = {o.start[0] + 1.0 * o.dir[0], o.start[1] + 1.0 * o.dir[1], o.start[2] + 1.0 * o.dir[2]};
				const Vertex l = {t[0] - 0.25 * o.dir[0] + 0.12 * h[0], t[1] - 0.25 * o.dir[1] + 0.12 * h[1], t[2]};
				const Vertex rr = {t[0] - 0.25 * o.dir[0] - 0.12 * h[0], t[1] - 0.25 * o.dir[1] - 0.12 * h[1], t[2]};
				if (ccPolyline* pl = makePolyline({o.corner, o.start, t, l, rr, t}, false, "V2 corner", oc[i], QString(), *m_cloud))
					m_prevLines.push_back(pl);
			}
			if (m_cur.active && m_cur.wire)
			{
				// supports: a short tick up; the branches of a fork being offered; branches traced as well
				const v2::WireShape W = wireShapeCur(st);
				for (size_t k : W.supports)
					if (k < st.size())
					{
						const Vertex& q = st[k].pos;
						if (ccPolyline* pl = makePolyline({q, {q[0], q[1], q[2] + 0.6}}, false, "V2 corner", ccColor::Rgba(0, 230, 230, 255), QString(), *m_cloud))
							m_prevLines.push_back(pl);
					}
				if (m_forkOn)
					for (size_t i = 0; i < m_fork.branches.size() && i < 3; ++i)
					{
						std::vector<Vertex> L{m_fork.at};
						L.insert(L.end(), m_fork.branches[i].pts.begin(), m_fork.branches[i].pts.end());
						if (ccPolyline* pl = makePolyline(L, false, "V2 corner", oc[i], QString(), *m_cloud))
							m_prevLines.push_back(pl);
					}
				for (const auto& b : m_cur.branches)
					for (const auto& piece : piecesOf(b))
						if (ccPolyline* pl = makePolyline(piece, false, "V2 preview", ccColor::Rgba(255, 190, 60, 255), QString(), *m_cloud))
							m_prevLines.push_back(pl);
			}
		}
	}
	for (ccPolyline* pl : m_prevLines)
	{
		pl->setWidth(pl->getName() == "V2 section" ? 1 : pl->getName() == "V2 doubt" ? 6 : 3);
		if (m_associatedWin)
			m_associatedWin->addToOwnDB(pl);
	}
	// stations coloured by the property that led there (grey: over a gap), the first click
	if (m_prevMarks)
	{
		m_prevMarks->reserve(unsigned(st.size() + 1));
		m_prevMarks->reserveTheRGBTable();
		auto addMark = [this](const Vertex& q, const ccColor::Rgb& c) {
			m_prevMarks->addPoint(CCVector3(PointCoordinateType(q[0]), PointCoordinateType(q[1]), PointCoordinateType(q[2])));
			m_prevMarks->addColor(c);
		};
		if (m_stage == 1)
			addMark(m_first, ccColor::Rgb(255, 255, 0));
		std::vector<char> inDoubt(st.size(), 0);
		if (m_cur.active)
			for (const auto& r : doubts())
				for (size_t k = r.first; k <= r.second; ++k)
					inDoubt[k] = 1;
		if (m_cur.active)
			for (size_t k = 0; k < st.size(); ++k)
			{
				const auto& s = st[k];
				int best = 0;
				for (int c = 1; c < v2::CUE_COUNT; ++c)
					if (s.w[size_t(c)] > s.w[size_t(best)])
						best = c;
				// the active end white (arrows, manual vertices work there), hand-placed vertices yellow
				const bool activeEnd = st.size() >= 1 && k == (m_activeFront ? st.size() - 1 : 0);
				addMark(markPos(k), int(k) == m_sel ? ccColor::Rgb(255, 0, 255)
				               : inDoubt[k] ? ccColor::Rgb(230, 30, 30)
				               : activeEnd ? ccColor::Rgb(255, 255, 255)
				               : s.manual ? ccColor::Rgb(255, 230, 0)
				               : s.bridged ? ccColor::Rgb(150, 150, 150)
				                           : kCueColor[best]);
			}
		m_prevMarks->showColors(true);
	}
	followEnd();
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

// ------------------------------------------------------------------------------------------- texts

QString TraceV2Tool::stopText(const std::string& s)
{
	if (s == "end")
		return QString::fromUtf8("koniec línie");
	if (s == "wire end")
		return QString::fromUtf8("koniec vodiča");
	if (s == "fork")
		return QString::fromUtf8("iný vodič (kríženie / rozdvojenie)");
	if (s == "no points")
		return QString::fromUtf8("koniec mračna");
	if (s == "max length")
		return QString::fromUtf8("max. dĺžka");
	if (s == "start")
		return QString::fromUtf8("len jedným smerom");
	if (s == "steps")
		return QString::fromUtf8("krokovanie (↑ ďalej)");
	if (s.empty())
		return QString::fromUtf8("ručne");
	return QString::fromStdString(s);
}

QString TraceV2Tool::whyText(const std::string& s)
{
	if (s == "clicks too close")
		return QString::fromUtf8("kliky sú príliš blízko");
	if (s == "no points")
		return QString::fromUtf8("v okolí nie sú body");
	if (s == "no usable property")
		return QString::fromUtf8("žiadna vlastnosť mračna tu líniu neurčuje (ani tvar, ani intenzita, ani farba)");
	if (s == "line not found at the clicks")
		return QString::fromUtf8("pri kliknutiach sa línia nenašla");
	if (s == "the click is not ahead of the end")
		return QString::fromUtf8("klik nie je pred koncom línie, ale bokom");
	if (s == "the click does not match the line")
		return QString::fromUtf8("v mieste kliku nie je tá istá línia");
	if (s == "no points at the click")
		return QString::fromUtf8("v mieste kliku nie sú body");
	if (s == "the profile does not fit at the click")
		return QString::fromUtf8("profil v mieste kliku nesedí");
	if (s == "not found")
		return QString::fromUtf8("nenašiel sa");
	if (s == "too short")
		return QString::fromUtf8("príliš krátka");
	return QString::fromStdString(s);
}

QString TraceV2Tool::summary() const
{
	if (!m_cur.active)
		return QString();
	const auto& st = stations();
	QString what;
	double len = 0;
	int pieces = 1;
	std::string sb, sf;
	if (m_cur.profile)
	{
		what = QString::fromUtf8("Profil „%1“%2").arg(m_cur.profileName, m_cur.prof.mirrored ? QString::fromUtf8(" (otočený)") : QString());
		len = m_cur.prof.length, pieces = m_cur.prof.pieces, sb = m_cur.prof.stopBack, sf = m_cur.prof.stopFront;
	}
	else
	{
		const char* names[] = {"automaticky", "hrana povrchov", "značenie", "rozhranie"};
		what = m_kind == K_MARKING ? QString::fromUtf8("Značenie")
		       : m_cur.wire        ? QString::fromUtf8("Vodič")
		                           : QString::fromUtf8("Línia – %1").arg(QString::fromUtf8(names[std::clamp(int(m_cur.mode), 0, 3)]));
		len = m_cur.line.length, pieces = m_cur.line.pieces, sb = m_cur.line.stopBack, sf = m_cur.line.stopFront;
	}
	// weights of the properties along the line
	std::array<double, v2::CUE_COUNT> w{};
	size_t n = 0, bridged = 0;
	for (const auto& s : st)
	{
		if (s.bridged)
		{
			++bridged;
			continue;
		}
		for (int c = 0; c < v2::CUE_COUNT; ++c)
			w[size_t(c)] += s.w[size_t(c)];
		++n;
	}
	QString cues;
	if (!m_cur.profile && !m_cur.wire && n)
		for (int c = 0; c < v2::CUE_COUNT; ++c)
		{
			const double x = w[size_t(c)] / double(n);
			const ccColor::Rgb& k = kCueColor[c];
			const bool usable = m_cur.tpl.usable[size_t(c)];
			cues += QString("<span style='color: rgb(%1,%2,%3)'><b>%4</b> %5</span>&nbsp;&nbsp; ")
			            .arg(int(k.r) * 3 / 4)
			            .arg(int(k.g) * 3 / 4)
			            .arg(int(k.b) * 3 / 4)
			            .arg(QString::fromUtf8(v2::cueName(c)))
			            .arg(usable ? QString("%1 %").arg(100.0 * x, 0, 'f', 0) : QString::fromUtf8("–"));
		}
	QString html = QString::fromUtf8("<b>%1</b>: %2 m%3, %4 staníc").arg(what).arg(len, 0, 'f', 2).arg(pieces > 1 ? QString::fromUtf8(", %1 kusov").arg(pieces) : QString()).arg(st.size());
	if (!cues.isEmpty())
		html += QString::fromUtf8("<br>Podľa: ") + cues;
	if (!m_cur.extraTxt.isEmpty())
		html += "<br>" + m_cur.extraTxt.toHtmlEscaped();
	html += QString::fromUtf8("<br>Začiatok: %1 &nbsp;·&nbsp; Koniec: %2").arg(stopText(sb), stopText(sf));
	{
		const size_t nd = doubts().size();
		if (nd)
			html += QString::fromUtf8("<br><font color='#c03030'><b>Neisté úseky: %1</b></font> (červené)").arg(nd);
	}
	if (m_cur.profile && !m_cur.fromSection)
	{
		QStringList un;
		for (const size_t vi : m_cur.prof.followed)
			if (vi < m_cur.prof.used.v.size() && m_cur.prof.used.vertexUnseen(vi))
				un << QString::fromStdString(m_cur.prof.used.v[vi].name);
		if (!un.isEmpty())
			html += QString::fromUtf8("<br>Zo skenu nevidno: %1. Dopočítané z tvaru prvku.").arg(un.join(", "));
	}
	if (m_cur.fromSection)
		html += QString::fromUtf8("<br>Body z rezu sa sledujú spolu – <b>Uložiť profil do knižnice</b> = nabudúce len 2 kliky.");
	return html;
}

void TraceV2Tool::setInfo(const QString& html)
{
	m_info->setHtml(html);
	updateActions();
	fitPanel();
	// buttons shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this] { fitPanel(); });
}

void TraceV2Tool::updateActions()
{
	// the buttons under the text: only what can be done right now, each with its key
	struct Act
	{
		int key;
		QString text, tip;
		bool enabled;
		QColor color; //!< the colour of the branch in the view
	};
	std::vector<Act> acts;
	auto add = [&acts](int key, const char* text, const char* tip = "", bool enabled = true) {
		acts.push_back({key, QString::fromUtf8(text), QString::fromUtf8(tip), enabled, QColor()});
	};
	static const QColor kBranch[] = {QColor(32, 160, 32), QColor(32, 144, 208), QColor(192, 64, 192)};
	static const char* kBranchName[] = {"zelená", "modrá", "fialová"};
	auto turn = [](double d, int dec) {
		return std::fabs(d) < 1.0 ? QString::fromUtf8("rovno") : QString::fromUtf8("%1 %2°").arg(d > 0 ? QString::fromUtf8("vľavo") : QString::fromUtf8("vpravo")).arg(std::fabs(d), 0, 'f', dec);
	};
	int columns = 3;
	const bool net = m_net.active;
	if (m_paused)
		add(Qt::Key_Space, "Pokračovať (medzerník)");
	else if (net)
	{
		const bool sel = m_netSel >= 0 && size_t(m_netSel) < m_net.on.size();
		columns = 2;
		if (m_netJoin)
			add(Qt::Key_Escape, "Nespájať (Esc)");
		else
		{
			add(Qt::Key_X, sel && !m_net.on[size_t(m_netSel)] ? "Vrátiť (X)" : "Vynechať (X)", "Vynechaný vodič je sivý a neuloží sa.", sel);
			add(Qt::Key_T, "Zmeniť druh (T)", "Trolej – nosné lano – pomocné lano – vodič", sel);
			add(Qt::Key_S, "Rozdeliť (S)", "V mieste, kde si na vodič klikol.", sel);
			add(Qt::Key_J, "Spojiť s iným (J)", "Potom klikni na druhý vodič; spoja sa najbližšie konce.", sel);
		}
	}
	else if (m_forkOn && m_cur.active)
	{
		columns = 1;
		for (size_t i = 0; i < m_fork.branches.size() && i < 3; ++i)
			acts.push_back({int(Qt::Key_1) + int(i),
			                QString::fromUtf8("%1 – %2: %3, výška %4%5 cm")
			                    .arg(i + 1)
			                    .arg(QString::fromUtf8(kBranchName[i]))
			                    .arg(turn(m_fork.branches[i].turnDeg, 1))
			                    .arg(m_fork.branches[i].rise >= 0 ? "+" : "")
			                    .arg(100.0 * m_fork.branches[i].rise, 0, 'f', 0),
			                QString(), true, kBranch[i]});
		if (m_fork.branches.size() >= 2)
		{
			add(Qt::Key_4, "4 – obe, druhá ako odbočka");
			add(Qt::Key_5, "5 – stredom, kým idú spolu, potom prvou");
		}
		add(Qt::Key_Escape, "Zastaviť tu (Esc)");
	}
	else if (!m_corners.empty() && m_cur.active)
	{
		columns = 1;
		for (size_t i = 0; i < m_corners.size() && i < 3; ++i)
			acts.push_back({int(Qt::Key_1) + int(i),
			                QString::fromUtf8("%1 – %2: %3, zhoda %4").arg(i + 1).arg(QString::fromUtf8(kBranchName[i])).arg(turn(m_corners[i].turnDeg, 0)).arg(double(m_corners[i].conf), 0, 'f', 2),
			                QString(), true, kBranch[i]});
		add(Qt::Key_Escape, "Zastaviť tu (Esc)");
	}
	else if (m_pickUp)
		add(Qt::Key_Escape, "Nevyberať lano (Esc)");
	else if (m_cur.active)
	{
		const bool sel = m_sel >= 0;
		const bool doubt = !doubts().empty();
		if (m_editMode == 3)
		{
			add(Qt::Key_Left, "← Vrchol", "Predchádzajúci vrchol");
			add(Qt::Key_Right, "Vrchol →", "Ďalší vrchol");
			add(Qt::Key_Delete, "Zmazať (Del)", "Zmaže vybraný vrchol.", sel);
			add(Qt::Key_S, "Rozdeliť (S)", "Rozdelí líniu vo vybranom vrchole.", sel);
			add(Qt::Key_X, "Zmazať kus (X)", "Zmaže celý kus línie s vybraným vrcholom.", sel);
			if (m_cur.wire)
				add(Qt::Key_P, "Podpera (P)", "Vo vybranom vrchole je / nie je podpera.", sel);
		}
		else
		{
			add(Qt::Key_Up, m_editMode == 0 ? "↑ Sledovať ďalej" : m_editMode == 1 ? "↑ Krok ďalej" : "↑ Sledovať");
			add(Qt::Key_Down, m_editMode == 1 ? "↓ Krok späť" : "↓ Ubrať bod", "Ubrať posledný bod na aktívnom konci.");
			add(Qt::Key_Tab, "Druhý koniec (Tab)", "Šípky a ručné body pracujú na druhom konci línie.");
			const std::string& stop = m_cur.profile ? (m_activeFront ? m_cur.prof.stopFront : m_cur.prof.stopBack) : (m_activeFront ? m_cur.line.stopFront : m_cur.line.stopBack);
			if (stop == "end")
				add(Qt::Key_R, "Za rohom (R)", "Hľadať pokračovanie za ostrým rohom.");
			if (m_cur.wire)
				add(Qt::Key_L, "Nosné lano (L)", "Ukázať klikom, ktoré lano nesie tento trolej (inak sa nájde samo).");
		}
		if (m_cur.profile)
			add(Qt::Key_G, "Napasovať v reze (G)", "Otvorí rez mračna, v ktorom profil posunieš a natočíš presne na body. Potom sa celý prvok sleduje znova odtiaľ.");
		if (doubt)
		{
			add(Qt::Key_N, "Neistý úsek (N)", "Prejsť na ďalší neistý úsek.");
			add(Qt::Key_V, "V poriadku (V)", "Vybraný neistý úsek je v poriadku.", sel);
		}
	}
	else if (m_missed && m_stage == 0 && what() == W_PROFILE)
	{
		columns = 1;
		add(Qt::Key_G, "Položiť profil v reze ručne (G)", "Otvorí rez mračna pri klikoch; profil v ňom posunieš a natočíš na body a sleduje sa odtiaľ.");
	}
	while (m_actBtn.size() < acts.size())
	{
		auto* b = new QPushButton(m_actBox);
		b->setFocusPolicy(Qt::NoFocus);
		connect(b, &QPushButton::clicked, this, [this, b] { onShortcut(b->property("toolKey").toInt()); });
		m_actBtn.push_back(b);
	}
	for (size_t i = 0; i < m_actBtn.size(); ++i)
	{
		QPushButton* b = m_actBtn[i];
		m_actGrid->removeWidget(b);
		b->setVisible(i < acts.size());
		if (i >= acts.size())
			continue;
		const Act& a = acts[i];
		b->setProperty("toolKey", a.key);
		b->setText(a.text);
		b->setToolTip(a.tip);
		b->setEnabled(a.enabled);
		b->setStyleSheet(columns == 1 ? "text-align: left; padding: 4px 8px;" : "");
		QIcon icon;
		if (a.color.isValid())
		{
			QPixmap px(14, 14);
			px.fill(a.color);
			icon = QIcon(px);
		}
		b->setIcon(icon);
		b->ensurePolished();
		m_actGrid->addWidget(b, int(i) / columns, int(i) % columns);
	}
	for (int c = 0; c < 3; ++c)
		m_actGrid->setColumnStretch(c, c < columns ? 1 : 0);
	m_actBox->setVisible(!acts.empty());

	m_traceBox->setVisible(!net);
	m_bSave->setText(net ? QString::fromUtf8("Uložiť všetky (Enter)") : QString::fromUtf8("Uložiť (Enter)"));
	m_bSave->setEnabled(!m_paused && (net || (m_cur.active && stations().size() >= 2)));
	m_bDrop->setEnabled(!m_paused && (net || m_cur.active || m_stage == 1));
	m_bUndo->setEnabled(!m_paused);
	m_bPause->setVisible(!m_paused);
}

// ------------------------------------------------------------------------------------------- GUI test

void TraceV2Tool::runTestScript()
{
	// SLAMKIT_TRACEV2_TEST_MODE = index of "Sledovať", _STEP = max step (m), _CLICKS = "x,y,z;x,y,z;..."
	// (cloud coordinates), _COMMIT = 1 -> Enter at the end, _OUT = summary file, _EXIT = ms before exit
	if (const char* m = std::getenv("SLAMKIT_TRACEV2_TEST_MODE"))
		m_what->setCurrentIndex(atoi(m));
	if (const char* s = std::getenv("SLAMKIT_TRACEV2_TEST_STEP"))
		m_stepMax->setValue(atof(s));
	if (const char* g = std::getenv("SLAMKIT_TRACEV2_TEST_GAP"))
		m_gap->setValue(atof(g));
	if (const char* pc = std::getenv("SLAMKIT_TRACEV2_TEST_PIECES"))
		m_pieces->setChecked(atoi(pc) != 0);
	if (const char* ss = std::getenv("SLAMKIT_TRACEV2_TEST_SEEDSEC"))
		m_seedSec->setChecked(atoi(ss) != 0);
	if (const char* sc = std::getenv("SLAMKIT_TRACEV2_TEST_STEPS"))
		m_stepCount->setValue(atoi(sc));
	// _PROFILE = "name|text of the profile (lines separated by /)", _PROFILE_OUT = output index
	if (const char* pr = std::getenv("SLAMKIT_TRACEV2_TEST_PROFILE"))
	{
		const QStringList nt = QString::fromUtf8(pr).split('|');
		edgecore::VecProfile P;
		if (nt.size() == 2 && edgecore::vecProfileFromText(QString(nt[1]).replace('/', '\n').toStdString(), P))
		{
			ProfileEditor::librarySave(nt[0], P);
			fillProfiles("own:" + nt[0]);
		}
	}
	// _PRESET = id of a ready-made profile
	if (const char* pr = std::getenv("SLAMKIT_TRACEV2_TEST_PRESET"))
	{
		m_profile->setCurrentIndex(m_profile->findData(QString("preset:") + pr));
		profilePicked();
	}
	if (const char* po = std::getenv("SLAMKIT_TRACEV2_TEST_PROFILE_OUT"))
		m_profileOut->setCurrentIndex(atoi(po));
	// steps: "x,y,z" = a click, "key:Up|Down|Tab|Enter|Esc|Backspace|Left|Right|Delete|S|X|N|V|R|1|2|3" = a key,
	// "mode:0|1|2|3" = auto / stepping / manual / editing, "net" = all the wires, "settings:N" = the settings dialog (page N), "cross:0|1|2" = at a
	// crossing, "wait:MS" = a pause, "save:NAME" = the profile into the library
	int delay = 800;
	if (const char* c = std::getenv("SLAMKIT_TRACEV2_TEST_CLICKS"))
		for (const QString& part : QString(c).split(';', Qt::SkipEmptyParts))
		{
			if (part.startsWith("key:"))
			{
				const QString k = part.mid(4);
				static const QMap<QString, int> keys = {{"Up", Qt::Key_Up},       {"Down", Qt::Key_Down},   {"Tab", Qt::Key_Tab},     {"Enter", Qt::Key_Return},
				                                        {"Esc", Qt::Key_Escape},  {"Left", Qt::Key_Left},   {"Right", Qt::Key_Right}, {"Delete", Qt::Key_Delete},
				                                        {"S", Qt::Key_S},         {"X", Qt::Key_X},         {"N", Qt::Key_N},         {"V", Qt::Key_V},
				                                        {"R", Qt::Key_R}, {"G", Qt::Key_G}, {"1", Qt::Key_1},         {"2", Qt::Key_2},         {"3", Qt::Key_3},
				                                        {"4", Qt::Key_4},         {"5", Qt::Key_5},         {"L", Qt::Key_L},         {"P", Qt::Key_P},
				                                        {"T", Qt::Key_T},         {"J", Qt::Key_J},
				                                        {"Backspace", Qt::Key_Backspace}};
				const int key = keys.value(k, Qt::Key_Backspace);
				QTimer::singleShot(delay, this, [this, key]() { onShortcut(key); });
			}
			else if (part.startsWith("mode:"))
			{
				const int m = part.mid(5).toInt();
				QTimer::singleShot(delay, this, [this, m]() { setEditMode(m); });
			}
			else if (part == "net")
				QTimer::singleShot(delay, this, [this]() { findAllWires(); });
			else if (part.startsWith("settings"))
			{
				// "settings:N" = on its page N
				if (auto* t = m_settings->findChild<QTabWidget*>())
					t->setCurrentIndex(part.mid(9).toInt());
				QTimer::singleShot(delay, this, [this]() { openSettings(); });
			}
			else if (part.startsWith("cross:"))
			{
				const int m = part.mid(6).toInt();
				QTimer::singleShot(delay, this, [this, m]() { m_wForks->setCurrentIndex(m); });
			}
			else if (part.startsWith("wait:"))
			{
				delay += part.mid(5).toInt();
				continue;
			}
			else if (part.startsWith("save:"))
			{
				const QString name = part.mid(5);
				QTimer::singleShot(delay, this, [this, name]() { saveProfile(name); });
			}
			else
			{
				const QStringList xyz = part.split(',');
				if (xyz.size() != 3)
					continue;
				const Vertex P = {xyz[0].toDouble(), xyz[1].toDouble(), xyz[2].toDouble()};
				QTimer::singleShot(delay, this, [this, P]() { handlePoint(P); });
			}
			delay += 1200;
		}
	// _ZOOM = "x0,y0,x1,y1": the view on this box with the cloud in its colours (to look at the preview)
	if (const char* z = std::getenv("SLAMKIT_TRACEV2_TEST_ZOOM"))
	{
		const QStringList b = QString(z).split(',');
		if (b.size() == 4 && m_cloud)
			QTimer::singleShot(delay - 400, this, [this, b]() {
				m_cloud->showSF(false);
				m_cloud->showColors(true);
				const double zc = m_cloud->getOwnBB().getCenter().z;
				ccBBox box(CCVector3(b[0].toFloat(), b[1].toFloat(), float(zc - 0.5)), CCVector3(b[2].toFloat(), b[3].toFloat(), float(zc + 0.5)), true);
				if (m_associatedWin)
				{
					m_associatedWin->updateConstellationCenterAndZoom(&box);
					m_associatedWin->redraw();
				}
			});
	}
	QTimer::singleShot(delay, this, [this]() {
		const QString text = QString(m_info->text()).replace("<br>", "\n").remove(QRegularExpression("<[^>]*>")).replace("&nbsp;", " ");
		QString lines;
		for (const auto& s : stations())
			lines += QString("%1 %2 %3 %4 %5 %6\n").arg(s.pos[0], 0, 'f', 4).arg(s.pos[1], 0, 'f', 4).arg(s.pos[2], 0, 'f', 4).arg(s.piece).arg(s.bridged ? 1 : 0).arg(s.manual ? 1 : 0);
		if (std::getenv("SLAMKIT_TRACEV2_TEST_COMMIT"))
			commit();
		if (const char* csv = std::getenv("SLAMKIT_TRACEV2_TEST_CSV"))
			exportWireCsv(QString::fromLocal8Bit(csv));
		if (const char* out = std::getenv("SLAMKIT_TRACEV2_TEST_OUT"))
		{
			QFile f(QString::fromLocal8Bit(out));
			if (f.open(QIODevice::WriteOnly | QIODevice::Text))
			{
				QTextStream ts(&f);
				ts << text << "\n---\n" << lines << "---\n" << QString(m_info->text()).remove(QRegularExpression("<[^>]*>")) << "\n";
				// the saved results: shown in a 3D view?
				ccHObject* root = m_app->dbRootObject();
				std::vector<unsigned> saved;
				for (const Done& d : m_done)
					saved.insert(saved.end(), d.ids.begin(), d.ids.end());
				for (unsigned id : saved)
					if (ccHObject* o = root ? root->find(id) : nullptr)
					{
						ccHObject::Container all;
						o->filterChildren(all, true, CC_TYPES::POLY_LINE);
						int none = 0;
						for (ccHObject* c : all)
							none += c->getDisplay() ? 0 : 1;
						ts << "result " << o->getName() << " display " << (o->getDisplay() ? "yes" : "NONE") << " lines without display " << none << "\n";
						for (ccHObject* c : all)
							ts << "   " << c->getName() << " [" << c->getMetaData("SN_layer").toString() << "] " << ccHObjectCaster::ToPolyline(c)->size() << " v"
							   << (c->isEnabled() ? "" : " (hidden)") << "\n";
					}
				if (m_wTable)
					for (int r = 0; r < m_wTable->rowCount(); ++r)
					{
						QStringList cells;
						for (int c = 0; c < m_wTable->columnCount(); ++c)
							cells << (m_wTable->item(r, c) ? m_wTable->item(r, c)->text() : QString());
						ts << "table: " << cells.join(" | ") << "\n";
					}
			}
		}
		if (const char* e = std::getenv("SLAMKIT_TRACEV2_TEST_EXIT"))
			QTimer::singleShot(atoi(e), qApp, []() { qApp->exit(0); });
	});
}
