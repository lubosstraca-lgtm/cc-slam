#include "TraceV2Tool.h"

#include "CCCompat.h"
#include "EdgeCore.h"
#include "EdgeExport.h"
#include "ArcMeta.h"
#include "ProfileEditor.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccMainAppInterface.h>
#include <ccMesh.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdlib>

using edgecore::Vertex;

namespace
{
QString tag()
{
	return QStringLiteral("[Línie V2] ");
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
} // namespace

// ------------------------------------------------------------------------------------------- panel

TraceV2Tool::TraceV2Tool(ccMainAppInterface* app, QWidget* parent, Kind kind)
    : ccOverlayDialog(parent)
    , m_kind(kind)
    , m_app(app)
{
	const bool marking = kind == K_MARKING;
	setWindowTitle(marking ? QString::fromUtf8("Vodorovné značenie V2") : QString::fromUtf8("Sledovanie línií V2"));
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
	auto hint = [](const QString& text) {
		auto* l = new QLabel(text);
		l->setWordWrap(true);
		QFont f = l->font();
		f.setPointSizeF(f.pointSizeF() * 0.92);
		l->setFont(f);
		l->setStyleSheet("color: #606060;");
		return l;
	};

	// a section that opens / closes by its title (the state is remembered)
	auto section = [this](const QString& title, QWidget* body, const QString& key, bool openDefault) {
		auto* box = new QWidget;
		auto* l = new QVBoxLayout(box);
		l->setContentsMargins(0, 0, 0, 0);
		l->setSpacing(2);
		auto* head = new QToolButton;
		head->setText(title);
		head->setCheckable(true);
		head->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
		head->setStyleSheet("QToolButton { border: none; font-weight: bold; }");
		const bool open = QSettings().value("qSlamTraceV2/open_" + key, openDefault).toBool();
		head->setChecked(open);
		head->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
		body->setVisible(open);
		l->addWidget(head);
		l->addWidget(body);
		connect(head, &QToolButton::toggled, this, [this, head, body, key](bool on) {
			head->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
			body->setVisible(on);
			QSettings().setValue("qSlamTraceV2/open_" + key, on);
			fitPanel();
		});
		return box;
	};

	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(6, 6, 6, 6);

	auto* title = new QLabel(marking ? QString::fromUtf8("<b>Vodorovné značenie V2</b>") : QString::fromUtf8("<b>Sledovanie línií V2</b>"));
	v->addWidget(title);

	m_whatRow = new QWidget;
	auto* form = new QFormLayout(m_whatRow);
	form->setContentsMargins(0, 0, 0, 0);
	form->setLabelAlignment(Qt::AlignRight);
	m_what = new QComboBox;
	if (marking)
		m_what->addItem(QString::fromUtf8("Vodorovné značenie"), int(W_MARKING));
	else
	{
		m_what->addItem(QString::fromUtf8("Automaticky (hrana / rozhranie)"), int(W_AUTO));
		m_what->addItem(QString::fromUtf8("Hrana povrchov (obrubník, päta steny)"), int(W_EDGE));
		m_what->addItem(QString::fromUtf8("Rozhranie (asfalt / tráva, švy)"), int(W_BOUNDARY));
		m_what->addItem(QString::fromUtf8("Nakreslený profil (celý objekt)"), int(W_PROFILE));
	}
	m_what->setToolTip(QString::fromUtf8("Automaticky: v kliknutých bodoch sa zistí, či je tam schod povrchu alebo stena (hrana), inak sa sleduje\n"
	                                     "rozhranie (asfalt / tráva). Vodorovné značenie má vlastný nástroj „Vodorovné značenie V2“."));
	form->addRow(QString::fromUtf8("Sledovať:"), m_what);
	v->addWidget(m_whatRow);
	m_whatRow->setVisible(!marking);

	// profile
	m_profileBox = new QWidget;
	{
		auto* f = new QFormLayout(m_profileBox);
		f->setContentsMargins(0, 0, 0, 0);
		auto* row = new QHBoxLayout;
		m_profile = new QComboBox;
		m_profile->setMinimumWidth(150);
		auto* ed = new QPushButton(QString::fromUtf8("Editor…"));
		ed->setToolTip(QString::fromUtf8("Nakresliť / upraviť profil (spoločná knižnica s pôvodnou vektorizáciou)"));
		row->addWidget(m_profile, 1);
		row->addWidget(ed);
		f->addRow(QString::fromUtf8("Profil:"), row);
		m_profileOut = new QComboBox;
		m_profileOut->addItem(QString::fromUtf8("Len označené body profilu"));
		m_profileOut->addItem(QString::fromUtf8("Celý profil (línia v každom vrchole)"));
		m_profileOut->addItem(QString::fromUtf8("Celý profil + plocha (mesh)"));
		m_profileOut->setCurrentIndex(1);
		m_profileOut->setToolTip(QString::fromUtf8("Profil sa vždy sleduje celý (všetky jeho vrcholy naraz). Tu sa volí, čo sa uloží:\n"
		                                           " • len línie bodov označených na sledovanie\n • línie všetkých vrcholov\n • aj plochu (mesh) natiahnutú po profile"));
		f->addRow(QString::fromUtf8("Výstup:"), m_profileOut);
		connect(ed, &QPushButton::clicked, this, &TraceV2Tool::editProfile);
	}
	v->addWidget(m_profileBox);
	m_markBox = new QWidget;
	{
		auto* f = new QFormLayout(m_markBox);
		f->setContentsMargins(0, 0, 0, 0);
		m_markOut = new QComboBox;
		m_markOut->addItem(QString::fromUtf8("Os čiary"));
		m_markOut->addItem(QString::fromUtf8("Obrys čiary"));
		m_markOut->addItem(QString::fromUtf8("Os + obrys"));
		m_markOut->setCurrentIndex(2);
		f->addRow(QString::fromUtf8("Značenie:"), m_markOut);
	}
	v->addWidget(m_markBox);

	auto* gp = new QWidget;
	auto* pf = new QFormLayout(gp);
	pf->setContentsMargins(4, 0, 0, 0);
	pf->setLabelAlignment(Qt::AlignRight);
	m_stepMax = spin(0.05, 5.0, 0.5, 2, 0.05, " m",
	                 QString::fromUtf8("Najdlhší krok. Na rovnej, čistej línii sa krok predlžuje až po túto hodnotu,\n"
	                                   "pri strate línie sa skracuje (polovičkuje) – koniec sa nájde presne aj pri 1 m."));
	pf->addRow(QString::fromUtf8("Krok (max):"), m_stepMax);
	m_stepMin = spin(0.005, 0.20, 0.02, 3, 0.005, " m", QString::fromUtf8("Presnosť konca: krok sa pri hľadaní konca skracuje až po túto hodnotu."));
	pf->addRow(QString::fromUtf8("Presnosť konca:"), m_stepMin);
	m_half = spin(0.05, 2.0, 0.30, 2, 0.05, " m", QString::fromUtf8("Polovičná šírka rezu naprieč líniou (okolie, ktoré sa porovnáva)."));
	pf->addRow(QString::fromUtf8("Šírka okolia ±:"), m_half);
	m_search = spin(0.01, 0.5, 0.06, 2, 0.01, " m", QString::fromUtf8("O koľko sa môže línia posunúť do strany na jeden krok (po dlhom kroku / medzere viac)."));
	pf->addRow(QString::fromUtf8("Posun do strany:"), m_search);
	m_gap = spin(0.0, 30.0, 3.0, 1, 0.5, " m",
	             QString::fromUtf8("Prekážky a medzery do tejto dĺžky sa preskočia (auto pri obrubníku, medzera prerušovanej čiary).\n"
	                               "Pokračuje sa len tam, kde línia za medzerou spoľahlivo sedí."));
	pf->addRow(QString::fromUtf8("Preklenúť medzery do:"), m_gap);
	m_conf = spin(0.30, 0.95, 0.55, 2, 0.05, "", QString::fromUtf8("Potrebná zhoda (0–1). Vyššia = opatrnejšie, skôr zastaví."));
	pf->addRow(QString::fromUtf8("Min. zhoda:"), m_conf);
	m_turn = spin(5, 90, 30, 0, 5, QString::fromUtf8(" °"), QString::fromUtf8("Ostrejšie zalomenie medzi krokmi = roh / iný prvok: línia tam končí."));
	pf->addRow(QString::fromUtf8("Max. zalomenie:"), m_turn);
	m_tol = spin(0.005, 0.10, 0.015, 3, 0.005, " m", QString::fromUtf8("Profil: body bližšie ako toto k profilu naň sedia."));
	pf->addRow(QString::fromUtf8("Tolerancia profilu:"), m_tol);
	m_align = new QComboBox;
	m_align->addItem(QString::fromUtf8("Žiadne (každá stanica)"));
	m_align->addItem(QString::fromUtf8("Priamky (vrcholy len na zlomoch)"));
	m_align->addItem(QString::fromUtf8("Priamky a oblúky"));
	m_align->setCurrentIndex(2);
	m_align->setToolTip(QString::fromUtf8("Uložená línia sa vyrovná: kde je v tolerancii priamka, ostanú len jej koncové vrcholy;\n"
	                                      "s oblúkmi sa krivky uložia ako oblúky (v DXF ako ARC / bulge, v CloudCompare zhustené)."));
	pf->addRow(QString::fromUtf8("Vyrovnanie:"), m_align);
	m_simplify = spin(0.002, 0.10, 0.02, 3, 0.005, " m", QString::fromUtf8("Ako ďaleko môže byť stanica od vyrovnanej priamky / oblúka."));
	pf->addRow(QString::fromUtf8("Tolerancia vyrovnania:"), m_simplify);
	m_both = new QCheckBox(QString::fromUtf8("Oba smery od kliknutí"));
	m_both->setChecked(true);
	pf->addRow(m_both);
	m_pieces = new QCheckBox(QString::fromUtf8("Medzery = samostatné kusy (prerušovaná čiara)"));
	m_pieces->setToolTip(QString::fromUtf8("Zapnuté: za medzerou začne nový kus (čiarky prerušovanej čiary).\nVypnuté: medzera sa premostí rovnou čiarou."));
	pf->addRow(m_pieces);
	m_smooth = new QCheckBox(QString::fromUtf8("Vyhladiť (šum riedkeho mračna)"));
	m_smooth->setChecked(true);
	m_smooth->setToolTip(QString::fromUtf8("Stanice sa vyrovnajú krivkou cez susedov (do ±1 m) – odstráni rozptyl bodov ďaleko od trajektórie.\n"
	                                       "Poloha pozdĺž línie, konce a medzery ostanú."));
	pf->addRow(m_smooth);
	v->addWidget(section(QString::fromUtf8("Parametre (v metroch)"), gp, "params", true));

	auto* gc = new QWidget;
	auto* cl = new QVBoxLayout(gc);
	cl->setContentsMargins(4, 0, 0, 0);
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
	cl->addLayout(crow);
	auto* irow = new QHBoxLayout;
	irow->addWidget(new QLabel(QString::fromUtf8("Intenzita z poľa:")));
	m_intField = new QComboBox;
	irow->addWidget(m_intField, 1);
	cl->addLayout(irow);
	cl->addWidget(hint(QString::fromUtf8("V každom bode sa váži, ktorá vlastnosť líniu najlepšie určuje (výrazné maximum, zhoda s ostatnými, "
	                                     "šum pri učení). Body náhľadu sú zafarbené podľa vlastnosti, ktorá tam viedla.")));
	v->addWidget(section(QString::fromUtf8("Vlastnosti mračna"), gc, "cues", false));

	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setTextFormat(Qt::RichText);
	m_info->setMinimumWidth(330);
	v->addWidget(m_info);
	m_result = new QLabel;
	m_result->setWordWrap(true);
	m_result->setTextFormat(Qt::RichText);
	v->addWidget(m_result);

	auto* br = new QHBoxLayout;
	auto* bOk = new QPushButton(QString::fromUtf8("Uložiť (Enter)"));
	auto* bNo = new QPushButton(QString::fromUtf8("Zahodiť (Esc)"));
	auto* bUndo = new QPushButton(QString::fromUtf8("Späť (⌫)"));
	auto* bClose = new QPushButton(QString::fromUtf8("Zavrieť"));
	br->addWidget(bOk), br->addWidget(bNo), br->addWidget(bUndo), br->addStretch(), br->addWidget(bClose);
	v->addLayout(br);
	v->addWidget(hint(QString::fromUtf8("2 kliky na líniu (smer = od 1. k 2.) → sleduje sa. Klik za koncom = pokračovať (len ak tam línia sedí). "
	                                    "Enter = uložiť, Esc = zahodiť, Backspace = späť.")));
	connect(bOk, &QPushButton::clicked, this, &TraceV2Tool::commit);
	connect(bNo, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Escape); });
	connect(bUndo, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Backspace); });
	connect(bClose, &QPushButton::clicked, this, [this]() { stop(true); });

	m_scroll = new QScrollArea;
	m_scroll->setWidget(m_content);
	m_scroll->setWidgetResizable(true);
	m_scroll->setFrameShape(QFrame::NoFrame);
	auto* outer = new QVBoxLayout(this);
	outer->setContentsMargins(0, 0, 0, 0);
	outer->addWidget(m_scroll);

	connect(m_what, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		updateUi();
		fitPanel();
	});

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Return);
	addOverriddenShortcut(Qt::Key_Enter);
	addOverriddenShortcut(Qt::Key_Backspace);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &TraceV2Tool::onShortcut);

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
	if (!m_content || !m_scroll)
		return;
	m_content->adjustSize();
	const QSize want = m_content->sizeHint();
	int maxH = 4000;
	if (m_associatedWin)
		maxH = std::max(200, m_associatedWin->qtHeight() - 16);
	const int h = std::min(want.height() + 2, maxH);
	const int w = want.width() + (want.height() + 2 > maxH ? m_scroll->verticalScrollBar()->sizeHint().width() : 0) + 2;
	setMinimumSize(0, 0);
	setMaximumSize(QWIDGETSIZE_MAX, maxH);
	resize(w, h);
}

void TraceV2Tool::updateUi()
{
	const int w = what();
	m_profileBox->setVisible(w == W_PROFILE);
	m_markBox->setVisible(m_kind == K_MARKING);
	m_tol->setEnabled(w == W_PROFILE);
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		m_cue[c]->setEnabled(w != W_PROFILE);
	m_intField->setEnabled(w != W_PROFILE);
}

void TraceV2Tool::loadSettings()
{
	QSettings s;
	s.beginGroup(settingsGroup());
	const bool marking = m_kind == K_MARKING;
	const int wi = m_what->findData(s.value("what", marking ? int(W_MARKING) : int(W_AUTO)).toInt());
	m_what->setCurrentIndex(wi >= 0 ? wi : 0);
	m_stepMax->setValue(s.value("stepMax", marking ? 1.0 : 0.5).toDouble());
	m_stepMin->setValue(s.value("stepMin", 0.02).toDouble());
	m_half->setValue(s.value("half", 0.30).toDouble());
	m_search->setValue(s.value("search", 0.06).toDouble());
	m_gap->setValue(s.value("gap", marking ? 15.0 : 3.0).toDouble());
	m_conf->setValue(s.value("conf", 0.55).toDouble());
	m_turn->setValue(s.value("turn", 30.0).toDouble());
	m_tol->setValue(s.value("tol", 0.015).toDouble());
	m_simplify->setValue(s.value("alignTol", 0.02).toDouble());
	m_align->setCurrentIndex(std::clamp(s.value("align", 2).toInt(), 0, 2));
	m_both->setChecked(s.value("both", true).toBool());
	m_pieces->setChecked(s.value("pieces", marking).toBool());
	m_smooth->setChecked(s.value("smooth", true).toBool());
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
	s.setValue("tol", m_tol->value());
	s.setValue("alignTol", m_simplify->value());
	s.setValue("align", m_align->currentIndex());
	s.setValue("both", m_both->isChecked());
	s.setValue("pieces", m_pieces->isChecked());
	s.setValue("smooth", m_smooth->isChecked());
	s.setValue("profileOut", m_profileOut->currentIndex());
	s.setValue("markOut", m_markOut->currentIndex());
	int cues = 0;
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		cues |= m_cue[c]->isChecked() ? (1 << c) : 0;
	s.setValue("cues", cues);
	s.setValue("profile", m_profile->currentText());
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
	p.useCues = 0;
	for (int c = 0; c < v2::CUE_COUNT; ++c)
		p.useCues |= m_cue[c]->isChecked() ? (1 << c) : 0;
	if (w == W_PROFILE)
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

void TraceV2Tool::fillProfiles()
{
	QSettings s;
	const QString want = m_profile->count() ? m_profile->currentText() : s.value("qSlamTraceV2/profile").toString();
	m_profile->clear();
	for (const QString& n : ProfileEditor::libraryNames())
		m_profile->addItem(n);
	const int i = m_profile->findText(want);
	if (i >= 0)
		m_profile->setCurrentIndex(i);
}

void TraceV2Tool::editProfile()
{
	ProfileEditor dlg(this);
	edgecore::VecProfile P;
	if (m_profile->count() && ProfileEditor::libraryLoad(m_profile->currentText(), P))
	{
		dlg.setProfile(P);
		dlg.selectName(m_profile->currentText());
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
	dlg.exec();
	fillProfiles();
	const QString n = dlg.currentName();
	if (!n.isEmpty())
	{
		const int i = m_profile->findText(n);
		if (i >= 0)
			m_profile->setCurrentIndex(i);
	}
}

// ------------------------------------------------------------------------------------------- start / stop

void TraceV2Tool::setCloud(ccPointCloud* pc)
{
	if (pc != m_cloud)
	{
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
	setInfo(QString::fromUtf8("Mračno <b>%1</b>: %2, %3.<br>Klikni <b>prvý bod</b> na línii.")
	            .arg(m_cloud->getName())
	            .arg(hasI ? QString::fromUtf8("intenzita „%1“").arg(m_intField->currentText()) : QString::fromUtf8("<i>bez intenzity</i>"))
	            .arg(hasC ? QString::fromUtf8("farby") : QString::fromUtf8("<i>bez farieb</i>")));
	showPreview();
	const bool ok = ccOverlayDialog::start();
	fitPanel();
	return ok;
}

void TraceV2Tool::stop(bool accepted)
{
	saveSettings();
	m_delGuard.release();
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

void TraceV2Tool::onClick(int x, int y)
{
	if (!m_associatedWin || !m_cloud)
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
	if (m_stage == 0)
	{
		m_first = P;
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
		traceNew(m_first, P);
		return;
	}
	continueAt(P);
}

void TraceV2Tool::onShortcut(int key)
{
	if (key == Qt::Key_Escape)
	{
		if (m_cur.active || m_stage == 1)
		{
			discard();
			setInfo(QString::fromUtf8("Zahodené. Klikni <b>prvý bod</b> na línii."));
		}
		else
			stop(true);
	}
	else if (key == Qt::Key_Return || key == Qt::Key_Enter)
		commit();
	else if (key == Qt::Key_Backspace)
		undo();
}

// ------------------------------------------------------------------------------------------- tracing

void TraceV2Tool::traceNew(const Vertex& a, const Vertex& b)
{
	edgecore::PointSource* src = source();
	if (!src)
		return;
	const v2::Params p = params();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	Current C;
	C.profile = what() == W_PROFILE;
	QString err;
	if (C.profile)
	{
		edgecore::VecProfile P;
		if (!m_profile->count() || !ProfileEditor::libraryLoad(m_profile->currentText(), P))
			err = QString::fromUtf8("Nie je vybraný profil – nakresli ho v Editore.");
		else
		{
			C.profileName = m_profile->currentText();
			C.prof = v2::traceProfile(*src, P, a, b, p, m_tol->value());
			if (!C.prof.ok)
				err = QString::fromUtf8("Profil „%1“ sa pri kliknutiach nenašiel (%2). Klikni bližšie k prvku alebo skontroluj profil (Editor → Zachytiť rez).")
				          .arg(C.profileName, whyText(C.prof.error));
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
		showPreview();
		setInfo("<font color='#c03030'>" + err + "</font><br>Klikni <b>prvý bod</b> znova.");
		return;
	}
	C.active = true;
	m_undo.clear();
	m_cur = C;
	updateExtras();
	m_stage = 2;
	showPreview();
	setInfo(summary());
	m_app->dispToConsole(tag() + QString(summary()).replace("<br>", " | ").remove(QRegularExpression("<[^>]*>")).replace("&nbsp;", " "));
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

const std::vector<v2::Station>& TraceV2Tool::stations() const
{
	return m_cur.profile ? m_cur.prof.st : m_cur.line.st;
}

void TraceV2Tool::discard()
{
	m_cur = Current();
	m_undo.clear();
	m_stage = 0;
	showPreview();
}

bool TraceV2Tool::undo()
{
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
		setInfo(QString::fromUtf8("Zahodené. Klikni <b>prvý bod</b> na línii."));
		return true;
	}
	// the last stored result
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	while (root && !m_done.empty())
	{
		const unsigned id = m_done.back();
		m_done.pop_back();
		if (ccHObject* o = root->find(id))
		{
			const QString name = o->getName();
			m_app->removeFromDB(o);
			setInfo(QString::fromUtf8("Odstránené: %1").arg(name));
			return true;
		}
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
	const double tol = m_simplify->value();
	auto simplify = [this, tol](const std::vector<Vertex>& L) { return m_align->currentIndex() > 0 ? edgecore::simplifyPolyline(L, tol) : L; };
	QString layer;
	ccHObject* holder = nullptr;
	const double len = m_cur.profile ? m_cur.prof.length : m_cur.line.length;
	if (m_cur.profile)
	{
		const v2::ProfileResult& R = m_cur.prof;
		layer = "PROFILY";
		holder = new ccHObject(QString::fromUtf8("Profil V2 %1  %2  (%3 m)").arg(m_counter).arg(m_cur.profileName).arg(len, 0, 'f', 2));
		holder->setMetaData("SN_layer", layer);
		const int out = m_profileOut->currentIndex();
		std::vector<size_t> verts;
		if (out == 0)
			verts = R.followed;
		else
			for (size_t k = 0; k < R.used.v.size(); ++k)
				verts.push_back(k);
		static const ccColor::Rgba cols[] = {ccColor::Rgba(255, 120, 0, 255), ccColor::Rgba(0, 200, 255, 255), ccColor::Rgba(255, 0, 200, 255),
		                                     ccColor::Rgba(120, 255, 0, 255)};
		// one polyline per vertex and piece
		for (size_t f = 0; f < verts.size(); ++f)
		{
			const size_t vi = verts[f];
			std::vector<Vertex> L;
			for (size_t k = 0; k < R.st.size(); ++k)
			{
				if (k && R.st[k].piece != R.st[k - 1].piece)
				{
					if (ccPolyline* pl = outputPolyline(L, false, QString::fromUtf8("Vrchol %1").arg(vi + 1), QColor(cols[f % 4].r, cols[f % 4].g, cols[f % 4].b), layer))
						holder->addChild(pl);
					L.clear();
				}
				if (vi < R.section[k].size())
					L.push_back(R.section[k][vi]);
			}
			const auto& pv = R.used.v[vi];
			if (ccPolyline* pl = outputPolyline(L, false, QString::fromUtf8("Vrchol %1 (%2 / %3 cm)").arg(vi + 1).arg(pv.x * 100, 0, 'f', 1).arg(pv.y * 100, 0, 'f', 1),
			                                    QColor(cols[f % 4].r, cols[f % 4].g, cols[f % 4].b), layer))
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
		for (const auto& piece : piecesOf(R.st))
		{
			++n;
			if (piece.size() < 2)
				continue;
			const QString pname = R.pieces > 1 ? QString::fromUtf8("Kus %1 (%2 m)").arg(n).arg(polyLength(piece), 0, 'f', 2)
			                                   : QString::fromUtf8("%1 (%2 m)").arg(marking ? QString::fromUtf8("Čiara") : QString::fromUtf8("Línia")).arg(polyLength(piece), 0, 'f', 2);
			if (markOut != 1)
				if (ccPolyline* pl = outputPolyline(piece, false, pname + (marking ? QString::fromUtf8(" – os") : QString()), QColor(255, 140, 0), layer))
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
		m_app->addToDB(group, false, true, false, true);
	else if (subNew)
		m_app->addToDB(sub, false, true, false, true);
	else
		m_app->addToDB(holder, false, true, false, true);
	m_done.push_back(holder->getUniqueID());
	const QString msg = QString::fromUtf8("Uložené: %1").arg(holder->getName());
	m_app->dispToConsole(tag() + msg);
	discard();
	setInfo(msg + QString::fromUtf8(". Klikni <b>prvý bod</b> ďalšej línie."));
	m_app->updateUI();
}

ccPolyline* TraceV2Tool::outputPolyline(const std::vector<Vertex>& L, bool closed, const QString& name, const QColor& color, const QString& layer) const
{
	if (L.size() < 2 || !m_cloud)
		return nullptr;
	const double tol = m_simplify->value();
	const ccColor::Rgba col(static_cast<ColorCompType>(color.red()), static_cast<ColorCompType>(color.green()), static_cast<ColorCompType>(color.blue()), 255);
	switch (m_align->currentIndex())
	{
	case 1: // straight stretches: vertices only where the line bends more than the tolerance
		return makePolyline(edgecore::simplifyPolyline(L, tol), closed, name, col, layer, *m_cloud);
	case 2: // straight stretches and arcs (the DXF export writes the arcs, CloudCompare shows them densified)
	{
		const std::vector<edgecore::ArcVertex> A = edgecore::fitLinesArcs(L, tol);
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
		return makePolyline(L, closed, name, col, layer, *m_cloud);
	}
}

void TraceV2Tool::updateExtras()
{
	m_cur.extraTxt.clear();
	m_cur.extraMeta.clear();
	if (!m_cur.active || m_cur.profile)
		return;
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

void TraceV2Tool::showPreview()
{
	clearPreview();
	if (!m_cloud)
		return;
	if (m_prevMarks)
		m_prevMarks->clear();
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
			// cross-sections every ~1 m
			double acc = 1e9;
			for (size_t k = 0; k < R.section.size(); ++k)
			{
				if (k)
					acc += vdist(R.st[k].pos, R.st[k - 1].pos);
				if (acc < 1.0 && k + 1 < R.section.size())
					continue;
				acc = 0;
				if (ccPolyline* pl = makePolyline(R.section[k], R.used.closed, "V2 section", ccColor::Rgba(255, 255, 255, 255), QString(), *m_cloud))
				{
					pl->setWidth(1);
					m_prevLines.push_back(pl);
				}
			}
		}
		else
			for (const auto& piece : piecesOf(st))
				if (ccPolyline* pl = makePolyline(piece, false, "V2 preview", ccColor::Rgba(255, 140, 0, 255), QString(), *m_cloud))
					m_prevLines.push_back(pl);
	}
	for (ccPolyline* pl : m_prevLines)
	{
		pl->setWidth(pl->getName() == "V2 section" ? 1 : 3);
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
		if (m_cur.active)
			for (const auto& s : st)
			{
				int best = 0;
				for (int c = 1; c < v2::CUE_COUNT; ++c)
					if (s.w[size_t(c)] > s.w[size_t(best)])
						best = c;
				addMark(s.pos, s.bridged ? ccColor::Rgb(150, 150, 150) : kCueColor[best]);
			}
		m_prevMarks->showColors(true);
	}
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

// ------------------------------------------------------------------------------------------- texts

QString TraceV2Tool::stopText(const std::string& s)
{
	if (s == "end")
		return QString::fromUtf8("koniec línie");
	if (s == "no points")
		return QString::fromUtf8("koniec mračna");
	if (s == "max length")
		return QString::fromUtf8("max. dĺžka");
	if (s == "start")
		return QString::fromUtf8("len jedným smerom");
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
		what = m_kind == K_MARKING ? QString::fromUtf8("Značenie") : QString::fromUtf8("Línia – %1").arg(QString::fromUtf8(names[std::clamp(int(m_cur.mode), 0, 3)]));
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
	if (!m_cur.profile && n)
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
	html += QString::fromUtf8("<br><b>Enter</b> = uložiť, <b>Esc</b> = zahodiť, klik za koncom = pokračovať, <b>Backspace</b> = späť.");
	return html;
}

void TraceV2Tool::setInfo(const QString& html)
{
	m_info->setText(html);
	m_result->clear();
	fitPanel();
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
	// _PROFILE = "name|text of the profile (lines separated by /)", _PROFILE_OUT = output index
	if (const char* pr = std::getenv("SLAMKIT_TRACEV2_TEST_PROFILE"))
	{
		const QStringList nt = QString::fromUtf8(pr).split('|');
		edgecore::VecProfile P;
		if (nt.size() == 2 && edgecore::vecProfileFromText(QString(nt[1]).replace('/', '\n').toStdString(), P))
		{
			ProfileEditor::librarySave(nt[0], P);
			fillProfiles();
			m_profile->setCurrentIndex(m_profile->findText(nt[0]));
		}
	}
	if (const char* po = std::getenv("SLAMKIT_TRACEV2_TEST_PROFILE_OUT"))
		m_profileOut->setCurrentIndex(atoi(po));
	std::vector<Vertex> clicks;
	if (const char* c = std::getenv("SLAMKIT_TRACEV2_TEST_CLICKS"))
		for (const QString& part : QString(c).split(';', Qt::SkipEmptyParts))
		{
			const QStringList xyz = part.split(',');
			if (xyz.size() == 3)
				clicks.push_back({xyz[0].toDouble(), xyz[1].toDouble(), xyz[2].toDouble()});
		}
	int delay = 800;
	for (const Vertex& P : clicks)
	{
		QTimer::singleShot(delay, this, [this, P]() { handlePoint(P); });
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
			lines += QString("%1 %2 %3 %4 %5\n").arg(s.pos[0], 0, 'f', 4).arg(s.pos[1], 0, 'f', 4).arg(s.pos[2], 0, 'f', 4).arg(s.piece).arg(s.bridged ? 1 : 0);
		if (std::getenv("SLAMKIT_TRACEV2_TEST_COMMIT"))
			commit();
		if (const char* out = std::getenv("SLAMKIT_TRACEV2_TEST_OUT"))
		{
			QFile f(QString::fromLocal8Bit(out));
			if (f.open(QIODevice::WriteOnly | QIODevice::Text))
			{
				QTextStream ts(&f);
				ts << text << "\n---\n" << lines << "---\n" << QString(m_info->text()).remove(QRegularExpression("<[^>]*>")) << "\n";
			}
		}
		if (const char* e = std::getenv("SLAMKIT_TRACEV2_TEST_EXIT"))
			QTimer::singleShot(atoi(e), qApp, []() { qApp->exit(0); });
	});
}
