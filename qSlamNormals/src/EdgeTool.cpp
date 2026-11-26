#include "EdgeTool.h"
#include "EdgeExport.h"
#include "CCCompat.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccColorScalesManager.h>
#include <ccCylinder.h>
#include <ccGLMatrix.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QDateTime>
#include <QFile>
#include <QFileDialog>
#include <QTextStream>
#include <QButtonGroup>
#include <QComboBox>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QListWidget>
#include <QMainWindow>
#include <QPixmap>
#include <QProgressDialog>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <thread>

namespace
{
const char* kGroup = "qSlamNormals/EdgeTool";
constexpr double kPi = 3.14159265358979323846;
constexpr size_t kMaxPreviewPoints = 200000;
constexpr double kHorizontalNz = 0.866; //!< |n_z| above this = floor / ceiling (30 deg)

//! the depth-buffer read under the cursor is protected in ccGLWindowInterface: a pointer to it can
//! legally be formed through a derived class (never instantiated) and then called on any window
struct GLWinAccess : ccGLWindowInterface
{
	static auto click3DPos()
	{
		return &GLWinAccess::getClick3DPos;
	}
};

QString tag()
{
	return QStringLiteral("[Hrany] ");
}

QString errorSk(const std::string& e)
{
	if (e == "planes nearly parallel")
		return "Roviny sú takmer rovnobežné (alebo obe kliknutia padli na tú istú rovinu) – klikni na inú plochu, ďalej od hrany.";
	if (e == "no points near the line" || e == "planes do not meet")
		return "Roviny sa nestretávajú – pri priesečníku nemajú body (napr. dve vzdialené steny). Skús iné plochy.";
	if (e == "only pieces shorter than the minimum length")
		return "Spoločný úsek rovín je kratší ako 10 cm.";
	if (e == "plane too small")
		return "Z kliknutého bodu sa nedala vytvoriť rovina (malá alebo členitá plocha) – klikni na rovnú časť plochy.";
	if (e == "seed has no normal")
		return "Kliknutý bod nemá normálu.";
	if (e == "no terrain classification")
		return "Mračno nemá klasifikovaný terén – spusti „Klasifikácia terénu“.";
	if (e == "no terrain points around the click")
		return "Okolo kliknutia nie sú body terénu.";
	if (e == "two terrain picks")
		return "Obe kliknutia padli na terén – jedno musí byť na stene.";
	if (e == "plane not steep enough for a wall")
		return "S terénom sa pretína len stena (strmá rovina), nie podlaha ani strecha.";
	if (e == "no terrain in front of the wall")
		return "Pred stenou (na strane kliknutia na terén) nie sú body terénu, alebo stena nesiaha k terénu.";
	if (e == "no terrain at a corner")
		return "Pri niektorom rohu chýba terén.";
	if (e == "corner not vertical")
		return "Susedné steny sa nepretínajú v zvislom rohu.";
	return QString::fromStdString(e);
}

const ccColor::Rgba& paletteColor(int i)
{
	static const ccColor::Rgba palette[] = {ccColor::Rgba(40, 110, 255, 255), ccColor::Rgba(40, 200, 80, 255),  ccColor::Rgba(230, 60, 200, 255),
	                                        ccColor::Rgba(0, 200, 220, 255),  ccColor::Rgba(240, 150, 30, 255), ccColor::Rgba(150, 90, 230, 255),
	                                        ccColor::Rgba(120, 200, 40, 255), ccColor::Rgba(230, 70, 70, 255)};
	return palette[size_t(std::max(0, i)) % 8];
}

//! polyline in global frame of `ref`, with a layer tag (used by the DXF export)
ccPolyline* makePolyline(const std::vector<edgecore::Vertex>& L, bool closed, const QString& name, const ccColor::Rgba& color, const QString& layer,
                         const ccPointCloud& ref)
{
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
		delete vert;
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
	pl->setMetaData("SN_layer", layer);
	return pl;
}

double lengthOf(const std::vector<edgecore::Vertex>& L, bool closed)
{
	double len = 0;
	for (size_t k = 1; k <= L.size(); ++k)
	{
		if (k == L.size() && !closed)
			break;
		const auto& a = L[k - 1];
		const auto& b = L[k % L.size()];
		len += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
	}
	return len;
}

} // namespace

// =====================================================================================
// construction

EdgeTool::EdgeTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Hrany a útvary");

	m_info = new QLabel;
	m_info->setWordWrap(true);
	m_info->setMinimumWidth(300);

	auto spin = [](double lo, double hi, double val, int dec, double stepv, const QString& suffix, const QString& tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi);
		s->setDecimals(dec);
		s->setSingleStep(stepv);
		s->setValue(val);
		s->setSuffix(suffix);
		s->setToolTip(tip);
		return s;
	};
	m_angle = spin(1, 45, 10, 0, 1, " °", "Bod patrí rovine, ak jeho normála zviera s normálou roviny menší uhol.\n"
	                                     "Zmena sa prejaví po prepočítaní rovín (pri ďalšom kliknutí).");
	m_dist = spin(0.2, 20, 2, 1, 0.5, " cm", "Bod patrí rovine, ak je od nej bližšie ako táto hodnota.\n"
	                                       "Zmena sa prejaví po prepočítaní rovín (pri ďalšom kliknutí).");
	m_range = spin(0, 500, 0, 1, 1, " m", "Z plochy sa použije len časť do tejto vzdialenosti od kliknutého bodu\n"
	                                     "(napr. pri dlhej alebo mierne zakrivenej stene). 0 = celá plocha.");
	m_range->setSpecialValueText("bez limitu");
	m_gap = spin(0, 20, 0.3, 2, 0.1, " m", "Medzery v hrane (chýbajúce body jednej z rovín) do tejto dĺžky sa premostia,\n"
	                                       "dlhšie (napr. dvere) hranu rozdelia");
	m_split = new QCheckBox("Rozdeliť hranu pri otvoroch");
	m_split->setChecked(true);
	m_keepFirst = new QCheckBox("Ponechať prvú rovinu (hrana) / podlahu a strop (útvar)");
	m_showPlanes = new QCheckBox("Zobraziť vybrané roviny");
	m_showPlanes->setChecked(true);

	// ---- mode + tool (the tool list depends on the mode)
	m_modeInt = new QRadioButton("Interiér");
	m_modeExt = new QRadioButton("Exteriér");
	m_modeInt->setToolTip("Miestnosti, steny, podlahy, stropy, otvory, potrubia");
	m_modeExt->setToolTip("Fasády, terén (päta steny, objekt na teréne), obrubníky a iné línie, stĺpy");
	m_modeInt->setChecked(true);
	m_tool = new QComboBox;

	// ---- terrain (exterior)
	m_groundField = new QComboBox;
	m_groundField->setToolTip("Pole mračna, ktoré určuje terén: „SN Ground“ z Klasifikácie terénu, alebo „Classification“\n"
	                          "(LAS klasifikácia, napr. uložená z TreeSeg alebo z iného softvéru – terén = trieda 2)");
	m_groundValue = new QDoubleSpinBox;
	m_groundValue->setRange(-1e6, 1e6);
	m_groundValue->setDecimals(0);
	m_groundValue->setValue(2);
	m_groundValue->setToolTip("Hodnota poľa pre terén (SN Ground = 1, LAS Classification = 2)");
	m_groundInfo = new QLabel;
	m_groundInfo->setWordWrap(true);
	m_groundPanel = new QWidget;

	// ---- line tracing panel
	m_trStep = spin(2, 100, 10, 0, 1, " cm", "Vzdialenosť meracích miest pozdĺž línie");
	m_trHalf = spin(5, 100, 25, 0, 5, " cm", "Polovica šírky priečneho profilu okolo línie, ktorý sa sleduje (obrubník: 20–30 cm)");
	m_trConf = spin(20, 95, 55, 0, 5, " %", "Pod touto zhodou profilu s naučeným profilom sa línia považuje za stratenú");
	m_trGap = spin(0, 10, 0.6, 2, 0.1, " m", "Stratené úseky do tejto dĺžky sa premostia rovno, dlhšie línia ukončí");
	m_trTol = spin(0, 20, 1, 1, 0.5, " cm", "Zjednodušenie výslednej polylínie (vrcholy, ktoré sa od nej odchyľujú menej, sa vynechajú)");
	m_tracePanel = new QWidget;
	{
		auto* tf = new QFormLayout(m_tracePanel);
		tf->setContentsMargins(0, 0, 0, 0);
		tf->addRow("Krok:", m_trStep);
		tf->addRow("Šírka profilu ±:", m_trHalf);
		tf->addRow("Min. zhoda:", m_trConf);
		tf->addRow("Premostiť do:", m_trGap);
		tf->addRow("Zjednodušenie:", m_trTol);
		auto* hint = new QLabel("Klikni 2 body na línii (napr. päta obrubníka). Klik za koniec = pokračovať tým smerom, klik na čiaru = "
		                        "odtiaľto znova (zvyšok sa oreže), Enter = hotovo, Backspace = späť, Esc = zahodiť.");
		hint->setWordWrap(true);
		tf->addRow(hint);
	}

	// ---- pipe panel
	m_pipeMax = spin(0.05, 3, 1.2, 2, 0.1, " m", "Najväčší hľadaný priemer");
	m_pipeGap = spin(0, 5, 0.5, 2, 0.1, " m", "Zakryté úseky rúry do tejto dĺžky sa premostia");
	m_pipePanel = new QWidget;
	{
		auto* pf = new QFormLayout(m_pipePanel);
		pf->setContentsMargins(0, 0, 0, 0);
		pf->addRow("Max. priemer:", m_pipeMax);
		pf->addRow("Premostiť do:", m_pipeGap);
		auto* hint = new QLabel("Klikni na rúru (stĺp, zábradlie…): nájde sa valec a sleduje sa pozdĺž osi aj cez kolená. "
		                        "Výsledok: os (vrstva POTRUBIA) s priemerom v názve a valce na kontrolu.");
		hint->setWordWrap(true);
		pf->addRow(hint);
	}

	// ---- edge panel
	m_modeStraight = new QRadioButton("Priamka – priesečník celých rovín");
	m_modeStraight->setToolTip("Každá plocha sa nahradí jednou rovinou, hrana je ich priesečník: jedna úsečka (alebo viac, ak ju prerušia\n"
	                           "otvory). Najpresnejšie pre rovné steny a podlahy.");
	m_modeTraced = new QRadioButton("Lomená – sleduje skutočný tvar hrany");
	m_modeTraced->setToolTip("Plochy sa rozrastú aj po prehnutej/zvlnenej časti a hrana sa zmeria v krokoch pozdĺž priesečníka\n"
	                         "(lokálne roviny pri hrane). Vrchol pribudne tam, kde sa skutočná hrana odkloní viac ako o toleranciu.");
	auto* modeGroup = new QButtonGroup(this);
	modeGroup->addButton(m_modeStraight);
	modeGroup->addButton(m_modeTraced);
	m_modeStraight->setChecked(true);
	m_tol = spin(0, 50, 2, 1, 0.5, " cm", "Vrchol sa pridá tam, kde sa skutočná hrana odchyľuje od lomenej čiary viac ako o túto hodnotu.\n"
	                                     "0 = vrchol v každom kroku merania.");
	m_stepLen = spin(5, 200, 25, 0, 5, " cm", "Vzdialenosť meraní pozdĺž hrany = najkratšia možná strana lomenej čiary");
	m_edgePanel = new QWidget;
	{
		auto* mv = new QVBoxLayout(m_edgePanel);
		mv->setContentsMargins(0, 0, 0, 0);
		mv->setSpacing(2);
		mv->addWidget(m_modeStraight);
		mv->addWidget(m_modeTraced);
		auto* traceForm = new QFormLayout;
		traceForm->setContentsMargins(18, 0, 0, 0);
		traceForm->addRow("Tolerancia zlomu:", m_tol);
		traceForm->addRow("Krok merania:", m_stepLen);
		mv->addLayout(traceForm);
	}

	// ---- shape panel
	m_list = new QListWidget;
	m_list->setMinimumHeight(90);
	m_list->setMaximumHeight(140);
	m_list->setToolTip("Vybrané roviny. Delete = odobrať označenú, Backspace = odobrať poslednú.");
	m_objAuto = new QRadioButton("Objekty automaticky");
	m_objAuto->setToolTip("Bočné roviny sa zoskupia do objektov podľa toho, ktoré sa navzájom dotýkajú (steny jedného stĺpa)");
	m_objManual = new QRadioButton("Ručne");
	m_objManual->setToolTip("Bočné roviny patria k aktuálnemu objektu; tlačidlom „Ďalší objekt“ sa začne nový");
	auto* objGroup = new QButtonGroup(this);
	objGroup->addButton(m_objAuto);
	objGroup->addButton(m_objManual);
	m_objAuto->setChecked(true);
	m_btnNextObj = new QPushButton("Ďalší objekt");
	m_clickOrder = new QCheckBox("Poradie strán podľa klikania (nekonvexný tvar)");
	m_clickOrder->setToolTip("Inak sa bočné roviny objektu zoradia automaticky dookola stredu (stačí pre stĺpy a konvexné miestnosti).\n"
	                         "Pri tvare L a pod. klikaj steny postupne dookola a zapni túto voľbu.");
	auto* btnClose = new QPushButton("Uzavrieť (Enter)");
	auto* btnRemove = new QPushButton("Odobrať označenú");
	btnRemove->setToolTip("Odobrať označenú rovinu zo zoznamu (Delete); Backspace odoberie poslednú");
	m_shapePanel = new QWidget;
	{
		auto* sv = new QVBoxLayout(m_shapePanel);
		sv->setContentsMargins(0, 0, 0, 0);
		sv->setSpacing(3);
		sv->addWidget(m_list);
		auto* objRow = new QHBoxLayout;
		objRow->addWidget(m_objAuto);
		objRow->addWidget(m_objManual);
		objRow->addWidget(m_btnNextObj);
		sv->addLayout(objRow);
		sv->addWidget(m_clickOrder);
		auto* sb = new QHBoxLayout;
		sb->addWidget(btnClose);
		sb->addWidget(btnRemove);
		sv->addLayout(sb);
	}

	// ---- deviation panel
	m_refFit = new QRadioButton("vyrovnaná rovina (rovinnosť)");
	m_refFit->setToolTip("Odchýlky od roviny vyrovnanej metódou najmenších štvorcov");
	m_refLevel = new QRadioButton("vodorovná / zvislá");
	m_refLevel->setToolTip("Podlaha / strop: odchýlky od vodorovnej roviny v priemernej výške.\n"
	                       "Stena: odchýlky od zvislej roviny (smer steny z vyrovnania).");
	auto* refGroup = new QButtonGroup(this);
	refGroup->addButton(m_refFit);
	refGroup->addButton(m_refLevel);
	m_refFit->setChecked(true);
	auto* btnReport = new QPushButton("Uložiť protokol…");
	connect(btnReport, &QPushButton::clicked, this, &EdgeTool::saveReport);
	m_devPanel = new QWidget;
	{
		auto* dv = new QVBoxLayout(m_devPanel);
		dv->setContentsMargins(0, 0, 0, 0);
		dv->setSpacing(2);
		dv->addWidget(new QLabel("Referenčná rovina:"));
		auto* rr = new QHBoxLayout;
		rr->addWidget(m_refFit);
		rr->addWidget(m_refLevel);
		dv->addLayout(rr);
		auto* br = new QHBoxLayout;
		br->addStretch();
		br->addWidget(btnReport);
		dv->addLayout(br);
	}

	// ---- room panel
	m_minWall = spin(0.3, 10, 1.0, 2, 0.1, " m", "Kratšie zvislé plochy (stĺpy, nábytok) sa za stenu miestnosti nepovažujú");
	m_roomCeiling = new QCheckBox("Aj strop (hranol miestnosti)");
	m_roomCeiling->setChecked(true);
	m_roomPanel = new QWidget;
	{
		auto* rf = new QFormLayout(m_roomPanel);
		rf->setContentsMargins(0, 0, 0, 0);
		rf->addRow("Min. dĺžka steny:", m_minWall);
		rf->addRow(m_roomCeiling);
	}

	// ---- openings panel
	m_openMin = spin(0.1, 3, 0.4, 2, 0.05, " m", "Menšie otvory (šírka alebo výška) sa ignorujú");
	m_openPanel = new QWidget;
	{
		auto* of = new QFormLayout(m_openPanel);
		of->setContentsMargins(0, 0, 0, 0);
		of->addRow("Min. rozmer otvoru:", m_openMin);
		auto* hint = new QLabel("Otvor = diera v stene, cez ktorú skener videl za stenu. Tiene nábytku pred stenou sa vynechajú.");
		hint->setWordWrap(true);
		of->addRow(hint);
	}

	// ---- common settings
	auto* form = new QFormLayout;
	form->addRow("Uhol normál:", m_angle);
	form->addRow("Vzdialenosť od roviny:", m_dist);
	form->addRow("Max. dosah:", m_range);
	form->addRow("Premostiť medzery do:", m_gap);

	m_cursorOn = new QCheckBox("3D kurzor prichytený na mračno");
	m_cursorOn->setChecked(true);
	m_hoverOn = new QCheckBox("Zvýrazniť plochu pod kurzorom");
	m_hoverOn->setChecked(true);
	m_terrainOn = new QCheckBox("Klik na terén = terén (nerovná plocha)");
	m_terrainOn->setChecked(true);
	m_terrainOn->setToolTip("Bod klasifikovaný ako terén (pole „SN Ground“ z Klasifikácie terénu) sa nevyberie ako rovina, ale ako terén:\n"
	                        "• hrana stena + terén = päta steny, ktorá sleduje terén (lomená čiara v rovine steny),\n"
	                        "• útvar zo stien + terén = obrys dole položený na teréne, rohy vo výške terénu.\n"
	                        "Vypni, ak chceš z terénu (alebo podlahy) vybrať obyčajnú rovinu.");
	m_cursorLine1 = new QLabel(" ");
	m_cursorLine2 = new QLabel(" ");
	for (QLabel* l : {m_cursorLine1, m_cursorLine2})
	{
		QFont f = l->font();
		f.setPointSizeF(f.pointSizeF() * 0.9);
		l->setFont(f);
		l->setWordWrap(false);
		l->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed); // never widens the panel
		l->setFixedHeight(QFontMetrics(f).lineSpacing() + 2);
	}

	m_joinDist = spin(0.05, 5, 0.5, 2, 0.1, " m", "Konce hrán sa predĺžia / skrátia do spoločného rohu, ak sú od neho najviac takto ďaleko");
	auto* btnJoin = new QPushButton("Spojiť rohy");
	btnJoin->setToolTip("Predĺži / skráti susedné hrany do spoločných rohov a spojí ich do súvislých polylínií\n"
	                    "(nový objekt; pôvodné hrany sa skryjú, Späť ich vráti)");
	auto* btnDxf = new QPushButton("Export DXF…");
	btnDxf->setToolTip("Hrany a útvary do DXF s vrstvami, 3D alebo 2D pôdorys");
	connect(btnJoin, &QPushButton::clicked, this, &EdgeTool::joinCorners);
	connect(btnDxf, &QPushButton::clicked, this, &EdgeTool::exportDxf);

	auto* btnNew = new QPushButton("Znova");
	btnNew->setToolTip("Zabudnúť vybrané roviny a začať od začiatku (Esc)");
	auto* btnUndo = new QPushButton("Späť");
	btnUndo->setToolTip("Odstrániť poslednú vytvorenú hranu / útvar");
	auto* btnDone = new QPushButton("Hotovo");

	auto hline = []() {
		auto* l = new QFrame;
		l->setFrameShape(QFrame::HLine);
		l->setFrameShadow(QFrame::Sunken);
		return l;
	};

	auto* v = new QVBoxLayout(this);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(5);
	auto* modeRow = new QHBoxLayout;
	modeRow->addWidget(new QLabel("Režim:"));
	modeRow->addWidget(m_modeInt);
	modeRow->addWidget(m_modeExt);
	modeRow->addStretch();
	v->addLayout(modeRow);
	auto* toolRow = new QHBoxLayout;
	toolRow->addWidget(new QLabel("Nástroj:"));
	toolRow->addWidget(m_tool, 1);
	v->addLayout(toolRow);
	v->addWidget(m_info);
	v->addWidget(hline());
	v->addWidget(m_edgePanel);
	v->addWidget(m_shapePanel);
	v->addWidget(m_roomPanel);
	v->addWidget(m_openPanel);
	v->addWidget(m_devPanel);
	v->addWidget(m_tracePanel);
	v->addWidget(m_pipePanel);
	v->addWidget(hline());
	{
		auto* gl = new QVBoxLayout(m_groundPanel);
		gl->setContentsMargins(0, 0, 0, 0);
		gl->setSpacing(2);
		gl->addWidget(m_terrainOn);
		auto* gr = new QHBoxLayout;
		gr->addWidget(new QLabel("Terén z poľa:"));
		gr->addWidget(m_groundField, 1);
		gr->addWidget(new QLabel("="));
		gr->addWidget(m_groundValue);
		gl->addLayout(gr);
		gl->addWidget(m_groundInfo);
	}
	v->addWidget(m_groundPanel);
	v->addLayout(form);
	v->addWidget(m_split);
	v->addWidget(m_keepFirst);
	v->addWidget(m_showPlanes);
	v->addWidget(m_cursorOn);
	v->addWidget(m_hoverOn);
	v->addWidget(m_cursorLine1);
	v->addWidget(m_cursorLine2);
	v->addWidget(hline());
	auto* outRow = new QHBoxLayout;
	outRow->addWidget(btnJoin);
	outRow->addWidget(new QLabel("do"));
	outRow->addWidget(m_joinDist);
	outRow->addStretch();
	outRow->addWidget(btnDxf);
	v->addLayout(outRow);
	auto* buttons = new QHBoxLayout;
	buttons->addWidget(btnNew);
	buttons->addWidget(btnUndo);
	buttons->addStretch();
	buttons->addWidget(btnDone);
	v->addLayout(buttons);

	// ---- signals
	connect(m_tool, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		if (m_tool->signalsBlocked())
			return;
		(exterior() ? m_toolExt : m_toolInt) = currentTool();
		onToolChanged();
	});
	connect(m_modeExt, &QRadioButton::toggled, this, [this](bool) { fillToolCombo(exterior() ? m_toolExt : m_toolInt); });
	connect(m_groundField, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		const QString f = m_groundField->currentText();
		if (f == "SN Ground")
			m_groundValue->setValue(1);
		else if (f.compare("Classification", Qt::CaseInsensitive) == 0)
			m_groundValue->setValue(2);
		applyGroundSource();
	});
	connect(m_groundValue, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { applyGroundSource(); });
	auto updateMode = [this]() {
		m_tol->setEnabled(m_modeTraced->isChecked());
		m_stepLen->setEnabled(m_modeTraced->isChecked());
	};
	connect(m_modeTraced, &QRadioButton::toggled, this, updateMode);
	connect(m_modeTraced, &QRadioButton::toggled, this, [this](bool) {
		if (m_processing)
		{
			resetPicks(false); // planes come from another segmentation in the other mode
			setHoverRegion(-1);
		}
	});
	auto paramsChanged = [this]() {
		setHoverRegion(-1); // the segmentation will be recomputed at the next click
	};
	connect(m_angle, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, paramsChanged);
	connect(m_dist, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, paramsChanged);
	connect(m_objManual, &QRadioButton::toggled, this, [this](bool on) {
		m_btnNextObj->setEnabled(on);
		refreshPlaneList();
	});
	connect(m_btnNextObj, &QPushButton::clicked, this, &EdgeTool::nextObject);
	connect(btnClose, &QPushButton::clicked, this, &EdgeTool::closeShape);
	connect(btnRemove, &QPushButton::clicked, this, &EdgeTool::removeSelectedShapePlane);
	connect(m_list, &QListWidget::currentRowChanged, this, [this](int row) {
		highlightPreview(row);
		refresh();
	});
	connect(btnNew, &QPushButton::clicked, this, [this]() { resetPicks(false); });
	connect(btnUndo, &QPushButton::clicked, this, &EdgeTool::undoLast);
	connect(btnDone, &QPushButton::clicked, this, [this]() { stop(true); });
	connect(m_split, &QCheckBox::toggled, m_gap, &QWidget::setEnabled);
	connect(m_showPlanes, &QCheckBox::toggled, this, [this](bool on) {
		for (ccPointCloud* p : m_preview)
			if (p)
				p->setVisible(on);
		refresh();
	});
	connect(m_cursorOn, &QCheckBox::toggled, this, [this](bool on) {
		if (!on)
			hideCursor();
	});
	connect(m_hoverOn, &QCheckBox::toggled, this, [this](bool on) {
		if (!on)
			setHoverRegion(-1);
	});

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Return);
	addOverriddenShortcut(Qt::Key_Enter);
	addOverriddenShortcut(Qt::Key_Backspace);
	addOverriddenShortcut(Qt::Key_Delete);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &EdgeTool::onShortcut);

	m_cursorTimer = new QTimer(this);
	m_cursorTimer->setSingleShot(true);
	m_cursorTimer->setInterval(15);
	connect(m_cursorTimer, &QTimer::timeout, this, &EdgeTool::updateCursor);
	m_hoverTimer = new QTimer(this);
	m_hoverTimer->setSingleShot(true);
	m_hoverTimer->setInterval(120); // the surface highlight follows once the cursor rests
	connect(m_hoverTimer, &QTimer::timeout, this, &EdgeTool::updateHover);

	// cursor parts (2D overlay)
	const int sizes[C_COUNT] = {2, 2, 2, 3, 24, 10, 2, 2};
	for (int k = 0; k < C_COUNT; ++k)
	{
		auto* vert = new ccPointCloud("cursor vertices");
		vert->reserve(unsigned(sizes[k]));
		for (int i = 0; i < sizes[k]; ++i)
			vert->addPoint(CCVector3(0, 0, 0));
		auto* pl = new ccPolyline(vert);
		pl->reserve(unsigned(sizes[k]));
		pl->addPointIndex(0, unsigned(sizes[k]));
		pl->setClosed(k == C_RING || k == C_DOT);
		pl->addChild(vert);
		pl->set2DMode(true);
		pl->setForeground(true);
		pl->setColor(ccColor::Rgba(255, 230, 0, 255));
		pl->showColors(true);
		pl->setWidth(k == C_CROSS_H || k == C_CROSS_V ? 2 : 3);
		pl->setVisible(false);
		m_cursor[k] = pl;
	}

	loadSettings();
	updateMode();
	m_btnNextObj->setEnabled(m_objManual->isChecked());
	updatePanels();
}

EdgeTool::~EdgeTool()
{
	clearPreviews();
	setHoverRegion(-1);
	for (ccPolyline* pl : m_cursor)
		delete pl; // owns its vertices
}

void EdgeTool::setCloud(ccPointCloud* pc, std::shared_ptr<edgecore::Index> index, std::shared_ptr<const std::vector<uint32_t>> rep)
{
	m_rep = std::move(rep);
	m_tr = TraceState{};
	m_trUndo.clear();
	if (index != m_index)
	{
		m_seg[0] = edgecore::Segmentation{};
		m_seg[1] = edgecore::Segmentation{};
		m_regionNormal[0].clear();
		m_regionNormal[1].clear();
	}
	m_cloud = pc;
	m_index = std::move(index);
	m_groupID = 0;
	m_edges.clear();
	m_resultKind.clear();
	m_hiddenBy.clear();
	m_counter = 0;
	m_shapeCounter = 0;
	m_planes.clear();
	m_currentGroup = 1;
}

bool EdgeTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		m_associatedWin->signalEmitter()->disconnect(this);
	return ccOverlayDialog::linkWith(win);
}

bool EdgeTool::start()
{
	if (!m_associatedWin || !m_cloud || !m_index)
		return false;
	if (!ensureSegmentation())
		return false;
	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	connect(em, &ccGLWindowSignalEmitter::itemPicked, this, &EdgeTool::onItemPicked);
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, &EdgeTool::onMouseMoved);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | ccGLWindowInterface::INTERACT_SIG_MOUSE_MOVED);
	for (ccPolyline* pl : m_cursor)
		m_associatedWin->addToOwnDB(pl);
	m_associatedWin->setPickingMode(ccGLWindowInterface::POINT_PICKING);
	fillGroundFields();
	onToolChanged();
	return ccOverlayDialog::start();
}

void EdgeTool::stop(bool accepted)
{
	saveSettings();
	traceDiscard();
	clearPreviews();
	setHoverRegion(-1);
	m_cursorTimer->stop();
	m_hoverTimer->stop();
	hideCursor(false);
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		for (ccPolyline* pl : m_cursor)
			m_associatedWin->removeFromOwnDB(pl);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->displayNewMessage(QString(), ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 0, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		m_associatedWin->redraw(false, false);
	}
	if (!m_edges.empty())
		m_app->dispToConsole(tag() + QString("Vytvorené: %1 hrán, %2 útvarov").arg(m_counter).arg(m_shapeCounter));
	ccOverlayDialog::stop(accepted);
}

// =====================================================================================
// parameters

edgecore::GrowParams EdgeTool::growParams() const
{
	edgecore::GrowParams g;
	g.angleDeg = float(m_angle->value());
	g.distTol = float(m_dist->value() / 100.0);
	g.maxRange = float(m_range->value());
	g.signedNormals = true;
	// a closed shape is built from whole planes; a deviation map needs the whole (bent) surface
	g.followShape = devMode() || (edgeMode() && traced());
	return g;
}

edgecore::EdgeParams EdgeTool::edgeParams() const
{
	edgecore::EdgeParams e;
	e.maxGap = float(m_gap->value());
	e.split = m_split->isChecked();
	return e;
}

bool EdgeTool::traced() const
{
	return m_modeTraced->isChecked();
}

int EdgeTool::currentTool() const
{
	if (!m_tool || m_tool->currentIndex() < 0)
		return T_EDGE;
	return m_tool->currentData().toInt();
}

bool EdgeTool::exterior() const
{
	return m_modeExt && m_modeExt->isChecked();
}

bool EdgeTool::traceMode() const
{
	return currentTool() == T_TRACE;
}

bool EdgeTool::pipeMode() const
{
	return currentTool() == T_PIPE;
}

void EdgeTool::fillToolCombo(int preferTool)
{
	struct Item
	{
		int id;
		const char* name;
		const char* tip;
	};
	static const Item all[] = {
	    {T_EDGE, "Hrana z 2 rovín", "Klik na prvú a druhú rovinu → ich priesečník (priamka alebo lomená čiara); v exteriéri aj stena + terén = päta steny"},
	    {T_SHAPE, "Útvar z viacerých rovín", "Podlaha / terén (a strop) + bočné roviny jedného alebo viacerých objektov, Enter → uzavreté obrysy / hranoly"},
	    {T_ROOM, "Miestnosť jedným klikom", "Klik na podlahu vnútri miestnosti → steny, ktoré ju ohraničujú, sa nájdu samy → obrys (so stropom hranol)"},
	    {T_OPEN, "Otvory v stene", "Klik na stenu → dvere a okná ako obdĺžniky v rovine steny"},
	    {T_DEV, "Odchýlky od roviny", "Klik na stenu / podlahu → farebná mapa odchýlok od roviny + protokol"},
	    {T_TRACE, "Sledovanie línie", "2 body na línii (päta / hrana obrubníka, päta steny, schod…) → línia sa sleduje automaticky ďalej"},
	    {T_PIPE, "Potrubie / valec", "Klik na rúru, stĺp, zábradlie → os valca s priemerom, sleduje sa aj cez kolená"}};
	static const int interior[] = {T_EDGE, T_SHAPE, T_ROOM, T_OPEN, T_DEV, T_TRACE, T_PIPE};
	static const int outside[] = {T_EDGE, T_SHAPE, T_TRACE, T_PIPE, T_DEV};
	m_tool->blockSignals(true);
	m_tool->clear();
	const bool ext = exterior();
	const int* list = ext ? outside : interior;
	const size_t n = ext ? sizeof(outside) / sizeof(int) : sizeof(interior) / sizeof(int);
	int sel = 0;
	for (size_t i = 0; i < n; ++i)
		for (const Item& it : all)
			if (it.id == list[i])
			{
				m_tool->addItem(QString::fromUtf8(it.name), it.id);
				m_tool->setItemData(m_tool->count() - 1, QString::fromUtf8(it.tip), Qt::ToolTipRole);
				if (it.id == preferTool)
					sel = m_tool->count() - 1;
			}
	m_tool->setCurrentIndex(sel);
	m_tool->blockSignals(false);
	(ext ? m_toolExt : m_toolInt) = currentTool();
	if (m_groundPanel)
		m_groundPanel->setVisible(ext);
	onToolChanged();
}

void EdgeTool::fillGroundFields()
{
	m_groundField->blockSignals(true);
	m_groundField->clear();
	int sel = -1;
	if (m_cloud)
		for (unsigned i = 0; i < m_cloud->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(std::string(m_cloud->getScalarFieldName(int(i))));
			m_groundField->addItem(name);
			if (name == "SN Ground" || (sel < 0 && name.compare("Classification", Qt::CaseInsensitive) == 0))
				sel = m_groundField->count() - 1;
		}
	if (sel >= 0)
	{
		m_groundField->setCurrentIndex(sel);
		m_groundValue->setValue(m_groundField->currentText() == "SN Ground" ? 1 : 2);
	}
	m_groundField->blockSignals(false);
	applyGroundSource();
}

void EdgeTool::applyGroundSource()
{
	if (!m_index || !m_cloud)
		return;
	const int sfIdx = m_groundField->count() ? m_cloud->getScalarFieldIndexByName(m_groundField->currentText().toStdString()) : -1;
	CCCoreLib::ScalarField* sf = sfIdx >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(sfIdx)) : nullptr;
	if (!sf || !m_rep || m_rep->size() != m_index->size())
	{
		m_index->setGround({});
		m_groundInfo->setText(m_groundField->count() == 0 ? "Mračno nemá žiadne skalárne pole s terénom – spusti „Klasifikácia terénu“ alebo načítaj "
		                                                   "klasifikované mračno (pole Classification)."
		                                                 : "Vyber pole s terénom.");
		m_terrainOn->setEnabled(false);
		return;
	}
	const double v = m_groundValue->value();
	std::vector<uint8_t> flags(m_rep->size(), 0);
	size_t count = 0;
	for (size_t j = 0; j < m_rep->size(); ++j)
	{
		const uint32_t i = (*m_rep)[j];
		if (i < sf->size() && std::fabs(double(sf->getValue(i)) - v) < 0.5)
			flags[j] = 1, ++count;
	}
	m_index->setGround(std::move(flags));
	m_terrainOn->setEnabled(count > 0);
	m_groundInfo->setText(count ? QString("Terén: %1 % pracovných bodov").arg(100.0 * double(count) / double(std::max<size_t>(1, m_rep->size())), 0, 'f', 1)
	                            : QString("V poli „%1“ nie je hodnota %2.").arg(m_groundField->currentText()).arg(v));
}

bool EdgeTool::edgeMode() const
{
	return currentTool() == T_EDGE;
}

bool EdgeTool::shapeMode() const
{
	return currentTool() == T_SHAPE;
}

bool EdgeTool::roomMode() const
{
	return currentTool() == T_ROOM;
}

bool EdgeTool::openMode() const
{
	return currentTool() == T_OPEN;
}

bool EdgeTool::terrainActive() const
{
	return exterior() && m_terrainOn && m_terrainOn->isEnabled() && m_terrainOn->isChecked() && m_index && m_index->hasGround();
}

bool EdgeTool::devMode() const
{
	return currentTool() == T_DEV;
}

void EdgeTool::updatePanels()
{
	m_edgePanel->setVisible(edgeMode());
	m_shapePanel->setVisible(shapeMode());
	m_roomPanel->setVisible(roomMode());
	m_openPanel->setVisible(openMode());
	m_devPanel->setVisible(devMode());
	m_tracePanel->setVisible(traceMode());
	m_pipePanel->setVisible(pipeMode());
	m_groundPanel->setVisible(exterior());
}

bool EdgeTool::manualObjects() const
{
	return m_objManual && m_objManual->isChecked();
}

void EdgeTool::setInfo(const QString& text)
{
	m_info->setText(text);
}

void EdgeTool::refresh()
{
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

// =====================================================================================
// segmentation

int EdgeTool::segSlot() const
{
	return growParams().followShape ? 1 : 0;
}

bool EdgeTool::segmentationCurrent(int slot) const
{
	const edgecore::Segmentation& s = m_seg[slot];
	if (!s.valid())
		return false;
	const edgecore::GrowParams g = growParams();
	return std::fabs(s.params.angleDeg - g.angleDeg) < 1e-6f && std::fabs(s.params.distTol - g.distTol) < 1e-6f && s.params.followShape == g.followShape;
}

bool EdgeTool::ensureSegmentation()
{
	const int slot = segSlot();
	if (segmentationCurrent(slot))
		return true;
	if (!m_index)
		return false;

	const edgecore::GrowParams gp = growParams();
	QProgressDialog pdlg(QString("Hľadám rovinné plochy (%1 bodov)…").arg(m_index->size()), "Zrušiť", 0, 100, m_app->getMainWindow());
	pdlg.setWindowTitle("Hrany a útvary");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(0);
	pdlg.setValue(0);
	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	edgecore::Segmentation seg;
	bool ok = false;
	std::thread worker([&]() {
		try
		{
			ok = edgecore::segment(*m_index, gp, seg, [&](double f) {
				pct = int(f * 100.0);
				return !cancel.load();
			});
		}
		catch (...)
		{
			ok = false;
		}
		done = true;
	});
	while (!done)
	{
		pdlg.setValue(std::min(99, pct.load()));
		QApplication::processEvents(QEventLoop::AllEvents, 50);
		if (pdlg.wasCanceled())
			cancel = true;
		QThread::msleep(30);
	}
	worker.join();
	pdlg.close();
	if (!ok || cancel)
	{
		m_app->dispToConsole(tag() + "Hľadanie rovín prerušené", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return false;
	}
	// mean normal per region (cursor label)
	std::vector<std::array<float, 3>> rn(seg.regionCount(), {0.f, 0.f, 0.f});
	const float* Nn = m_index->normals();
	for (size_t r = 0; r < seg.regionCount(); ++r)
	{
		double s[3] = {0, 0, 0};
		for (uint32_t k = seg.offsets[r]; k < seg.offsets[r + 1]; ++k)
			for (int d = 0; d < 3; ++d)
				s[d] += Nn[3 * size_t(seg.members[k]) + d];
		const double l = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
		if (l > 0)
			rn[r] = {float(s[0] / l), float(s[1] / l), float(s[2] / l)};
	}
	m_seg[slot] = std::move(seg);
	m_regionNormal[slot] = std::move(rn);
	m_app->dispToConsole(tag() + QString("Rovinné plochy: %1 (%2)").arg(m_seg[slot].regionCount()).arg(slot ? "sledujú tvar" : "tuhé roviny"));
	return true;
}

bool EdgeTool::pickPlane(const float click[3], edgecore::Plane& out)
{
	if (!ensureSegmentation())
		return false;
	const int slot = segSlot();
	const int32_t region = edgecore::regionAt(*m_index, m_seg[slot], click);
	if (region >= 0)
		out = edgecore::planeFromRegion(*m_index, m_seg[slot], region, click, float(m_range->value()));
	else // a small surface the segmentation left out: grow it directly
		out = edgecore::growPlane(*m_index, click, growParams());
	return true;
}

// =====================================================================================
// picking

void EdgeTool::onShortcut(int key)
{
	if (traceMode())
	{
		if (key == Qt::Key_Escape)
			traceDiscard();
		else if (key == Qt::Key_Return || key == Qt::Key_Enter)
			traceFinish();
		else if (key == Qt::Key_Backspace && !traceUndo())
			undoLast();
		return;
	}
	if (pipeMode())
	{
		if (key == Qt::Key_Backspace)
			undoLast();
		return;
	}
	if (key == Qt::Key_Escape)
		resetPicks(false);
	else if (shapeMode() && (key == Qt::Key_Return || key == Qt::Key_Enter))
		closeShape();
	else if (shapeMode() && key == Qt::Key_Backspace)
		removeLastShapePlane();
	else if (shapeMode() && key == Qt::Key_Delete)
		removeSelectedShapePlane();
}

void EdgeTool::onItemPicked(ccHObject* entity, unsigned, int, int, const CCVector3& P, const CCVector3d&)
{
	if (!entity || !m_index)
		return;
	if (entity != m_cloud && entity != m_hover && std::find(m_preview.begin(), m_preview.end(), entity) == m_preview.end())
		return;
	const float click[3] = {P.x, P.y, P.z};

	if (traceMode())
	{
		traceClick(click);
		return;
	}
	if (pipeMode())
	{
		makePipe(click);
		return;
	}
	if (roomMode())
	{
		makeRoom(click);
		return;
	}
	edgecore::Plane pl;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	bool ok = true;
	if ((edgeMode() || shapeMode()) && terrainActive() && m_index->isGround(m_index->nearest(click)))
		pl = edgecore::terrainPick(*m_index, click);
	else
		ok = pickPlane(click, pl);
	QApplication::restoreOverrideCursor();
	if (!ok)
		return;
	if (!pl.ok)
	{
		if (shapeMode())
			updateShapeInfo(QString("<font color='#c03030'>%1</font>").arg(errorSk(pl.error)));
		else
			setInfo(errorSk(pl.error));
		return;
	}
	if (shapeMode())
	{
		addShapePlane(std::move(pl));
		return;
	}
	if (devMode())
	{
		makeDeviation(pl);
		return;
	}
	if (openMode())
	{
		makeOpenings(pl);
		return;
	}

	const QString planeTxt = pl.terrain ? QString("terén")
	                                    : QString("%1 bodov, RMS %2 mm").arg(pl.members.size()).arg(pl.rms * 1000.0, 0, 'f', 1);
	if (m_step == 0)
	{
		m_A = std::move(pl);
		showPreview(0, &m_A);
		showPreview(1, nullptr);
		m_step = 1;
		setInfo(m_A.terrain ? QString("Terén.<br>Klikni na <b>stenu</b> – hrana bude päta steny na teréne.")
		                    : QString("Rovina A: %1.<br>Klikni na bod <b>druhej</b> roviny (alebo na terén).").arg(planeTxt));
		refresh();
		return;
	}
	showPreview(1, &pl);
	edgecore::TraceParams tp;
	tp.enabled = traced();
	tp.tolerance = float(m_tol->value() / 100.0);
	tp.step = float(m_stepLen->value() / 100.0);
	edgecore::Edge e;
	if (m_A.terrain || pl.terrain)
	{
		// the foot of a wall follows the terrain: always measured along the wall
		edgecore::TraceParams tt = tp;
		if (!traced())
			tt.step = 0.25f;
		e = edgecore::terrainEdge(*m_index, m_A.terrain ? pl : m_A, m_A.terrain ? m_A : pl, edgeParams(), tt);
	}
	else
		e = edgecore::intersect(*m_index, m_A, pl, edgeParams(), tp);
	if (!e.ok)
	{
		setInfo(QString("Rovina B: %1.<br><font color='#c03030'>%2</font>").arg(planeTxt, errorSk(e.error)));
		refresh();
		return;
	}
	addEdge(e, m_A, pl);
	if (m_keepFirst->isChecked())
		resetPicks(true);
	else
	{
		m_step = 0;
		m_A = edgecore::Plane{};
	}
	refresh();
}

void EdgeTool::onToolChanged()
{
	if (!m_shapePanel)
		return;
	updatePanels();
	m_planes.clear();
	m_currentGroup = 1;
	m_step = 0;
	m_A = edgecore::Plane{};
	traceDiscard();
	clearPreviews();
	setHoverRegion(-1);
	refreshPlaneList();
	QString msg3d;
	if (shapeMode())
	{
		updateShapeInfo();
		msg3d = "Útvar: klikaj podlahu/strop a bočné roviny, Enter = uzavrieť";
	}
	else if (roomMode())
	{
		setInfo("Klikni na <b>podlahu</b> vnútri miestnosti.");
		msg3d = "Miestnosť: klikni na podlahu vnútri miestnosti";
	}
	else if (openMode())
	{
		setInfo("Klikni na <b>stenu</b> s otvormi (dvere, okná).");
		msg3d = "Otvory: klikni na stenu";
	}
	else if (devMode())
	{
		setInfo("Klikni na stenu, podlahu alebo strop – vznikne mapa odchýlok od roviny.");
		msg3d = "Odchýlky: klikni na plochu";
	}
	else if (traceMode())
	{
		setInfo("Klikni <b>prvý bod</b> na línii (napr. päta obrubníka).");
		msg3d = "Línia: klikni 2 body na línii, ďalej sa sleduje sama";
	}
	else if (pipeMode())
	{
		setInfo("Klikni na <b>rúru</b> alebo stĺp.");
		msg3d = "Potrubie: klikni na rúru";
	}
	else
	{
		setInfo("Klikni na bod <b>prvej</b> roviny.");
		msg3d = "Hrana: klikni na prvú, potom na druhú rovinu";
	}
	if (m_associatedWin)
	{
		m_associatedWin->displayNewMessage(msg3d, ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		refresh();
	}
	adjustSize();
}

void EdgeTool::resetPicks(bool keepFirst)
{
	if (shapeMode())
	{
		m_planes.clear();
		m_currentGroup = 1;
		clearPreviews();
		refreshPlaneList();
		updateShapeInfo();
		refresh();
		return;
	}
	if (keepFirst && m_A.ok)
	{
		m_step = 1;
		if (m_preview.size() > 1)
			showPreview(1, nullptr);
		setInfo("Prvá rovina zostáva. Klikni na bod <b>ďalšej</b> roviny (Esc = znova).");
	}
	else
	{
		m_step = 0;
		m_A = edgecore::Plane{};
		clearPreviews();
		setInfo("Klikni na bod <b>prvej</b> roviny.");
	}
	refresh();
}

// =====================================================================================
// previews & hover

void EdgeTool::clearPreviews()
{
	for (ccPointCloud*& p : m_preview)
		if (p)
		{
			if (m_associatedWin)
				m_associatedWin->removeFromOwnDB(p);
			delete p;
			p = nullptr;
		}
	m_preview.clear();
}

void EdgeTool::showPreview(int which, const edgecore::Plane* plane)
{
	if (which < 0)
		return;
	if (size_t(which) >= m_preview.size())
		m_preview.resize(size_t(which) + 1, nullptr);
	ccPointCloud*& slot = m_preview[size_t(which)];
	if (slot)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(slot);
		delete slot;
		slot = nullptr;
	}
	if (!plane || plane->members.empty() || !m_associatedWin)
		return;
	// displayed thinned out: a whole floor would otherwise cost a long VBO upload at every click
	const size_t n = plane->members.size();
	const size_t stride = (n + kMaxPreviewPoints - 1) / kMaxPreviewPoints;
	auto* pc = new ccPointCloud(QString("Rovina %1").arg(which + 1));
	if (!pc->reserve(unsigned(n / stride + 1)))
	{
		delete pc;
		return;
	}
	const float* X = m_index->xyz();
	for (size_t k = 0; k < n; k += stride)
	{
		const uint32_t j = plane->members[k];
		pc->addPoint(CCVector3(X[3 * j], X[3 * j + 1], X[3 * j + 2]));
	}
	pc->copyGlobalShiftAndScale(*m_cloud);
	pc->setColor(paletteColor(which));
	pc->showColors(true);
	pc->setPointSize(2);
	pc->setVisible(m_showPlanes->isChecked());
	m_associatedWin->addToOwnDB(pc);
	slot = pc;
}

void EdgeTool::highlightPreview(int which)
{
	for (size_t i = 0; i < m_preview.size(); ++i)
		if (m_preview[i])
			m_preview[i]->setPointSize(int(i) == which ? 5 : 2);
}

void EdgeTool::setHoverRegion(int region)
{
	if (region == m_hoverRegion && (region < 0 || m_hover))
		return;
	if (m_hover)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(m_hover);
		delete m_hover;
		m_hover = nullptr;
	}
	m_hoverRegion = region;
	const int slot = segSlot();
	if (region < 0 || !m_associatedWin || !m_index || !segmentationCurrent(slot) || size_t(region) >= m_seg[slot].regionCount())
	{
		m_hoverRegion = -1;
		return;
	}
	const edgecore::Segmentation& s = m_seg[slot];
	const uint32_t b = s.offsets[size_t(region)], e = s.offsets[size_t(region) + 1];
	const size_t n = e - b;
	const size_t stride = (n + kMaxPreviewPoints - 1) / kMaxPreviewPoints;
	auto* pc = new ccPointCloud("Plocha pod kurzorom");
	if (!pc->reserve(unsigned(n / stride + 1)))
	{
		delete pc;
		return;
	}
	const float* X = m_index->xyz();
	for (uint32_t k = b; k < e; k += uint32_t(stride))
	{
		const uint32_t j = s.members[k];
		pc->addPoint(CCVector3(X[3 * j], X[3 * j + 1], X[3 * j + 2]));
	}
	pc->copyGlobalShiftAndScale(*m_cloud);
	pc->setColor(ccColor::Rgba(255, 245, 150, 255));
	pc->showColors(true);
	pc->setPointSize(2);
	m_associatedWin->addToOwnDB(pc);
	m_hover = pc;
}

// =====================================================================================
// edge results

void EdgeTool::addEdge(const edgecore::Edge& e, const edgecore::Plane& A, const edgecore::Plane& B)
{
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_counter;
	double total = 0;
	std::vector<unsigned> ids;
	std::vector<ccPolyline*> created;
	size_t nVert = 0;
	for (size_t s = 0; s < e.lines.size(); ++s)
	{
		const std::vector<edgecore::Vertex>& L = e.lines[s];
		if (L.size() < 2)
			continue;
		const double len = lengthOf(L, false);
		ccPolyline* pl = makePolyline(L, false,
		                              (A.terrain || B.terrain) ? QString("Päta steny %1%2 (%3 m)").arg(m_counter).arg(e.lines.size() > 1 ? QString(".%1").arg(s + 1) : QString()).arg(len, 0, 'f', 3) :
		                              e.lines.size() > 1 ? QString("Hrana %1.%2 (%3 m)").arg(m_counter).arg(s + 1).arg(len, 0, 'f', 3)
		                                                 : QString("Hrana %1 (%2 m)").arg(m_counter).arg(len, 0, 'f', 3),
		                              ccColor::red, "HRANY", *m_cloud);
		if (!pl)
			continue;
		total += len;
		nVert += L.size();
		group->addChild(pl);
		ids.push_back(pl->getUniqueID());
		created.push_back(pl);
	}
	if (ids.empty())
	{
		if (newGroup)
		{
			delete group;
			m_groupID = 0;
		}
		setInfo("Nedostatok pamäte.");
		return;
	}
	if (newGroup)
		m_app->addToDB(group, false, true, false, false);
	else
		for (ccPolyline* pl : created)
			m_app->addToDB(pl, false, true, false, false);
	pushResult(ids, 0);

	QString msg = QString("Hrana %1: %2 m, %3 %4, uhol rovín %5°")
	                  .arg(m_counter)
	                  .arg(total, 0, 'f', 3)
	                  .arg(e.lines.size())
	                  .arg(e.lines.size() == 1 ? "úsek" : (e.lines.size() < 5 ? "úseky" : "úsekov"))
	                  .arg(e.angleDeg, 0, 'f', 2);
	if (A.terrain || B.terrain)
		msg += QString(", päta steny na teréne: %1 vrcholov, terén zmeraný v %2 z %3 miest, max. odchýlka od priamky %4 cm")
		           .arg(nVert)
		           .arg(e.stationsOk)
		           .arg(e.stations)
		           .arg(e.maxDeviation * 100.0, 0, 'f', 1);
	else if (traced())
		msg += QString(", lomená: %1 vrcholov, max. odchýlka od priamky %2 cm (zmerané %3 z %4 miest)")
		           .arg(nVert)
		           .arg(e.maxDeviation * 100.0, 0, 'f', 1)
		           .arg(e.stationsOk)
		           .arg(e.stations);
	else
		msg += QString(", RMS rovín %1 / %2 mm").arg(A.rms * 1000.0, 0, 'f', 1).arg(B.rms * 1000.0, 0, 'f', 1);
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + "<br>" + (m_keepFirst->isChecked() ? QString() : QString("Klikni na bod <b>prvej</b> roviny ďalšej hrany.")));
}

ccHObject* EdgeTool::resultGroup(bool& isNew)
{
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	isNew = !group;
	if (isNew)
	{
		group = new ccHObject(QString("Hrany – %1").arg(m_cloud->getName()));
		group->setMetaData("SN_results", true);
		m_groupID = group->getUniqueID();
	}
	return group;
}

void EdgeTool::addResult(ccHObject* obj, bool groupIsNew, ccHObject* group)
{
	if (groupIsNew)
		m_app->addToDB(group, false, true, false, false);
	else
		m_app->addToDB(obj, false, true, false, false);
}

void EdgeTool::pushResult(std::vector<unsigned> ids, int kind, std::vector<unsigned> hidden)
{
	m_edges.push_back(std::move(ids));
	m_resultKind.push_back(kind);
	m_hiddenBy.push_back(std::move(hidden));
}

void EdgeTool::undoLast()
{
	if (m_edges.empty())
		return;
	ccHObject* root = m_app->dbRootObject();
	for (unsigned id : m_edges.back())
		if (ccHObject* o = root ? root->find(id) : nullptr)
			m_app->removeFromDB(o, true);
	for (unsigned id : m_hiddenBy.back())
		if (ccHObject* o = root ? root->find(id) : nullptr)
			o->setEnabled(true);
	const int kind = m_resultKind.back();
	m_edges.pop_back();
	m_resultKind.pop_back();
	m_hiddenBy.pop_back();
	if (kind == 1)
		--m_shapeCounter;
	else if (kind == 0)
		--m_counter;
	if (kind == 3)
		--m_devCounter;
	if (kind == 4)
		--m_shapeCounter;
	if (kind == 5)
		--m_openCounter;
	if (kind == 6)
		--m_lineCounter;
	if (kind == 7)
		--m_pipeCounter;
	const QString what = kind == 6               ? "Posledná línia odstránená."
	                     : kind == 7             ? "Posledné potrubie odstránené."
	                     : kind == 1 || kind == 4 ? "Posledný útvar odstránený."
	                     : kind == 5            ? "Posledné otvory odstránené."
	                     : kind == 2 ? "Spojenie rohov zrušené."
	                     : kind == 3 ? "Posledná mapa odchýlok odstránená."
	                                 : "Posledná hrana odstránená.";
	if (shapeMode())
		updateShapeInfo(what);
	else if (traceMode() || pipeMode())
		setInfo(what);
	else
		setInfo(QString("%1 Klikni na bod %2 roviny.").arg(what, m_step == 0 ? "prvej" : "druhej"));
	m_app->updateUI();
	refresh();
}

void EdgeTool::makeRoom(const float click[3])
{
	if (!ensureSegmentation())
		return;
	edgecore::RoomParams rp;
	rp.minWallLength = m_minWall->value();
	rp.ceiling = m_roomCeiling->isChecked();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::Room R = edgecore::roomFromClick(*m_index, m_seg[segSlot()], click, rp);
	QApplication::restoreOverrideCursor();
	if (!R.ok)
	{
		QString why;
		if (R.error == "click on the floor")
			why = "Klikni na podlahu (vodorovnú plochu s normálou hore).";
		else if (R.error == "too few walls")
			why = "Nenašli sa aspoň 3 steny okolo kliknutého miesta (skús menšiu min. dĺžku steny).";
		else if (R.error == "outline crosses itself" || R.error == "neighbouring sides parallel")
			why = "Steny sa nepodarilo poskladať do obrysu – skús útvar z viacerých rovín.";
		else
			why = QString::fromStdString(R.error);
		setInfo(QString("<font color='#c03030'>%1</font>").arg(why));
		return;
	}
	// preview of the walls that were found
	clearPreviews();
	showPreview(0, &R.floor);
	QString summary;
	if (emitShape(R.shape, R.floor, R.ceiling.ok ? &R.ceiling : nullptr, "Miestnosť", summary))
	{
		m_resultKind.back() = 4;
		m_app->dispToConsole(tag() + summary + QString(" (%1 stien)").arg(R.walls.size()));
		setInfo(summary + "<br>Klikni na podlahu ďalšej miestnosti.");
	}
	refresh();
}

void EdgeTool::makeOpenings(const edgecore::Plane& wall)
{
	edgecore::OpeningParams op;
	op.minWidth = op.minHeight = m_openMin->value();
	const edgecore::Openings O = edgecore::findOpenings(*m_index, wall, op);
	if (!O.ok)
	{
		setInfo(QString("<font color='#c03030'>%1</font>").arg(O.error == "not a wall" ? QString("Klikni na stenu (zvislú plochu).") : errorSk(O.error)));
		return;
	}
	clearPreviews();
	showPreview(0, &wall);
	if (O.list.empty())
	{
		setInfo("V tejto stene sa nenašli žiadne otvory.");
		refresh();
		return;
	}
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_openCounter;
	auto* holder = new ccHObject(QString("Otvory %1 (%2)").arg(m_openCounter).arg(O.list.size()));
	const ccColor::Rgba cyan(0, 220, 230, 255);
	QStringList lines;
	int nd = 0, nw = 0;
	for (const edgecore::Opening& o : O.list)
	{
		const QString name = o.door ? QString("Dvere %1 (%2 × %3 m)").arg(++nd).arg(o.width, 0, 'f', 3).arg(o.height, 0, 'f', 3)
		                            : QString("Okno %1 (%2 × %3 m, parapet %4 m)").arg(++nw).arg(o.width, 0, 'f', 3).arg(o.height, 0, 'f', 3).arg(o.sill, 0, 'f', 3);
		std::vector<edgecore::Vertex> rect(o.corners.begin(), o.corners.end());
		if (ccPolyline* pl = makePolyline(rect, true, name + (o.uncertain ? " ?" : ""), cyan, "OTVORY", *m_cloud))
			holder->addChild(pl);
		lines << name + (o.uncertain ? " – za otvorom nič nevidno, over" : "");
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 5);
	for (const QString& l : lines)
		m_app->dispToConsole(tag() + l);
	setInfo(QString("Otvory: %1 dverí, %2 okien.<br>%3").arg(nd).arg(nw).arg(lines.join("<br>")));
	refresh();
}

void EdgeTool::makeDeviation(const edgecore::Plane& pl)
{
	const edgecore::Reference ref = m_refLevel->isChecked() ? edgecore::Reference::LevelOrPlumb : edgecore::Reference::BestFit;
	const edgecore::Deviation D = edgecore::deviationFromPlane(*m_index, pl.members, pl.n, ref);
	if (!D.ok)
	{
		setInfo(errorSk(D.error));
		return;
	}
	++m_devCounter;
	// cloud of the surface's working points with the signed deviation in mm
	auto* pc = new ccPointCloud(QString("Odchýlky %1 (RMS %2 mm)").arg(m_devCounter).arg(D.rms * 1000.0, 0, 'f', 1));
	if (!pc->reserve(unsigned(pl.members.size())))
	{
		delete pc;
		setInfo("Nedostatok pamäte.");
		return;
	}
	const float* X = m_index->xyz();
	for (uint32_t j : pl.members)
		pc->addPoint(CCVector3(X[3 * j], X[3 * j + 1], X[3 * j + 2]));
	pc->copyGlobalShiftAndScale(*m_cloud);
	std::vector<float> mm(D.d.size());
	for (size_t i = 0; i < mm.size(); ++i)
		mm[i] = D.d[i] * 1000.0f;
	ccScalarField* sf = nullptr;
	const int idx = cccompat::setScalarField(pc, "Odchylka [mm]", mm, &sf);
	if (idx >= 0 && sf)
	{
		sf->setColorScale(ccColorScalesManager::GetDefaultScale(ccColorScalesManager::BWR));
		sf->setSymmetricalScale(true);
		pc->setCurrentDisplayedScalarField(idx);
		pc->showSF(true);
		pc->showColors(false);
		pc->showSFColorsScale(true);
	}
	pc->setPointSize(3);
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	group->addChild(pc);
	addResult(pc, newGroup, group);
	pushResult({pc->getUniqueID()}, 3);

	// protocol
	auto G = [this](const double p[3]) { return m_cloud->toGlobal3d(CCVector3d(p[0], p[1], p[2])); };
	auto Gm = [&](uint32_t pos) {
		const float* q = X + 3 * size_t(pl.members[pos]);
		return m_cloud->toGlobal3d(CCVector3(q[0], q[1], q[2]));
	};
	const CCVector3d c = G(D.c), pmin = Gm(D.argMin), pmax = Gm(D.argMax);
	const QString kind = D.horizontal ? (D.fitN[2] > 0 ? "vodorovná (podlaha)" : "vodorovná (strop)") : "zvislá / šikmá (stena)";
	const QString refTxt = ref == edgecore::Reference::BestFit ? "vyrovnaná (najmenšie štvorce)" : (D.horizontal ? "vodorovná" : "zvislá");
	QString r;
	QTextStream t(&r);
	t << "PROTOKOL ODCHÝLOK OD ROVINY\n";
	t << "Mračno: " << m_cloud->getName() << "\n";
	t << "Dátum: " << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm") << "\n";
	t << "Plocha č. " << m_devCounter << ": " << kind << ", " << pl.members.size() << " bodov (pracovné mračno, voxel " << QString::number(m_index->spacing() * 100.0, 'f', 0) << " cm)\n";
	t << "Referenčná rovina: " << refTxt << "\n";
	t << QString("  normála: %1 %2 %3\n").arg(D.n[0], 0, 'f', 5).arg(D.n[1], 0, 'f', 5).arg(D.n[2], 0, 'f', 5);
	t << QString("  bod (ťažisko): %1 %2 %3\n").arg(c.x, 0, 'f', 3).arg(c.y, 0, 'f', 3).arg(c.z, 0, 'f', 3);
	t << QString("Sklon vyrovnanej roviny: %1 mm/m %2\n").arg(D.tiltMmPerM, 0, 'f', 2).arg(D.horizontal ? "(od vodorovnej)" : "(odklon od zvislice)");
	t << "Odchýlky (+ = smerom von z plochy: nad podlahu, pod strop, do miestnosti):\n";
	t << QString("  priemer %1 mm, RMS %2 mm\n").arg(D.mean * 1000, 0, 'f', 1).arg(D.rms * 1000, 0, 'f', 1);
	t << QString("  min %1 mm v bode %2 %3 %4\n").arg(D.minv * 1000, 0, 'f', 1).arg(pmin.x, 0, 'f', 3).arg(pmin.y, 0, 'f', 3).arg(pmin.z, 0, 'f', 3);
	t << QString("  max %1 mm v bode %2 %3 %4\n").arg(D.maxv * 1000, 0, 'f', 1).arg(pmax.x, 0, 'f', 3).arg(pmax.y, 0, 'f', 3).arg(pmax.z, 0, 'f', 3);
	t << QString("  rozpätie %1 mm, P5 %2 mm, medián %3 mm, P95 %4 mm\n")
	         .arg((D.maxv - D.minv) * 1000, 0, 'f', 1)
	         .arg(D.p5 * 1000, 0, 'f', 1)
	         .arg(D.p50 * 1000, 0, 'f', 1)
	         .arg(D.p95 * 1000, 0, 'f', 1);
	t << QString("  podiel bodov s |odchýlkou| ≤ 2 mm: %1 %, ≤ 5 mm: %2 %, ≤ 10 mm: %3 %, ≤ 20 mm: %4 %, > 20 mm: %5 %\n")
	         .arg(D.share[0] * 100, 0, 'f', 1)
	         .arg(D.share[1] * 100, 0, 'f', 1)
	         .arg(D.share[2] * 100, 0, 'f', 1)
	         .arg(D.share[3] * 100, 0, 'f', 1)
	         .arg(D.share[4] * 100, 0, 'f', 1);
	t.flush();
	m_lastReport += (m_lastReport.isEmpty() ? QString() : QString("\n")) + r;
	for (const QString& line : r.split('\n', Qt::SkipEmptyParts))
		m_app->dispToConsole(tag() + line);
	setInfo(QString("Odchýlky %1: RMS %2 mm, min %3 / max %4 mm, sklon %5 mm/m (protokol v konzole)")
	            .arg(m_devCounter)
	            .arg(D.rms * 1000, 0, 'f', 1)
	            .arg(D.minv * 1000, 0, 'f', 1)
	            .arg(D.maxv * 1000, 0, 'f', 1)
	            .arg(D.tiltMmPerM, 0, 'f', 2));
	refresh();
}

void EdgeTool::saveReport()
{
	if (m_lastReport.isEmpty())
	{
		setInfo("Zatiaľ nie je žiadny protokol – klikni na plochu.");
		return;
	}
	const QString f = QFileDialog::getSaveFileName(m_app->getMainWindow(), "Protokol odchýlok", QString(), "Text (*.txt)");
	if (f.isEmpty())
		return;
	QFile file(f);
	if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
	{
		setInfo("Súbor sa nedá zapísať.");
		return;
	}
	const QByteArray utf8 = m_lastReport.toUtf8();
	file.write("\xEF\xBB\xBF"); // BOM: Windows editors detect UTF-8
	file.write(utf8);
	file.close();
	m_app->dispToConsole(tag() + "Protokol: " + f);
}

void EdgeTool::joinCorners()
{
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	if (!group)
	{
		setInfo("Zatiaľ nie sú žiadne hrany na spojenie.");
		return;
	}
	// visible straight / traced edges of this session (layer HRANY)
	ccHObject::Container polys;
	group->filterChildren(polys, true, CC_TYPES::POLY_LINE, true);
	std::vector<std::vector<edgecore::Vertex>> lines;
	std::vector<unsigned> source;
	for (ccHObject* o : polys)
	{
		if (!o->isEnabled() || o->getMetaData("SN_layer").toString() != "HRANY")
			continue;
		auto* pl = static_cast<ccPolyline*>(o);
		std::vector<edgecore::Vertex> L;
		for (unsigned i = 0; i < pl->size(); ++i)
		{
			const CCVector3d loc = m_cloud->toLocal3d(pl->toGlobal3d(*pl->getPoint(i)));
			L.push_back({loc.x, loc.y, loc.z});
		}
		if (L.size() >= 2)
		{
			lines.push_back(std::move(L));
			source.push_back(o->getUniqueID());
		}
	}
	if (lines.size() < 2)
	{
		setInfo("Na spojenie treba aspoň 2 viditeľné hrany.");
		return;
	}
	edgecore::JoinParams jp;
	jp.maxExtend = m_joinDist->value();
	const edgecore::JoinResult R = edgecore::joinEdges(lines, jp);
	if (R.corners == 0)
	{
		setInfo(QString("Žiadne hrany nekončia do %1 m od spoločného rohu.").arg(jp.maxExtend, 0, 'f', 2));
		return;
	}
	auto* joined = new ccHObject(QString("Spojené hrany (%1 rohov)").arg(R.corners));
	const ccColor::Rgba orange(255, 150, 0, 255);
	for (size_t i = 0; i < R.lines.size(); ++i)
	{
		const double len = lengthOf(R.lines[i], R.closed[i]);
		if (ccPolyline* pl = makePolyline(R.lines[i], R.closed[i],
		                                  QString("%1 %2 (%3 m)").arg(R.closed[i] ? "Uzavretý obrys" : "Lomená").arg(i + 1).arg(len, 0, 'f', 3), orange,
		                                  "HRANY", *m_cloud))
			joined->addChild(pl);
	}
	group->addChild(joined);
	m_app->addToDB(joined, false, true, false, false);
	// the originals are hidden (not deleted): undo shows them again, the DXF export skips them
	for (unsigned id : source)
		if (ccHObject* o = root->find(id))
			o->setEnabled(false);
	pushResult({joined->getUniqueID()}, 2, source);
	const QString msg = QString("Spojené rohy: %1, z %2 hrán vzniklo %3 polylínií").arg(R.corners).arg(lines.size()).arg(R.lines.size());
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + " (pôvodné hrany sú skryté).");
	m_app->updateUI();
	refresh();
}

void EdgeTool::exportDxf()
{
	std::vector<ccHObject*> roots;
	ccHObject* root = m_app->dbRootObject();
	if (ccHObject* g = (m_groupID && root) ? root->find(m_groupID) : nullptr)
		roots.push_back(g);
	else
		roots = edgeexport::resultGroups(m_app);
	edgeexport::exportDxfDialog(m_app->getMainWindow(), m_app, roots);
}

// =====================================================================================
// closed shapes

QString EdgeTool::planeLabel(int i) const
{
	const edgecore::Plane& P = m_planes[size_t(i)].plane;
	if (P.terrain)
		return QString::fromUtf8("%1  ⛰ terén  (%2 b. okolo kliknutia)").arg(i + 1).arg(P.members.size());
	QString kind;
	if (std::fabs(P.n[2]) > kHorizontalNz)
		kind = P.n[2] > 0 ? QString::fromUtf8("↑ podlaha") : QString::fromUtf8("↓ strop");
	else
		kind = manualObjects() ? QString::fromUtf8("→ bočná · obj. %1").arg(m_planes[size_t(i)].group) : QString::fromUtf8("→ bočná");
	const double n = double(P.members.size());
	const QString cnt = n >= 1e6 ? QString("%1 M").arg(n / 1e6, 0, 'f', 2) : (n >= 1e3 ? QString("%1 k").arg(n / 1e3, 0, 'f', 0) : QString::number(int(n)));
	return QString("%1  %2  (%3 b., RMS %4 mm)").arg(i + 1).arg(kind, cnt).arg(P.rms * 1000.0, 0, 'f', 1);
}

void EdgeTool::refreshPlaneList()
{
	if (!m_list)
		return;
	const int row = m_list->currentRow();
	m_list->blockSignals(true);
	m_list->clear();
	for (int i = 0; i < int(m_planes.size()); ++i)
	{
		QPixmap px(12, 12);
		const ccColor::Rgba& c = paletteColor(i);
		px.fill(QColor(c.r, c.g, c.b));
		m_list->addItem(new QListWidgetItem(QIcon(px), planeLabel(i)));
	}
	if (row >= 0 && row < m_list->count())
		m_list->setCurrentRow(row);
	m_list->blockSignals(false);
	if (m_btnNextObj)
		m_btnNextObj->setText(QString("Ďalší objekt (teraz %1)").arg(m_currentGroup));
}

void EdgeTool::rebuildShapePreviews()
{
	clearPreviews();
	for (size_t i = 0; i < m_planes.size(); ++i)
		showPreview(int(i), &m_planes[i].plane);
}

void EdgeTool::updateShapeInfo(const QString& extra)
{
	int nh = 0, ns = 0;
	for (const auto& P : m_planes)
		(std::fabs(P.plane.n[2]) > kHorizontalNz ? nh : ns)++;
	QString t;
	if (nh == 0)
		t = "Klikni na <b>podlahu alebo terén</b> (prípadne aj strop) a na bočné roviny objektov.";
	else if (ns < 3)
		t = QString("Klikni bočné roviny objektu (ešte aspoň %1).").arg(3 - ns);
	else
		t = "Pridaj ďalšie roviny alebo <b>Enter</b> = uzavrieť.";
	if (!extra.isEmpty())
		t += "<br>" + extra;
	setInfo(t);
}

void EdgeTool::addShapePlane(edgecore::Plane&& pl)
{
	ShapePlane sp;
	sp.plane = std::move(pl);
	sp.group = std::fabs(sp.plane.n[2]) > kHorizontalNz ? 0 : m_currentGroup;
	m_planes.push_back(std::move(sp));
	showPreview(int(m_planes.size()) - 1, &m_planes.back().plane);
	refreshPlaneList();
	m_list->setCurrentRow(int(m_planes.size()) - 1);
	updateShapeInfo();
	refresh();
}

void EdgeTool::removeShapePlane(int index)
{
	if (index < 0 || size_t(index) >= m_planes.size())
		return;
	m_planes.erase(m_planes.begin() + index);
	rebuildShapePreviews(); // colours follow the list order
	refreshPlaneList();
	m_list->setCurrentRow(std::min(index, int(m_planes.size()) - 1));
	updateShapeInfo();
	refresh();
}

void EdgeTool::removeLastShapePlane()
{
	if (!m_planes.empty())
		removeShapePlane(int(m_planes.size()) - 1);
}

void EdgeTool::removeSelectedShapePlane()
{
	removeShapePlane(m_list->currentRow());
}

void EdgeTool::nextObject()
{
	// only if the current object already has a side (no empty objects)
	for (const auto& P : m_planes)
		if (P.group == m_currentGroup)
		{
			++m_currentGroup;
			break;
		}
	refreshPlaneList();
	updateShapeInfo(QString("Ďalšie bočné roviny patria k objektu %1.").arg(m_currentGroup));
}

void EdgeTool::closeShape()
{
	if (!shapeMode())
		return;
	std::vector<int> sides;
	for (size_t i = 0; i < m_planes.size(); ++i)
		if (std::fabs(m_planes[i].plane.n[2]) <= kHorizontalNz)
			sides.push_back(int(i));
	if (sides.size() < 3)
	{
		updateShapeInfo("<font color='#c03030'>Treba aspoň 3 bočné roviny.</font>");
		return;
	}
	// objects: manual numbers, or sides touching each other (union-find over adjacent pairs)
	std::vector<std::vector<int>> objects;
	if (manualObjects())
	{
		std::map<int, std::vector<int>> byGroup;
		for (int i : sides)
			byGroup[m_planes[size_t(i)].group].push_back(i);
		for (auto& g : byGroup)
			objects.push_back(g.second);
	}
	else
	{
		std::vector<int> parent(sides.size());
		std::iota(parent.begin(), parent.end(), 0);
		std::function<int(int)> find = [&](int x) { return parent[size_t(x)] == x ? x : parent[size_t(x)] = find(parent[size_t(x)]); };
		QApplication::setOverrideCursor(Qt::WaitCursor);
		for (size_t a = 0; a < sides.size(); ++a)
			for (size_t b = a + 1; b < sides.size(); ++b)
				if (edgecore::planesAdjacent(*m_index, m_planes[size_t(sides[a])].plane, m_planes[size_t(sides[b])].plane))
					parent[size_t(find(int(a)))] = find(int(b));
		QApplication::restoreOverrideCursor();
		std::map<int, std::vector<int>> comp;
		for (size_t a = 0; a < sides.size(); ++a)
			comp[find(int(a))].push_back(sides[a]);
		for (auto& c : comp)
			objects.push_back(c.second);
	}

	QStringList done, failed;
	std::vector<bool> objOk(objects.size(), false);
	for (size_t o = 0; o < objects.size(); ++o)
	{
		const auto& obj = objects[o];
		QString summary, error;
		if (makeShape(obj, summary, error))
		{
			done << summary;
			objOk[o] = true;
		}
		else
		{
			QStringList nums;
			for (int i : obj)
				nums << QString::number(i + 1);
			failed << QString("roviny %1: %2").arg(nums.join(", "), error);
		}
	}
	for (const QString& s : done)
		m_app->dispToConsole(tag() + s);
	for (const QString& s : failed)
		m_app->dispToConsole(tag() + "Neuzavreté – " + s, ccMainAppInterface::WRN_CONSOLE_MESSAGE);

	QString msg = done.size() == 1 ? done.front() : QString("Vytvorené útvary: %1 (podrobnosti v konzole).").arg(done.size());
	if (!failed.isEmpty())
		msg += QString("<br><font color='#c03030'>Neuzavreté: %1</font>").arg(failed.join("; "));

	if (!done.isEmpty())
	{
		// keep only the floor / ceiling for the next objects when asked; failed objects stay for correction
		std::vector<ShapePlane> keep;
		std::vector<bool> used(m_planes.size(), false);
		for (size_t o = 0; o < objects.size(); ++o)
			if (objOk[o])
				for (int i : objects[o])
					used[size_t(i)] = true;
		for (size_t i = 0; i < m_planes.size(); ++i)
		{
			const bool horizontal = std::fabs(m_planes[i].plane.n[2]) > kHorizontalNz;
			if ((horizontal && m_keepFirst->isChecked()) || (!horizontal && !used[i]))
				keep.push_back(std::move(m_planes[i]));
		}
		m_planes = std::move(keep);
		m_currentGroup = 1;
		for (const auto& P : m_planes)
			m_currentGroup = std::max(m_currentGroup, P.group + (P.group ? 1 : 0));
		rebuildShapePreviews();
		refreshPlaneList();
	}
	updateShapeInfo(msg);
	refresh();
}

bool EdgeTool::makeShape(const std::vector<int>& sideIdx, QString& summary, QString& error)
{
	if (sideIdx.size() < 3)
	{
		error = "menej ako 3 bočné roviny";
		return false;
	}
	// object position / height range from its sides
	double cx = 0, cy = 0, zmin = 1e300, zmax = -1e300;
	const float* X = m_index->xyz();
	for (int i : sideIdx)
	{
		const edgecore::Plane& P = m_planes[size_t(i)].plane;
		cx += P.c[0] / double(sideIdx.size());
		cy += P.c[1] / double(sideIdx.size());
		const size_t stride = std::max<size_t>(1, P.members.size() / 5000);
		for (size_t k = 0; k < P.members.size(); k += stride)
		{
			const double z = X[3 * size_t(P.members[k]) + 2];
			zmin = std::min(zmin, z);
			zmax = std::max(zmax, z);
		}
	}
	auto heightAt = [&](const edgecore::Plane& P) { return P.c[2] - (P.n[0] * (cx - P.c[0]) + P.n[1] * (cy - P.c[1])) / P.n[2]; };
	// a terrain pick is the base when there is one (the outline then stands on the terrain)
	const edgecore::Plane* terrain = nullptr;
	for (const auto& SP : m_planes)
		if (SP.plane.terrain)
			terrain = &SP.plane;
	// base = floor (normal up) just below the object, top = ceiling (normal down) just above it
	const edgecore::Plane *base = nullptr, *top = nullptr;
	double bestB = -1e300, bestT = 1e300;
	for (const auto& SP : m_planes)
	{
		const edgecore::Plane& P = SP.plane;
		if (std::fabs(P.n[2]) <= kHorizontalNz || P.terrain)
			continue;
		const double h = heightAt(P);
		if (P.n[2] > 0 && h <= zmin + 0.25 && h > bestB)
			bestB = h, base = &P;
		if (P.n[2] < 0 && h >= zmax - 0.25 && h < bestT)
			bestT = h, top = &P;
	}
	if (terrain)
		base = terrain;
	if (!base)
	{
		// no floor below: any horizontal plane closest to the bottom of the object
		double best = 1e300;
		for (const auto& SP : m_planes)
			if (std::fabs(SP.plane.n[2]) > kHorizontalNz && !SP.plane.terrain && &SP.plane != top && std::fabs(heightAt(SP.plane) - zmin) < best)
				best = std::fabs(heightAt(SP.plane) - zmin), base = &SP.plane;
	}
	if (!base)
	{
		error = "chýba podlaha (vodorovná rovina)";
		return false;
	}
	std::vector<const edgecore::Plane*> sides;
	for (int i : sideIdx)
		sides.push_back(&m_planes[size_t(i)].plane);
	edgecore::Shape S;
	if (base->terrain)
	{
		edgecore::TraceParams tp;
		tp.enabled = true;
		tp.step = traced() ? float(m_stepLen->value() / 100.0) : 0.25f;
		tp.tolerance = traced() ? float(m_tol->value() / 100.0) : 1e6f; // straight mode: corners only, at the terrain height
		QApplication::setOverrideCursor(Qt::WaitCursor);
		S = edgecore::closedShapeOnTerrain(*m_index, sides, *base, top, !m_clickOrder->isChecked(), tp);
		QApplication::restoreOverrideCursor();
	}
	else
		S = edgecore::closedShape(sides, *base, top, !m_clickOrder->isChecked(), 10.0, m_index.get());
	if (!S.ok)
	{
		const int a = S.badA >= 0 ? sideIdx[size_t(S.badA)] + 1 : 0, b = S.badB >= 0 ? sideIdx[size_t(S.badB)] + 1 : 0;
		if (S.error == "side parallel to base")
			error = QString("rovina č. %1 je takmer rovnobežná s podlahou/stropom").arg(a);
		else if (S.error == "neighbouring sides parallel")
			error = QString("susedné roviny č. %1 a %2 sú takmer rovnobežné (chýba medzi nimi rovina?)").arg(a).arg(b);
		else if (S.error == "no terrain at a corner")
			error = QString("pri rohu rovín č. %1 a %2 chýba terén").arg(a).arg(b);
		else if (S.error == "corner not vertical")
			error = QString("roviny č. %1 a %2 sa nepretínajú v zvislom rohu").arg(a).arg(b);
		else if (S.error == "outline crosses itself")
			error = "obrys sa kríži – pri nekonvexnom tvare zapni poradie podľa klikania";
		else
			error = QString::fromStdString(S.error);
		return false;
	}

	return emitShape(S, *base, top, base->terrain ? "Objekt na teréne" : "Útvar", summary);
}

bool EdgeTool::emitShape(const edgecore::Shape& S, const edgecore::Plane& baseRef, const edgecore::Plane* top, const QString& kindName, QString& summary)
{
	const edgecore::Plane* base = &baseRef;
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_shapeCounter;
	QString lens;
	for (double L : S.sideLengths)
		lens += QString("%1 × ").arg(L, 0, 'f', 3);
	lens.chop(3);
	double height = 0;
	if (top && base->terrain)
	{
		// on the terrain: mean height of the vertical corner edges
		for (size_t i = 0; i < S.corners.size() && i < S.top.size(); ++i)
			height += (S.top[i][2] - S.bottom[size_t(S.corners[i])][2]) / double(S.corners.size());
	}
	else if (top)
		height = std::fabs((top->c[0] - base->c[0]) * base->n[0] + (top->c[1] - base->c[1]) * base->n[1] + (top->c[2] - base->c[2]) * base->n[2]);
	auto* shape = new ccHObject(top ? QString("%1 %2 (%3 m, výška %4 m)").arg(kindName).arg(m_shapeCounter).arg(lens).arg(height, 0, 'f', 3)
	                                : QString("%1 %2 (%3 m)").arg(kindName).arg(m_shapeCounter).arg(lens));
	const ccColor::Rgba col(255, 60, 200, 255);
	if (ccPolyline* b = makePolyline(S.bottom, true, base->terrain ? "Obrys dole (na teréne)" : "Obrys dole", col, "OBRYS_DOLE", *m_cloud))
		shape->addChild(b);
	if (top)
	{
		if (ccPolyline* t = makePolyline(S.top, true, "Obrys hore", col, "OBRYS_HORE", *m_cloud))
			shape->addChild(t);
		for (size_t i = 0; i < S.corners.size() && i < S.top.size(); ++i)
			if (ccPolyline* e = makePolyline({S.bottom[size_t(S.corners[i])], S.top[i]}, false, QString("Zvislá hrana %1").arg(i + 1), col, "ZVISLE_HRANY", *m_cloud))
				shape->addChild(e);
	}
	group->addChild(shape);
	addResult(shape, newGroup, group);
	pushResult({shape->getUniqueID()}, 1);

	QString angles;
	for (double a : S.cornerAnglesDeg)
		angles += QString("%1°, ").arg(a, 0, 'f', 1);
	angles.chop(2);
	summary = QString("%1 %2: strany %3 m, uhly %4, obvod %5 m, plocha %6 m²%7")
	              .arg(kindName)
	              .arg(m_shapeCounter)
	              .arg(lens, angles)
	              .arg(S.perimeter, 0, 'f', 3)
	              .arg(S.area, 0, 'f', 3)
	              .arg(top ? QString(", výška %1 m").arg(height, 0, 'f', 3) : QString());
	return true;
}

// =====================================================================================
// 3D cursor

void EdgeTool::onMouseMoved(int x, int y, Qt::MouseButtons buttons)
{
	if (!m_cursorOn->isChecked() && !m_hoverOn->isChecked())
		return;
	if (buttons != Qt::NoButton) // camera is being moved
	{
		m_cursorTimer->stop();
		m_hoverTimer->stop();
		if (m_cursorShown)
			hideCursor(false); // the view redraws anyway
		return;
	}
	m_mouseX = x;
	m_mouseY = y;
	if (!m_cursorTimer->isActive())
		m_cursorTimer->start();
}

void EdgeTool::hideCursor(bool redraw)
{
	for (ccPolyline* pl : m_cursor)
		if (pl)
			pl->setVisible(false);
	if (m_cursorLine1)
	{
		m_cursorLine1->setText(" ");
		m_cursorLine2->setText(" ");
	}
	if (m_cursorShown && redraw && m_associatedWin)
		m_associatedWin->redraw(true, false);
	m_cursorShown = false;
}

void EdgeTool::updateCursor()
{
	if (!m_associatedWin || !m_index || !m_cloud)
		return;
	const double dpr = m_associatedWin->getDevicePixelRatio();
	CCVector3d P;
	if (!(m_associatedWin->*GLWinAccess::click3DPos())(int(m_mouseX * dpr), int(m_mouseY * dpr), P, false))
	{
		hideCursor();
		m_pendingHover = -1;
		m_hoverTimer->start();
		return;
	}
	const float q[3] = {float(P.x), float(P.y), float(P.z)};
	const uint32_t j = m_index->nearest(q);
	const float* S = m_index->xyz() + 3 * size_t(j);
	const double dx = S[0] - P.x, dy = S[1] - P.y, dz = S[2] - P.z;
	if (dx * dx + dy * dy + dz * dz > 0.15 * 0.15) // nothing of this cloud under the cursor
	{
		hideCursor();
		m_pendingHover = -1;
		m_hoverTimer->start();
		return;
	}
	// surface under the cursor: its region (stable) or, without one, the point's own normal
	const int slot = segSlot();
	int region = -1;
	if (segmentationCurrent(slot))
		region = edgecore::regionAt(*m_index, m_seg[slot], q);
	const float* Np = m_index->normals() + 3 * size_t(j);
	std::array<float, 3> nrm = {Np[0], Np[1], Np[2]};
	if (region >= 0 && size_t(region) < m_regionNormal[slot].size())
		nrm = m_regionNormal[slot][size_t(region)];
	if (m_hoverOn->isChecked())
	{
		m_pendingHover = region;
		if (region != m_hoverRegion)
			m_hoverTimer->start();
	}
	if (!m_cursorOn->isChecked())
		return;

	ccGLCameraParameters cam;
	m_associatedWin->getGLCameraParameters(cam);
	CCVector3d s2, t2;
	if (!cam.project(CCVector3d(S[0], S[1], S[2]), s2))
	{
		hideCursor();
		return;
	}
	const double cx = s2.x - m_associatedWin->glWidth() / 2.0, cy = s2.y - m_associatedWin->glHeight() / 2.0;
	auto setPts = [](ccPolyline* pl, const std::vector<std::array<double, 2>>& pts, const ccColor::Rgba* col) {
		auto* v = static_cast<ccPointCloud*>(pl->getAssociatedCloud());
		for (unsigned i = 0; i < v->size() && i < pts.size(); ++i)
			*const_cast<CCVector3*>(v->getPointPersistentPtr(i)) = CCVector3(PointCoordinateType(pts[i][0]), PointCoordinateType(pts[i][1]), 0);
		v->invalidateBoundingBox();
		if (col)
			pl->setColor(*col);
		pl->setVisible(true);
	};
	auto circle = [&](double r, int n) {
		std::vector<std::array<double, 2>> c(static_cast<size_t>(n));
		for (int i = 0; i < n; ++i)
			c[size_t(i)] = {cx + r * std::cos(2 * kPi * i / n), cy + r * std::sin(2 * kPi * i / n)};
		return c;
	};
	const double arm = 9.0 * dpr;
	setPts(m_cursor[C_CROSS_H], {{cx - arm, cy}, {cx + arm, cy}}, nullptr);
	setPts(m_cursor[C_CROSS_V], {{cx, cy - arm}, {cx, cy + arm}}, nullptr);

	// normal: toward the viewer = green, away = red; arrow on screen, or ⊙ / ⊗ when seen end-on
	const CCVector3d Td(S[0] + 0.1 * nrm[0], S[1] + 0.1 * nrm[1], S[2] + 0.1 * nrm[2]);
	bool toward = true;
	double ex = 0, ey = 0, el = 0;
	if (cam.project(Td, t2))
	{
		toward = t2.z < s2.z; // normalized depth: smaller = closer to the camera
		ex = t2.x - s2.x, ey = t2.y - s2.y, el = std::sqrt(ex * ex + ey * ey);
	}
	static const ccColor::Rgba green(70, 230, 70, 255), red(240, 70, 70, 255);
	const ccColor::Rgba& col = toward ? green : red;
	for (int k : {C_SHAFT, C_HEAD, C_RING, C_DOT, C_X1, C_X2})
		m_cursor[k]->setVisible(false);
	const double L = 30.0 * dpr;
	// screen length of a 10 cm normal compared with a 10 cm segment across the view: short = end-on
	const double crossLen = cam.pixelSize > 0 ? 0.1 / cam.pixelSize : 0.0;
	const bool endOn = el < 0.35 * std::max(crossLen, 1.0) || el < 2.0;
	if (!endOn)
	{
		const double ux = ex / el, uy = ey / el;
		const double tx = cx + ux * L, ty = cy + uy * L;
		const double h = 9.0 * dpr, a = 28.0 * kPi / 180.0;
		const double bx = -ux, by = -uy;
		const std::array<double, 2> h1 = {tx + h * (bx * std::cos(a) - by * std::sin(a)), ty + h * (bx * std::sin(a) + by * std::cos(a))};
		const std::array<double, 2> h2 = {tx + h * (bx * std::cos(-a) - by * std::sin(-a)), ty + h * (bx * std::sin(-a) + by * std::cos(-a))};
		setPts(m_cursor[C_SHAFT], {{cx, cy}, {tx, ty}}, &col);
		setPts(m_cursor[C_HEAD], {h1, {tx, ty}, h2}, &col);
	}
	else
	{
		setPts(m_cursor[C_RING], circle(13.0 * dpr, 24), &col);
		if (toward)
			setPts(m_cursor[C_DOT], circle(3.0 * dpr, 10), &col);
		else
		{
			const double r = 9.0 * dpr * 0.7071;
			setPts(m_cursor[C_X1], {{cx - r, cy - r}, {cx + r, cy + r}}, &col);
			setPts(m_cursor[C_X2], {{cx - r, cy + r}, {cx + r, cy - r}}, &col);
		}
	}
	m_cursorShown = true;

	const CCVector3d G = m_cloud->toGlobal3d(CCVector3(S[0], S[1], S[2]));
	const double nz = std::fabs(double(nrm[2]));
	const QString kind = nz > kHorizontalNz ? (nrm[2] > 0 ? "vodorovná, normála hore" : "vodorovná, normála dole") : (nz < 0.2 ? "zvislá" : "šikmá");
	m_cursorLine1->setText(QString("X %1   Y %2   Z %3").arg(G.x, 0, 'f', 3).arg(G.y, 0, 'f', 3).arg(G.z, 0, 'f', 3));
	m_cursorLine2->setText(QString("%1 · %2").arg(kind, toward ? "k tebe" : "od teba"));
	m_associatedWin->redraw(true, false);
}

void EdgeTool::updateHover()
{
	if (!m_hoverOn->isChecked())
		return;
	if (traceMode() || pipeMode())
	{
		// planes are not picked here: no surface highlight
		if (m_hoverRegion >= 0)
		{
			setHoverRegion(-1);
			refresh();
		}
		return;
	}
	const int before = m_hoverRegion;
	setHoverRegion(m_pendingHover);
	if (m_hoverRegion != before)
		refresh(); // a new surface: full redraw
}

// =====================================================================================
// settings

void EdgeTool::loadSettings()
{
	QSettings st;
	st.beginGroup(kGroup);
	m_angle->setValue(st.value("angle", m_angle->value()).toDouble());
	m_dist->setValue(st.value("distCm", m_dist->value()).toDouble());
	m_range->setValue(st.value("range", m_range->value()).toDouble());
	m_gap->setValue(st.value("gap", m_gap->value()).toDouble());
	m_joinDist->setValue(st.value("joinDist", m_joinDist->value()).toDouble());
	m_split->setChecked(st.value("split", m_split->isChecked()).toBool());
	m_keepFirst->setChecked(st.value("keepFirst", m_keepFirst->isChecked()).toBool());
	m_showPlanes->setChecked(st.value("showPlanes", m_showPlanes->isChecked()).toBool());
	(st.value("traced", false).toBool() ? m_modeTraced : m_modeStraight)->setChecked(true);
	m_tol->setValue(st.value("tolCm", m_tol->value()).toDouble());
	m_stepLen->setValue(st.value("stepCm", m_stepLen->value()).toDouble());
	m_cursorOn->setChecked(st.value("cursor", m_cursorOn->isChecked()).toBool());
	m_hoverOn->setChecked(st.value("hover", m_hoverOn->isChecked()).toBool());
	m_terrainOn->setChecked(st.value("terrain", m_terrainOn->isChecked()).toBool());
	m_toolInt = st.value("toolInt", int(T_EDGE)).toInt();
	m_toolExt = st.value("toolExt", int(T_EDGE)).toInt();
	m_modeExt->blockSignals(true);
	(st.value("exterior", false).toBool() ? m_modeExt : m_modeInt)->setChecked(true);
	m_modeExt->blockSignals(false);
	m_trStep->setValue(st.value("trStep", m_trStep->value()).toDouble());
	m_trHalf->setValue(st.value("trHalf", m_trHalf->value()).toDouble());
	m_trConf->setValue(st.value("trConf", m_trConf->value()).toDouble());
	m_trGap->setValue(st.value("trGap", m_trGap->value()).toDouble());
	m_trTol->setValue(st.value("trTol", m_trTol->value()).toDouble());
	m_pipeMax->setValue(st.value("pipeMax", m_pipeMax->value()).toDouble());
	m_pipeGap->setValue(st.value("pipeGap", m_pipeGap->value()).toDouble());
	fillToolCombo(exterior() ? m_toolExt : m_toolInt);
	m_minWall->setValue(st.value("minWall", m_minWall->value()).toDouble());
	m_roomCeiling->setChecked(st.value("roomCeiling", true).toBool());
	m_openMin->setValue(st.value("openMin", m_openMin->value()).toDouble());
	(st.value("refLevel", false).toBool() ? m_refLevel : m_refFit)->setChecked(true);
	m_clickOrder->setChecked(st.value("clickOrder", false).toBool());
	(st.value("manualObjects", false).toBool() ? m_objManual : m_objAuto)->setChecked(true);
	st.endGroup();
	m_gap->setEnabled(m_split->isChecked());
}

void EdgeTool::saveSettings() const
{
	QSettings st;
	st.beginGroup(kGroup);
	st.setValue("angle", m_angle->value());
	st.setValue("distCm", m_dist->value());
	st.setValue("range", m_range->value());
	st.setValue("gap", m_gap->value());
	st.setValue("joinDist", m_joinDist->value());
	st.setValue("split", m_split->isChecked());
	st.setValue("keepFirst", m_keepFirst->isChecked());
	st.setValue("showPlanes", m_showPlanes->isChecked());
	st.setValue("traced", m_modeTraced->isChecked());
	st.setValue("tolCm", m_tol->value());
	st.setValue("stepCm", m_stepLen->value());
	st.setValue("cursor", m_cursorOn->isChecked());
	st.setValue("hover", m_hoverOn->isChecked());
	st.setValue("terrain", m_terrainOn->isChecked());
	st.setValue("exterior", exterior());
	st.setValue("toolInt", m_toolInt);
	st.setValue("toolExt", m_toolExt);
	st.setValue("trStep", m_trStep->value());
	st.setValue("trHalf", m_trHalf->value());
	st.setValue("trConf", m_trConf->value());
	st.setValue("trGap", m_trGap->value());
	st.setValue("trTol", m_trTol->value());
	st.setValue("pipeMax", m_pipeMax->value());
	st.setValue("pipeGap", m_pipeGap->value());
	st.setValue("minWall", m_minWall->value());
	st.setValue("roomCeiling", m_roomCeiling->isChecked());
	st.setValue("openMin", m_openMin->value());
	st.setValue("refLevel", m_refLevel->isChecked());
	st.setValue("clickOrder", m_clickOrder->isChecked());
	st.setValue("manualObjects", m_objManual->isChecked());
	st.endGroup();
}

// =====================================================================================
// line tracing

namespace
{
double dist3(const edgecore::Vertex& a, const edgecore::Vertex& b)
{
	return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}
edgecore::Vertex unit3(const edgecore::Vertex& a)
{
	const double l = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	return l > 0 ? edgecore::Vertex{a[0] / l, a[1] / l, a[2] / l} : edgecore::Vertex{1, 0, 0};
}
double polyLength(const std::vector<edgecore::Vertex>& L)
{
	double s = 0;
	for (size_t i = 1; i < L.size(); ++i)
		s += dist3(L[i - 1], L[i]);
	return s;
}
} // namespace

edgecore::LineTraceParams EdgeTool::traceParams() const
{
	edgecore::LineTraceParams p;
	p.step = float(m_trStep->value() / 100.0);
	p.halfWidth = float(m_trHalf->value() / 100.0);
	p.minScore = float(m_trConf->value() / 100.0);
	p.maxGap = float(m_trGap->value());
	return p;
}

QString EdgeTool::traceStopText(const std::string& s) const
{
	if (s == "lost")
		return "profil sa zmenil";
	if (s == "no points")
		return "chýbajú body";
	if (s == "max length")
		return "max. dĺžka";
	if (s == "closed")
		return "uzavretá";
	return QString::fromStdString(s);
}

void EdgeTool::tracePushUndo()
{
	m_trUndo.push_back(m_tr);
	if (m_trUndo.size() > 50)
		m_trUndo.erase(m_trUndo.begin());
}

bool EdgeTool::traceUndo()
{
	if (m_trUndo.empty())
		return false;
	m_tr = m_trUndo.back();
	m_trUndo.pop_back();
	traceShow();
	if (m_tr.stage == 0)
		setInfo("Klikni <b>prvý bod</b> na línii.");
	else if (m_tr.stage == 1)
		setInfo("Klikni <b>druhý bod</b> na tej istej línii.");
	else
		setInfo(QString("Späť. Línia %1 m.").arg(polyLength(m_tr.pts), 0, 'f', 2));
	return true;
}

void EdgeTool::traceDiscard()
{
	m_tr = TraceState{};
	m_trUndo.clear();
	traceShow();
}

void EdgeTool::traceShow()
{
	if (m_trLine)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(m_trLine);
		delete m_trLine;
		m_trLine = nullptr;
	}
	if (m_trMark)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(m_trMark);
		delete m_trMark;
		m_trMark = nullptr;
	}
	if (!m_associatedWin || !m_cloud)
		return;
	if (m_tr.pts.size() >= 2)
	{
		m_trLine = makePolyline(m_tr.pts, false, "Línia (rozpracovaná)", ccColor::Rgba(255, 140, 0, 255), "LINIE", *m_cloud);
		if (m_trLine)
		{
			m_trLine->setWidth(3);
			m_associatedWin->addToOwnDB(m_trLine);
		}
	}
	// the clicked points / the end waiting for a direction
	std::vector<edgecore::Vertex> marks;
	if (m_tr.stage == 1)
		marks.push_back(m_tr.p1);
	else if (m_tr.stage >= 2 && !m_tr.pts.empty())
	{
		marks.push_back(m_tr.pts[size_t(std::max(0, std::min(int(m_tr.pts.size()) - 1, m_tr.seedA)))]);
		marks.push_back(m_tr.pts[size_t(std::max(0, std::min(int(m_tr.pts.size()) - 1, m_tr.seedB)))]);
		if (m_tr.stage == 3)
			marks.push_back(m_tr.waitEnd ? m_tr.pts.back() : m_tr.pts.front());
	}
	if (!marks.empty())
	{
		m_trMark = new ccPointCloud("Body línie");
		if (m_trMark->reserve(unsigned(marks.size())))
			for (const auto& v : marks)
				m_trMark->addPoint(CCVector3(PointCoordinateType(v[0]), PointCoordinateType(v[1]), PointCoordinateType(v[2])));
		m_trMark->copyGlobalShiftAndScale(*m_cloud);
		m_trMark->setColor(m_tr.stage == 3 ? ccColor::Rgba(255, 0, 0, 255) : ccColor::Rgba(255, 255, 0, 255));
		m_trMark->showColors(true);
		m_trMark->setPointSize(9);
		m_associatedWin->addToOwnDB(m_trMark);
	}
	refresh();
}

void EdgeTool::traceClick(const float click[3])
{
	const edgecore::Vertex Q = {click[0], click[1], click[2]};
	const edgecore::LineTraceParams p = traceParams();
	if (m_tr.stage == 0)
	{
		tracePushUndo();
		m_tr = TraceState{};
		m_tr.p1 = Q;
		m_tr.stage = 1;
		setInfo("Klikni <b>druhý bod</b> na tej istej línii (asi 0,3–1 m od prvého).");
		traceShow();
		return;
	}
	if (m_tr.stage == 1)
	{
		if (dist3(m_tr.p1, Q) < 0.05)
		{
			setInfo("Druhý bod je príliš blízko prvého – klikni ďalej pozdĺž línie.");
			return;
		}
		QApplication::setOverrideCursor(Qt::WaitCursor);
		edgecore::LineTemplate T = edgecore::makeLineTemplate(*m_index, m_tr.p1, Q, p);
		if (!T.ok)
		{
			QApplication::restoreOverrideCursor();
			setInfo("<font color='red'>V okolí kliknutých bodov je málo bodov mračna – klikni na líniu znova.</font>");
			m_tr.stage = 0;
			traceShow();
			return;
		}
		tracePushUndo();
		m_tr.tplF = T;
		m_tr.tplB = edgecore::mirroredTemplate(T);
		const edgecore::Vertex dir = unit3({Q[0] - m_tr.p1[0], Q[1] - m_tr.p1[1], Q[2] - m_tr.p1[2]});
		const edgecore::LineTraceResult F = edgecore::traceLine(*m_index, m_tr.tplF, Q, dir, p);
		const edgecore::LineTraceResult B = edgecore::traceLine(*m_index, m_tr.tplB, m_tr.p1, {-dir[0], -dir[1], -dir[2]}, p, F.pts.empty() ? nullptr : &F.pts.back());
		QApplication::restoreOverrideCursor();
		m_tr.pts.assign(B.pts.rbegin(), B.pts.rend());
		m_tr.seedA = int(m_tr.pts.size());
		m_tr.pts.push_back(m_tr.p1);
		m_tr.seedB = int(m_tr.pts.size());
		m_tr.pts.push_back(Q);
		m_tr.pts.insert(m_tr.pts.end(), F.pts.begin(), F.pts.end());
		m_tr.stage = 2;
		QString warn;
		if (T.selfScore < 0.6f)
			warn = "<br><font color='#c06000'>Profil línie je málo výrazný – sledovanie môže zablúdiť.</font>";
		setInfo(QString("Línia %1 m (konce: %2 / %3).%4<br>Klik za koniec = pokračovať, klik na čiaru = odtiaľto znova, <b>Enter</b> = hotovo.")
		            .arg(polyLength(m_tr.pts), 0, 'f', 2)
		            .arg(traceStopText(B.stop), traceStopText(F.stop))
		            .arg(warn));
		traceShow();
		return;
	}
	if (m_tr.stage == 3)
	{
		tracePushUndo();
		traceContinue(m_tr.waitEnd, Q);
		return;
	}
	// stage 2: on the line = trim there, elsewhere = continue from the nearer end
	const size_t n = m_tr.pts.size();
	size_t bestSeg = 0;
	double bestD = std::numeric_limits<double>::max(), bestT = 0;
	edgecore::Vertex bestX = Q;
	for (size_t i = 0; i + 1 < n; ++i)
	{
		const auto& a = m_tr.pts[i];
		const auto& b = m_tr.pts[i + 1];
		const edgecore::Vertex ab = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
		const double l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
		double t = l2 > 0 ? ((Q[0] - a[0]) * ab[0] + (Q[1] - a[1]) * ab[1] + (Q[2] - a[2]) * ab[2]) / l2 : 0;
		const double tc = std::max(0.0, std::min(1.0, t));
		const edgecore::Vertex X = {a[0] + ab[0] * tc, a[1] + ab[1] * tc, a[2] + ab[2] * tc};
		const double d = dist3(X, Q);
		if (d < bestD)
			bestD = d, bestSeg = i, bestT = t, bestX = X;
	}
	const bool beyondEnd = (bestSeg == 0 && bestT < 0) || (bestSeg + 2 == n && bestT > 1);
	const double nearTol = std::max(0.12, 1.5 * double(p.step));
	tracePushUndo();
	if (bestD < nearTol && !beyondEnd)
		traceTrim(bestSeg, bestX);
	else
		traceContinue(dist3(Q, m_tr.pts.front()) < dist3(Q, m_tr.pts.back()) ? 0 : 1, Q);
}

void EdgeTool::traceTrim(size_t seg, const edgecore::Vertex& X)
{
	auto& P = m_tr.pts;
	const int n = int(P.size());
	int cutSide; // 1 = drop everything after X (toward the back), 0 = before X (toward the front)
	if (int(seg) >= m_tr.seedB)
		cutSide = 1;
	else if (int(seg) + 1 <= m_tr.seedA)
		cutSide = 0;
	else // inside the clicked segment: cut toward the nearer end
		cutSide = dist3(X, P.back()) < dist3(X, P.front()) ? 1 : 0;
	if (cutSide == 1)
	{
		P.resize(std::min<size_t>(seg + 1, size_t(n)));
		if (dist3(P.back(), X) > 1e-4)
			P.push_back(X);
		m_tr.seedB = std::min(m_tr.seedB, int(P.size()) - 1);
		m_tr.seedA = std::min(m_tr.seedA, m_tr.seedB);
	}
	else
	{
		const int removed = int(seg) + 1;
		P.erase(P.begin(), P.begin() + removed);
		int added = 0;
		if (P.empty() || dist3(P.front(), X) > 1e-4)
			P.insert(P.begin(), X), added = 1;
		m_tr.seedA = std::max(0, m_tr.seedA - removed + added);
		m_tr.seedB = std::max(m_tr.seedA, m_tr.seedB - removed + added);
	}
	m_tr.waitEnd = cutSide;
	m_tr.stage = 3;
	setInfo(QString("Línia orezaná (%1 m). Klikni, <b>kam má pokračovať</b> (Backspace = späť, Enter = hotovo).").arg(polyLength(P), 0, 'f', 2));
	traceShow();
}

void EdgeTool::traceContinue(int end, const edgecore::Vertex& Q)
{
	auto& P = m_tr.pts;
	if (P.empty())
		return;
	const size_t n = P.size();
	const edgecore::Vertex E = end ? P.back() : P.front();
	const edgecore::Vertex prev = end ? P[n - 1 - std::min<size_t>(n - 1, 4)] : P[std::min<size_t>(n - 1, 4)];
	edgecore::Vertex endDir = unit3({E[0] - prev[0], E[1] - prev[1], E[2] - prev[2]});
	if (n < 2)
		endDir = unit3({Q[0] - E[0], Q[1] - E[1], Q[2] - E[2]});
	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::LineTemplate& tpl = end ? m_tr.tplF : m_tr.tplB;
	const edgecore::LineExtension X = edgecore::extendLine(*m_index, tpl, E, endDir, Q, traceParams());
	QApplication::restoreOverrideCursor();
	if (!X.ok)
		return;
	if (end)
		P.insert(P.end(), X.pts.begin(), X.pts.end());
	else
	{
		P.insert(P.begin(), X.pts.rbegin(), X.pts.rend());
		m_tr.seedA += int(X.pts.size());
		m_tr.seedB += int(X.pts.size());
	}
	m_tr.stage = 2;
	QString warn;
	if (X.snapConfidence < 0.5f)
		warn = "<br><font color='#c06000'>Kliknutý bod nesedí s profilom línie – skontroluj pokračovanie.</font>";
	setInfo(QString("Línia %1 m%2, pokračovanie skončilo: %3.%4<br>Klik za koniec = pokračovať, klik na čiaru = odtiaľto znova, <b>Enter</b> = hotovo.")
	            .arg(polyLength(P), 0, 'f', 2)
	            .arg(X.corner ? QString(" (s rohom)") : QString())
	            .arg(traceStopText(X.forward.stop))
	            .arg(warn));
	traceShow();
}

void EdgeTool::traceFinish()
{
	if (m_tr.stage < 2 || m_tr.pts.size() < 2)
	{
		traceDiscard();
		return;
	}
	const edgecore::LineTraceParams p = traceParams();
	std::vector<edgecore::Vertex> L = m_trTol->value() > 0 ? edgecore::simplifyPolyline(m_tr.pts, m_trTol->value() / 100.0) : m_tr.pts;
	const double len = polyLength(m_tr.pts);
	const bool closed = L.size() > 3 && len > 2.0 && dist3(L.front(), L.back()) < 1.5 * double(p.step);
	if (closed)
		L.pop_back();
	++m_lineCounter;
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	ccPolyline* pl = makePolyline(L, closed, QString("Línia %1 (%2 m)").arg(m_lineCounter).arg(len, 0, 'f', 2), ccColor::Rgba(255, 140, 0, 255), "LINIE", *m_cloud);
	if (!pl)
		return;
	pl->setWidth(2);
	group->addChild(pl);
	addResult(pl, newGroup, group);
	pushResult({pl->getUniqueID()}, 6);
	m_app->dispToConsole(tag() + QString("Línia %1: %2 m, %3 vrcholov%4").arg(m_lineCounter).arg(len, 0, 'f', 3).arg(L.size()).arg(closed ? ", uzavretá" : ""));
	traceDiscard();
	setInfo(QString("Línia %1 uložená (%2 m). Klikni <b>prvý bod</b> ďalšej línie.").arg(m_lineCounter).arg(len, 0, 'f', 2));
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// pipes

void EdgeTool::makePipe(const float click[3])
{
	edgecore::PipeParams pp;
	pp.maxRadius = float(m_pipeMax->value() / 2.0);
	pp.maxGap = float(m_pipeGap->value());
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::Pipe P = edgecore::tracePipe(*m_index, click, pp);
	QApplication::restoreOverrideCursor();
	if (!P.ok)
	{
		setInfo(P.error == "no normals" ? QString("<font color='red'>Mračno nemá normály.</font>")
		                                : QString("<font color='red'>Na kliknutom mieste sa nenašiel valec (rovná plocha, príliš tenká alebo málo viditeľná rúra).</font>"));
		return;
	}
	auto stopTxt = [](const std::string& s) {
		if (s == "end")
			return QString("koniec / zakryté");
		if (s == "radius")
			return QString("zmena priemeru");
		if (s == "turn")
			return QString("ostré koleno");
		if (s == "max length")
			return QString("max. dĺžka");
		return QString::fromStdString(s);
	};
	++m_pipeCounter;
	const double d = 2.0 * P.radius;
	const QString dTxt = d < 1.0 ? QString("Ø %1 mm").arg(d * 1000.0, 0, 'f', 0) : QString("Ø %1 m").arg(d, 0, 'f', 3);
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	auto* holder = new ccHObject(QString("Potrubie %1  %2  (%3 m)").arg(m_pipeCounter).arg(dTxt).arg(P.length, 0, 'f', 2));
	holder->setMetaData("SN_diameter", d);
	const std::vector<edgecore::Vertex> axis = edgecore::simplifyPolyline(P.axis, std::max(0.005, 0.2 * P.radius));
	const ccColor::Rgba col(0, 170, 255, 255);
	if (ccPolyline* pl = makePolyline(axis, false, QString("Os %1").arg(dTxt), col, "POTRUBIA", *m_cloud))
	{
		pl->setWidth(2);
		pl->setMetaData("SN_diameter", d);
		holder->addChild(pl);
	}
	// cylinders along the axis (visual check)
	for (size_t k = 0; k + 1 < axis.size(); ++k)
	{
		const edgecore::Vertex& a = axis[k];
		const edgecore::Vertex& b = axis[k + 1];
		const double L = dist3(a, b);
		if (L < 1e-3)
			continue;
		const CCVector3 dir(PointCoordinateType((b[0] - a[0]) / L), PointCoordinateType((b[1] - a[1]) / L), PointCoordinateType((b[2] - a[2]) / L));
		ccGLMatrix M = ccGLMatrix::FromToRotation(CCVector3(0, 0, 1), dir);
		M.setTranslation(CCVector3(PointCoordinateType(0.5 * (a[0] + b[0])), PointCoordinateType(0.5 * (a[1] + b[1])), PointCoordinateType(0.5 * (a[2] + b[2]))));
		auto* cyl = new ccCylinder(PointCoordinateType(P.radius), PointCoordinateType(L), &M, QString("Valec %1").arg(k + 1), 24);
		if (auto* v = dynamic_cast<ccPointCloud*>(cyl->getAssociatedCloud()))
			v->copyGlobalShiftAndScale(*m_cloud);
		cyl->setColor(ccColor::Rgba(120, 200, 255, 255));
		cyl->showColors(true);
		holder->addChild(cyl);
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 7);
	edgecore::Plane shown;
	shown.members = P.members;
	showPreview(0, &shown);
	const QString msg = QString("Potrubie %1: %2, dĺžka %3 m, %4 úsekov, RMS %5 mm, konce: %6 / %7")
	                        .arg(m_pipeCounter)
	                        .arg(dTxt)
	                        .arg(P.length, 0, 'f', 2)
	                        .arg(std::max<size_t>(1, axis.size() - 1))
	                        .arg(P.rms * 1000.0, 0, 'f', 1)
	                        .arg(stopTxt(P.stopA), stopTxt(P.stopB));
	setInfo(msg + "<br>Klikni na ďalšiu rúru (Backspace = odstrániť poslednú).");
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}
