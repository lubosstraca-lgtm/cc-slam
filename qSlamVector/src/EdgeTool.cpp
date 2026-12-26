#include "ShowInView.h"
#include "EdgeTool.h"
#include "EdgeExport.h"
#include "ProfileEditor.h"
#include "WireCore.h"
#include "CCCompat.h"
#include "ProfileView.h"
#include "OpeningEditor.h"
#include "SlamClip.h"
#include "ScreenPick.h"
#include "JobProfile.h"
#include "ArcMeta.h"
#include "ToolWindow.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccColorScalesManager.h>
#include <ccCylinder.h>
#include <ccCone.h>
#include <ccBox.h>
#include <ccMesh.h>
#include <ccGLMatrix.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QTextStream>
#include <QButtonGroup>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QGridLayout>
#include <QSpinBox>
#include <QAction>
#include <QScrollArea>
#include <QMenu>
#include <QOpenGLFunctions_2_1>
#include <QFileInfo>
#include <QLineEdit>
#include <QInputDialog>
#include <QMessageBox>
#include <QScrollBar>
#include <QShortcut>
#include <QToolButton>
#include <QKeyEvent>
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
//! pages of the settings, in the order of their creation; a tool shows only its own ones
enum SettingsPage
{
	P_PLANES = 0,
	P_TRACE,
	P_TRACE_OUT,
	P_SPOT,
	P_WIRE,
	P_PIPE,
	P_CLOUD,
	P_VIEW
};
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

//! a polyline drawn dashed (an estimated part of an edge); saved and exported as any other polyline
class DashedPolyline : public ccPolyline
{
public:
	using ccPolyline::ccPolyline;

protected:
	void drawMeOnly(CC_DRAW_CONTEXT& context) override
	{
		auto* gl = context.glFunctions<QOpenGLFunctions_2_1>();
		if (gl)
		{
			gl->glPushAttrib(GL_LINE_BIT | GL_ENABLE_BIT);
			gl->glEnable(GL_LINE_STIPPLE);
			gl->glLineStipple(3, 0x0F0F);
		}
		ccPolyline::drawMeOnly(context);
		if (gl)
			gl->glPopAttrib();
	}
};

//! polyline in global frame of `ref`, with a layer tag (used by the DXF export)
ccPolyline* makePolyline(const std::vector<edgecore::Vertex>& L, bool closed, const QString& name, const ccColor::Rgba& color, const QString& layer,
                         const ccPointCloud& ref, bool dashed = false)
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
	ccPolyline* pl = dashed ? new DashedPolyline(vert) : new ccPolyline(vert);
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
	setWindowTitle("Roviny a útvary");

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
	namespace win = slamkit::win;
	auto hint = [](const QString& text) { return new win::Hint(text); };
	// two toggle buttons, one of them always on
	auto pair = [this](QToolButton*& a, const char* textA, const char* tipA, QToolButton*& b, const char* textB, const char* tipB) {
		auto* row = new QWidget;
		auto* l = new QHBoxLayout(row);
		l->setContentsMargins(0, 0, 0, 0);
		l->setSpacing(4);
		a = win::toggle(QString::fromUtf8(textA), QString::fromUtf8(tipA));
		b = win::toggle(QString::fromUtf8(textB), QString::fromUtf8(tipB));
		auto* g = new QButtonGroup(this);
		g->addButton(a);
		g->addButton(b);
		a->setChecked(true);
		l->addWidget(a, 1);
		l->addWidget(b, 1);
		return row;
	};
	// a button that does not take the keyboard focus (Enter, Esc... belong to the tool)
	auto quiet = [](QPushButton* b) {
		b->setFocusPolicy(Qt::NoFocus);
		return b;
	};

	// ---- everything that is set once: a dialog with the pages of the tool in use
	m_settingsDlg = new win::SettingsDialog(windowTitle(), this, [this]() {
		if (m_defaults)
			m_defaults();
	});
	auto page = [this](const char* name) { return m_settingsDlg->page(QString::fromUtf8(name)); };
	QFormLayout* fPlanes = page("Roviny a hrany");
	QFormLayout* fTrace = page("Sledovanie");
	QFormLayout* fOut = page("Výstup línie");
	QFormLayout* fSection = page("Kóty");
	QFormLayout* fWire = page("Vodiče a značky");
	QFormLayout* fPipe = page("Stĺpy a rúry");
	QFormLayout* fCloud = page("Mračno");
	QFormLayout* fView = page("Zobrazenie");
	auto rowOf = [](std::initializer_list<QWidget*> ws) {
		auto* l = new QHBoxLayout;
		l->setContentsMargins(0, 0, 0, 0);
		for (QWidget* w : ws)
			l->addWidget(w);
		l->addStretch();
		return l;
	};
	// the same as one widget: a row of the panel that can be hidden
	auto rowBox = [rowOf](std::initializer_list<QWidget*> ws) {
		auto* w = new QWidget;
		w->setLayout(rowOf(ws));
		return w;
	};
	auto label = [](const char* t) { return new QLabel(QString::fromUtf8(t)); };

	m_angle = spin(1, 45, 10, 0, 1, " °", "Bod patrí rovine, ak jeho normála zviera s normálou roviny menší uhol.\n"
	                                     "Zmena sa prejaví po prepočítaní rovín (pri ďalšom kliknutí).");
	m_dist = spin(0.2, 20, 2, 1, 0.5, " cm", "Bod patrí rovine, ak je od nej bližšie ako táto hodnota.\n"
	                                       "Zmena sa prejaví po prepočítaní rovín (pri ďalšom kliknutí).");
	m_range = spin(0, 500, 0, 1, 1, " m", "Z plochy sa použije len časť do tejto vzdialenosti od kliknutého bodu\n"
	                                     "(napr. pri dlhej alebo mierne zakrivenej stene). 0 = celá plocha.");
	m_range->setSpecialValueText("bez limitu");
	m_gap = spin(0, 20, 0.3, 2, 0.1, " m", "Medzery v hrane (chýbajúce body jednej z rovín) do tejto dĺžky sa premostia,\n"
	                                       "dlhšie (napr. dvere) hranu rozdelia");
	m_split = new QCheckBox("Rozdeliť hranu pri medzere nad");
	m_split->setChecked(true);
	m_split->setToolTip("Dvere a iné otvory hranu prerušia. Kratšie medzery (chýbajúce body jednej z rovín) sa premostia.\n"
	                    "Vypnuté = hrana je vždy jedna.");
	m_keepFirst = new QCheckBox; // the text follows the tool, see updatePanels
	m_showPlanes = new QCheckBox("Zobraziť roviny");
	m_showPlanes->setToolTip("Vybrané roviny sú v 3D okne zafarbené");
	m_showPlanes->setChecked(true);
	m_mergeAuto = new QCheckBox("Pridať kusy automaticky");
	m_mergeAuto->setToolTip("Pri kliknutí na plochu sa k nej automaticky pridajú ďalšie plochy v tej istej rovine\n"
	                        "(do 2 m od nej, uhol do 2°, posun do 2 cm). Ručne: Shift + klik.");
	m_mergeNext = win::toggle(QString::fromUtf8("Pridať kus (Shift + klik)"),
	                          QString::fromUtf8("Ďalšia kliknutá plocha sa nezoberie ako nová rovina, ale pridá sa k poslednej (alebo označenej v zozname):\n"
	                                            "kusy jednej steny rozdelenej dverami, stĺpom… Rovnako funguje klik so stlačeným Shift."));

	// ---- mode + tool (which tools are offered depends on the family and the mode)
	m_modeRow = pair(m_modeInt, "Interiér", "Miestnosti, steny, podlahy, stropy, otvory, pôdorys podlažia", m_modeExt, "Exteriér",
	                 "Fasády a terén: päta steny, objekt na teréne");
	m_toolRow = new QWidget;
	m_toolGrid = new QGridLayout(m_toolRow);
	m_toolGrid->setContentsMargins(0, 0, 0, 0);
	m_toolGrid->setSpacing(4);
	m_tools = new QButtonGroup(this);

	// ---- terrain
	m_groundField = new QComboBox;
	m_groundField->setToolTip("Pole mračna, ktoré určuje terén: „SN Ground“ z Klasifikácie terénu, alebo „Classification“\n"
	                          "(LAS klasifikácia, napr. uložená z TreeSeg alebo z iného softvéru – terén = trieda 2)");
	m_groundValue = new QDoubleSpinBox;
	m_groundValue->setRange(-1e6, 1e6);
	m_groundValue->setDecimals(0);
	m_groundValue->setValue(2);
	m_groundValue->setToolTip("Hodnota poľa pre terén (SN Ground = 1, LAS Classification = 2)");
	m_groundInfo = hint(QString());
	m_terrainOn = new QCheckBox("Klik na terén = terén (nerovná plocha)");
	m_terrainOn->setChecked(true);
	m_terrainOn->setToolTip("Bod klasifikovaný ako terén sa nevyberie ako rovina, ale ako terén:\n"
	                        "• hrana stena + terén = päta steny, ktorá sleduje terén (lomená čiara v rovine steny),\n"
	                        "• útvar zo stien + terén = obrys dole položený na teréne, rohy vo výške terénu.\n"
	                        "Vypni, ak chceš z terénu (alebo podlahy) vybrať obyčajnú rovinu.");
	{
		// job profile shared by the SLAM plugins: Interior -> interior mode, the others -> exterior
		m_profile = new QComboBox;
		m_profile->addItems(slamkit::profileNames());
		m_profile->setToolTip(QString::fromUtf8("Profil zákazky – spoločný pre všetky SLAM pluginy, uloží sa do mračna.\n"
		                                        "Interiér prepne režim na Interiér, ostatné na Exteriér."));
		fCloud->addRow(QString::fromUtf8("Profil zákazky:"), m_profile);
		fCloud->addRow(QString::fromUtf8("Terén z poľa:"), m_groundField);
		fCloud->addRow(QString::fromUtf8("Hodnota terénu:"), m_groundValue);
		m_trIntField = new QComboBox;
		m_trIntField->setToolTip(QString::fromUtf8("Skalárne pole s intenzitou (sledovanie značenia, dopravné značky)"));
		fCloud->addRow(QString::fromUtf8("Intenzita z poľa:"), m_trIntField);
		// what belongs to the cloud has no default value
		for (QWidget* w : std::initializer_list<QWidget*>{m_profile, m_groundField, m_groundValue, m_trIntField})
			w->setProperty("slamkit_skip", true);
	}

	// ---- line tracing panel
	m_trStep = spin(2, 100, 10, 0, 1, " cm", "Vzdialenosť meracích miest pozdĺž línie");
	m_trHalf = spin(5, 100, 25, 0, 5, " cm", "Polovica šírky priečneho profilu okolo línie, ktorý sa sleduje (obrubník: 20–30 cm)");
	m_trConf = spin(20, 95, 55, 0, 5, " %", "Pod touto zhodou profilu s naučeným profilom sa línia považuje za stratenú");
	m_trGap = spin(0, 10, 0.6, 2, 0.1, " m", "Stratené úseky do tejto dĺžky sa premostia rovno, dlhšie línia ukončí");
	m_trTol = spin(0, 20, 1, 1, 0.5, " cm", "Zjednodušenie výslednej polylínie (vrcholy, ktoré sa od nej odchyľujú menej, sa vynechajú)");
	m_trForceLen = spin(0.2, 20, 2, 1, 0.5, " m", "O koľko sa línia potlačí ďalej tlačidlom „Pokračovať napriek tomu“");
	QWidget* trModeRow = pair(m_trAuto, "Automaticky", "2 kliky na línii → línia sa sleduje sama ďalej, kým sa jej profil nezmení", m_trManual, "Ručne",
	                          "Každý klik = vrchol polylínie (Backspace = odobrať posledný, Enter = hotovo)");
	m_trPickRow = pair(m_trPickCloud, "Klikať v mračne", "2 kliky priamo na línii v 3D (napr. na päte obrubníka)", m_trPickSection, "Klikať v reze",
	                   "2 hrubé kliky pozdĺž línie → otvorí sa okno s priečnym rezom, v ňom sa presne kliknú\n"
	                   "sledované body (päta, hrana, vrch obrubníka…). Viac bodov = viac línií naraz.");
	m_trWhat = new QComboBox;
	m_trWhat->addItem(QString::fromUtf8("Automaticky (podľa klikov)"));
	m_trWhat->addItem(QString::fromUtf8("Hranu povrchov (obrubník, stena)"));
	m_trWhat->addItem(QString::fromUtf8("Vodorovné značenie"));
	m_trWhat->addItem(QString::fromUtf8("Rozhranie (asfalt / tráva, dlažba)"));
	m_trWhat->addItem(QString::fromUtf8("Uložený profil (zvodidlo, koľajnica)"));
	m_trWhat->addItem(QString::fromUtf8("Nakreslený profil (z editora)"));
	m_trWhat->setToolTip(QString::fromUtf8("Čo presne sa sleduje. Automaticky: v kliknutých bodoch sa hľadá roh dvoch plôch, pruh farby\n"
	                                       "alebo prechod intenzity – čo sa nájde v oboch bodoch, to sa sleduje. Pri konkrétnej voľbe sa hľadá\n"
	                                       "len tento druh (napr. čiara na ceste vedľa obrubníka sa nezamení s obrubníkom)."));
	m_trWhatInfo = hint(QString());
	m_trVMode = new QComboBox;
	m_trVMode->addItem(QString::fromUtf8("ako šírka (±)"));
	m_trVMode->addItem(QString::fromUtf8("vlastná: hore / dole"));
	m_trVMode->addItem(QString::fromUtf8("celá výška (±1,5 m)"));
	m_trVMode->setToolTip(QString::fromUtf8("Výška priečneho rezu okolo línie:\n"
	                                        "• ako šírka – štvorec ± šírka,\n"
	                                        "• vlastná – len body do zadanej výšky nad a hĺbky pod líniou (napr. obrubník bez áut a stromov nad ním),\n"
	                                        "• celá výška – vysoký rez (stena s pätou, zvodidlo so stĺpikmi); hrubší raster, pomalšie."));
	m_trUp = spin(1, 150, 10, 0, 5, " cm", QString::fromUtf8("Výška rezu nad líniou"));
	m_trDown = spin(1, 150, 10, 0, 5, " cm", QString::fromUtf8("Hĺbka rezu pod líniou"));
	m_trChannels = new QComboBox;
	m_trChannels->addItem("automaticky", 0);
	m_trChannels->setItemData(0, "Po 2 klikoch sa každý kanál (tvar, intenzita, farba) vyskúša: vyberie sa ten, ktorého priečny profil\n"
	                             "je medzi kliknutými bodmi rovnaký a má jednoznačnú polohu (rovná zem bez hrany nie je dobrá na tvar,\n"
	                             "rovnomerný asfalt nie je dobrý na intenzitu). Ak sú dobré viaceré, použijú sa spolu.",
	                          Qt::ToolTipRole);
	m_trChannels->addItem("tvaru (geometria)", int(edgecore::CH_GEOMETRY));
	m_trChannels->addItem("intenzity", int(edgecore::CH_INTENSITY));
	m_trChannels->addItem("farby", int(edgecore::CH_COLOR));
	m_trChannels->addItem("tvaru + intenzity", int(edgecore::CH_GEOMETRY | edgecore::CH_INTENSITY));
	m_trChannels->addItem("tvaru + farby", int(edgecore::CH_GEOMETRY | edgecore::CH_COLOR));
	m_trChannels->setToolTip("Podľa čoho sa porovnáva priečny profil línie:\n"
	                         "• tvar – obrubník, päta steny, hrana schodu,\n"
	                         "• intenzita / farba – vodorovné značenie, hrana asfaltu a dlažby, okraj trávnika.");
	m_trDir = new QComboBox;
	m_trDir->addItem("len v smere kliknutia (1. → 2. bod)");
	m_trDir->addItem("oboma smermi");
	m_trDir->setToolTip("Jedným smerom: línia sa sleduje od 1. kliku cez 2. klik ďalej, za 1. klik nie.\n"
	                    "Za 1. klik sa dá pokračovať aj neskôr – klikom za ten koniec.");
	m_trShape = new QComboBox;
	m_trShape->addItem("lomená čiara");
	m_trShape->addItem("priamky a oblúky");
	m_trShape->setToolTip("Priamky a oblúky: línia sa nahradí rovnými úsekmi a kruhovými oblúkmi v rámci tolerancie zjednodušenia\n"
	                      "(obrubníky v zákrutách, okraje chodníkov). V DXF 2D pôdoryse sú to skutočné oblúky,\n"
	                      "v 3D DXF zahustená lomená čiara (3D polylínia oblúky nepozná).");
	m_trJoinOn = new QCheckBox("Napájať na existujúce línie do");
	m_trJoinOn->setToolTip("Koniec novej línie blízko konca existujúcej línie (vrstva LINIE) sa s ňou spojí do jednej polylínie;\n"
	                       "koniec blízko inej časti línie sa na ňu prichytí (T-spoj). Pôvodné línie sa skryjú, odstránenie\n"
	                       "výsledku ich vráti.");
	m_trJoinOn->setChecked(true);
	m_trJoinTol = spin(0.01, 2, 0.15, 2, 0.05, " m", "Najväčšia vzdialenosť konca od existujúcej línie pri napájaní");
	m_trDash = new QCheckBox(QString::fromUtf8("Prerušovaná čiara: preskočiť medzery do"));
	m_trDash->setToolTip(QString::fromUtf8("Vodorovné značenie (pruh farby): kde farba skončí, sledovanie hľadá ďalší úsek čiary\n"
	                                       "v predĺžení (aj v oblúku) až do tejto vzdialenosti. Každý úsek je samostatná čiara / obrys."));
	m_trDash->setChecked(true);
	m_trDashGap = spin(1, 40, 15, 1, 1, " m", QString::fromUtf8("Najdlhšia medzera medzi úsekmi prerušovanej čiary"));
	m_trPaint = new QComboBox;
	m_trPaint->addItem(QString::fromUtf8("os čiary"));
	m_trPaint->addItem(QString::fromUtf8("obrys (uzavretý)"));
	m_trPaint->addItem(QString::fromUtf8("os aj obrys"));
	m_trPaint->setToolTip(QString::fromUtf8("Pre vodorovné značenie: os = stred pruhu, obrys = uzavretý polygón okrajov a koncov pruhu\n"
	                                        "(šírka sa meria v každom kroku). Iné línie (hrany, rohy) majú vždy len os."));
	m_trPreset = new QComboBox;
	m_trPreset->setToolTip(QString::fromUtf8("Uložený profil prvku so stálym prierezom (zvodidlo, koľajnica, obrubník…).\n"
	                                         "S predlohou stačí kliknúť 2 body pozdĺž prvku (aj hrubo, do ~30 cm) – profil sa v reze nájde sám\n"
	                                         "a sleduje sa celý so všetkými jeho líniami. Predloha vznikne z hotovej línie tlačidlom Uložiť."));
	auto* btnPresetSave = quiet(new QPushButton(QString::fromUtf8("Uložiť…")));
	btnPresetSave->setToolTip(QString::fromUtf8("Profil práve sledovanej línie (aj viacerých bodov z rezu) uložiť ako predlohu"));
	auto* btnPresetMenu = quiet(new QPushButton(QString::fromUtf8("…")));
	btnPresetMenu->setMaximumWidth(28);
	{
		auto* menu = new QMenu(btnPresetMenu);
		menu->addAction(QString::fromUtf8("Zmazať vybranú predlohu"), this, &EdgeTool::presetDelete);
		menu->addAction(QString::fromUtf8("Exportovať vybranú do súboru…"), this, &EdgeTool::presetExport);
		menu->addAction(QString::fromUtf8("Importovať zo súboru…"), this, &EdgeTool::presetImport);
		btnPresetMenu->setMenu(menu);
	}
	connect(btnPresetSave, &QPushButton::clicked, this, &EdgeTool::presetSave);
	m_trSharp = new QCheckBox(QString::fromUtf8("Hrana povrchov: aj ostrosť hrany (pole SN Curvature)"));
	m_trSharp->setToolTip(QString::fromUtf8("Pri „Sledovať: Hranu povrchov“ sa okrem tvaru porovnáva aj ostrosť hrany z plugin-u Normály\n"
	                                        "(pole SN Curvature, λ0 / (λ0+λ1+λ2) okolia bodu). Sledovanie tak prejde aj cez nízke miesta\n"
	                                        "(znížený obrubník pri vjazde) a v šume drží hranu pevnejšie. Bez poľa sa nepoužije."));
	m_trSharp->setChecked(true);
	m_trForce = quiet(new QPushButton("Pokračovať napriek tomu"));
	m_trForce->setToolTip("Línia sa zastavila (profil sa zmenil): potlačí ju ďalej o nastavenú dĺžku aj pri slabej zhode,\n"
	                      "potom sa sleduje znova normálne");
	m_tracePanel = new QWidget;
	{
		auto* tv = new QVBoxLayout(m_tracePanel);
		tv->setContentsMargins(0, 0, 0, 0);
		tv->setSpacing(6);
		tv->addWidget(trModeRow);
		m_trAutoBox = new QWidget;
		auto* af = new QFormLayout(m_trAutoBox);
		af->setContentsMargins(0, 0, 0, 0);
		af->addRow(QString::fromUtf8("Sledovať:"), m_trWhat);
		af->addRow(m_trWhatInfo);
		m_trPresetRow = new QWidget;
		{
			auto* prr = new QHBoxLayout(m_trPresetRow);
			prr->setContentsMargins(0, 0, 0, 0);
			prr->addWidget(new QLabel(QString::fromUtf8("Profil:")));
			prr->addWidget(m_trPreset, 1);
			prr->addWidget(btnPresetSave);
			prr->addWidget(btnPresetMenu);
		}
		af->addRow(m_trPresetRow);
		m_trVecRow = new QWidget;
		{
			auto* vr = new QHBoxLayout(m_trVecRow);
			vr->setContentsMargins(0, 0, 0, 0);
			m_trVec = new QComboBox;
			m_trVec->setToolTip(QString::fromUtf8("Profil z knižnice editora: nakreslený, z tabuľky alebo z DXF, so sledovanými bodmi a premenlivými rozmermi"));
			auto* bEd = quiet(new QPushButton(QString::fromUtf8("Editor…")));
			bEd->setToolTip(QString::fromUtf8("Nakresliť / upraviť profil, import z DXF, premenlivé rozmery, skúšobné napasovanie na rez"));
			vr->addWidget(new QLabel(QString::fromUtf8("Profil:")));
			vr->addWidget(m_trVec, 1);
			vr->addWidget(bEd);
			connect(bEd, &QPushButton::clicked, this, &EdgeTool::openProfileEditor);
		}
		af->addRow(m_trVecRow);
		af->addRow(m_trPickRow);
		tv->addWidget(m_trAutoBox);

		af->addRow("Smer:", m_trDir);
		af->addRow(QString::fromUtf8("Šírka rezu ±:"), m_trHalf);
		af->addRow(m_trForce);
		fTrace->addRow(QString::fromUtf8("Výška rezu:"), m_trVMode);
		fTrace->addRow(QString::fromUtf8("hore / dole:"), rowOf({m_trUp, m_trDown}));
		auto updateV = [this](int k) {
			m_trUp->setEnabled(k == 1);
			m_trDown->setEnabled(k == 1);
		};
		connect(m_trVMode, QOverload<int>::of(&QComboBox::currentIndexChanged), this, updateV);
		updateV(m_trVMode->currentIndex());
		fTrace->addRow("Krok:", m_trStep);
		fTrace->addRow("Min. zhoda:", m_trConf);
		fTrace->addRow("Premostiť do:", m_trGap);
		fTrace->addRow("Potlačiť o:", m_trForceLen);
		fTrace->addRow(QString::fromUtf8("Porovnávať podľa:"), m_trChannels);
		fTrace->addRow(m_trSharp);

		// what comes out: on the panel, it changes with every kind of line
		m_trOutBox = new QWidget;
		auto* of = new QFormLayout(m_trOutBox);
		of->setContentsMargins(0, 0, 0, 0);
		auto* shapeRow = new QHBoxLayout;
		shapeRow->addWidget(m_trShape, 1);
		shapeRow->addWidget(label("±"));
		shapeRow->addWidget(m_trTol);
		of->addRow(QString::fromUtf8("Uložiť ako:"), shapeRow);
		of->addRow(QString::fromUtf8("Značenie:"), m_trPaint);
		tv->addWidget(m_trOutBox);
		fOut->addRow(rowOf({m_trDash, m_trDashGap}));
		fOut->addRow(rowOf({m_trJoinOn, m_trJoinTol}));
		connect(m_trDash, &QCheckBox::toggled, m_trDashGap, &QWidget::setEnabled);
		connect(m_trJoinOn, &QCheckBox::toggled, m_trJoinTol, &QWidget::setEnabled);
	}

	// ---- pipe panel
	m_pipeMax = spin(0.05, 3, 1.2, 2, 0.1, " m", "Najväčší hľadaný priemer");
	m_pipeGap = spin(0, 5, 0.5, 2, 0.1, " m", "Zakryté úseky rúry do tejto dĺžky sa premostia");
	m_pipePanel = new QWidget;
	{
		auto* pf = new QFormLayout(m_pipePanel);
		pf->setContentsMargins(0, 0, 0, 0);
		pf->setLabelAlignment(Qt::AlignRight);
		m_pipeShape = new QComboBox;
		m_pipeShape->addItem(QString::fromUtf8("Automaticky – okrúhly / mrežový / hranatý"));
		m_pipeShape->addItem(QString::fromUtf8("Len okrúhly"));
		m_pipeShape->addItem(QString::fromUtf8("Len hranatý / mrežový"));
		m_pipeShape->addItem(QString::fromUtf8("Plný hranatý stĺp (podľa jeho stien)"));
		m_pipeShape->setToolTip(QString::fromUtf8("Automaticky: stĺp sa zmeria po vrstvách každých 10 cm (kružnica alebo obdĺžnik), os je priamka cez ich stredy\n"
		                                          "(sklon do 10°) a priemer / strany po výške sa rozdelia na časti: valec, kužeľ, hranol, zrezaný ihlan.\n"
		                                          "Stupňovitý stĺp (napr. 0–3 m ⌀ 0,30, vyššie ⌀ 0,20) = dva valce; mrežový stožiar zúžený hore = zrezaný ihlan.\n"
		                                          "Plný hranatý: prierez z jeho zvislých stien (keď je vidno len jednu - dve steny)."));
		pf->addRow("Tvar:", m_pipeShape);
		m_pipeArms = new QCheckBox(QString::fromUtf8("Zvislý stĺp: aj výložníky (lampa, trakčné vedenie)"));
		m_pipeArms->setToolTip(QString::fromUtf8("Pri zvislom stĺpe sa pri jeho vrchu hľadajú ramená: výložník lampy, konzola / výložník trakčného\n"
		                                         "vedenia. Výsledok: os ramena (vrstva VYLOZNIKY), dĺžka, smer a výška konca."));
		m_pipeArms->setChecked(true);
		m_pipeWires = new QCheckBox(QString::fromUtf8("… a vodiče na konci výložníka (trolej, nosné lano)"));
		m_pipeWires->setToolTip(QString::fromUtf8("Od konca výložníka sa sledujú vodiče: od najnižšieho bodu (trolejový drôt) a od najvyššieho (nosné lano).\n"
		                                          "Výsledok je vo vrstve VEDENIE ako pri nástroji Vodiče."));
		m_pipeWires->setChecked(false);
		connect(m_pipeArms, &QCheckBox::toggled, m_pipeWires, &QWidget::setEnabled);
		pf->addRow(m_pipeArms);
		pf->addRow(m_pipeWires);
		m_beamSize = new QComboBox;
		m_beamSize->addItem(QString::fromUtf8("Zmerať z mračna"));
		m_beamSize->addItem(QString::fromUtf8("Zadaný (šírka × výška)"));
		m_beamSize->setToolTip(QString::fromUtf8("Zadaný: keď je hranol vidno len z jednej strany (krokva zdola, trám pri stene). Stena, ktorá je vidno,\n"
		                                         "ostane na mieste a rozmer sa pridá smerom od nej."));
		m_beamW = spin(1, 200, 14, 1, 1, " cm", "Šírka prierezu (vodorovne naprieč hranolom)");
		m_beamH = spin(1, 200, 18, 1, 1, " cm", "Výška prierezu (kolmo na hranol, nahor)");
		m_beamTwo = new QCheckBox(QString::fromUtf8("2 kliky: začiatok a koniec hranola"));
		m_beamTwo->setToolTip(QString::fromUtf8("Smer hranola dajú dva kliky (napr. väznica so samými napojeniami, krátky hranol pri spoji).\n"
		                                        "Bez toho sa smer zistí z okolia kliku."));
		connect(m_beamSize, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
			m_beamDims->setVisible(i == 1);
			fitPanel();
		});
		connect(m_beamTwo, &QCheckBox::toggled, this, [this](bool) {
			m_beamHasFirst = false;
			if (currentTool() == T_BEAM)
				onToolChanged();
		});
		pf->addRow("Rozmer:", m_beamSize);
		m_beamDims = new QWidget;
		m_beamDims->setLayout(rowOf({m_beamW, new QLabel(QString::fromUtf8("×")), m_beamH}));
		m_beamDims->setVisible(false);
		pf->addRow(m_beamDims);
		pf->addRow(m_beamTwo);
		pf->addRow(QString::fromUtf8("Max. priemer / šírka:"), m_pipeMax);
		fPipe->addRow("Premostiť do:", m_pipeGap);
	}

	// ---- edge panel
	QWidget* edgeRow = pair(m_modeStraight, "Priamka", "Priesečník celých rovín: jedna úsečka (alebo viac, ak ju prerušia otvory).\n"
	                                                   "Najpresnejšie pre rovné steny a podlahy.\n"
	                                                   "Útvar v exteriéri: spodok je priamka medzi rohmi.",
	                        m_modeTraced, "Lomená",
	                        "Sleduje skutočný tvar hrany: plochy sa rozrastú aj po prehnutej / zvlnenej časti a hrana sa zmeria\n"
	                        "v krokoch pozdĺž priesečníka. Vrchol pribudne tam, kde sa odkloní viac ako o toleranciu.\n"
	                        "Útvar v exteriéri: spodok kopíruje terén.");
	m_tol = spin(0, 50, 2, 1, 0.5, " cm", "Vrchol sa pridá tam, kde sa skutočná hrana odchyľuje od lomenej čiary viac ako o túto hodnotu.\n"
	                                     "0 = vrchol v každom kroku merania.");
	m_stepLen = spin(5, 200, 25, 0, 5, " cm", "Lomená: hrana sa zmeria každých toľkoto cm = najkratšia možná strana lomenej čiary.\n"
	                                             "Kratší krok lepšie kopíruje terén a členitú stenu, dlhší menej kopíruje šum.");
	m_edgePanel = new QWidget;
	{
		auto* mv = new QVBoxLayout(m_edgePanel);
		mv->setContentsMargins(0, 0, 0, 0);
		mv->setSpacing(4);
		m_straightRow = edgeRow;
		mv->addWidget(m_straightRow);
		// always in sight (Ľuboš), usable with Lomená only
		m_tolRow = new QWidget;
		auto* tf = new QFormLayout(m_tolRow);
		tf->setContentsMargins(0, 0, 0, 0);
		tf->setVerticalSpacing(4);
		tf->addRow(QString::fromUtf8("Krok merania:"), m_stepLen);
		tf->addRow(QString::fromUtf8("Vrchol pri odklone nad:"), m_tol);
		mv->addWidget(m_tolRow);
		m_splitRow = rowBox({m_split, m_gap});
		mv->addWidget(m_splitRow);
		m_cornerNew = new QCheckBox(QString::fromUtf8("Roh stien aj cez zvod alebo krík"));
		m_cornerNew->setToolTip(QString::fromUtf8("Platí pre 2 zvislé steny a hranu Priamka: roh sa nakreslí aj tam, kde pri ňom vidno len jednu stenu\n"
		                                          "alebo ani jednu (zvod, krík). Časti bez bodov sú prerušované, vo vrstve HRANY_ODHAD."));
		mv->addWidget(m_cornerNew);
		mv->addWidget(m_keepFirst);
	}

	// ---- selection (picked planes / walls) - shared by the plane tools
	m_list = new QListWidget;
	m_list->setFixedHeight(92);
	m_list->setToolTip("Vybrané roviny. Delete = odobrať označenú, Backspace = odobrať poslednú.");
	auto* btnRemove = quiet(new QPushButton("Odobrať (Delete)"));
	btnRemove->setToolTip("Odobrať označenú rovinu / stenu zo zoznamu");
	m_listBox = new QWidget;
	{
		auto* lv = new QVBoxLayout(m_listBox);
		lv->setContentsMargins(0, 0, 0, 0);
		lv->setSpacing(4);
		m_selTitle = new QLabel;
		lv->addWidget(m_selTitle);
		lv->addWidget(m_list);
	}
	m_btnRemove = btnRemove;
	m_selPanel = new QWidget;
	{
		auto* sv = new QVBoxLayout(m_selPanel);
		sv->setContentsMargins(0, 0, 0, 0);
		sv->setSpacing(4);
		sv->addWidget(m_listBox);
		auto* sr = new QHBoxLayout;
		m_mergeNext->setMinimumHeight(24);
		sr->addWidget(m_mergeNext, 1);
		sr->addWidget(btnRemove);
		sv->addLayout(sr);
		m_planeRow = rowBox({m_showPlanes, m_mergeAuto});
		sv->addWidget(m_planeRow);
	}

	// ---- shape panel
	m_objAuto = new QRadioButton("Objekty automaticky");
	m_objAuto->setToolTip("Bočné roviny sa zoskupia do objektov podľa toho, ktoré sa navzájom dotýkajú (steny jedného stĺpa)");
	m_objManual = new QRadioButton("Ručne");
	m_objManual->setToolTip("Bočné roviny patria k aktuálnemu objektu; tlačidlom „Ďalší objekt“ sa začne nový");
	auto* objGroup = new QButtonGroup(this);
	objGroup->addButton(m_objAuto);
	objGroup->addButton(m_objManual);
	m_objAuto->setChecked(true);
	m_btnNextObj = quiet(new QPushButton("Ďalší objekt"));
	m_clickOrder = new QCheckBox("Poradie strán podľa klikania");
	m_clickOrder->setToolTip("Inak sa strany zoradia samy podľa toho, ktoré sa navzájom dotýkajú (aj tvar L, U, T a uskočené steny).\n"
	                         "Zapni, ak automatické poradie zlyhá – potom klikaj steny postupne dookola.");
	m_shapePanel = new QWidget;
	{
		auto* sv = new QVBoxLayout(m_shapePanel);
		sv->setContentsMargins(0, 0, 0, 0);
		sv->setSpacing(4);
		auto* objRow = rowOf({m_objAuto, m_objManual});
		objRow->addWidget(m_btnNextObj);
		sv->addLayout(objRow);
		sv->addWidget(m_clickOrder);
	}

	// ---- wireframe panel
	QWidget* frameRow = pair(m_frameManual, "Označím steny sám", "Každý klik na stenu ju pridá do zoznamu (aj so všetkými jej kusmi v tej istej rovine)", m_frameAuto,
	                         "Navrhnúť celý dom",
	                         "Klik na jednu stenu → susedné steny okolo domu sa nájdu samy. Pred nakreslením ich môžeš\n"
	                         "pridať (klik) alebo odobrať (Delete).");
	m_frameBottom = new QComboBox;
	m_frameBottom->addItem(QString::fromUtf8("Automaticky"));
	m_frameBottom->addItem(QString::fromUtf8("Kde končia body steny"));
	m_frameBottom->addItem(QString::fromUtf8("Nekresliť"));
	m_frameBottom->setToolTip(QString::fromUtf8("Automaticky: v exteriéri päta steny na teréne (treba klasifikovaný terén), inak kde končia body steny.\n"
	                                            "Koniec bodov môže byť aj preklad nad oknom alebo krík pred stenou."));
	m_frameEstimated = new QCheckBox(QString::fromUtf8("Kresliť aj odhadnuté časti (prerušovane)"));
	m_frameEstimated->setChecked(true);
	m_frameEstimated->setToolTip(QString::fromUtf8("Časti hrán, pri ktorých v mračne nie sú body (zvod, krík, zákryt). Sú vo vrstve HRANY_ODHAD."));
	auto* btnFrameNext = quiet(new QPushButton(QString::fromUtf8("Nájsť susedné steny")));
	btnFrameNext->setToolTip(QString::fromUtf8("Od označenej steny v zozname nájde ďalšie steny okolo domu a pridá ich do zoznamu"));
	connect(btnFrameNext, &QPushButton::clicked, this, [this]() {
		if (m_frameWalls.empty())
		{
			setInfo(QString::fromUtf8("Najprv klikni aspoň na jednu <b>stenu</b>."));
			return;
		}
		const int row = m_list->currentRow();
		QString note;
		frameAddNeighbours(row >= 0 && size_t(row) < m_frameWalls.size() ? size_t(row) : m_frameWalls.size() - 1, note);
		frameChanged(note);
	});
	connect(m_frameAuto, &QToolButton::toggled, this, [this](bool) {
		if (currentTool() == T_FRAME && m_frameWalls.empty() && m_info->isVisible())
			setInfo(frameHint());
	});
	m_framePanel = new QWidget;
	{
		auto* fv = new QVBoxLayout(m_framePanel);
		fv->setContentsMargins(0, 0, 0, 0);
		fv->setSpacing(4);
		fv->addWidget(frameRow);
		fv->addWidget(btnFrameNext);
		auto* bottomRow = new QHBoxLayout;
		bottomRow->addWidget(label("Spodok stien:"));
		bottomRow->addWidget(m_frameBottom, 1);
		fv->addLayout(bottomRow);
		fv->addWidget(m_frameEstimated);
	}

	// ---- deviation panel
	m_devPanel = pair(m_refFit, "Rovinnosť", "Odchýlky od roviny vyrovnanej metódou najmenších štvorcov", m_refLevel, "Vodorovná / zvislá",
	                  "Podlaha / strop: odchýlky od vodorovnej roviny v priemernej výške.\n"
	                  "Stena: odchýlky od zvislej roviny (smer steny z vyrovnania).");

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
	m_openAuto = win::toggle(QString::fromUtf8("Auto"), QString::fromUtf8("Klik na stenu nájde a nakreslí dvere a okná sám"));
	m_openHalf = win::toggle(QString::fromUtf8("Poloauto"), QString::fromUtf8("Klik na stenu otvorí okno len s touto stenou. Nájdené otvory sú v ňom už nakreslené,\n"
	                                                                          "chýbajúce pridáš klikom do otvoru a všetky sa dajú upraviť ťahaním rohov."));
	m_openManual = win::toggle(QString::fromUtf8("Manuál"), QString::fromUtf8("Klik na stenu otvorí okno len s touto stenou, bez nájdených otvorov.\n"
	                                                                          "Každý otvor označíš klikom a upravíš ťahaním rohov."));
	m_openAuto->setChecked(true);
	{
		auto* g = new QButtonGroup(this);
		for (QToolButton* b : {m_openAuto, m_openHalf, m_openManual})
			g->addButton(b);
	}
	m_openEdit = quiet(new QPushButton(QString::fromUtf8("Upraviť otvory v okne…")));
	m_openEdit->setToolTip(QString::fromUtf8("Otvorí okno poslednej steny s jej otvormi (aj po režime Auto): pridať, zmazať, posunúť rohy.\n"
	                                         "V režime Poloauto a Manuál stačí na stenu znova kliknúť."));
	m_openEdit->setEnabled(false);
	connect(m_openEdit, &QPushButton::clicked, this, [this]() {
		// the last clicked wall, otherwise the last one with openings
		int known = -1;
		for (size_t i = 0; i < m_openWalls.size(); ++i)
			if (openingsAlive(i) && (!m_lastPlane.ok || m_openWalls[i].wall.members == m_lastPlane.members))
				known = int(i);
		if (!m_lastPlane.ok && known >= 0)
			m_lastPlane = m_openWalls[size_t(known)].wall;
		if (!m_lastPlane.ok)
			return;
		showPreview(0, &m_lastPlane);
		refreshPlaneList();
		openOpeningWindow(known, QString());
	});
	m_openPanel = new QWidget;
	{
		auto* ov = new QVBoxLayout(m_openPanel);
		ov->setContentsMargins(0, 0, 0, 0);
		ov->setSpacing(4);
		auto* modes = new QHBoxLayout;
		modes->setSpacing(4);
		for (QToolButton* b : {m_openAuto, m_openHalf, m_openManual})
			modes->addWidget(b, 1);
		ov->addLayout(modes);
		ov->addWidget(rowBox({label("Min. rozmer otvoru:"), m_openMin}));
		ov->addWidget(m_openEdit);
	}
	for (QToolButton* b : {m_openHalf, m_openManual, m_openAuto})
		connect(b, &QToolButton::toggled, this, [this](bool on) {
			if (on && currentTool() == T_OPEN && m_openMin)
				setInfo(openingHint());
		});

	// ---- floor plan panel
	m_planCut = spin(0.3, 3.0, 1.0, 2, 0.1, " m", "Výška vodorovného rezu nad kliknutou podlahou");
	m_planGap = spin(0.1, 3.0, 0.3, 2, 0.05, " m", "Dlhšia medzera v stene (dvere, prechod) stenu v pôdoryse preruší");
	m_planPanel = new QWidget;
	{
		auto* pf = new QFormLayout(m_planPanel);
		pf->setContentsMargins(0, 0, 0, 0);
		pf->addRow("Rez nad podlahou:", m_planCut);
		pf->addRow("Prerušiť pri medzere nad:", m_planGap);
	}

	// ---- section panel
	m_secSlab = spin(1, 100, 5, 0, 1, " cm", "Polovičná hrúbka rezu (body do tejto vzdialenosti od roviny rezu)");
	m_sectionPanel = new QWidget;
	{
		auto* sf = new QFormLayout(m_sectionPanel);
		sf->setContentsMargins(0, 0, 0, 0);
		m_secMode = new QComboBox;
		m_secMode->addItem(QString::fromUtf8("Box – len medzi kliknutými bodmi"));
		m_secMode->addItem(QString::fromUtf8("Rovina – cez celé mračno (nekonečná)"));
		m_secMode->setToolTip(QString::fromUtf8("Box: rez siaha len od 1. po 2. kliknutý bod (+ 30 cm).\n"
		                                        "Rovina: zvislá rovina cez oba body pokračuje na obe strany cez celé mračno."));
		sf->addRow("Rozsah:", m_secMode);
		sf->addRow("Hrúbka rezu ±:", m_secSlab);
	}

	// ---- spot heights panel
	m_spotGrid = spin(0.5, 100, 5, 1, 0.5, " m", "Rozostup mriežky kót");
	m_spotRadius = spin(0.05, 2, 0.3, 2, 0.05, " m", "Výška kóty = medián výšok terénu v tomto okruhu");
	m_spotFromGround = new QCheckBox("Výška z terénu (medián okolo bodu)");
	m_spotFromGround->setToolTip("Inak sa použije presne kliknutý bod");
	m_spotFromGround->setChecked(true);
	m_spotDecimals = new QSpinBox;
	m_spotDecimals->setRange(0, 3);
	m_spotDecimals->setValue(2);
	m_spotPanel = new QWidget;
	{
		auto* kf = new QFormLayout(m_spotPanel);
		kf->setContentsMargins(0, 0, 0, 0);
		kf->addRow("Mriežka po:", m_spotGrid);
		kf->addRow(m_spotFromGround);
		fSection->addRow("Okruh kóty:", m_spotRadius);
		fSection->addRow("Desatinné miesta:", m_spotDecimals);
	}

	// ---- overhead wire panel
	m_wireRadius = spin(0.02, 0.5, 0.08, 2, 0.01, " m", QString::fromUtf8("Body vodiča sú najviac takto ďaleko od preloženej reťazovky"));
	m_wireGap = spin(1, 60, 12, 1, 1, " m", QString::fromUtf8("Úsek bez bodov vodiča, ktorý sa ešte premostí"));
	m_wireClear = new QCheckBox(QString::fromUtf8("Zmerať výšku nad terénom / vozovkou"));
	m_wireClear->setChecked(true);
	fWire->addRow(QString::fromUtf8("Vodič, tolerancia:"), m_wireRadius);
	fWire->addRow(QString::fromUtf8("Vodič, premostiť do:"), m_wireGap);
	fWire->addRow(m_wireClear);
	// ---- sign boards panel
	m_signMinInt = spin(0, 65535, 0, 0, 10, "", QString::fromUtf8("Body reflexnej fólie majú aspoň takúto intenzitu (0 = automaticky z okolia kliku; pre hľadanie v celom mračne 0 = 60 % maxima)"));
	m_signMinArea = spin(0.02, 20, 0.15, 2, 0.05, QString::fromUtf8(" m²"), QString::fromUtf8("Menšie reflexné plochy (odrazky, ŠPZ) sa pri hľadaní v celom mračne vynechajú"));
	fWire->addRow(QString::fromUtf8("Značky, min. intenzita:"), m_signMinInt);
	fWire->addRow(QString::fromUtf8("Značky, min. plocha:"), m_signMinArea);

	// ---- display
	m_cursorOn = new QCheckBox("3D kurzor prichytený na mračno");
	m_cursorOn->setChecked(true);
	m_hoverOn = new QCheckBox("Zvýrazniť plochu pod kurzorom");
	m_hoverOn->setChecked(true);
	m_joinDist = spin(0.05, 5, 0.5, 2, 0.1, " m", "Konce hrán sa predĺžia / skrátia do spoločného rohu, ak sú od neho najviac takto ďaleko");
	fView->addRow(m_cursorOn);
	fView->addRow(m_hoverOn);
	fPlanes->addRow("Max. dosah roviny:", m_range);
	m_precisionRow = rowBox({label("Bod patrí rovine do:"), m_dist, label("a"), m_angle});

	m_cursorLine1 = hint(" ");
	m_cursorLine2 = hint(" ");
	for (QLabel* l : {m_cursorLine1, m_cursorLine2})
	{
		l->setWordWrap(false);
		l->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed); // never widens the panel
		l->setFixedHeight(QFontMetrics(l->font()).lineSpacing() + 2);
	}

	// ---- results of the session
	m_results = new QListWidget;
	m_results->setFixedHeight(110);
	m_results->setToolTip("Všetko, čo tento nástroj vytvoril. Označ a „Odstrániť“ – zmaže sa aj z DB.");
	auto* btnDelRes = quiet(new QPushButton("Odstrániť"));
	btnDelRes->setToolTip("Odstrániť označený výsledok (hranu, útvar, líniu…)");
	auto* btnJoin = quiet(new QPushButton("Spojiť rohy do"));
	btnJoin->setToolTip("Predĺži / skráti susedné hrany do spoločných rohov a spojí ich do súvislých polylínií\n"
	                    "(nový objekt; pôvodné hrany sa skryjú, odstránenie výsledku ich vráti)");
	auto* btnDxf = quiet(new QPushButton("Export DXF…"));
	btnDxf->setToolTip("Hrany, útvary, línie a kóty do DXF s vrstvami, 3D alebo 2D pôdorys, s čistou topológiou");
	connect(btnJoin, &QPushButton::clicked, this, &EdgeTool::joinCorners);
	connect(btnDxf, &QPushButton::clicked, this, &EdgeTool::exportDxf);
	connect(btnDelRes, &QPushButton::clicked, this, [this]() {
		const int row = m_results->currentRow();
		if (row >= 0 && size_t(row) < m_edges.size())
		{
			removeResult(size_t(row), size_t(row) + 1 == m_edges.size());
			setInfo("Výsledok odstránený.");
		}
	});

	m_btnFragments = quiet(new QPushButton(QString::fromUtf8("Spojiť zlomky…")));
	m_btnFragments->setToolTip(QString::fromUtf8("Všetky línie (vrstva LINIE): kusy, ktorých konce na seba nadväzujú cez medzeru (rovnaký smer,\n"
	                                             "malé bočné posunutie – napr. obrubník prerušený autom), sa spoja do jednej polylínie.\n"
	                                             "Pôvodné kusy sa skryjú; Backspace spojenie vráti."));
	connect(m_btnFragments, &QPushButton::clicked, this, &EdgeTool::joinFragments);

	// ==== the window, from top to bottom
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	auto* head = win::head(
	    windowTitle(), [this]() { openSettings(); }, QString::fromUtf8("Profil zákazky, terén, 3D kurzor, podrobnosti výpočtu. Bežne ich netreba meniť."),
	    [this]() { stop(true); }, QString::fromUtf8("Ukončí nástroj. Hotové výsledky ostanú, rozpracované sa zahodí."));
	m_title = head->findChild<QLabel*>();
	v->addWidget(head);
	v->addWidget(m_modeRow);
	v->addWidget(m_toolRow);
	v->addWidget(win::line());

	// ---- the choices of the tool
	v->addWidget(m_edgePanel);
	v->addWidget(m_framePanel);
	v->addWidget(m_planPanel);
	v->addWidget(m_roomPanel);
	v->addWidget(m_openPanel);
	v->addWidget(m_devPanel);
	v->addWidget(m_tracePanel);
	v->addWidget(m_sectionPanel);
	v->addWidget(m_spotPanel);
	v->addWidget(m_pipePanel);
	v->addWidget(m_shapePanel);
	v->addWidget(m_precisionRow);
	v->addWidget(m_terrainOn);

	// ---- what to do now
	m_info = new win::InfoBox;
	m_info->setAlignment(Qt::AlignTop | Qt::AlignLeft);
	// the buttons must not jump under the cursor when the text gets a line longer
	m_info->setMinimumHeight(3 * m_info->fontMetrics().lineSpacing() + 14);
	v->addWidget(m_info);
	v->addWidget(m_groundInfo);
	v->addWidget(m_selPanel);

	// ---- the actions
	v->addWidget(win::line());
	{
		auto* a = new QHBoxLayout;
		m_btnMain = win::primary(QString());
		m_btnMain->setMinimumHeight(27);
		m_btnUndo = new QPushButton(QString::fromUtf8("Späť (⌫)"));
		m_btnUndo->setToolTip(QString::fromUtf8("Vráti posledný krok; keď nie je nič rozpracované, odstráni posledný výsledok (Backspace)"));
		m_btnDrop = new QPushButton(QString::fromUtf8("Zahodiť (Esc)"));
		m_btnDrop->setToolTip(QString::fromUtf8("Zabudne vybrané roviny / rozpracovanú líniu a začne od začiatku. Hotové výsledky ostanú."));
		a->addWidget(m_btnUndo);
		a->addWidget(m_btnDrop);
		m_btnPause = new QPushButton(QString::fromUtf8("Pauza (medzerník)"));
		m_btnPause->setToolTip(QString::fromUtf8("Kliky do mračna nič nevyberajú – dá sa voľne otáčať a dvojklikom meniť stred otáčania."));
		a->addWidget(m_btnPause);
		a->addStretch(0); // without the main action the others stay at the left
		v->addWidget(m_btnMain);
		v->addLayout(a);
		for (QPushButton* q : {m_btnMain, m_btnUndo, m_btnDrop, m_btnPause})
			quiet(q);
		connect(m_btnMain, &QPushButton::clicked, this, &EdgeTool::mainAction);
		connect(m_btnUndo, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Backspace); });
		connect(m_btnDrop, &QPushButton::clicked, this, [this]() { onShortcut(Qt::Key_Escape); });
		connect(m_btnPause, &QPushButton::clicked, this, [this]() { setPaused(!m_paused); });
	}

	// ---- what the tool has made
	{
		auto* body = new QWidget;
		auto* rv = new QVBoxLayout(body);
		rv->setContentsMargins(0, 0, 0, 0);
		rv->setSpacing(4);
		rv->addWidget(m_results);
		auto* r1 = new QHBoxLayout;
		r1->addWidget(btnDelRes);
		r1->addStretch();
		r1->addWidget(m_btnFragments);
		r1->addWidget(btnDxf);
		rv->addLayout(r1);
		m_joinRow = new QWidget;
		m_joinRow->setLayout(rowOf({btnJoin, m_joinDist}));
		rv->addWidget(m_joinRow);
		m_resultSec = new win::Section(QString::fromUtf8("Výsledky"), body, "qSlamVector/open_results", false, [this]() { fitPanel(); });
		v->addWidget(m_resultSec);
	}
	v->addWidget(m_cursorLine1);
	v->addWidget(m_cursorLine2);
	m_content->setMinimumWidth(win::kWidth);
	m_scroll = win::wrap(this, m_content);

	// ---- signals
	connect(m_tools, QOverload<QAbstractButton*>::of(&QButtonGroup::buttonClicked), this, [this](QAbstractButton*) {
		if (m_family == F_PLANES)
			(exterior() ? m_toolExt : m_toolInt) = currentTool();
		onToolChanged();
	});
	connect(m_modeExt, &QToolButton::toggled, this, [this](bool) { fillTools(exterior() ? m_toolExt : m_toolInt); });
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
		m_cornerNew->setEnabled(!m_modeTraced->isChecked());
		if (m_shapePanel)
			updatePanels();
		fitPanel();
	};
	connect(m_modeTraced, &QToolButton::toggled, this, updateMode);
	connect(m_modeTraced, &QToolButton::toggled, this, [this](bool) {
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
		m_btnNextObj->setVisible(on);
		refreshPlaneList();
	});
	connect(m_btnNextObj, &QPushButton::clicked, this, &EdgeTool::nextObject);
	connect(btnRemove, &QPushButton::clicked, this, &EdgeTool::removeSelectedItem);
	connect(m_list, &QListWidget::currentRowChanged, this, [this](int row) {
		highlightPreview(row);
		refresh();
	});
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
	auto traceUi = [this]() {
		m_trAutoBox->setVisible(m_trAuto->isChecked());
		const int what = traceWhat();
		m_trChannels->setEnabled(what == 0);
		m_trPresetRow->setVisible(what == 4);
		m_trVecRow->setVisible(what == 5);
		m_trPickRow->setVisible(what != 4 && what != 5);
		m_trPaint->setVisible(what == 0 || what == 2);
		if (QWidget* l = static_cast<QFormLayout*>(m_trOutBox->layout())->labelForField(m_trPaint))
			l->setVisible(what == 0 || what == 2);
		m_trDash->setEnabled(what == 0 || what == 2);
		static const char* info[] = {
		    "2 kliky na línii: v oboch bodoch sa nájde roh plôch, pruh farby alebo prechod intenzity a ten sa sleduje.",
		    "Sleduje sa roh dvoch plôch (podľa tvaru): päta / vrch obrubníka, päta steny, hrana schodu. Intenzita sa ignoruje.",
		    "Sleduje sa stred pruhu farby (intenzity) – plná aj prerušovaná čiara; výsledok os a / alebo obrys.",
		    "Sleduje sa ostrý prechod intenzity alebo farby na rovnej ploche (asfalt / dlažba, okraj trávnika).",
		    "Uložený profil sa nájde v reze pri 2. kliku (stačí hrubo, do 30 cm) a sleduje sa so všetkými svojimi líniami.",
		    "Profil z editora sa napasuje pri 2. kliku (do 30 cm, aj otočený) a sleduje sa; premenlivé rozmery (výška obrubníka pri vjazde) sa menia v povolenom rozsahu."};
		m_trWhatInfo->setText(QString::fromUtf8(info[std::clamp(what, 0, 5)]));
		fitPanel();
	};
	connect(m_trWhat, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [traceUi](int) { traceUi(); });
	// switching Auto / Ručne keeps the line: it goes on in the other mode
	connect(m_trAuto, &QToolButton::toggled, this, [this, traceUi](bool) {
		traceUi();
		if (!m_processing || !traceMode())
			return;
		if (m_tr.stage >= 2)
			traceInfo(traceAuto() ? QString("<b>Auto</b> – línia pokračuje: klik za koniec = dosledovať tým smerom.")
			                      : QString("<b>Ručne</b> – línia pokračuje: klik = vrchol pri bližšom konci."));
		else
		{
			m_tr.stage = 0;
			traceShow();
			setInfo(traceAuto() ? QString("Klikni <b>prvý bod</b> na línii.") : QString("Klikaj <b>vrcholy</b> línie (Backspace = odobrať posledný, Enter = hotovo)."));
		}
	});
	connect(m_trPickSection, &QToolButton::toggled, this, [this, traceUi](bool) {
		traceUi();
		if (m_processing && traceMode() && m_tr.stage == 1)
		{
			m_tr.stage = 0;
			traceShow();
			setInfo("Klikni <b>prvý bod</b> na línii.");
		}
	});
	connect(m_trForce, &QPushButton::clicked, this, &EdgeTool::traceForce);

	addOverriddenShortcut(Qt::Key_Escape);
	addOverriddenShortcut(Qt::Key_Return);
	addOverriddenShortcut(Qt::Key_Enter);
	addOverriddenShortcut(Qt::Key_Backspace);
	addOverriddenShortcut(Qt::Key_Delete);
	// Delete while the focus is in the panel (the list of planes): only our item is removed
	auto* del = new QShortcut(QKeySequence(Qt::Key_Delete), this);
	del->setContext(Qt::WidgetWithChildrenShortcut);
	connect(del, &QShortcut::activated, this, [this]() { onShortcut(Qt::Key_Delete); });
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &EdgeTool::onShortcut);

	m_cursorTimer = new QTimer(this);
	m_cursorTimer->setSingleShot(true);
	m_cursorTimer->setInterval(15);
	connect(m_cursorTimer, &QTimer::timeout, this, &EdgeTool::updateCursor);
	m_keyCatch = new slamkit::KeyCatcher(this);
	m_clickTimer = new QTimer(this);
	m_clickTimer->setSingleShot(true);
	m_clickTimer->setInterval(110); // a second press within this time = double click (CloudCompare: pivot)
	connect(m_clickTimer, &QTimer::timeout, this, &EdgeTool::onClickTimer);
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

	// a long name (of a saved profile) must not make the window wider
	for (QComboBox* c : {m_trWhat, m_trPreset, m_trVec, m_trShape, m_secMode, m_pipeShape, m_beamSize, m_frameBottom})
	{
		c->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
		c->setMinimumContentsLength(12);
		c->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
	}
	// the keyboard belongs to the tool (space = pause)
	for (QCheckBox* c : {m_split, m_keepFirst, m_showPlanes, m_mergeAuto, m_cornerNew, m_clickOrder, m_frameEstimated, m_roomCeiling, m_spotFromGround,
	                     m_terrainOn, m_pipeArms, m_pipeWires, m_beamTwo})
		c->setFocusPolicy(Qt::NoFocus);
	m_defaults = win::snapshot(m_settingsDlg, false);
	loadSettings();
	updateMode();
	traceUi();
	m_btnNextObj->setVisible(m_objManual->isChecked());
	updatePanels();
}

EdgeTool::~EdgeTool()
{
	blockAppDelete(false);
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
	if (pc != m_cloud)
	{
		m_trSrc.reset();
		m_trSrcKey.clear();
	}
	m_room = edgecore::Room{};
	m_roomActive = false;
	m_roomResultIds.clear();
	m_lastPlane = edgecore::Plane{};
	m_openWalls.clear();
	m_secStage = 0;
	m_spotHolder = 0;
	m_resultName.clear();
	if (index != m_index)
	{
		m_seg[0] = edgecore::Segmentation{};
		m_seg[1] = edgecore::Segmentation{};
		m_regionNormal[0].clear();
		m_regionNormal[1].clear();
		m_wallSceneValid = false;
	}
	m_frameWalls.clear();
	m_frameLast.clear();
	m_frameCounter = 0;
	m_cloud = pc;
	if (m_profile)
	{
		m_profile->setCurrentIndex(slamkit::jobProfile(pc));
		if (slamkit::profileChangedFor("qSlamNormals/EdgeTool", pc))
			(slamkit::jobProfile(pc) == slamkit::PROFILE_INTERIOR ? m_modeInt : m_modeExt)->setChecked(true);
	}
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
	// planes are segmented once per cloud (the line / pipe tools do not need them)
	if ((m_family == F_PLANES || m_family == F_DEV) && !ensureSegmentation())
		return false;
	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	connect(em, &ccGLWindowSignalEmitter::mouseMoved, this, &EdgeTool::onMouseMoved);
	connect(em, &ccGLWindowSignalEmitter::leftButtonClicked, this, &EdgeTool::onLeftPress);
	connect(em, &ccGLWindowSignalEmitter::buttonReleased, this, &EdgeTool::onButtonReleased);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | ccGLWindowInterface::INTERACT_SIG_MOUSE_MOVED |
	                                    ccGLWindowInterface::INTERACT_SIG_LB_CLICKED | ccGLWindowInterface::INTERACT_SIG_BUTTON_RELEASED);
	for (ccPolyline* pl : m_cursor)
		m_associatedWin->addToOwnDB(pl);
	// CloudCompare's point picking is not used (slow on big clouds): see onLeftPress
	m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
	m_pressed = m_pressMoved = m_skipRelease = false;
	fillGroundFields();
	fillTraceFields();
	presetFill();
	refreshResults();
	if (slamclip::active() || slamclip::shapesActive())
		slamclip::apply(m_app); // clouds loaded since the clip was set
	onToolChanged();
	blockAppDelete(true);
	const bool ok = ccOverlayDialog::start();
	m_paused = false;
	// the keys work also after a click into the panel or the DB tree, but not in another window (settings, section)
	m_keyCatch->setCondition([this]() {
		const QWidget* w = QApplication::activeWindow();
		return w == this || !qobject_cast<const QDialog*>(w);
	});
	m_keyCatch->engage({int(Qt::Key_Space), int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter), int(Qt::Key_Backspace), int(Qt::Key_Delete)},
	                   [this](int k) {
		                   if (k == Qt::Key_Space)
			                   setPaused(!m_paused);
		                   else
			                   onShortcut(k);
	                   });
	fitPanel();
	return ok;
}

void EdgeTool::setPaused(bool paused)
{
	if (paused && !m_paused)
		m_infoBeforePause = m_infoHtml;
	m_paused = paused;
	if (paused)
	{
		m_cursorTimer->stop();
		m_hoverTimer->stop();
		m_clickTimer->stop();
		setHoverRegion(-1);
		hideCursor(false);
	}
	slamkit::pauseMessage(m_associatedWin, paused);
	m_btnPause->setText(paused ? QString::fromUtf8("Pokračovať (medzerník)") : QString::fromUtf8("Pauza (medzerník)"));
	if (paused)
		setInfo(QString::fromUtf8("<b>Pauza</b> – kliky do mračna nič nesledujú (otáčaj, posúvaj, dvojklik = stred otáčania). "
		                          "<b>Medzerník</b> = pokračovať."));
	else
		setInfo(m_infoBeforePause); // the trace in progress goes on
}

void EdgeTool::stop(bool accepted)
{
	m_keyCatch->release();
	if (m_paused)
		setPaused(false);
	blockAppDelete(false);
	saveSettings();
	traceDiscard();
	m_settingsDlg->hide();
	m_roomActive = false;
	m_secStage = 0;
	clearPreviews();
	setHoverRegion(-1);
	m_cursorTimer->stop();
	m_hoverTimer->stop();
	m_clickTimer->stop();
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
	return m_tools && m_tools->checkedId() >= 0 ? m_tools->checkedId() : int(T_EDGE);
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
	return currentTool() == T_PIPE || currentTool() == T_POLE || currentTool() == T_BEAM;
}

void EdgeTool::setFamily(int family)
{
	if (family == m_family && m_toolGrid->count() > 0)
		return;
	saveSettings();
	m_family = std::max(0, std::min(int(F_DEV), family));
	static const char* titles[] = {"Roviny a útvary", "Sledovanie línie", "Potrubia a valce", "Odchýlky od roviny"};
	setWindowTitle(QString::fromUtf8(titles[m_family]));
	m_title->setText("<b>" + windowTitle() + "</b>");
	m_settingsDlg->setWindowTitle(QString::fromUtf8("Nastavenia – ") + windowTitle());
	m_modeRow->setVisible(m_family == F_PLANES);
	QSettings st;
	st.beginGroup(kGroup);
	const int last = st.value(QString("tool_family%1").arg(m_family), -1).toInt();
	st.endGroup();
	fillTools(m_family == F_PLANES ? (exterior() ? m_toolExt : m_toolInt) : last);
}

void EdgeTool::fillTools(int preferTool)
{
	struct Item
	{
		int id;
		const char* name;  //!< on the button
		const char* title; //!< the full name
		const char* tip;
	};
	static const Item all[] = {
	    {T_EDGE, "Hrana z 2 rovín", "Hrana z 2 rovín", "Klik na prvú a druhú rovinu → ich priesečník (priamka alebo lomená čiara); v exteriéri aj stena + terén = päta steny"},
	    {T_SHAPE, "Útvar", "Útvar z viacerých rovín", "Bočné roviny jedného alebo viacerých objektov, podľa potreby aj podlaha / terén a strop (inak spodok a vrch tam, kde končia body stien), Enter → uzavreté obrysy / hranoly (aj tvar L, U, T)"},
	    {T_ROOM, "Miestnosť", "Miestnosť jedným klikom", "Klik na podlahu vnútri miestnosti → steny, ktoré ju ohraničujú, sa nájdu samy → obrys (so stropom hranol); steny sa dajú pridať / odobrať"},
	    {T_OPEN, "Otvory", "Otvory v stene", "Klik na stenu → dvere a okná ako obdĺžniky v rovine steny"},
	    {T_PLAN, "Pôdorys", "Pôdorys podlažia jedným klikom", "Klik na podlahu → všetky steny podlažia v reze nad podlahou, spojené v rohoch"},
	    {T_DEV, "Odchýlky", "Odchýlky od roviny", "Klik na stenu / podlahu → farebná mapa odchýlok od roviny + protokol"},
	    {T_TRACE, "Línia", "Sledovanie línie", "Päta / hrana obrubníka, päta steny, schod, značenie… – automaticky alebo ručne klikaním vrcholov"},
	    {T_SECTION, "Rez", "Rez (profil)", "2 kliky = os rezu → okno profilu s meraním a kreslením, uloženie do 3D"},
	    {T_SPOT, "Kóty", "Výškové kóty", "Klik = kóta (bod s výškou); mriežka kót na teréne; export do DXF"},
	    {T_WIRE, "Vodič", "Vzdušné vedenie", "Klik na vodič → 3D reťazovka vodiča, najnižší bod, výška nad terénom"},
	    {T_SIGN, "Značky", "Dopravné značky / tabule", "Klik na tabuľu → obdĺžnik tabule s rozmermi; alebo všetky reflexné tabule v mračne naraz"},
	    {T_PIPE, "Rúra", "Potrubie / rúra", "Klik na rúru, zábradlie → os rúry s priemerom a valce, sleduje sa aj cez kolená"},
	    {T_POLE, "Stĺp", "Stĺp (okrúhly, mrežový, hranatý)", "Klik na stojaci stĺp → okrúhly: valce / kužele po výške (aj stupňovitý); mrežový / hranatý: zrezané ihlany / hranoly; os, sklon"},
	    {T_FRAME, "Kostra budovy", "Kostra budovy", "Označ steny (alebo klikni na jednu a zvyšok sa navrhne), Enter → naraz rohy, vrchné hrany a päta celej budovy; strecha ani podlaha netreba"},
	    {T_BEAM, "Hranol", "Hranol / nosník (vodorovný, šikmý)", "Klik na trám, krokvu, väznicu, oceľový profil alebo mrežový nosník (prepojenie brány) → kváder po celej dĺžke, os, prierez, sklon"}};
	std::vector<int> list;
	switch (m_family)
	{
	case F_PLANES:
		list = exterior() ? std::vector<int>{T_EDGE, T_FRAME, T_SHAPE} : std::vector<int>{T_EDGE, T_FRAME, T_SHAPE, T_ROOM, T_OPEN, T_PLAN};
		break;
	case F_LINES:
		list = {T_TRACE, T_SECTION, T_SPOT, T_WIRE, T_SIGN};
		break;
	case F_PIPES:
		list = {T_POLE, T_BEAM, T_PIPE};
		break;
	default:
		list = {T_DEV};
		break;
	}
	// the buttons of the tools offered now
	const QList<QAbstractButton*> old = m_tools->buttons();
	for (QAbstractButton* b : old)
	{
		m_tools->removeButton(b);
		m_toolGrid->removeWidget(b);
		b->hide();
		b->deleteLater();
	}
	const int columns = list.size() == 5 ? 5 : 3;
	int n = 0;
	for (int id : list)
		for (const Item& it : all)
			if (it.id == id)
			{
				QToolButton* b = slamkit::win::toggle(QString::fromUtf8(it.name), "<b>" + QString::fromUtf8(it.title).toHtmlEscaped() + "</b><br>" + QString::fromUtf8(it.tip).toHtmlEscaped());
				m_tools->addButton(b, id);
				m_toolGrid->addWidget(b, n / columns, n % columns);
				++n;
			}
	QAbstractButton* sel = m_tools->button(preferTool);
	(sel ? sel : m_tools->button(list.front()))->setChecked(true);
	m_toolRow->setVisible(list.size() > 1);
	if (m_family == F_PLANES)
		(exterior() ? m_toolExt : m_toolInt) = currentTool();
	onToolChanged();
}

void EdgeTool::fillGroundFields()
{
	m_groundField->blockSignals(true);
	m_groundField->clear();
	int sel = -1;
	bool cls2 = false;
	//! the field holds class 2 (sampled: at most ~2 M values are read)
	auto hasClass2 = [](ccPointCloud* pc, int idx) {
		CCCoreLib::ScalarField* sf = cccompat::rawPtr(pc->getScalarField(idx));
		const size_t n = sf ? sf->size() : 0, step = n / 2000000 + 1;
		for (size_t i = 0; i < n; i += step)
			if (std::lround(sf->getValue(unsigned(i))) == 2)
				return true;
		return false;
	};
	if (m_cloud)
		for (unsigned i = 0; i < m_cloud->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(std::string(m_cloud->getScalarFieldName(int(i))));
			m_groundField->addItem(name);
			// the standard terrain (Classification = 2, e.g. from SLAM ground / TreeSeg) wins over the
			// older "SN Ground" field when it holds terrain
			if (name.compare("Classification", Qt::CaseInsensitive) == 0 && hasClass2(m_cloud, int(i)))
				sel = m_groundField->count() - 1, cls2 = true;
			else if (name == "SN Ground" && !cls2)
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
		                                                 : "Vyber pole s terénom (Nastavenia → Mračno).");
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
	const int t = currentTool();
	// straight / traced also decides whether the bottom of an outline follows the terrain or only joins its corners
	const bool straightOrTraced = t == T_EDGE || (t == T_SHAPE && exterior());
	m_edgePanel->setVisible(t == T_EDGE || t == T_SHAPE);
	m_straightRow->setVisible(straightOrTraced);
	m_tolRow->setVisible(straightOrTraced);
	m_tolRow->setEnabled(m_modeTraced->isChecked());
	m_splitRow->setVisible(t == T_EDGE);
	m_cornerNew->setVisible(t == T_EDGE);
	m_keepFirst->setText(QString::fromUtf8(t == T_SHAPE ? "Ponechať podlahu a strop pre ďalší útvar" : "Ponechať prvú rovinu pre ďalšiu hranu"));
	m_shapePanel->setVisible(t == T_SHAPE);
	m_roomPanel->setVisible(t == T_ROOM);
	m_openPanel->setVisible(t == T_OPEN);
	m_precisionRow->setVisible(m_family == F_PLANES || m_family == F_DEV);
	m_terrainOn->setVisible(m_family == F_PLANES && exterior());
	m_framePanel->setVisible(t == T_FRAME);
	m_planPanel->setVisible(t == T_PLAN);
	m_devPanel->setVisible(t == T_DEV);
	m_tracePanel->setVisible(t == T_TRACE);
	m_sectionPanel->setVisible(t == T_SECTION);
	m_spotPanel->setVisible(t == T_SPOT);
	m_pipePanel->setVisible(t == T_PIPE || t == T_POLE || t == T_BEAM);
	if (auto* pf = qobject_cast<QFormLayout*>(m_pipePanel->layout()))
	{
		// poles: their shape; beams: the size and 2 clicks
		auto show = [pf](QWidget* w, bool on) {
			w->setVisible(on);
			if (QWidget* l = pf->labelForField(w))
				l->setVisible(on);
		};
		show(m_pipeShape, t == T_POLE);
		show(m_pipeArms, t == T_POLE);
		show(m_pipeWires, t == T_POLE);
		show(m_beamSize, t == T_BEAM);
		show(m_beamDims, t == T_BEAM && m_beamSize->currentIndex() == 1);
		show(m_beamTwo, t == T_BEAM);
	}
	m_beamHasFirst = false;
	m_selPanel->setVisible(t == T_FRAME || t == T_EDGE || t == T_SHAPE || t == T_ROOM || t == T_OPEN || t == T_DEV);
	// the list only where more surfaces are picked; the others have one, named in the text
	const bool list = t == T_FRAME || t == T_SHAPE || t == T_ROOM;
	m_listBox->setVisible(list);
	m_btnRemove->setVisible(list);
	m_selTitle->setText(t == T_FRAME || t == T_ROOM ? QString::fromUtf8("Vybrané steny") : QString::fromUtf8("Vybrané roviny"));
	m_mergeNext->setVisible(t == T_FRAME || t == T_EDGE || t == T_SHAPE || t == T_OPEN || t == T_DEV);
	m_mergeAuto->setVisible(t == T_EDGE || t == T_SHAPE || t == T_DEV); // the others always do it
	m_mergeNext->setChecked(false);
	m_groundInfo->setVisible((m_family == F_PLANES && exterior()) || t == T_SPOT);
	m_btnFragments->setVisible(m_family == F_LINES);
	m_joinRow->setVisible(m_family == F_PLANES);

	// the main action
	QString text, tip;
	switch (t)
	{
	case T_SHAPE:
		text = "Uzavrieť (Enter)", tip = "Zo zoznamu rovín vytvorí uzavreté obrysy / hranoly";
		break;
	case T_FRAME:
		text = "Nakresliť (Enter)", tip = "Zo stien v zozname nakreslí rohy, horné hrany a pätu";
		break;
	case T_ROOM:
		text = "Miestnosť hotová (Enter)", tip = "Ďalší klik na podlahu začne novú miestnosť";
		break;
	case T_TRACE:
		text = "Uložiť líniu (Enter)", tip = "Dokončí sledovanú líniu a uloží ju do DB";
		break;
	case T_DEV:
		text = "Uložiť protokol…", tip = "Odchýlky všetkých zmeraných plôch do textového súboru";
		break;
	case T_SPOT:
		text = "Mriežka kót na celom teréne", tip = "Kóty v pravidelnej mriežke po celom teréne (treba klasifikovaný terén)";
		break;
	case T_SIGN:
		text = "Nájsť všetky značky", tip = "Nájde všetky reflexné tabule v celom mračne naraz (podľa intenzity)";
		break;
	default:
		break; // one or two clicks make the result, nothing to confirm
	}
	m_btnMain->setVisible(!text.isEmpty());
	m_btnMain->setText(text);
	m_btnMain->setToolTip(tip);
	m_btnDrop->setVisible(!(t == T_SPOT || t == T_PIPE || t == T_POLE || t == T_PLAN || t == T_WIRE || t == T_SIGN));
	updateActions();
}

void EdgeTool::updateActions()
{
	if (!m_btnMain)
		return;
	bool on = true;
	switch (currentTool())
	{
	case T_SHAPE:
		on = m_planes.size() >= 3;
		break;
	case T_FRAME:
		on = !m_frameWalls.empty();
		break;
	case T_ROOM:
		on = m_roomActive;
		break;
	case T_TRACE:
		on = m_tr.pts.size() >= 2;
		break;
	case T_DEV:
		on = !m_lastReport.isEmpty();
		break;
	default:
		break;
	}
	m_btnMain->setEnabled(on);
	if (m_openEdit)
	{
		bool any = m_lastPlane.ok;
		for (size_t i = 0; i < m_openWalls.size(); ++i)
			any |= openingsAlive(i);
		m_openEdit->setEnabled(any);
	}
	if (m_resultSec)
		m_resultSec->setTitle(m_edges.empty() ? QString::fromUtf8("Výsledky") : QString::fromUtf8("Výsledky (%1)").arg(m_edges.size()));
}

void EdgeTool::mainAction()
{
	switch (currentTool())
	{
	case T_DEV:
		saveReport();
		break;
	case T_SPOT:
		spotGridRun();
		break;
	case T_SIGN:
		signFindAll();
		break;
	default:
		onShortcut(Qt::Key_Return);
		break;
	}
}

void EdgeTool::fitPanel()
{
	slamkit::win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void EdgeTool::blockAppDelete(bool block)
{
	if (block)
		m_delGuard.engage(m_app ? m_app->getMainWindow() : nullptr);
	else
		m_delGuard.release();
}

void EdgeTool::openSettings()
{
	// only the pages of the tool in use
	const int t = currentTool();
	const bool planes = m_family == F_PLANES || m_family == F_DEV;
	const std::vector<std::pair<int, bool>> pages = {{P_PLANES, planes},
	                                                 {P_TRACE, t == T_TRACE},
	                                                 {P_TRACE_OUT, t == T_TRACE},
	                                                 {P_SPOT, t == T_SPOT},
	                                                 {P_WIRE, t == T_WIRE || t == T_SIGN},
	                                                 {P_PIPE, m_family == F_PIPES},
	                                                 {P_CLOUD, true},
	                                                 {P_VIEW, true}};
	int first = -1;
	for (const auto& p : pages)
	{
		m_settingsDlg->showPage(p.first, p.second);
		if (p.second && first < 0)
			first = p.first;
	}
	m_settingsDlg->selectPage(first);

	// modal: the keys of the tool do not take the digits and the Enter typed here
	const std::function<void()> before = slamkit::win::snapshot(m_settingsDlg, true);
	if (m_settingsDlg->run())
	{
		if (m_cloud && m_profile->currentIndex() != slamkit::jobProfile(m_cloud))
		{
			slamkit::setJobProfile(m_cloud, m_profile->currentIndex());
			(m_profile->currentIndex() == slamkit::PROFILE_INTERIOR ? m_modeInt : m_modeExt)->setChecked(true);
		}
		saveSettings();
	}
	else
		before();
	fitPanel();
}

bool EdgeTool::manualObjects() const
{
	return m_objManual && m_objManual->isChecked();
}

void EdgeTool::setInfo(const QString& text)
{
	m_infoHtml = text;
	m_info->setHtml(text);
	updateActions();
	if (isVisible() && std::max(m_info->minimumHeight(), m_info->heightForWidth(m_info->width())) != m_info->height())
		fitPanel();
}

void EdgeTool::refresh()
{
	updateActions();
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
	QElapsedTimer clock;
	clock.start();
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
	if (slot == 0)
		m_wallSceneValid = false;
	m_regionNormal[slot] = std::move(rn);
	m_app->dispToConsole(tag() + QString::fromUtf8("Rovinné plochy: %1 (%2), %3 s")
	                                  .arg(m_seg[slot].regionCount())
	                                  .arg(QString::fromUtf8(slot ? "sledujú tvar" : "tuhé roviny"))
	                                  .arg(double(clock.elapsed()) / 1000.0, 0, 'f', 1));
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
	const int t = currentTool();
	if (t == T_BEAM && m_beamHasFirst && (key == Qt::Key_Escape || key == Qt::Key_Backspace))
	{
		m_beamHasFirst = false;
		clearPreviews();
		onToolChanged();
		return;
	}
	const bool enter = key == Qt::Key_Return || key == Qt::Key_Enter;
	if (t == T_TRACE)
	{
		if (key == Qt::Key_Escape)
		{
			traceDiscard();
			setInfo(m_trManual->isChecked() ? QString("Zahodené. Klikaj <b>vrcholy</b> línie.") : QString("Zahodené. Klikni <b>prvý bod</b> na línii."));
		}
		else if (enter)
			traceFinish();
		else if (key == Qt::Key_Backspace && !traceUndo())
			undoLast();
		return;
	}
	if (t == T_SECTION)
	{
		if (key == Qt::Key_Escape)
		{
			m_secStage = 0;
			clearPreviews();
			setInfo("Klikni <b>začiatok</b> osi rezu.");
			refresh();
		}
		else if (key == Qt::Key_Backspace)
			undoLast();
		return;
	}
	if (t == T_SPOT || t == T_PIPE || t == T_POLE || t == T_PLAN || t == T_WIRE || t == T_SIGN)
	{
		if (key == Qt::Key_Backspace)
			undoLast();
		return;
	}
	if (t == T_ROOM)
	{
		if (key == Qt::Key_Escape || enter)
		{
			m_roomActive = false;
			m_roomResultIds.clear();
			m_roomWalls.clear();
			clearPreviews();
			refreshPlaneList();
			setInfo(enter ? QString("Miestnosť hotová. Klikni na <b>podlahu</b> ďalšej miestnosti.") : QString("Klikni na <b>podlahu</b> vnútri miestnosti."));
			refresh();
		}
		else if (key == Qt::Key_Delete)
			removeSelectedItem();
		else if (key == Qt::Key_Backspace)
		{
			m_roomActive = false;
			m_roomResultIds.clear();
			m_roomWalls.clear();
			clearPreviews();
			refreshPlaneList();
			undoLast();
		}
		return;
	}
	if (t == T_FRAME)
	{
		if (enter)
			frameFinish();
		else if (key == Qt::Key_Escape)
			frameReset();
		else if (key == Qt::Key_Delete)
			frameRemoveWall(m_list->currentRow());
		else if (key == Qt::Key_Backspace && !m_frameWalls.empty())
			frameRemoveWall(int(m_frameWalls.size()) - 1);
		else if (key == Qt::Key_Backspace)
		{
			// the wireframe goes, its walls come back: one can be taken out or added and drawn again
			const bool frameLast = !m_resultKind.empty() && m_resultKind.back() == 13;
			undoLast();
			if (frameLast && !m_frameLast.empty())
			{
				m_frameWalls.swap(m_frameLast);
				m_frameLast.clear();
				frameChanged(QString::fromUtf8("Kostra odstránená, jej steny sú späť v zozname."));
			}
		}
		return;
	}
	if (key == Qt::Key_Escape)
		resetPicks(false);
	else if (t == T_SHAPE && enter)
		closeShape();
	else if (t == T_SHAPE && key == Qt::Key_Backspace && !m_planes.empty())
		removeLastShapePlane();
	else if (key == Qt::Key_Delete)
		removeSelectedItem();
	else if (key == Qt::Key_Backspace)
		undoLast();
}

bool EdgeTool::mergeRequested() const
{
	return (QApplication::keyboardModifiers() & Qt::ShiftModifier) || (m_mergeNext && m_mergeNext->isChecked());
}

edgecore::Plane EdgeTool::withCoplanarParts(edgecore::Plane P)
{
	if (!P.ok || P.terrain || !ensureSegmentation())
		return P;
	const edgecore::Segmentation& seg = m_seg[segSlot()];
	const std::vector<int32_t> regs = edgecore::coplanarRegions(*m_index, seg, P);
	for (int32_t r : regs)
	{
		const uint32_t j = seg.members[seg.offsets[size_t(r)]];
		const float* X = m_index->xyz() + 3 * size_t(j);
		const edgecore::Plane Q = edgecore::planeFromRegion(*m_index, seg, r, X, 0.f);
		if (Q.ok)
			P = edgecore::mergePlanes(*m_index, P, Q);
	}
	return P;
}

void EdgeTool::removeSelectedItem()
{
	const int t = currentTool();
	const int row = m_list->currentRow();
	if (t == T_SHAPE)
		removeSelectedShapePlane();
	else if (t == T_ROOM)
		roomRemoveWall(row);
	else if (t == T_FRAME)
		frameRemoveWall(row);
	else if (t == T_EDGE)
		resetPicks(false);
	else
	{
		m_lastPlane = edgecore::Plane{};
		clearPreviews();
		refreshPlaneList();
		refresh();
	}
}

void EdgeTool::onItemPicked(ccHObject* entity, unsigned, int, int, const CCVector3& P, const CCVector3d&)
{
	// not connected any more (fast picking through the depth buffer), kept for CloudCompare's picking
	if (!entity || !m_index)
		return;
	if (entity != m_cloud && entity != m_hover && std::find(m_preview.begin(), m_preview.end(), entity) == m_preview.end())
		return;
	const float click[3] = {P.x, P.y, P.z};
	handleClick(click);
}

void EdgeTool::onLeftPress(int x, int y)
{
	if (m_clickTimer->isActive())
	{
		// second press soon after a click: a double click (CloudCompare moves the pivot there)
		m_clickTimer->stop();
		m_skipRelease = true;
	}
	else
		m_skipRelease = false;
	m_pressed = true;
	m_pressMoved = false;
	m_pressX = x, m_pressY = y;
	m_pressTime = QDateTime::currentMSecsSinceEpoch();
}

void EdgeTool::onButtonReleased()
{
	const bool click = m_pressed && !m_pressMoved && !m_skipRelease && QDateTime::currentMSecsSinceEpoch() - m_pressTime < 300;
	m_pressed = false;
	m_skipRelease = false;
	if (click)
		m_clickTimer->start();
}

void EdgeTool::onClickTimer()
{
	if (!m_associatedWin || !m_index || !m_cloud || m_paused)
		return;
	// the visible point under the cursor (also through the clip). 1) the point found under the
	// resting cursor - exactly what is highlighted - when the click is where the cursor rested;
	// 2) the depth buffer at the click and around it (after a press CloudCompare may redraw a
	// thinned-out frame, so a single pixel can be empty)
	const double dpr = m_associatedWin->getDevicePixelRatio();
	auto nearCloud = [this](const float q[3]) {
		const float* S = m_index->xyz() + 3 * size_t(m_index->nearest(q));
		return (S[0] - q[0]) * (S[0] - q[0]) + (S[1] - q[1]) * (S[1] - q[1]) + (S[2] - q[2]) * (S[2] - q[2]) <= 0.15 * 0.15;
	};
	float click[3] = {0, 0, 0};
	bool found = false;
	CCVector3d D;
	// the last cursor point must still be under the click with the current view (zoom by the wheel
	// does not move the mouse)
	if (m_lastHitValid)
	{
		ccGLCameraParameters cam;
		m_associatedWin->getGLCameraParameters(cam);
		CCVector3d s;
		const double px = m_pressX * dpr, py = m_associatedWin->glHeight() - m_pressY * dpr;
		if (!cam.project(CCVector3d(m_lastHit[0], m_lastHit[1], m_lastHit[2]), s) || std::hypot(s.x - px, s.y - py) > 4 * dpr)
			m_lastHitValid = false;
	}
	if (m_lastHitValid && std::abs(m_pressX - m_lastHitX) + std::abs(m_pressY - m_lastHitY) <= 2)
	{
		click[0] = m_lastHit[0], click[1] = m_lastHit[1], click[2] = m_lastHit[2];
		found = true;
	}
	if (!found)
	{
		CCVector3d Dp;
		if (slamkit::depthPick(m_associatedWin, m_pressX, m_pressY, Dp, [&](const CCVector3d& d) {
			    const float q[3] = {float(d.x), float(d.y), float(d.z)};
			    return nearCloud(q);
		    }))
		{
			click[0] = float(Dp.x), click[1] = float(Dp.y), click[2] = float(Dp.z);
			found = true;
		}
	}
	if (!found && m_lastHitValid && std::abs(m_pressX - m_lastHitX) + std::abs(m_pressY - m_lastHitY) <= 8)
	{
		click[0] = m_lastHit[0], click[1] = m_lastHit[1], click[2] = m_lastHit[2];
		found = true;
	}
	if (!found)
	{
		m_app->dispToConsole(tag() + QString("Klik %1, %2 (mierka obrazovky %3): v hĺbke obrazu nie je bod mračna").arg(m_pressX).arg(m_pressY).arg(dpr));
		setInfo("Na kliknutom mieste nie je žiadny bod tohto mračna.");
		return;
	}
	D = CCVector3d(click[0], click[1], click[2]);
	// lines: the exact point of the full cloud nearest to the clicked surface
	if (currentTool() == T_TRACE)
		if (edgecore::PointSource* src = traceSource())
		{
			std::vector<edgecore::TracePt> near3;
			src->query({D.x, D.y, D.z}, 0.03, near3);
			double best = 1e9;
			for (const auto& q : near3)
			{
				const double d = (q.x - D.x) * (q.x - D.x) + (q.y - D.y) * (q.y - D.y) + (q.z - D.z) * (q.z - D.z);
				if (d < best)
					best = d, click[0] = q.x, click[1] = q.y, click[2] = q.z;
			}
		}
	handleClick(click);
}

void EdgeTool::handleClick(const float clickIn[3])
{
	float click[3] = {clickIn[0], clickIn[1], clickIn[2]};
	if (const int mode = slamclip::pendingPick()) // asked for in the toolbar "Orez výšky"
	{
		const double gz = m_cloud->toGlobal3d(CCVector3d(click[0], click[1], click[2])).z;
		slamclip::setFromClick(mode, gz);
		setInfo(QString("Orez nastavený (%1 m). Pokračuj v nástroji.").arg(gz, 0, 'f', 2));
		refresh();
		return;
	}
	const int t = currentTool();

	switch (t)
	{
	case T_TRACE:
		traceClick(click);
		return;
	case T_PIPE:
		makePipe(click);
		return;
	case T_POLE:
		makePole(click);
		return;
	case T_BEAM:
		makeBeam(click);
		return;
	case T_PLAN:
		makeFloorPlan(click);
		return;
	case T_SECTION:
		sectionClick(click);
		return;
	case T_SPOT:
		spotClick(click);
		return;
	case T_WIRE:
		wireClick(click);
		return;
	case T_SIGN:
		signClick(click);
		return;
	case T_FRAME:
		frameClick(click);
		return;
	default:
		break;
	}
	const bool merge = mergeRequested();
	if (merge && m_mergeNext->isChecked())
		m_mergeNext->setChecked(false); // one click only

	edgecore::Plane pl;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	bool ok = true;
	if ((t == T_EDGE || t == T_SHAPE) && terrainActive() && m_index->isGround(m_index->nearest(click)))
		pl = edgecore::terrainPick(*m_index, click);
	else
		ok = pickPlane(click, pl);
	QApplication::restoreOverrideCursor();
	if (!ok)
		return;

	if (t == T_ROOM)
	{
		// a floor = a new room; a wall = added to the room being edited
		if (!m_roomActive || (pl.ok && pl.n[2] > kHorizontalNz))
		{
			makeRoom(click);
			return;
		}
		if (!pl.ok || std::fabs(pl.n[2]) > 0.3)
		{
			setInfo("Klikni na <b>stenu</b> (zvislú plochu), ktorá sa má pridať, alebo na <b>podlahu</b> ďalšej miestnosti.");
			return;
		}
		roomAddWall(std::move(pl));
		return;
	}

	if (!pl.ok)
	{
		if (t == T_SHAPE)
			updateShapeInfo(QString("<font color='#c03030'>%1</font>").arg(errorSk(pl.error)));
		else
			setInfo(errorSk(pl.error));
		return;
	}
	// a wall split by a door / column into several surfaces is one plane
	if (!pl.terrain && (t == T_OPEN || m_mergeAuto->isChecked()))
	{
		QApplication::setOverrideCursor(Qt::WaitCursor);
		pl = withCoplanarParts(std::move(pl));
		QApplication::restoreOverrideCursor();
	}

	// Shift + click: the surface is added to the selected plane
	if (merge && !pl.terrain)
	{
		if (t == T_SHAPE && !m_planes.empty())
		{
			int row = m_list->currentRow();
			if (row < 0 || size_t(row) >= m_planes.size())
				row = int(m_planes.size()) - 1;
			if (!m_planes[size_t(row)].plane.terrain)
			{
				m_planes[size_t(row)].plane = edgecore::mergePlanes(*m_index, m_planes[size_t(row)].plane, pl);
				rebuildShapePreviews();
				refreshPlaneList();
				m_list->setCurrentRow(row);
				updateShapeInfo(QString("Plocha pridaná k rovine č. %1 (%2 častí).").arg(row + 1).arg(m_planes[size_t(row)].plane.parts));
				refresh();
				return;
			}
		}
		if (t == T_EDGE && m_step == 1 && !m_A.terrain)
		{
			m_A = edgecore::mergePlanes(*m_index, m_A, pl);
			if (!traced() && ensureSegmentation())
				m_regionsA.push_back(edgecore::regionAt(*m_index, m_seg[0], click));
			showPreview(0, &m_A);
			refreshPlaneList();
			setInfo(QString("Rovina A: %1 častí, %2 bodov, RMS %3 mm.<br>Klikni na bod <b>druhej</b> roviny (Shift + klik = pridať ďalšiu časť).")
			            .arg(m_A.parts)
			            .arg(m_A.members.size())
			            .arg(m_A.rms * 1000.0, 0, 'f', 1));
			refresh();
			return;
		}
		if ((t == T_OPEN || t == T_DEV) && m_lastPlane.ok)
		{
			// the previous result of this wall is replaced (openings in the window: only when it is confirmed)
			if (!(t == T_OPEN && openingMode() != 0) && !m_edges.empty() && m_resultKind.back() == (t == T_OPEN ? 5 : 3))
				removeResult(m_edges.size() - 1, true);
			pl = edgecore::mergePlanes(*m_index, m_lastPlane, pl);
		}
	}

	if (t == T_SHAPE)
	{
		addShapePlane(std::move(pl));
		return;
	}
	if (t == T_DEV)
	{
		m_lastPlane = pl;
		clearPreviews();
		showPreview(0, &m_lastPlane);
		refreshPlaneList();
		makeDeviation(pl);
		return;
	}
	if (t == T_OPEN)
	{
		const bool same = merge && m_lastPlane.ok;
		const edgecore::Plane before = m_lastPlane;
		m_lastPlane = pl;
		refreshPlaneList();
		if (same) // the openings stay with the wall and its new piece
			for (WallOpenings& w : m_openWalls)
				if (w.wall.members == before.members)
					w.wall = pl;
		makeOpenings(pl, click, same);
		return;
	}

	const QString planeTxt = pl.terrain ? QString("terén")
	                                    : QString("%1 bodov, RMS %2 mm%3")
	                                          .arg(pl.members.size())
	                                          .arg(pl.rms * 1000.0, 0, 'f', 1)
	                                          .arg(pl.parts > 1 ? QString(", %1 častí").arg(pl.parts) : QString());
	if (m_step == 0)
	{
		m_A = std::move(pl);
		m_regionsA.clear();
		if (!m_A.terrain && !traced() && ensureSegmentation())
			m_regionsA.push_back(edgecore::regionAt(*m_index, m_seg[0], click));
		showPreview(0, &m_A);
		showPreview(1, nullptr);
		m_step = 1;
		refreshPlaneList();
		setInfo(m_A.terrain ? QString("Terén.<br>Klikni na <b>stenu</b> – hrana bude päta steny na teréne.")
		                    : QString("Rovina A: %1.<br>Klikni na bod <b>druhej</b> roviny (alebo na terén). Shift + klik = pridať ďalšiu časť k A.").arg(planeTxt));
		refresh();
		return;
	}
	showPreview(1, &pl);
	auto nextEdge = [this]() {
		if (m_keepFirst->isChecked())
			resetPicks(true);
		else
		{
			m_step = 0;
			m_A = edgecore::Plane{};
			clearPreviews(); // the planes of a finished edge are not highlighted any more
			refreshPlaneList();
		}
		refresh();
	};
	if (m_cornerNew->isChecked() && !traced() && !m_A.terrain && !pl.terrain && addWallCorner(click))
	{
		nextEdge();
		return;
	}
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
	nextEdge();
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
	m_lastPlane = edgecore::Plane{};
	m_roomActive = false;
	m_roomWalls.clear();
	m_roomResultIds.clear();
	m_frameWalls.clear();
	m_secStage = 0;
	traceDiscard();
	clearPreviews();
	setHoverRegion(-1);
	refreshPlaneList();
	QString msg3d;
	switch (currentTool())
	{
	case T_SHAPE:
		updateShapeInfo();
		msg3d = "Útvar: klikaj steny (podlaha a strop nepovinne), Enter = uzavrieť";
		break;
	case T_FRAME:
		setInfo(frameHint());
		msg3d = QString::fromUtf8("Kostra budovy: klikni na stenu, Enter = nakresliť");
		break;
	case T_ROOM:
		setInfo("Klikni na <b>podlahu</b> vnútri miestnosti.");
		msg3d = "Miestnosť: klikni na podlahu vnútri miestnosti";
		break;
	case T_OPEN:
		setInfo(openingHint());
		msg3d = "Otvory: klikni na stenu";
		break;
	case T_PLAN:
		setInfo("Klikni na <b>podlahu</b> podlažia.");
		msg3d = "Pôdorys: klikni na podlahu";
		break;
	case T_DEV:
		setInfo("Klikni na stenu, podlahu alebo strop – vznikne mapa odchýlok od roviny.");
		msg3d = "Odchýlky: klikni na plochu";
		break;
	case T_TRACE:
		setInfo(m_trManual->isChecked() ? QString("Klikaj <b>vrcholy</b> línie (Backspace = odobrať posledný, Enter = hotovo).")
		                                : QString("Klikni <b>prvý bod</b> na línii%1.").arg(tracePickSection() ? " (hrubo, okno rezu sa otvorí po druhom kliku)" : " (napr. päta obrubníka)"));
		msg3d = m_trManual->isChecked() ? "Línia: klikaj vrcholy, Enter = hotovo" : "Línia: klikni 2 body na línii, ďalej sa sleduje sama";
		break;
	case T_SECTION:
		setInfo("Klikni <b>začiatok</b> osi rezu.");
		msg3d = "Rez: klikni začiatok a koniec osi rezu";
		break;
	case T_SPOT:
		setInfo("Klikni bod – vznikne výšková kóta.");
		msg3d = "Kóty: klikaj body";
		break;
	case T_WIRE:
		setInfo(QString::fromUtf8("Klikni na <b>vodič</b> vzdušného vedenia."));
		msg3d = QString::fromUtf8("Vedenie: klikni na vodič");
		break;
	case T_SIGN:
		setInfo(QString::fromUtf8("Klikni na <b>tabuľu</b> značky (alebo <b>Nájsť všetky značky</b>)."));
		msg3d = QString::fromUtf8("Značky: klikni na tabuľu");
		break;
	case T_PIPE:
		setInfo("Klikni na <b>rúru</b>.");
		msg3d = "Potrubie: klikni na rúru";
		break;
	case T_POLE:
		setInfo(QString::fromUtf8("Klikni na <b>stĺp</b> (okrúhly, mrežový alebo hranatý), najlepšie 1–2 m nad zemou."));
		msg3d = QString::fromUtf8("Stĺp: klikni na stĺp");
		break;
	case T_BEAM:
		setInfo(m_beamTwo && m_beamTwo->isChecked() ? QString::fromUtf8("Klikni na <b>začiatok</b> hranola, potom na jeho <b>koniec</b>.")
		                                             : QString::fromUtf8("Klikni na <b>hranol</b> (trám, krokva, väznica, oceľový profil, mrežový nosník) mimo spoja."));
		msg3d = QString::fromUtf8("Hranol: klikni na hranol");
		break;
	default:
		setInfo("Klikni na bod <b>prvej</b> roviny.");
		msg3d = "Hrana: klikni na prvú, potom na druhú rovinu";
		break;
	}
	if (m_associatedWin)
	{
		m_associatedWin->displayNewMessage(msg3d, ccGLWindowInterface::UPPER_CENTER_MESSAGE, false, 3600, ccGLWindowInterface::MANUAL_SEGMENTATION_MESSAGE);
		refresh();
	}
	fitPanel();
	QTimer::singleShot(0, this, [this]() { fitPanel(); }); // once more when the new buttons are laid out
}

void EdgeTool::resetPicks(bool keepFirst)
{
	const int t = currentTool();
	if (t == T_SHAPE)
	{
		m_planes.clear();
		m_currentGroup = 1;
		clearPreviews();
		refreshPlaneList();
		updateShapeInfo();
		refresh();
		return;
	}
	if (t != T_EDGE)
	{
		m_roomActive = false;
		m_roomWalls.clear();
		m_roomResultIds.clear();
		m_lastPlane = edgecore::Plane{};
		m_secStage = 0;
		clearPreviews();
		refreshPlaneList();
		onToolChanged();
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
	refreshPlaneList();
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
	slamclip::applyTo(pc);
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
	slamclip::applyTo(pc);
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
	addResults(std::vector<ccHObject*>(created.begin(), created.end()), newGroup, group);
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
		group = new ccHObject(QString::fromUtf8("SLAM – %1").arg(m_cloud->getName()));
		group->setMetaData("SN_results", true);
		m_groupID = group->getUniqueID();
	}
	return group;
}

void EdgeTool::addResult(ccHObject* obj, bool groupIsNew, ccHObject* group)
{
	addResults({obj}, groupIsNew, group);
}

void EdgeTool::addResults(const std::vector<ccHObject*>& objs, bool groupIsNew, ccHObject* group)
{
	// into the sublayer of its DXF layer ("SLAM – cloud / LINIE – …"), so whole layers can be
	// switched on / off in the DB tree or in the SLAM panel (and the DXF export follows it)
	std::vector<ccHObject*> toAdd;
	auto addOnce = [&toAdd](ccHObject* o) {
		if (std::find(toAdd.begin(), toAdd.end(), o) == toAdd.end())
			toAdd.push_back(o);
	};
	for (ccHObject* obj : objs)
	{
		ccHObject* target = group;
		bool subNew = false;
		if (obj && group && obj->getParent() == group && !obj->getMetaData("SN_sublayer").isValid())
			if (ccHObject* sub = edgeexport::sublayer(group, edgeexport::layerOfTree(obj), subNew))
			{
				group->detachChild(obj);
				sub->addChild(obj);
				target = sub;
			}
		// a new result is always visible: its layer and group switched on (the user may have hidden them)
		for (ccHObject* g = target; g && g != m_app->dbRootObject(); g = g->getParent())
			g->setEnabled(true);
		if (subNew)
			addOnce(target);
		else if (target == group || std::find(toAdd.begin(), toAdd.end(), target) == toAdd.end())
			addOnce(obj);
	}
	if (groupIsNew)
		slamkit::addToDBShown(m_app, group, m_cloud, m_associatedWin, false, true, false, true);
	else
		for (ccHObject* o : toAdd)
			slamkit::addToDBShown(m_app, o, m_cloud, m_associatedWin, false, true, false, true);
}

void EdgeTool::pushResult(std::vector<unsigned> ids, int kind, std::vector<unsigned> hidden)
{
	QString name;
	ccHObject* root = m_app->dbRootObject();
	if (!ids.empty())
		if (ccHObject* o = root ? root->find(ids.front()) : nullptr)
			name = o->getName();
	if (ids.size() > 1)
		name += QString(" (+%1)").arg(ids.size() - 1);
	m_edges.push_back(std::move(ids));
	m_resultKind.push_back(kind);
	m_hiddenBy.push_back(std::move(hidden));
	m_resultName.push_back(name);
	refreshResults();
}

void EdgeTool::refreshResults()
{
	if (!m_results)
		return;
	m_resultName.resize(m_edges.size());
	m_results->clear();
	updateActions();
	for (size_t i = 0; i < m_edges.size(); ++i)
		m_results->addItem(m_resultName[i].isEmpty() ? QString("Výsledok %1").arg(i + 1) : m_resultName[i]);
	if (m_results->count())
	{
		m_results->setCurrentRow(m_results->count() - 1);
		m_results->scrollToBottom();
	}
}

void EdgeTool::removeResult(size_t index, bool decrement)
{
	if (index >= m_edges.size())
		return;
	ccHObject* root = m_app->dbRootObject();
	for (unsigned id : m_edges[index])
		if (ccHObject* o = root ? root->find(id) : nullptr)
			m_app->removeFromDB(o, true);
	for (unsigned id : m_hiddenBy[index])
		if (ccHObject* o = root ? root->find(id) : nullptr)
			o->setEnabled(true);
	const int kind = m_resultKind[index];
	if (m_edges[index] == m_roomResultIds)
		m_roomResultIds.clear();
	m_edges.erase(m_edges.begin() + std::ptrdiff_t(index));
	m_resultKind.erase(m_resultKind.begin() + std::ptrdiff_t(index));
	m_hiddenBy.erase(m_hiddenBy.begin() + std::ptrdiff_t(index));
	if (index < m_resultName.size())
		m_resultName.erase(m_resultName.begin() + std::ptrdiff_t(index));
	if (decrement)
	{
		switch (kind)
		{
		case 0:
			--m_counter;
			break;
		case 1:
		case 4:
			--m_shapeCounter;
			break;
		case 3:
			--m_devCounter;
			break;
		case 5:
			--m_openCounter;
			break;
		case 6:
			--m_lineCounter;
			break;
		case 7:
			--m_pipeCounter;
			break;
		case 8:
			--m_planCounter;
			break;
		case 9:
			--m_secCounter;
			break;
		case 10:
			--m_spotCounter;
			break;
		case 11:
			--m_wireCounter;
			break;
		case 12:
			--m_signCounter;
			break;
		case 13:
			--m_frameCounter;
			break;
		default:
			break;
		}
	}
	refreshResults();
	m_app->updateUI();
	refresh();
}

void EdgeTool::undoLast()
{
	if (m_edges.empty())
	{
		setInfo("Nie je čo vrátiť.");
		return;
	}
	const int kind = m_resultKind.back();
	removeResult(m_edges.size() - 1, true);
	const QString what = kind == 6               ? "Posledná línia odstránená."
	                     : kind == 7             ? "Posledné potrubie odstránené."
	                     : kind == 1 || kind == 4 ? "Posledný útvar odstránený."
	                     : kind == 5            ? "Posledné otvory odstránené."
	                     : kind == 2            ? "Spojenie rohov zrušené."
	                     : kind == 3            ? "Posledná mapa odchýlok odstránená."
	                     : kind == 8            ? "Posledný pôdorys odstránený."
	                     : kind == 9            ? "Posledný rez odstránený."
	                     : kind == 10           ? "Posledná kóta odstránená."
	                     : kind == 11           ? QString::fromUtf8("Posledný vodič odstránený.")
	                     : kind == 12           ? QString::fromUtf8("Posledné značky odstránené.")
	                     : kind == 13           ? QString::fromUtf8("Posledná kostra odstránená.")
	                                            : "Posledná hrana odstránená.";
	if (shapeMode())
		updateShapeInfo(what);
	else if (edgeMode())
		setInfo(QString("%1 Klikni na bod %2 roviny.").arg(what, m_step == 0 ? "prvej" : "druhej"));
	else
		setInfo(what);
}

namespace
{
QString roomErrorSk(const std::string& e)
{
	if (e == "click on the floor")
		return "Klikni na podlahu (vodorovnú plochu s normálou hore).";
	if (e == "too few walls")
		return "Okolo kliknutého miesta sa nenašli aspoň 3 steny.";
	if (e == "outline crosses itself")
		return "Steny sa nepodarilo poskladať do obrysu (kríži sa).";
	if (e == "neighbouring sides parallel")
		return "Dve susedné steny sú rovnobežné – chýba medzi nimi stena.";
	return QString::fromStdString(e);
}
} // namespace

static edgecore::RoomParams EdgeToolRoomParams(double minWall, bool ceiling)
{
	edgecore::RoomParams rp;
	rp.minWallLength = minWall;
	rp.ceiling = ceiling;
	return rp;
}

void EdgeTool::makeRoom(const float click[3])
{
	if (!ensureSegmentation())
		return;
	const edgecore::RoomParams rp = EdgeToolRoomParams(m_minWall->value(), m_roomCeiling->isChecked());
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::Room R = edgecore::roomFromClick(*m_index, m_seg[segSlot()], click, rp);
	QApplication::restoreOverrideCursor();
	m_roomResultIds.clear(); // a new room: the previous one stays as it is
	for (int d = 0; d < 3; ++d)
		m_roomClick[d] = click[d];
	if (!R.floor.ok)
	{
		m_roomActive = false;
		m_roomWalls.clear();
		clearPreviews();
		refreshPlaneList();
		setInfo(QString("<font color='#c03030'>%1</font>").arg(roomErrorSk(R.error.empty() ? "click on the floor" : R.error)));
		refresh();
		return;
	}
	m_room = R;
	m_roomWalls = R.walls;
	m_roomActive = true;
	roomEmit(R);
}

void EdgeTool::roomAddWall(edgecore::Plane&& wall)
{
	// a piece of a wall that is already in the list is merged into it
	for (edgecore::Plane& W : m_roomWalls)
	{
		const double c = std::fabs(W.n[0] * wall.n[0] + W.n[1] * wall.n[1] + W.n[2] * wall.n[2]);
		const double off = std::fabs((wall.c[0] - W.c[0]) * W.n[0] + (wall.c[1] - W.c[1]) * W.n[1] + (wall.c[2] - W.c[2]) * W.n[2]);
		if (c > std::cos(3.0 * kPi / 180.0) && off < 0.05)
		{
			W = edgecore::mergePlanes(*m_index, W, wall);
			roomRecompute();
			return;
		}
	}
	m_roomWalls.push_back(std::move(wall));
	roomRecompute();
}

void EdgeTool::roomRemoveWall(int index)
{
	if (!m_roomActive || index < 0 || size_t(index) >= m_roomWalls.size())
		return;
	m_roomWalls.erase(m_roomWalls.begin() + index);
	roomRecompute();
}

void EdgeTool::roomRecompute()
{
	const edgecore::RoomParams rp = EdgeToolRoomParams(m_minWall->value(), m_roomCeiling->isChecked());
	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::Room R = edgecore::roomFromWalls(*m_index, m_room.floor, m_room.ceiling, m_roomWalls, m_roomClick, rp);
	QApplication::restoreOverrideCursor();
	R.candidates = m_room.candidates;
	m_room = R;
	roomEmit(R);
}

void EdgeTool::roomEmit(const edgecore::Room& R)
{
	// an edited room replaces its previous result
	if (!m_roomResultIds.empty())
		for (size_t i = 0; i < m_edges.size(); ++i)
			if (m_edges[i] == m_roomResultIds)
			{
				removeResult(i, i + 1 == m_edges.size());
				break;
			}
	m_roomResultIds.clear();
	// previews: walls in list order, then the floor
	clearPreviews();
	for (size_t i = 0; i < m_roomWalls.size(); ++i)
		showPreview(int(i), &m_roomWalls[i]);
	showPreview(int(m_roomWalls.size()), &R.floor);
	refreshPlaneList();

	size_t used = 0;
	for (const edgecore::Plane& W : m_roomWalls)
		for (const edgecore::Plane& U : R.walls)
			if (std::fabs(W.c[0] - U.c[0]) + std::fabs(W.c[1] - U.c[1]) + std::fabs(W.c[2] - U.c[2]) < 1e-6)
			{
				++used;
				break;
			}
	const QString diag = QString("Steny: %1 v zozname, %2 tvorí obrys%3.")
	                         .arg(m_roomWalls.size())
	                         .arg(used)
	                         .arg(R.openRays > 0.02 ? QString(", %1 % smerov z miesta kliknutia nemá stenu (otvor alebo chýbajúca stena)").arg(R.openRays * 100.0, 0, 'f', 0)
	                                                : QString());
	if (!R.ok)
	{
		setInfo(QString("<font color='#c03030'>%1</font><br>%2<br>Klikni v 3D na chýbajúce steny (pridajú sa), nesprávne odober v zozname (Delete).")
		            .arg(roomErrorSk(R.error), diag));
		refresh();
		return;
	}
	QString summary;
	if (emitShape(R.shape, R.floor, R.ceiling.ok ? &R.ceiling : nullptr, "Miestnosť", summary))
	{
		m_resultKind.back() = 4;
		m_roomResultIds = m_edges.back();
		m_app->dispToConsole(tag() + summary + QString(" (%1 stien)").arg(R.walls.size()));
		setInfo(summary + "<br>" + diag + "<br>Klik na stenu = pridať, Delete = odobrať označenú, <b>Enter</b> = hotovo, klik na podlahu = ďalšia miestnosť.");
	}
	refresh();
}

namespace
{
std::vector<unsigned> intensityGreys(const std::vector<float>& vals);
}

int EdgeTool::openingMode() const
{
	return m_openHalf && m_openHalf->isChecked() ? 1 : m_openManual && m_openManual->isChecked() ? 2 : 0;
}

QString EdgeTool::openingHint() const
{
	return openingMode() == 0 ? QString::fromUtf8("Klikni na <b>stenu</b> s otvormi (dvere, okná).")
	                          : QString::fromUtf8("Klikni na <b>stenu</b> s otvormi. Otvorí sa okno len s touto stenou a otvory v ňom označíš klikom.");
}

bool EdgeTool::openingsAlive(size_t i) const
{
	return std::find(m_edges.begin(), m_edges.end(), m_openWalls[i].ids) != m_edges.end();
}

int EdgeTool::openingsAt(const float click[3], const double n[3])
{
	for (size_t i = m_openWalls.size(); i-- > 0;)
		if (!openingsAlive(i))
			m_openWalls.erase(m_openWalls.begin() + std::ptrdiff_t(i));
	for (size_t i = m_openWalls.size(); i-- > 0;)
	{
		const edgecore::Plane& w = m_openWalls[i].wall;
		edgecore::WallImage img;
		double u, v, d;
		if (w.n[0] * n[0] + w.n[1] * n[1] + w.n[2] * n[2] < 0.98 || !img.setFrame(*m_index, w))
			continue;
		img.toWall(click, u, v, d);
		if (std::fabs(d) < 0.05 && u > img.u0() - 0.05 && u < img.u1() + 0.05 && v > img.v0() - 0.05 && v < img.v1() + 0.05)
			return int(i);
	}
	return -1;
}

void EdgeTool::makeOpenings(const edgecore::Plane& wall, const float click[3], bool sameWall)
{
	clearPreviews();
	showPreview(0, &wall);
	const int mode = openingMode();
	const int known = mode != 0 || sameWall ? openingsAt(click, wall.n) : -1;
	if (mode != 0)
	{
		// the window after the click is finished, as with the section
		refresh();
		QTimer::singleShot(0, this, [this, known]() {
			if (m_lastPlane.ok && currentTool() == T_OPEN)
				openOpeningWindow(known, QString());
		});
		return;
	}
	edgecore::OpeningParams op;
	op.minWidth = op.minHeight = m_openMin->value();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::Openings O = edgecore::findOpenings(*m_index, wall, op);
	edgecore::WallImage img;
	if (O.ok && !O.list.empty() && img.setFrame(*m_index, wall))
	{
		// a single stray point must not move a side: on the edges of the wall in the full cloud
		wallPoints(img, nullptr, nullptr);
		for (edgecore::Opening& o : O.list)
		{
			img.fromCorners(o);
			img.snapAll(o, 0.10);
			img.finish(o);
		}
	}
	QApplication::restoreOverrideCursor();
	if (!O.ok)
	{
		setInfo(QString("<font color='#c03030'>%1</font>").arg(O.error == "not a wall" ? QString("Klikni na stenu (zvislú plochu).") : errorSk(O.error)));
		refresh();
		return;
	}
	const QString diag = QString("Stena: %1 bodov%2. Diery v stene: %3 – zamietnuté: %4 malé, %5 pri okraji steny, %6 tvar, %7 tieň predmetu pred stenou.")
	                         .arg(wall.members.size())
	                         .arg(wall.parts > 1 ? QString(" (%1 častí)").arg(wall.parts) : QString())
	                         .arg(O.holes)
	                         .arg(O.rejSmall)
	                         .arg(O.rejBorder)
	                         .arg(O.rejShape)
	                         .arg(O.rejShadow);
	m_app->dispToConsole(tag() + "Otvory: " + diag);
	if (O.list.empty())
	{
		setInfo(QString::fromUtf8("V tejto stene sa nenašli žiadne otvory. Označiť sa dajú ručne: <b>Upraviť otvory v okne…</b><br>%1<br>"
		                          "Ak chýba kus steny (za stĺpom, za dverami), pridaj ho: Shift + klik.")
		            .arg(diag));
		refresh();
		return;
	}
	emitOpenings(wall, O.list, -1, diag);
}

void EdgeTool::wallPoints(edgecore::WallImage& img, std::vector<ProfileView::Pt>* front, std::vector<ProfileView::Pt>* around) const
{
	// all points of the cloud at the wall, not only one per 2 cm; drawn one per few millimetres
	const double kSide = 0.3, kDepth = 0.6;
	const double a0 = img.u0() - kSide, a1 = img.u1() + kSide, b0 = img.v0() - kSide, b1 = img.v1() + kSide;
	double px = 0.004;
	while ((a1 - a0) / px * ((b1 - b0) / px) > 1.0e7)
		px *= 1.5;
	const size_t pw = size_t((a1 - a0) / px) + 1, ph = size_t((b1 - b0) / px) + 1;
	std::vector<uint8_t> used(pw * ph, 0); // 1 the wall, 2 beside it
	std::vector<std::array<float, 2>> on;
	std::vector<float> tone;
	const bool rgb = m_cloud->hasColors();
	int sfi = -1;
	if (!rgb)
		for (unsigned i = 0; i < m_cloud->getNumberOfScalarFields() && sfi < 0; ++i)
			if (QString::fromStdString(std::string(m_cloud->getScalarFieldName(int(i)))).contains("intens", Qt::CaseInsensitive))
				sfi = int(i);
	const ccScalarField* sf = sfi >= 0 ? static_cast<const ccScalarField*>(cccompat::rawPtr(m_cloud->getScalarField(sfi))) : nullptr;
	const bool clipOn = slamclip::active();
	const double clipLo = (clipOn && slamclip::state().useBottom) ? m_cloud->toLocal3d(CCVector3d(0, 0, slamclip::state().bottom)).z : -1e300;
	const double clipHi = (clipOn && slamclip::state().useTop) ? m_cloud->toLocal3d(CCVector3d(0, 0, slamclip::state().top)).z : 1e300;
	const float* X = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	const size_t n = m_cloud->size();
	for (size_t i = 0; i < n; ++i)
	{
		double u, v, d;
		img.toWall(X + 3 * i, u, v, d);
		if (std::fabs(d) > kDepth || u < a0 || u > a1 || v < b0 || v > b1 || X[3 * i + 2] < clipLo || X[3 * i + 2] > clipHi ||
		    slamclip::hiddenByShape(m_cloud, unsigned(i)))
			continue;
		uint8_t& seen = used[size_t((v - b0) / px) * pw + size_t((u - a0) / px)];
		if (std::fabs(d) <= img.tolerance())
		{
			on.push_back({float(u), float(v)});
			if (!front || (seen & 1))
				continue;
			seen |= 1;
			unsigned c = 0xC8C8C8u;
			if (rgb)
			{
				const ccColor::Rgba& q = m_cloud->getPointColor(unsigned(i));
				c = (unsigned(q.r) << 16) | (unsigned(q.g) << 8) | unsigned(q.b);
			}
			else if (sf)
				tone.push_back(float(sf->getValue(unsigned(i))));
			front->push_back({float(u), float(v), c});
		}
		else if (around && std::fabs(d) > 2.0 * img.tolerance() && !(seen & 2))
		{
			seen |= 2;
			around->push_back({float(u), float(v), d < 0 ? 0x2A5570u : 0x80522Cu});
		}
	}
	if (sf && front)
	{
		const std::vector<unsigned> grey = intensityGreys(tone);
		for (size_t i = 0; i < front->size(); ++i)
			(*front)[i].rgb = grey[i];
	}
	img.setPoints(std::move(on));
}

void EdgeTool::openOpeningWindow(int known, const QString& diag)
{
	if (!m_cloud || !m_index || !m_lastPlane.ok)
		return;
	const edgecore::Plane wall = m_lastPlane;
	edgecore::WallImage img;
	if (!img.setFrame(*m_index, wall))
	{
		m_lastPlane = edgecore::Plane{};
		updateActions();
		setInfo(QString("<font color='#c03030'>%1</font>").arg(wall.members.size() < 30 ? errorSk("few points") : QString("Klikni na stenu (zvislú plochu).")));
		refresh();
		return;
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	std::vector<edgecore::Opening> list;
	bool found = false;
	if (known >= 0 && size_t(known) < m_openWalls.size())
	{
		list = m_openWalls[size_t(known)].list;
		for (edgecore::Opening& o : list)
			img.fromCorners(o);
	}
	else if (openingMode() == 1)
	{
		edgecore::OpeningParams op;
		op.minWidth = op.minHeight = m_openMin->value();
		list = edgecore::findOpenings(*m_index, wall, op).list;
		found = true;
		for (edgecore::Opening& o : list)
			img.fromCorners(o);
	}

	std::vector<ProfileView::Pt> front, around;
	wallPoints(img, &front, &around);
	if (found) // on the edges of the wall in the full cloud
		for (edgecore::Opening& o : list)
			img.snapAll(o, 0.10), img.finish(o);
	QApplication::restoreOverrideCursor();
	const edgecore::Vertex o = img.toCloud(0, 0);
	const double lift = m_cloud->toGlobal3d(CCVector3d(o[0], o[1], o[2])).z;
	if (!editOpenings(m_app->getMainWindow(), img, std::move(front), std::move(around), lift, m_openMin->value(), list))
	{
		setInfo(QString::fromUtf8("Okno zatvorené bez zmeny. Klikni na <b>stenu</b> s otvormi."));
		refresh();
		return;
	}
	emitOpenings(wall, list, known, diag);
}

void EdgeTool::emitOpenings(const edgecore::Plane& wall, const std::vector<edgecore::Opening>& list, int known, const QString& diag)
{
	if (known >= 0 && size_t(known) < m_openWalls.size())
	{
		// changed openings replace the old ones
		const auto it = std::find(m_edges.begin(), m_edges.end(), m_openWalls[size_t(known)].ids);
		if (it != m_edges.end())
			removeResult(size_t(it - m_edges.begin()), true);
		m_openWalls.erase(m_openWalls.begin() + known);
	}
	if (list.empty())
	{
		setInfo(QString::fromUtf8("Na stene nie je označený žiadny otvor. Klikni na <b>stenu</b> s otvormi."));
		refresh();
		return;
	}
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_openCounter;
	auto* holder = new ccHObject(QString("Otvory %1 (%2)").arg(m_openCounter).arg(list.size()));
	const ccColor::Rgba cyan(0, 220, 230, 255);
	QStringList lines;
	int nd = 0, nw = 0;
	for (const edgecore::Opening& o : list)
	{
		const QString name = o.door ? QString("Dvere %1 (%2 × %3 m)").arg(++nd).arg(o.width, 0, 'f', 3).arg(o.height, 0, 'f', 3)
		                            : QString("Okno %1 (%2 × %3 m, parapet %4 m)").arg(++nw).arg(o.width, 0, 'f', 3).arg(o.height, 0, 'f', 3).arg(o.sill, 0, 'f', 3);
		std::vector<edgecore::Vertex> rect(o.corners.begin(), o.corners.end());
		if (ccPolyline* pl = makePolyline(rect, true, name + (o.uncertain ? " ?" : ""), cyan, "OTVORY", *m_cloud))
		{
			pl->setWidth(3);
			holder->addChild(pl);
		}
		lines << name + (o.uncertain ? " – za otvorom nič nevidno, over" : "");
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 5);
	m_openWalls.push_back({wall, list, {holder->getUniqueID()}});
	updateActions();
	for (const QString& l : lines)
		m_app->dispToConsole(tag() + l);
	setInfo(QString::fromUtf8("Otvory: %1 dverí, %2 okien.<br>%3%4").arg(nd).arg(nw).arg(lines.join("<br>"), diag.isEmpty() ? QString() : "<br><small>" + diag + "</small>"));
	m_app->updateUI();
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
	addResult(joined, false, group);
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

QString EdgeTool::planeText(const edgecore::Plane& P, int number, int group) const
{
	if (P.terrain)
		return QString::fromUtf8("%1  ⛰ terén  (%2 b. okolo kliknutia)").arg(number).arg(P.members.size());
	QString kind;
	if (std::fabs(P.n[2]) > kHorizontalNz)
		kind = P.n[2] > 0 ? QString::fromUtf8("↑ podlaha") : QString::fromUtf8("↓ strop");
	else
		kind = group > 0 ? QString::fromUtf8("→ bočná · obj. %1").arg(group) : QString::fromUtf8("→ zvislá");
	const double n = double(P.members.size());
	const QString cnt = n >= 1e6 ? QString("%1 M").arg(n / 1e6, 0, 'f', 2) : (n >= 1e3 ? QString("%1 k").arg(n / 1e3, 0, 'f', 0) : QString::number(int(n)));
	return QString("%1  %2  (%3 b., RMS %4 mm%5)")
	    .arg(number)
	    .arg(kind, cnt)
	    .arg(P.rms * 1000.0, 0, 'f', 1)
	    .arg(P.parts > 1 ? QString(", %1 častí").arg(P.parts) : QString());
}

QString EdgeTool::planeLabel(int i) const
{
	const ShapePlane& SP = m_planes[size_t(i)];
	return planeText(SP.plane, i + 1, manualObjects() ? SP.group : 0);
}

void EdgeTool::refreshPlaneList()
{
	if (!m_list)
		return;
	const int row = m_list->currentRow();
	m_list->blockSignals(true);
	m_list->clear();
	auto add = [this](const QString& text, int colorIndex) {
		QPixmap px(12, 12);
		const ccColor::Rgba& c = paletteColor(colorIndex);
		px.fill(QColor(c.r, c.g, c.b));
		m_list->addItem(new QListWidgetItem(QIcon(px), text));
	};
	switch (currentTool())
	{
	case T_SHAPE:
		for (int i = 0; i < int(m_planes.size()); ++i)
			add(planeLabel(i), i);
		break;
	case T_EDGE:
		if (m_step == 1 && m_A.ok)
			add(QString("A: ") + planeText(m_A, 1, 0), 0);
		break;
	case T_ROOM:
		if (m_roomActive)
		{
			for (int i = 0; i < int(m_roomWalls.size()); ++i)
			{
				const edgecore::Plane& W = m_roomWalls[size_t(i)];
				bool used = false;
				for (const edgecore::Plane& U : m_room.walls)
					used |= std::fabs(W.c[0] - U.c[0]) + std::fabs(W.c[1] - U.c[1]) + std::fabs(W.c[2] - U.c[2]) < 1e-6;
				add(QString("Stena %1%2  (%3 b.%4)")
				        .arg(i + 1)
				        .arg(used || !m_room.ok ? QString() : QString::fromUtf8(" – nepoužitá (za inou stenou)"))
				        .arg(W.members.size())
				        .arg(W.parts > 1 ? QString(", %1 častí").arg(W.parts) : QString()),
				    i);
			}
		}
		break;
	case T_FRAME:
		for (int i = 0; i < int(m_frameWalls.size()); ++i)
		{
			const wallframe::Wall& W = m_frameWalls[size_t(i)].wall;
			add(QString::fromUtf8("Stena %1  (%2 × %3 m, RMS %4 mm%5)")
			        .arg(i + 1)
			        .arg(W.s1 - W.s0, 0, 'f', 1)
			        .arg(W.v1 - W.v0, 0, 'f', 1)
			        .arg(W.rms * 1000.0, 0, 'f', 1)
			        .arg(W.regions.size() > 1 ? QString::fromUtf8(", kusov: %1").arg(W.regions.size()) : QString()),
			    i);
		}
		break;
	case T_OPEN:
	case T_DEV:
		if (m_lastPlane.ok)
			add(planeText(m_lastPlane, 1, 0), 0);
		break;
	default:
		break;
	}
	if (row >= 0 && row < m_list->count())
		m_list->setCurrentRow(row);
	m_list->blockSignals(false);
	if (m_btnNextObj)
		m_btnNextObj->setText(QString("Ďalší objekt (teraz %1)").arg(m_currentGroup));
	updateActions();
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
	if (nh + ns == 0)
		t = "Klikni na <b>steny</b> (bočné roviny) objektu, aspoň 3. Podlaha, terén alebo strop sú nepovinné.";
	else if (ns < 3)
		t = QString("Klikni bočné roviny objektu (ešte aspoň %1).").arg(3 - ns);
	else
		t = QString("Pridaj ďalšie roviny alebo <b>Enter</b> = uzavrieť%1.").arg(nh ? "" : " (aj bez podlahy a stropu)");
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
		// corners hidden by a drain pipe or a shrub: walls that do not touch are still one object when none closes alone
		if (std::none_of(objects.begin(), objects.end(), [](const std::vector<int>& o) { return o.size() >= 3; }))
			objects = {sides};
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
	if (!top && !base)
	{
		// only a ceiling was picked, lower than the walls (they run on above it): it is the top, not the base
		for (const auto& SP : m_planes)
			if (SP.plane.n[2] < -kHorizontalNz && zmax - heightAt(SP.plane) < heightAt(SP.plane) - zmin)
				top = &SP.plane;
	}
	if (!base)
	{
		// no floor below: any horizontal plane closest to the bottom of the object
		double best = 1e300;
		for (const auto& SP : m_planes)
			if (std::fabs(SP.plane.n[2]) > kHorizontalNz && !SP.plane.terrain && &SP.plane != top && std::fabs(heightAt(SP.plane) - zmin) < best)
				best = std::fabs(heightAt(SP.plane) - zmin), base = &SP.plane;
	}
	std::vector<const edgecore::Plane*> sides;
	for (int i : sideIdx)
		sides.push_back(&m_planes[size_t(i)].plane);
	// no floor picked: the outline stands on the terrain beside the walls, or where the points of the walls end
	edgecore::Plane own;
	if (!base)
	{
		if (terrainActive())
			own = edgecore::baseFromSides(*m_index, sides, true);
		if (!own.ok)
			own = edgecore::baseFromSides(*m_index, sides, false);
		if (!own.ok)
		{
			error = "steny nemajú body";
			return false;
		}
		base = &own;
	}
	// no ceiling picked: the corners go up to where the points of the walls end; until then any level above the walls
	const bool ownTop = !top;
	edgecore::Plane above;
	if (ownTop)
	{
		above.ok = true;
		above.n[0] = 0, above.n[1] = 0, above.n[2] = -1;
		above.c[0] = cx, above.c[1] = cy, above.c[2] = std::max(zmax, base->c[2]) + 1.0;
		top = &above;
	}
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
		if (!S.ok && base == &own)
			own = edgecore::baseFromSides(*m_index, sides, false); // the terrain was not picked by hand: a level outline instead
	}
	if (!base->terrain)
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

	if (ownTop)
	{
		edgecore::topFromSides(*m_index, sides, S);
		top = nullptr;
	}
	if (!emitShape(S, *base, top, base->terrain ? "Objekt na teréne" : "Útvar", summary))
		return false;
	if (base == &own)
		summary += base->terrain ? QString::fromUtf8(", spodok na teréne pri stenách")
		                         : QString::fromUtf8(", bez podlahy: spodok tam, kde končia body stien (výška %1 m)").arg(own.c[2], 0, 'f', 2);
	if (ownTop && !S.top.empty())
	{
		double lo = 1e300, hi = -1e300;
		for (const auto& v : S.top)
			lo = std::min(lo, v[2]), hi = std::max(hi, v[2]);
		summary += hi - lo < 0.005 ? QString::fromUtf8(", bez stropu: vrch tam, kde pri rohoch končia body stien (výška %1 m)").arg(hi, 0, 'f', 2)
		                           : QString::fromUtf8(", bez stropu: vrch tam, kde pri rohoch končia body stien (výška %1 až %2 m)").arg(lo, 0, 'f', 2).arg(hi, 0, 'f', 2);
	}
	else if (ownTop)
		summary += QString::fromUtf8(", vrch sa zo stien nedal určiť (klikni aj strop)");
	return true;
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
	const bool hasTop = !S.top.empty();
	if (hasTop && (!top || base->terrain))
	{
		// on the terrain or without a ceiling plane: mean height of the vertical corner edges
		for (size_t i = 0; i < S.corners.size() && i < S.top.size(); ++i)
			height += (S.top[i][2] - S.bottom[size_t(S.corners[i])][2]) / double(S.corners.size());
	}
	else if (top)
		height = std::fabs((top->c[0] - base->c[0]) * base->n[0] + (top->c[1] - base->c[1]) * base->n[1] + (top->c[2] - base->c[2]) * base->n[2]);
	auto* shape = new ccHObject(hasTop ? QString("%1 %2 (%3 m, výška %4 m)").arg(kindName).arg(m_shapeCounter).arg(lens).arg(height, 0, 'f', 3)
	                                : QString("%1 %2 (%3 m)").arg(kindName).arg(m_shapeCounter).arg(lens));
	const ccColor::Rgba col(255, 60, 200, 255);
	if (ccPolyline* b = makePolyline(S.bottom, true, base->terrain ? "Obrys dole (na teréne)" : "Obrys dole", col, "OBRYS_DOLE", *m_cloud))
		shape->addChild(b);
	if (hasTop)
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
	              .arg(hasTop ? QString(", výška %1 m").arg(height, 0, 'f', 3) : QString());
	return true;
}

// =====================================================================================
// 3D cursor

void EdgeTool::onMouseMoved(int x, int y, Qt::MouseButtons buttons)
{
	if (m_pressed && (buttons & Qt::LeftButton) && std::abs(x - m_pressX) + std::abs(y - m_pressY) > 3)
		m_pressMoved = true; // rotating the view, not a click
	if (buttons == Qt::NoButton)
	{
		m_mouseX = x; // also used to pick through the clip
		m_mouseY = y;
	}
	if (m_paused || (!m_cursorOn->isChecked() && !m_hoverOn->isChecked()))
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
		m_lastHitValid = false;
		hideCursor();
		m_pendingHover = -1;
		m_hoverTimer->start();
		return;
	}
	const float q[3] = {float(P.x), float(P.y), float(P.z)};
	const uint32_t j = m_index->nearest(q);
	const float* S = m_index->xyz() + 3 * size_t(j);
	const double dx = S[0] - P.x, dy = S[1] - P.y, dz = S[2] - P.z;
	m_lastHitValid = dx * dx + dy * dy + dz * dz <= 0.15 * 0.15;
	if (m_lastHitValid)
	{
		m_lastHit[0] = q[0], m_lastHit[1] = q[1], m_lastHit[2] = q[2];
		m_lastHitX = m_mouseX, m_lastHitY = m_mouseY;
	}
	if (!m_lastHitValid) // nothing of this cloud under the cursor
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
	m_pipeShape->setCurrentIndex(std::clamp(st.value("poleShape", 0).toInt(), 0, 3));
	m_beamSize->setCurrentIndex(std::clamp(st.value("beamSize", 0).toInt(), 0, 1));
	m_beamW->setValue(st.value("beamW", m_beamW->value()).toDouble());
	m_beamH->setValue(st.value("beamH", m_beamH->value()).toDouble());
	m_beamTwo->setChecked(st.value("beamTwo", false).toBool());
	m_pipeArms->setChecked(st.value("pipeArms", true).toBool());
	m_pipeWires->setChecked(st.value("pipeWires", false).toBool());
	m_trForceLen->setValue(st.value("trForce", m_trForceLen->value()).toDouble());
	(st.value("trManual", false).toBool() ? m_trManual : m_trAuto)->setChecked(true);
	(st.value("trSection", false).toBool() ? m_trPickSection : m_trPickCloud)->setChecked(true);
	m_trChannels->setCurrentIndex(std::max(0, m_trChannels->findData(st.value("trChannelsAuto", 0).toInt())));
	fillVecProfiles(st.value("trVec").toString());
	m_trWhat->setCurrentIndex(std::clamp(st.value("trWhat", 0).toInt(), 0, 5));
	m_trSharp->setChecked(st.value("trSharp", true).toBool());
	m_secMode->setCurrentIndex(std::clamp(st.value("secMode", 0).toInt(), 0, 1));
	m_trVMode->setCurrentIndex(std::clamp(st.value("trVMode", 0).toInt(), 0, 2));
	m_trUp->setValue(st.value("trUp", 10.0).toDouble());
	m_trDown->setValue(st.value("trDown", 10.0).toDouble());
	m_trDir->setCurrentIndex(st.value("trBoth", false).toBool() ? 1 : 0);
	m_trShape->setCurrentIndex(st.value("trArcs", false).toBool() ? 1 : 0);
	m_trJoinOn->setChecked(st.value("trJoin", true).toBool());
	m_trDash->setChecked(st.value("trDash", true).toBool());
	m_trDashGap->setValue(st.value("trDashGap", 15.0).toDouble());
	m_trDashGap->setEnabled(m_trDash->isChecked());
	m_trPaint->setCurrentIndex(std::clamp(st.value("trPaint", 0).toInt(), 0, 2));
	m_trJoinTol->setValue(st.value("trJoinTol", m_trJoinTol->value()).toDouble());
	m_trJoinTol->setEnabled(m_trJoinOn->isChecked());
	m_mergeAuto->setChecked(st.value("mergeAuto", false).toBool());
	m_planCut->setValue(st.value("planCut", m_planCut->value()).toDouble());
	m_planGap->setValue(st.value("planGap", m_planGap->value()).toDouble());
	m_secSlab->setValue(st.value("secSlab", m_secSlab->value()).toDouble());
	m_spotGrid->setValue(st.value("spotGrid", m_spotGrid->value()).toDouble());
	m_spotRadius->setValue(st.value("spotRadius", m_spotRadius->value()).toDouble());
	m_spotFromGround->setChecked(st.value("spotGround", true).toBool());
	m_spotDecimals->setValue(st.value("spotDec", m_spotDecimals->value()).toInt());
	fillTools(exterior() ? m_toolExt : m_toolInt);
	(st.value("frameAuto", false).toBool() ? m_frameAuto : m_frameManual)->setChecked(true);
	m_frameBottom->setCurrentIndex(std::clamp(st.value("frameBottom", 0).toInt(), 0, 2));
	m_frameEstimated->setChecked(st.value("frameEstimated", true).toBool());
	m_cornerNew->setChecked(st.value("cornerNew", false).toBool());
	m_minWall->setValue(st.value("minWall", m_minWall->value()).toDouble());
	m_roomCeiling->setChecked(st.value("roomCeiling", true).toBool());
	m_openMin->setValue(st.value("openMin", m_openMin->value()).toDouble());
	{
		const int om = st.value("openMode", 0).toInt();
		(om == 1 ? m_openHalf : om == 2 ? m_openManual : m_openAuto)->setChecked(true);
	}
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
	st.setValue("poleShape", m_pipeShape->currentIndex());
	st.setValue("beamSize", m_beamSize->currentIndex());
	st.setValue("beamW", m_beamW->value());
	st.setValue("beamH", m_beamH->value());
	st.setValue("beamTwo", m_beamTwo->isChecked());
	st.setValue("pipeArms", m_pipeArms->isChecked());
	st.setValue("pipeWires", m_pipeWires->isChecked());
	st.setValue("trForce", m_trForceLen->value());
	st.setValue("trManual", m_trManual->isChecked());
	st.setValue("trSection", m_trPickSection->isChecked());
	st.setValue("trChannelsAuto", m_trChannels->currentData().toInt());
	st.setValue("trWhat", m_trWhat->currentIndex());
	st.setValue("trSharp", m_trSharp->isChecked());
	st.setValue("trVec", m_trVec->currentText());
	st.setValue("secMode", m_secMode->currentIndex());
	st.setValue("trVMode", m_trVMode->currentIndex());
	st.setValue("trUp", m_trUp->value());
	st.setValue("trDown", m_trDown->value());
	st.setValue("trBoth", m_trDir->currentIndex() == 1);
	st.setValue("trArcs", m_trShape->currentIndex() == 1);
	st.setValue("trJoin", m_trJoinOn->isChecked());
	st.setValue("trDash", m_trDash->isChecked());
	st.setValue("trDashGap", m_trDashGap->value());
	st.setValue("trPaint", m_trPaint->currentIndex());
	st.setValue("trJoinTol", m_trJoinTol->value());
	st.setValue("mergeAuto", m_mergeAuto->isChecked());
	st.setValue("planCut", m_planCut->value());
	st.setValue("planGap", m_planGap->value());
	st.setValue("secSlab", m_secSlab->value());
	st.setValue("spotGrid", m_spotGrid->value());
	st.setValue("spotRadius", m_spotRadius->value());
	st.setValue("spotGround", m_spotFromGround->isChecked());
	st.setValue("spotDec", m_spotDecimals->value());
	if (m_tools->checkedId() >= 0)
		st.setValue(QString("tool_family%1").arg(m_family), currentTool());
	st.setValue("frameAuto", m_frameAuto->isChecked());
	st.setValue("frameBottom", m_frameBottom->currentIndex());
	st.setValue("frameEstimated", m_frameEstimated->isChecked());
	st.setValue("cornerNew", m_cornerNew->isChecked());
	st.setValue("minWall", m_minWall->value());
	st.setValue("roomCeiling", m_roomCeiling->isChecked());
	st.setValue("openMin", m_openMin->value());
	st.setValue("openMode", openingMode());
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
edgecore::Vertex lerp3(const edgecore::Vertex& a, const edgecore::Vertex& b, double t)
{
	return {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
}
//! a point of a section frame: origin + across * h + up * v
edgecore::Vertex framePoint(const edgecore::Vertex& o, const edgecore::Vertex& h, const edgecore::Vertex& v, double a, double b)
{
	return {o[0] + a * h[0] + b * v[0], o[1] + a * h[1] + b * v[1], o[2] + a * h[2] + b * v[2]};
}

unsigned rampColor(double t)
{
	t = std::max(0.0, std::min(1.0, t));
	const double r = std::max(0.0, std::min(1.0, 1.5 - std::fabs(4 * t - 3))), g = std::max(0.0, std::min(1.0, 1.5 - std::fabs(4 * t - 2))),
	             b = std::max(0.0, std::min(1.0, 1.5 - std::fabs(4 * t - 1)));
	return (unsigned(r * 255) << 16) | (unsigned(g * 255) << 8) | unsigned(b * 255);
}

//! intensity -> grey, stretched between the 2nd and 98th percentile
std::vector<unsigned> intensityGreys(const std::vector<float>& vals)
{
	std::vector<unsigned> out(vals.size(), 0xC8C8C8u);
	if (vals.empty())
		return out;
	std::vector<float> s = vals;
	std::sort(s.begin(), s.end());
	const float lo = s[size_t(0.02 * double(s.size() - 1))], hi = s[size_t(0.98 * double(s.size() - 1))];
	const float span = hi > lo ? hi - lo : 1.f;
	for (size_t i = 0; i < vals.size(); ++i)
	{
		const int g = int(std::lround(40 + 215 * std::max(0.f, std::min(1.f, (vals[i] - lo) / span))));
		out[i] = (unsigned(g) << 16) | (unsigned(g) << 8) | unsigned(g);
	}
	return out;
}

//! the cross-section window: the user clicks the points to follow (snapped to the corner of the profile)
bool pickSectionAnchors(QWidget* parent, const std::vector<edgecore::SectionPt>& pts, double boxHalf, int channels, bool hasIntensity, bool hasColor,
                        std::vector<std::array<double, 2>>& anchors)
{
	QDialog dlg(parent);
	dlg.setWindowTitle("Priečny rez – vyber sledované body");
	dlg.resize(860, 620);
	auto* v = new QVBoxLayout(&dlg);
	auto* view = new ProfileView;
	std::vector<ProfileView::Pt> vp(pts.size());
	std::vector<unsigned> cols(pts.size(), 0xC8C8C8u);
	if ((channels & edgecore::CH_INTENSITY) && hasIntensity)
	{
		std::vector<float> iv(pts.size());
		for (size_t i = 0; i < pts.size(); ++i)
			iv[i] = pts[i].i;
		cols = intensityGreys(iv);
	}
	else if ((channels & edgecore::CH_COLOR) && hasColor)
		for (size_t i = 0; i < pts.size(); ++i)
			cols[i] = (unsigned(pts[i].r) << 16) | (unsigned(pts[i].g) << 8) | unsigned(pts[i].b2);
	for (size_t i = 0; i < pts.size(); ++i)
		vp[i] = {pts[i].a, pts[i].b, cols[i]};
	view->box = QRectF(QPointF(-boxHalf, -boxHalf), QPointF(boxHalf, boxHalf));
	view->setPoints(std::move(vp));
	auto* snap = new QCheckBox("Prichytiť na roh profilu (päta, hrana) do 3 cm");
	snap->setChecked(true);
	auto* info = new QLabel;
	info->setWordWrap(true);
	auto update = [&]() {
		QStringList t;
		for (size_t i = 0; i < anchors.size(); ++i)
			t << QString("%1: %2 / %3 cm").arg(i + 1).arg(anchors[i][0] * 100.0, 0, 'f', 1).arg(anchors[i][1] * 100.0, 0, 'f', 1);
		info->setText(anchors.empty() ? QString("Klikni bod(y), ktoré sa majú sledovať – napr. pätu a vrch obrubníka. "
		                                        "Ľavý klik = pridať, pravý klik = odobrať posledný, koliesko = zväčšiť, ťahanie = posun.")
		                              : QString("Sledované body (vodorovne / zvislo od osi): ") + t.join(",  ") + QString(". Každý bod = jedna línia."));
		view->markers.clear();
		for (const auto& a : anchors)
			view->markers.push_back(QPointF(a[0], a[1]));
		view->update();
	};
	view->onClick = [&](double u, double w, Qt::MouseButton b, Qt::KeyboardModifiers) {
		if (b == Qt::RightButton)
		{
			if (!anchors.empty())
				anchors.pop_back();
		}
		else if (b == Qt::LeftButton)
		{
			std::array<double, 2> q = {u, w};
			if (snap->isChecked())
				q = edgecore::sectionCorner(pts, u, w, 0.03);
			anchors.push_back(q);
		}
		update();
	};
	v->addWidget(view, 1);
	v->addWidget(snap);
	v->addWidget(info);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	bb->button(QDialogButtonBox::Ok)->setText("Sledovať");
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	update();
	return dlg.exec() == QDialog::Accepted && !anchors.empty();
}

} // namespace

bool EdgeTool::traceAuto() const
{
	return !m_trManual->isChecked();
}

bool EdgeTool::tracePickSection() const
{
	return m_trPickSection->isChecked();
}

void EdgeTool::fillTraceFields()
{
	const QString prev = m_trIntField->currentText();
	m_trIntField->blockSignals(true);
	m_trIntField->clear();
	m_trIntField->addItem(QString::fromUtf8("— žiadne —"));
	int sel = 0;
	if (m_cloud)
		for (unsigned i = 0; i < m_cloud->getNumberOfScalarFields(); ++i)
		{
			const QString name = QString::fromStdString(std::string(m_cloud->getScalarFieldName(int(i))));
			m_trIntField->addItem(name);
			if (name == prev || (sel == 0 && name.contains("intens", Qt::CaseInsensitive)))
				sel = m_trIntField->count() - 1;
		}
	m_trIntField->setCurrentIndex(sel);
	m_trIntField->blockSignals(false);
}

bool EdgeTool::traceSharpOn() const
{
	return m_trSharp && m_trSharp->isChecked() && traceWhat() == 1 && m_cloud && m_cloud->getScalarFieldIndexByName("SN Curvature") >= 0;
}

int EdgeTool::traceWhat() const
{
	return m_trWhat ? m_trWhat->currentIndex() : 0;
}

bool EdgeTool::tracePresetOn() const
{
	return traceWhat() == 4 && m_trPreset->currentIndex() > 0;
}

edgecore::LineTraceParams EdgeTool::traceParams() const
{
	edgecore::LineTraceParams p;
	p.step = float(m_trStep->value() / 100.0);
	p.halfWidth = float(m_trHalf->value() / 100.0);
	// vertical window of the section; a tall one gets a coarser raster (the match stays fast)
	if (m_trVMode->currentIndex() == 1)
		p.up = float(m_trUp->value() / 100.0), p.down = float(m_trDown->value() / 100.0);
	else if (m_trVMode->currentIndex() == 2)
		p.up = p.down = 1.5f;
	const float ext = std::max(p.halfWidth, std::max(p.up, p.down));
	p.cell = std::max(0.01f, ext / 50.0f);
	switch (traceWhat())
	{
	case 1:
		p.forceFeature = edgecore::FEAT_CORNER;
		break;
	case 2:
		p.forceFeature = edgecore::FEAT_STRIPE;
		break;
	case 3:
		p.forceFeature = edgecore::FEAT_EDGE;
		break;
	default:
		break;
	}
	p.minScore = float(m_trConf->value() / 100.0);
	p.maxGap = float(m_trGap->value());
	p.dashGap = m_trDash->isChecked() ? float(m_trDashGap->value()) : 0.f;
	p.channels = traceWhat() == 0 ? m_trChannels->currentData().toInt() : 0;
	if (traceWhat() == 1)
		p.channels = edgecore::CH_GEOMETRY | (traceSharpOn() ? int(edgecore::CH_INTENSITY) : 0);
	if (p.channels == 0) // automatic: resolved when the template is made
		p.channels = edgecore::CH_GEOMETRY;
	return p;
}

edgecore::PointSource* EdgeTool::traceSource()
{
	if (!m_cloud)
		return nullptr;
	const QString intName = traceSharpOn() ? QString("SN Curvature") : m_trIntField->currentIndex() > 0 ? m_trIntField->currentText() : QString();
	const QString key = QString("%1|%2|%3").arg(m_cloud->getUniqueID()).arg(m_cloud->size()).arg(intName);
	if (m_trSrc && key == m_trSrcKey)
		return m_trSrc.get();
	// the full-resolution cloud, tiled on demand (1 cm)
	edgecore::TileSource::Access a;
	a.xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	a.n = m_cloud->size();
	const int sfIdx = intName.isEmpty() ? -1 : m_cloud->getScalarFieldIndexByName(intName.toStdString());
	if (sfIdx >= 0)
		if (CCCoreLib::ScalarField* sf = cccompat::rawPtr(m_cloud->getScalarField(sfIdx)))
		{
			const float scale = traceSharpOn() ? 1000.f : 1.f; // curvature 0 .. 0.33 -> intensity-like values
			a.intensity = [sf, scale](size_t i) { return scale * float(sf->getValue(unsigned(i))); };
		}
	if (m_cloud->hasColors())
	{
		ccPointCloud* pc = m_cloud;
		a.color = [pc](size_t i, uint8_t c[3]) {
			const ccColor::Rgba& q = pc->getPointColor(unsigned(i));
			c[0] = q.r, c[1] = q.g, c[2] = q.b;
		};
	}
	m_trSrc = std::make_shared<edgecore::TileSource>(a, 0.01, 6.0, 40);
	m_trSrcKey = key;
	return m_trSrc.get();
}

QString EdgeTool::traceStopText(int end) const
{
	const std::string& s = m_tr.stop[end];
	QString t;
	if (s.empty())
		return QString::fromUtf8("—");
	if (s == "lost")
		t = "profil sa zmenil";
	else if (s == "turn")
		t = "prudká zmena smeru";
	else if (s == "no points")
		t = "chýbajú body";
	else if (s == "max length")
		return "max. dĺžka";
	else if (s == "closed")
		return "uzavretá";
	else if (s == "manual")
		return "orezaná";
	else if (s == "start")
		return QString::fromUtf8("1. klik (sleduje sa len jedným smerom)");
	else if (s == "hand")
		return "ručne";
	else if (s == "end of paint")
		return QString::fromUtf8("koniec čiary (ďalší úsek sa nenašiel)");
	else
		t = QString::fromStdString(s);
	return QString("<font color='#c03030'>%1</font> (zhoda %2 %%3)")
	    .arg(t)
	    .arg(m_tr.stopScore[end] * 100.0, 0, 'f', 0)
	    .arg(m_tr.stopTurn[end] > 1.0f ? QString(", zmena smeru %1°").arg(m_tr.stopTurn[end], 0, 'f', 0) : QString());
}

void EdgeTool::traceInfo(const QString& head)
{
	const bool stopped = m_tr.stage >= 2 && m_tr.tplF.ok &&
	                     ((m_tr.stop[0] == "lost" || m_tr.stop[0] == "turn" || m_tr.stop[0] == "no points") ||
	                      (m_tr.stop[1] == "lost" || m_tr.stop[1] == "turn" || m_tr.stop[1] == "no points"));
	m_trForce->setEnabled(stopped);
	if (!traceAuto() || !m_tr.tplF.ok)
	{
		setInfo(QString("%1<br>Línia: %2 m, %3 ručných vrcholov. %4 Backspace = späť, <b>Enter</b> = hotovo.")
		            .arg(head)
		            .arg(polyLength(m_tr.pts), 0, 'f', 2)
		            .arg(std::count_if(m_tr.score.begin(), m_tr.score.end(), [](float s) { return s < 0; }))
		            .arg(traceAuto() ? QString("Auto: klik za koniec = dosledovať tým smerom (profil sa naučí z posledného úseku).")
		                             : QString("Klik = vrchol pri bližšom konci, prepnutie na Auto = sledovať ďalej samo.")));
		return;
	}
	QString t = head;
	if (m_tr.stage >= 2)
	{
		t += QString("<br>Línia %1 m%2. Koniec pri 1. kliku: %3; koniec za 2. klikom: %4.")
		         .arg(polyLength(m_tr.pts), 0, 'f', 2)
		         .arg(m_tr.lines.size() > 1 ? QString(" (%1 línie naraz)").arg(m_tr.lines.size()) : QString())
		         .arg(traceStopText(0), traceStopText(1));
		if (m_tr.stage == 3)
			t += "<br>Klik na čiaru = odseknúť aj druhý koniec, klik mimo nej = <b>kam má pokračovať</b>, Enter = hotovo, Backspace = späť.";
		else
			t += QString("<br>Klik za koniec = pokračovať, klik na čiaru = odtiaľto znova, <b>Enter</b> = hotovo%1.")
			         .arg(stopped ? ", „Pokračovať napriek tomu“ = potlačiť cez zlý úsek" : "");
	}
	setInfo(t);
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
		setInfo(traceAuto() ? QString("Klikni <b>prvý bod</b> na línii.") : QString("Klikaj <b>vrcholy</b> línie."));
	else if (m_tr.stage == 1)
		setInfo("Klikni <b>druhý bod</b> na tej istej línii.");
	else
		traceInfo("Späť.");
	return true;
}

void EdgeTool::traceDiscard()
{
	m_tr = TraceState{};
	m_trUndo.clear();
	if (m_trForce)
		m_trForce->setEnabled(false);
	traceShow();
}

void EdgeTool::traceShow()
{
	for (ccPolyline*& pl : m_trLines)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(pl);
		delete pl;
	}
	m_trLines.clear();
	for (ccPointCloud** pc : {&m_trMark, &m_trScoreCloud})
		if (*pc)
		{
			if (m_associatedWin)
				m_associatedWin->removeFromOwnDB(*pc);
			delete *pc;
			*pc = nullptr;
		}
	if (!m_associatedWin || !m_cloud)
		return;
	for (size_t an = 0; an < m_tr.lines.size(); ++an)
		if (m_tr.lines[an].size() >= 2)
			if (ccPolyline* pl = makePolyline(m_tr.lines[an], false, "Línia (rozpracovaná)", ccColor::Rgba(255, 140, 0, 255), "LINIE", *m_cloud))
			{
				pl->setWidth(2);
				m_associatedWin->addToOwnDB(pl);
				m_trLines.push_back(pl);
			}
	// confidence of every station: green = sure, yellow = weaker, red = bridged / forced
	if (m_tr.score.size() == m_tr.pts.size() && !m_tr.pts.empty())
	{
		const float minS = float(m_trConf->value() / 100.0);
		size_t n = 0;
		for (const auto& L : m_tr.lines)
			n += L.size();
		m_trScoreCloud = new ccPointCloud("Istota línie");
		if (m_trScoreCloud->reserve(unsigned(n)) && m_trScoreCloud->reserveTheRGBTable())
		{
			for (const auto& L : m_tr.lines)
				for (size_t k = 0; k < L.size() && k < m_tr.score.size(); ++k)
				{
					m_trScoreCloud->addPoint(CCVector3(PointCoordinateType(L[k][0]), PointCoordinateType(L[k][1]), PointCoordinateType(L[k][2])));
					const float s = m_tr.score[k];
					m_trScoreCloud->addColor(s < 0 ? ccColor::Rgba(40, 140, 255, 255) // clicked by hand
					                               : (s >= 0.8f ? ccColor::Rgba(40, 220, 60, 255) : (s >= minS ? ccColor::Rgba(250, 220, 0, 255) : ccColor::Rgba(240, 40, 40, 255))));
				}
			m_trScoreCloud->copyGlobalShiftAndScale(*m_cloud);
			m_trScoreCloud->showColors(true);
			m_trScoreCloud->setPointSize(5);
			m_associatedWin->addToOwnDB(m_trScoreCloud);
		}
		else
		{
			delete m_trScoreCloud;
			m_trScoreCloud = nullptr;
		}
	}
	// clicked points (yellow), the end waiting for a direction (orange), ends that stopped (red)
	std::vector<std::pair<edgecore::Vertex, ccColor::Rgba>> marks;
	const ccColor::Rgba yellow(255, 255, 0, 255), orange(255, 120, 0, 255), red(255, 0, 0, 255);
	if (m_tr.stage == 1)
		marks.push_back({m_tr.p1, yellow});
	else if (m_tr.stage >= 2 && !m_tr.pts.empty() && !m_tr.manual && m_tr.tplF.ok)
	{
		const int n = int(m_tr.pts.size());
		marks.push_back({m_tr.pts[size_t(std::max(0, std::min(n - 1, m_tr.seedA)))], yellow});
		marks.push_back({m_tr.pts[size_t(std::max(0, std::min(n - 1, m_tr.seedB)))], yellow});
		auto bad = [](const std::string& s) { return s == "lost" || s == "turn" || s == "no points"; };
		if (bad(m_tr.stop[0]))
			marks.push_back({m_tr.pts.front(), red});
		if (bad(m_tr.stop[1]))
			marks.push_back({m_tr.pts.back(), red});
		if (m_tr.stage == 3)
			marks.push_back({m_tr.waitEnd ? m_tr.pts.back() : m_tr.pts.front(), orange});
	}
	else if (m_tr.stage >= 2 && !m_tr.pts.empty())
		marks.push_back({m_tr.pts.back(), yellow});
	if (!marks.empty())
	{
		m_trMark = new ccPointCloud("Body línie");
		if (m_trMark->reserve(unsigned(marks.size())) && m_trMark->reserveTheRGBTable())
			for (const auto& m : marks)
			{
				m_trMark->addPoint(CCVector3(PointCoordinateType(m.first[0]), PointCoordinateType(m.first[1]), PointCoordinateType(m.first[2])));
				m_trMark->addColor(m.second);
			}
		m_trMark->copyGlobalShiftAndScale(*m_cloud);
		m_trMark->showColors(true);
		m_trMark->setPointSize(10);
		m_associatedWin->addToOwnDB(m_trMark);
	}
	refresh();
}

void EdgeTool::traceClick(const float click[3])
{
	const edgecore::Vertex Q = {click[0], click[1], click[2]};
	// ---- by hand: every click is a vertex (a new line, or at the nearer end of the current one)
	if (!traceAuto())
	{
		tracePushUndo();
		if (m_tr.stage < 2)
		{
			m_tr = TraceState{};
			m_tr.manual = true;
			m_tr.stage = 2;
			m_tr.pts = {Q};
			m_tr.lines = {{Q}};
			m_tr.score = {-1.f};
			m_tr.stop[0] = m_tr.stop[1] = "hand";
		}
		else
			traceAddVertex(Q);
		traceShow();
		traceInfo(QString("Vrchol pridaný."));
		return;
	}
	// ---- automatic on a line clicked by hand so far: its end teaches the profile
	if (m_tr.stage >= 2 && !m_tr.tplF.ok)
	{
		if (m_tr.pts.size() < 2)
		{
			// one vertex: it is the first click of the automatic line
			const edgecore::Vertex first = m_tr.pts.front();
			tracePushUndo();
			m_tr = TraceState{};
			m_tr.p1 = first;
			m_tr.stage = 1;
		}
		else
		{
			const int end = dist3(Q, m_tr.pts.back()) <= dist3(Q, m_tr.pts.front()) ? 1 : 0;
			if (!traceTemplateFromEnd(end))
				return;
			m_tr.manual = false;
		}
	}
	if (m_tr.stage == 0)
	{
		tracePushUndo();
		m_tr = TraceState{};
		m_tr.p1 = Q;
		m_tr.stage = 1;
		setInfo(tracePickSection() ? QString("Klikni <b>druhý bod</b> pozdĺž línie (hrubo, 0,3–2 m od prvého) – otvorí sa priečny rez.")
		                           : QString("Klikni <b>druhý bod</b> na tej istej línii (asi 0,3–1 m od prvého)."));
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
		if (traceWhat() == 5)
		{
			traceVecStart(m_tr.p1, Q);
			return;
		}
		if (tracePickSection() && !tracePresetOn())
		{
			m_tr.q1 = Q;
			// the window opens after this click has been handled
			QTimer::singleShot(0, this, &EdgeTool::openSectionPicker);
			return;
		}
		traceStart(m_tr.p1, Q, {}, m_trHalf->value() / 100.0);
		return;
	}
	// stage 2 / 3: on the line = cut it there (the side away from the clicks, or the nearer end
	// between them), elsewhere = continue from the nearer end
	const edgecore::LineTraceParams p = traceParams();
	const size_t n = m_tr.pts.size();
	size_t bestSeg = 0;
	double bestD = std::numeric_limits<double>::max(), bestT = 0;
	for (const auto& L : m_tr.lines)
		for (size_t i = 0; i + 1 < L.size(); ++i)
		{
			const auto& a = L[i];
			const auto& b = L[i + 1];
			const edgecore::Vertex ab = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
			const double l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
			const double t = l2 > 0 ? ((Q[0] - a[0]) * ab[0] + (Q[1] - a[1]) * ab[1] + (Q[2] - a[2]) * ab[2]) / l2 : 0;
			const double d = dist3(lerp3(a, b, std::max(0.0, std::min(1.0, t))), Q);
			if (d < bestD)
				bestD = d, bestSeg = i, bestT = t;
		}
	const bool beyondEnd = (bestSeg == 0 && bestT < 0) || (bestSeg + 2 == n && bestT > 1);
	const double nearTol = std::max(0.12, 1.5 * double(p.step));
	tracePushUndo();
	if (bestD < nearTol && !beyondEnd)
		traceTrim(bestSeg, std::max(0.0, std::min(1.0, bestT)));
	else
		traceContinue(dist3(Q, m_tr.pts.front()) < dist3(Q, m_tr.pts.back()) ? 0 : 1, Q);
}

void EdgeTool::openSectionPicker()
{
	edgecore::PointSource* src = traceSource();
	if (!src || m_tr.stage != 1)
		return;
	const edgecore::Vertex a = m_tr.p1, b = m_tr.q1;
	const edgecore::Vertex mid = lerp3(a, b, 0.5), dir = unit3({b[0] - a[0], b[1] - a[1], b[2] - a[2]});
	const double boxHalf = m_trHalf->value() / 100.0;
	const double viewHalf = std::max(0.6, boxHalf + 0.25);
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const std::vector<edgecore::SectionPt> pts = edgecore::sectionPoints(*src, mid, dir, viewHalf, 0.05);
	QApplication::restoreOverrideCursor();
	if (pts.size() < 20)
	{
		setInfo("<font color='#c03030'>V reze je málo bodov – klikni oba body bližšie k línii.</font>");
		m_tr.stage = 0;
		traceShow();
		return;
	}
	std::vector<std::array<double, 2>> anchors;
	const int shownCh = traceWhat() == 1 ? int(edgecore::CH_GEOMETRY)
	                    : (traceWhat() == 0 && m_trChannels->currentData().toInt()) ? m_trChannels->currentData().toInt()
	                                                                                 : int(edgecore::CH_INTENSITY | edgecore::CH_COLOR);
	if (!pickSectionAnchors(m_app->getMainWindow(), pts, boxHalf, shownCh, src->hasIntensity(), src->hasColor(), anchors))
	{
		setInfo("Rez zrušený. Klikni <b>prvý bod</b> na línii.");
		m_tr.stage = 0;
		traceShow();
		return;
	}
	// the template must hold every anchor with its +-4 cm patch
	double need = boxHalf;
	for (const auto& an : anchors)
		need = std::max(need, std::max(std::fabs(an[0]), std::fabs(an[1])) + 0.06);
	traceStart(a, b, anchors, std::min(1.0, need));
}

void EdgeTool::traceStart(const edgecore::Vertex& a, const edgecore::Vertex& b, const std::vector<std::array<double, 2>>& anchors, double halfWidth)
{
	edgecore::PointSource* src = traceSource();
	if (!src)
		return;
	m_lastClickA = a, m_lastClickB = b, m_hasLastClicks = true;
	edgecore::LineTraceParams p = traceParams();
	p.halfWidth = float(halfWidth);
	// a saved profile: found in the section at the second click, then followed as it is
	edgecore::LineTemplate preset;
	const bool usePreset = anchors.empty() && tracePresetOn();
	if (traceWhat() == 4 && m_trPreset->currentIndex() <= 0)
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Vyber uložený profil</font> (alebo ho vytvor tlačidlom Uložiť z hotovej línie / editorom profilu)."));
		m_tr.stage = 0;
		traceShow();
		return;
	}
	if (usePreset && !presetLoad(preset))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Predlohu „%1“ sa nepodarilo načítať.</font>").arg(m_trPreset->currentText()));
		m_tr.stage = 0;
		traceShow();
		return;
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	QString chosen;
	edgecore::ProfilePlacement placed;
	if (usePreset)
	{
		placed = edgecore::placeProfile(*src, preset, a, b, 0.3);
		if (!placed.ok || placed.confidence < 0.5f)
		{
			QApplication::restoreOverrideCursor();
			setInfo(QString::fromUtf8("<font color='#c03030'>Profil „%1“ sa pri 2. kliku nenašiel</font> (zhoda %2 %). Klikni bližšie k prvku "
			                          "(do 30 cm), prípadne vyber inú predlohu.")
			            .arg(m_trPreset->currentText())
			            .arg(placed.confidence * 100.0, 0, 'f', 0));
			m_tr.stage = 0;
			traceShow();
			return;
		}
		p.channels = placed.tpl.channels;
		p.halfWidth = placed.tpl.half;
		chosen = QString::fromUtf8("Predloha <b>%1</b> nájdená (zhoda %2 %%3).")
		             .arg(m_trPreset->currentText())
		             .arg(placed.confidence * 100.0, 0, 'f', 0)
		             .arg(placed.mirrored ? QString::fromUtf8(", otočená") : QString());
	}
	else if (traceWhat() == 2 || traceWhat() == 3)
	{
		// marking / intensity step: intensity or colour, whichever is consistent between the clicks
		edgecore::ChannelChoice ch = edgecore::chooseLineChannels(*src, a, b, p, anchors);
		int c = ch.channels & (edgecore::CH_INTENSITY | edgecore::CH_COLOR);
		if (!c)
			c = ch.available[1] && (!ch.available[2] || ch.quality[1] >= ch.quality[2]) ? int(edgecore::CH_INTENSITY)
			    : ch.available[2]                                                    ? int(edgecore::CH_COLOR)
			                                                                         : 0;
		if (!c)
		{
			QApplication::restoreOverrideCursor();
			setInfo(QString::fromUtf8("<font color='#c03030'>Mračno nemá intenzitu ani farbu</font> – značenie sa nedá sledovať. Zvoľ „Hranu povrchov“."));
			m_tr.stage = 0;
			traceShow();
			return;
		}
		p.channels = c;
		chosen = QString::fromUtf8("Sleduje sa: <b>%1</b> podľa <b>%2</b>.")
		             .arg(traceWhat() == 2 ? QString::fromUtf8("vodorovné značenie") : QString::fromUtf8("rozhranie"),
		                  c == edgecore::CH_INTENSITY ? QString::fromUtf8("intenzity") : c == edgecore::CH_COLOR ? QString::fromUtf8("farby") : QString::fromUtf8("intenzity a farby"));
	}
	else if (traceWhat() == 1)
		chosen = traceSharpOn() ? QString::fromUtf8("Sleduje sa: <b>hrana povrchov</b> (tvar + ostrosť hrany).") : QString::fromUtf8("Sleduje sa: <b>hrana povrchov</b> (tvar).");
	else if (m_trChannels->currentData().toInt() == 0)
	{
		const edgecore::ChannelChoice ch = edgecore::chooseLineChannels(*src, a, b, p, anchors);
		p.channels = ch.channels;
		QStringList used, all;
		const char* names[3] = {"tvar", "intenzita", "farba"};
		for (int k = 0; k < 3; ++k)
		{
			if (ch.channels & (1 << k))
				used << names[k];
			all << (ch.available[k] ? QString("%1 %2 %").arg(names[k]).arg(ch.quality[k] * 100.0, 0, 'f', 0) : QString::fromUtf8("%1 –").arg(names[k]));
		}
		const QString why = ch.byFeature ? (ch.channels == edgecore::CH_GEOMETRY ? QString::fromUtf8("v oboch bodoch je hrana tvaru")
		                                                                        : QString::fromUtf8("v oboch bodoch je ostrý prechod %1").arg(ch.channels == edgecore::CH_INTENSITY ? "intenzity" : "farby"))
		                                 : QString::fromUtf8("podľa zhody profilu");
		chosen = QString("Sleduje sa podľa: <b>%1</b> (automaticky – %3; vhodnosť: %2).").arg(used.join(" + "), all.join(", "), why);
		m_app->dispToConsole(tag() + QString("Línia – kanály: %1 (%2)").arg(used.join(" + "), all.join(", ")));
	}
	edgecore::LineTemplate T = usePreset ? placed.tpl : edgecore::makeLineTemplate(*src, a, b, p, anchors);
	if (!T.ok)
	{
		QApplication::restoreOverrideCursor();
		setInfo("<font color='#c03030'>V okolí kliknutých bodov je málo bodov mračna – klikni na líniu znova.</font>");
		m_tr.stage = 0;
		traceShow();
		return;
	}
	tracePushUndo();
	m_tr.tplF = T;
	m_tr.tplB = edgecore::mirroredTemplate(T);
	// the clicks snapped onto the feature (corner of the shape / intensity step), when one was found
	const edgecore::Vertex sa = T.seedA, sb = T.seedB;
	const edgecore::Vertex dir = unit3({sb[0] - sa[0], sb[1] - sa[1], sb[2] - sa[2]});
	const edgecore::LineTraceResult F = edgecore::traceLine(*src, m_tr.tplF, sb, dir, p);
	const bool both = m_trDir->currentIndex() == 1;
	edgecore::LineTraceResult B;
	if (both)
		B = edgecore::traceLine(*src, m_tr.tplB, sa, {-dir[0], -dir[1], -dir[2]}, p, F.pts.empty() ? nullptr : &F.pts.back());
	else
	{
		B.stop = "start";
		B.lines.assign(T.anchors.size(), {});
	}
	QApplication::restoreOverrideCursor();
	// stations: back part (reversed), the two clicks, forward part
	edgecore::Vertex h, v;
	edgecore::sectionFrame(dir, h, v);
	const size_t na = T.anchors.size();
	m_tr.pts.assign(B.pts.rbegin(), B.pts.rend());
	m_tr.score.assign(B.score.rbegin(), B.score.rend());
	m_tr.lines.assign(na, {});
	for (size_t an = 0; an < na; ++an)
		m_tr.lines[an].assign(B.lines[an].rbegin(), B.lines[an].rend());
	m_tr.seedA = int(m_tr.pts.size());
	for (const edgecore::Vertex& s : {sa, sb})
	{
		m_tr.pts.push_back(s);
		m_tr.score.push_back(1.f);
		for (size_t an = 0; an < na; ++an)
			m_tr.lines[an].push_back(framePoint(s, h, v, T.anchors[an][0], T.anchors[an][1]));
	}
	m_tr.seedB = m_tr.seedA + 1;
	m_tr.pts.insert(m_tr.pts.end(), F.pts.begin(), F.pts.end());
	m_tr.score.insert(m_tr.score.end(), F.score.begin(), F.score.end());
	for (size_t an = 0; an < na; ++an)
		m_tr.lines[an].insert(m_tr.lines[an].end(), F.lines[an].begin(), F.lines[an].end());
	m_tr.stop[0] = B.stop, m_tr.stopScore[0] = B.stopScore, m_tr.stopTurn[0] = B.stopTurnDeg;
	m_tr.stop[1] = F.stop, m_tr.stopScore[1] = F.stopScore, m_tr.stopTurn[1] = F.stopTurnDeg;
	m_tr.stage = 2;
	QString head = "Línia nájdená.";
	if (!chosen.isEmpty())
		head += "<br>" + chosen;
	if (T.channels != p.channels)
		head += "<br><font color='#c06000'>Mračno nemá zvolenú intenzitu / farbu – sleduje sa podľa toho, čo má.</font>";
	if (T.selfScore < 0.6f)
		head += "<br><font color='#c06000'>Profil línie je málo výrazný – sledovanie môže zablúdiť.</font>";
	traceShow();
	traceInfo(head);
}

void EdgeTool::traceAddVertex(const edgecore::Vertex& Q)
{
	auto& P = m_tr.pts;
	if (P.empty())
		return;
	const int end = (P.size() < 2 || dist3(Q, P.back()) <= dist3(Q, P.front())) ? 1 : 0;
	// the clicked point belongs to the followed line nearest to it; the others keep their offsets
	size_t k = 0;
	double best = 1e300;
	for (size_t an = 0; an < m_tr.lines.size(); ++an)
		if (!m_tr.lines[an].empty())
		{
			const double d = dist3(Q, end ? m_tr.lines[an].back() : m_tr.lines[an].front());
			if (d < best)
				best = d, k = an;
		}
	const edgecore::Vertex ref = m_tr.lines.empty() || m_tr.lines[k].empty() ? (end ? P.back() : P.front()) : (end ? m_tr.lines[k].back() : m_tr.lines[k].front());
	auto shifted = [&](const edgecore::Vertex& e) { return edgecore::Vertex{Q[0] + e[0] - ref[0], Q[1] + e[1] - ref[1], Q[2] + e[2] - ref[2]}; };
	if (end)
	{
		P.push_back(shifted(P.back()));
		for (auto& L : m_tr.lines)
			if (!L.empty())
				L.push_back(shifted(L.back()));
		m_tr.score.push_back(-1.f);
	}
	else
	{
		P.insert(P.begin(), shifted(P.front()));
		for (auto& L : m_tr.lines)
			if (!L.empty())
				L.insert(L.begin(), shifted(L.front()));
		m_tr.score.insert(m_tr.score.begin(), -1.f);
		++m_tr.seedA, ++m_tr.seedB;
	}
	m_tr.stop[end] = "hand";
	m_tr.stage = 2;
}

bool EdgeTool::traceTemplateFromEnd(int end)
{
	edgecore::PointSource* src = traceSource();
	const auto& P = m_tr.pts;
	if (!src || P.size() < 2)
		return false;
	const size_t n = P.size();
	const edgecore::Vertex b = end ? P[n - 1] : P[0];
	const edgecore::Vertex prev = end ? P[n - 2] : P[1];
	const double L = dist3(prev, b);
	if (L < 0.05)
	{
		setInfo("Posledný ručný úsek je príliš krátky na naučenie profilu – pridaj vrchol ďalej.");
		return false;
	}
	// at most the last 0.6 m: the profile right at the end
	const double use = std::min(L, 0.6);
	const edgecore::Vertex a = {b[0] + (prev[0] - b[0]) * use / L, b[1] + (prev[1] - b[1]) * use / L, b[2] + (prev[2] - b[2]) * use / L};
	edgecore::LineTraceParams p = traceParams();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	if (traceWhat() != 1 && (traceWhat() != 0 || m_trChannels->currentData().toInt() == 0))
	{
		p.channels = edgecore::chooseLineChannels(*src, a, b, p).channels;
		if (traceWhat() == 2 || traceWhat() == 3)
			p.channels = (p.channels & (edgecore::CH_INTENSITY | edgecore::CH_COLOR)) ? (p.channels & (edgecore::CH_INTENSITY | edgecore::CH_COLOR))
			                                                                              : int(src->hasIntensity() ? edgecore::CH_INTENSITY : edgecore::CH_COLOR);
	}
	const edgecore::LineTemplate T = edgecore::makeLineTemplate(*src, a, b, p);
	QApplication::restoreOverrideCursor();
	if (!T.ok)
	{
		setInfo("<font color='#c03030'>Z posledného úseku sa nedá naučiť profil línie (málo bodov) – pokračuj ručne.</font>");
		return false;
	}
	// a template made toward the end travels away from the line at that end
	if (end)
		m_tr.tplF = T, m_tr.tplB = edgecore::mirroredTemplate(T);
	else
		m_tr.tplB = T, m_tr.tplF = edgecore::mirroredTemplate(T);
	return true;
}

void EdgeTool::traceTrim(size_t seg, double t)
{
	auto& P = m_tr.pts;
	const int n = int(P.size());
	if (n < 2)
		return;
	seg = std::min(seg, size_t(n - 2));
	int cutSide; // 1 = drop everything after the cut (toward the back), 0 = before it (toward the front)
	if (int(seg) >= m_tr.seedB)
		cutSide = 1;
	else if (int(seg) + 1 <= m_tr.seedA)
		cutSide = 0;
	else // inside the clicked segment: cut toward the nearer end
		cutSide = (t > 0.5) ? 1 : 0;
	auto cut = [&](std::vector<edgecore::Vertex>& L) {
		const edgecore::Vertex X = lerp3(L[seg], L[seg + 1], t);
		if (cutSide == 1)
		{
			L.resize(seg + 1);
			if (dist3(L.back(), X) > 1e-4)
				L.push_back(X);
		}
		else
		{
			L.erase(L.begin(), L.begin() + std::ptrdiff_t(seg + 1));
			if (L.empty() || dist3(L.front(), X) > 1e-4)
				L.insert(L.begin(), X);
		}
	};
	const size_t before = P.size();
	cut(P);
	for (auto& L : m_tr.lines)
		if (L.size() == before)
			cut(L);
	// scores follow the stations
	if (cutSide == 1)
	{
		m_tr.score.resize(std::min(m_tr.score.size(), seg + 1));
		m_tr.score.resize(P.size(), 1.f);
		m_tr.seedB = std::min(m_tr.seedB, int(P.size()) - 1);
		m_tr.seedA = std::min(m_tr.seedA, m_tr.seedB);
		m_tr.stop[1] = "manual";
	}
	else
	{
		const int removed = int(seg) + 1;
		const int added = int(P.size()) - (int(before) - removed);
		m_tr.score.erase(m_tr.score.begin(), m_tr.score.begin() + std::min<std::ptrdiff_t>(removed, std::ptrdiff_t(m_tr.score.size())));
		m_tr.score.insert(m_tr.score.begin(), size_t(std::max(0, added)), 1.f);
		m_tr.seedA = std::max(0, m_tr.seedA - removed + added);
		m_tr.seedB = std::max(m_tr.seedA, m_tr.seedB - removed + added);
		m_tr.stop[0] = "manual";
	}
	m_tr.waitEnd = cutSide;
	m_tr.stage = 3;
	traceShow();
	traceInfo(QString("Línia orezaná (%1 m).").arg(polyLength(P), 0, 'f', 2));
}

void EdgeTool::traceContinue(int end, const edgecore::Vertex& Q)
{
	auto& P = m_tr.pts;
	edgecore::PointSource* src = traceSource();
	if (P.empty() || !src)
		return;
	const size_t n = P.size();
	const edgecore::Vertex E = end ? P.back() : P.front();
	const edgecore::Vertex prev = end ? P[n - 1 - std::min<size_t>(n - 1, 4)] : P[std::min<size_t>(n - 1, 4)];
	edgecore::Vertex endDir = unit3({E[0] - prev[0], E[1] - prev[1], E[2] - prev[2]});
	if (n < 2)
		endDir = unit3({Q[0] - E[0], Q[1] - E[1], Q[2] - E[2]});
	QApplication::setOverrideCursor(Qt::WaitCursor);
	edgecore::LineTemplate& tpl = end ? m_tr.tplF : m_tr.tplB;
	const edgecore::LineExtension X = edgecore::extendLine(*src, tpl, E, endDir, Q, traceParams());
	QApplication::restoreOverrideCursor();
	if (!X.ok)
		return;
	// scores: the bridge up to the click counts as sure, the traced part as measured
	std::vector<float> sc(X.pts.size() - X.forward.pts.size(), 1.f);
	sc.insert(sc.end(), X.forward.score.begin(), X.forward.score.end());
	sc.resize(X.pts.size(), 1.f);
	if (end)
	{
		P.insert(P.end(), X.pts.begin(), X.pts.end());
		m_tr.score.insert(m_tr.score.end(), sc.begin(), sc.end());
		for (size_t an = 0; an < m_tr.lines.size() && an < X.lines.size(); ++an)
			m_tr.lines[an].insert(m_tr.lines[an].end(), X.lines[an].begin(), X.lines[an].end());
	}
	else
	{
		P.insert(P.begin(), X.pts.rbegin(), X.pts.rend());
		m_tr.score.insert(m_tr.score.begin(), sc.rbegin(), sc.rend());
		for (size_t an = 0; an < m_tr.lines.size() && an < X.lines.size(); ++an)
			m_tr.lines[an].insert(m_tr.lines[an].begin(), X.lines[an].rbegin(), X.lines[an].rend());
		m_tr.seedA += int(X.pts.size());
		m_tr.seedB += int(X.pts.size());
	}
	m_tr.stop[end] = X.forward.stop, m_tr.stopScore[end] = X.forward.stopScore, m_tr.stopTurn[end] = X.forward.stopTurnDeg;
	m_tr.stage = 2;
	QString head = QString("Pokračovanie%1.").arg(X.corner ? QString(" s rohom") : QString());
	if (X.snapConfidence < 0.5f)
		head += "<br><font color='#c06000'>Kliknutý bod nesedí s profilom línie – skontroluj pokračovanie.</font>";
	traceShow();
	traceInfo(head);
}

void EdgeTool::traceForce()
{
	edgecore::PointSource* src = traceSource();
	if (!src || m_tr.stage != 2 || !m_tr.tplF.ok || m_tr.pts.size() < 2)
		return;
	auto bad = [](const std::string& s) { return s == "lost" || s == "turn" || s == "no points"; };
	const int end = bad(m_tr.stop[1]) ? 1 : (bad(m_tr.stop[0]) ? 0 : -1);
	if (end < 0)
		return;
	tracePushUndo();
	auto& P = m_tr.pts;
	const size_t n = P.size();
	const edgecore::Vertex E = end ? P.back() : P.front();
	const edgecore::Vertex prev = end ? P[n - 1 - std::min<size_t>(n - 1, 4)] : P[std::min<size_t>(n - 1, 4)];
	const edgecore::Vertex dir = unit3({E[0] - prev[0], E[1] - prev[1], E[2] - prev[2]});
	edgecore::LineTemplate& tpl = end ? m_tr.tplF : m_tr.tplB;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::LineTraceResult R = edgecore::traceLine(*src, tpl, E, dir, traceParams(), nullptr, m_trForceLen->value());
	QApplication::restoreOverrideCursor();
	if (R.pts.empty())
	{
		setInfo("<font color='#c03030'>Ani nasilu sa nedá pokračovať – za koncom nie sú body mračna.</font>");
		return;
	}
	if (end)
	{
		P.insert(P.end(), R.pts.begin(), R.pts.end());
		m_tr.score.insert(m_tr.score.end(), R.score.begin(), R.score.end());
		for (size_t an = 0; an < m_tr.lines.size() && an < R.lines.size(); ++an)
			m_tr.lines[an].insert(m_tr.lines[an].end(), R.lines[an].begin(), R.lines[an].end());
	}
	else
	{
		P.insert(P.begin(), R.pts.rbegin(), R.pts.rend());
		m_tr.score.insert(m_tr.score.begin(), R.score.rbegin(), R.score.rend());
		for (size_t an = 0; an < m_tr.lines.size() && an < R.lines.size(); ++an)
			m_tr.lines[an].insert(m_tr.lines[an].begin(), R.lines[an].rbegin(), R.lines[an].rend());
		m_tr.seedA += int(R.pts.size());
		m_tr.seedB += int(R.pts.size());
	}
	m_tr.stop[end] = R.stop, m_tr.stopScore[end] = R.stopScore, m_tr.stopTurn[end] = R.stopTurnDeg;
	traceShow();
	traceInfo(QString("Potlačené o %1 m (%2 m pridaných).").arg(m_trForceLen->value(), 0, 'f', 1).arg(R.length, 0, 'f', 2));
}

void EdgeTool::joinFragments()
{
	ccHObject* root = m_app->dbRootObject();
	if (!root || !m_cloud)
		return;
	bool ok = false;
	const double maxGap = QInputDialog::getDouble(m_app->getMainWindow(), QString::fromUtf8("Spojiť zlomky"),
	                                              QString::fromUtf8("Najväčšia medzera medzi koncami (m):"), 2.0, 0.05, 50.0, 2, &ok);
	if (!ok)
		return;
	const double maxAngle = 20.0 * M_PI / 180.0;
	struct Piece
	{
		std::vector<edgecore::ArcVertex> v;
		std::vector<unsigned> from; //!< ids of the original polylines
		bool alive = true;
	};
	std::vector<Piece> P;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POLY_LINE, true);
	for (ccHObject* o : all)
	{
		if (!o->isEnabled() || o->getMetaData("SN_layer").toString() != "LINIE")
			continue;
		bool visible = true;
		for (ccHObject* q = o->getParent(); q && q != root; q = q->getParent())
			visible = visible && q->isEnabled();
		auto* pl = static_cast<ccPolyline*>(o);
		if (!visible || pl->is2DMode() || pl->isClosed() || pl->size() < 2)
			continue;
		Piece C;
		C.v = arcmeta::read(pl);
		for (auto& a : C.v)
		{
			const CCVector3d L = m_cloud->toLocal3d(pl->toGlobal3d(CCVector3d(a.p[0], a.p[1], a.p[2])));
			a.p = {L.x, L.y, L.z};
		}
		C.from = {pl->getUniqueID()};
		P.push_back(std::move(C));
	}
	// direction at an end, pointing out of the line (over the last ~1 m)
	auto outDir = [](const std::vector<edgecore::ArcVertex>& v, bool atEnd) {
		const edgecore::Vertex E = atEnd ? v.back().p : v.front().p;
		edgecore::Vertex F = atEnd ? v[v.size() - 2].p : v[1].p;
		for (size_t k = 1; k < v.size(); ++k)
		{
			const edgecore::Vertex& q = atEnd ? v[v.size() - 1 - k].p : v[k].p;
			F = q;
			if (std::hypot(q[0] - E[0], q[1] - E[1]) > 1.0)
				break;
		}
		const double dx = E[0] - F[0], dy = E[1] - F[1], l = std::hypot(dx, dy);
		return l > 1e-9 ? std::array<double, 2>{dx / l, dy / l} : std::array<double, 2>{0, 0};
	};
	int joins = 0;
	while (true)
	{
		// the closest facing pair of ends
		double best = maxGap;
		int bi = -1, bj = -1, be = 0, bf = 0;
		for (size_t i = 0; i < P.size(); ++i)
			for (size_t j = 0; j < P.size(); ++j)
			{
				if (i == j || !P[i].alive || !P[j].alive)
					continue;
				for (int ei = 0; ei < 2; ++ei)
					for (int ej = 0; ej < 2; ++ej)
					{
						if (i > j && true)
							continue; // each pair once (both orientations are tried below)
						const edgecore::Vertex A = ei ? P[i].v.back().p : P[i].v.front().p;
						const edgecore::Vertex B = ej ? P[j].v.back().p : P[j].v.front().p;
						const double gx = B[0] - A[0], gy = B[1] - A[1], gap = std::hypot(gx, gy);
						if (gap >= best || std::fabs(B[2] - A[2]) > 0.3 + 0.05 * gap)
							continue;
						const auto da = outDir(P[i].v, ei == 1), db = outDir(P[j].v, ej == 1);
						// the two ends point at each other
						if (std::acos(std::clamp(-(da[0] * db[0] + da[1] * db[1]), -1.0, 1.0)) > maxAngle)
							continue;
						if (gap > 1e-6)
						{
							// B lies ahead of A (small side offset) and A ahead of B
							const double along = gx * da[0] + gy * da[1], side = std::fabs(-gx * da[1] + gy * da[0]);
							if (along <= 0 || side > std::max(0.05, 0.05 * gap))
								continue;
						}
						best = gap, bi = int(i), bj = int(j), be = ei, bf = ej;
					}
			}
		if (bi < 0)
			break;
		// i oriented to end at its joined end, j to start at its joined end
		std::vector<edgecore::ArcVertex> A = be ? P[size_t(bi)].v : edgecore::reversedArcs(P[size_t(bi)].v);
		std::vector<edgecore::ArcVertex> B = bf ? edgecore::reversedArcs(P[size_t(bj)].v) : P[size_t(bj)].v;
		A.back().bulge = 0; // the gap is bridged straight
		if (dist3(A.back().p, B.front().p) < 1e-4)
			A.pop_back();
		A.insert(A.end(), B.begin(), B.end());
		Piece M;
		M.v = std::move(A);
		M.from = P[size_t(bi)].from;
		M.from.insert(M.from.end(), P[size_t(bj)].from.begin(), P[size_t(bj)].from.end());
		P[size_t(bi)].alive = P[size_t(bj)].alive = false;
		P.push_back(std::move(M));
		++joins;
	}
	if (!joins)
	{
		setInfo(QString::fromUtf8("Žiadne zlomky na spojenie (medzera do %1 m, rovnaký smer).").arg(maxGap, 0, 'f', 2));
		return;
	}
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	std::vector<unsigned> hidden, ids;
	std::vector<ccHObject*> created;
	for (const Piece& M : P)
	{
		if (!M.alive || M.from.size() < 2)
			continue;
		const std::vector<edgecore::Vertex> shown = arcmeta::hasArcs(M.v) ? edgecore::densifyArcs(M.v, false, 0.003) : [&]() {
			std::vector<edgecore::Vertex> v;
			for (const auto& a : M.v)
				v.push_back(a.p);
			return v;
		}();
		double total = 0;
		for (size_t k = 1; k < shown.size(); ++k)
			total += dist3(shown[k - 1], shown[k]);
		++m_lineCounter;
		ccPolyline* pl = makePolyline(shown, false, QString::fromUtf8("Línia %1 (%2 m, spojená z %3)").arg(m_lineCounter).arg(total, 0, 'f', 2).arg(M.from.size()),
		                              ccColor::Rgba(255, 140, 0, 255), "LINIE", *m_cloud);
		if (!pl)
			continue;
		if (arcmeta::hasArcs(M.v))
			pl->setMetaData("SN_arcs", arcmeta::encode(M.v));
		pl->setWidth(2);
		group->addChild(pl);
		created.push_back(pl);
		ids.push_back(pl->getUniqueID());
		hidden.insert(hidden.end(), M.from.begin(), M.from.end());
	}
	for (unsigned id : hidden)
		if (ccHObject* o = root->find(id))
			o->setEnabled(false);
	addResults(created, newGroup, group);
	pushResult(ids, 6, hidden);
	const QString msg = QString::fromUtf8("Spojené: %1 línií z %2 kusov (medzera do %3 m)").arg(ids.size()).arg(hidden.size()).arg(maxGap, 0, 'f', 2);
	setInfo(msg + QString::fromUtf8(". Backspace = vrátiť."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

void EdgeTool::joinToExisting(std::vector<edgecore::ArcVertex>& A, bool& closed, double tol, std::vector<unsigned>& hidden, QStringList& joined)
{
	ccHObject* root = m_app->dbRootObject();
	if (!root || A.size() < 2 || closed)
		return;
	// the lines of this tool in the DB, in the local coordinates of the working cloud
	struct Cand
	{
		ccPolyline* pl;
		std::vector<edgecore::ArcVertex> v;
		bool closed;
	};
	std::vector<Cand> cands;
	ccHObject::Container all;
	root->filterChildren(all, true, CC_TYPES::POLY_LINE, true);
	for (ccHObject* o : all)
	{
		if (!o->isEnabled() || o->getMetaData("SN_layer").toString() != "LINIE")
			continue;
		auto* pl = static_cast<ccPolyline*>(o);
		if (pl->is2DMode() || pl->size() < 2)
			continue;
		Cand C{pl, arcmeta::read(pl), pl->isClosed()};
		for (auto& a : C.v)
		{
			const CCVector3d L = m_cloud->toLocal3d(pl->toGlobal3d(CCVector3d(a.p[0], a.p[1], a.p[2])));
			a.p = {L.x, L.y, L.z};
		}
		cands.push_back(std::move(C));
	}
	auto used = [&](const Cand& C) { return std::find(hidden.begin(), hidden.end(), C.pl->getUniqueID()) != hidden.end(); };
	for (int end = 0; end < 2; ++end)
	{
		const edgecore::Vertex E = end ? A.back().p : A.front().p;
		// 1. an end of an existing line: one polyline
		int bi = -1;
		bool bFirst = false;
		double bd = tol;
		for (size_t i = 0; i < cands.size(); ++i)
		{
			const Cand& C = cands[i];
			if (C.closed || used(C))
				continue;
			const double d0 = dist3(E, C.v.front().p), d1 = dist3(E, C.v.back().p);
			if (d0 <= bd)
				bd = d0, bi = int(i), bFirst = true;
			if (d1 <= bd)
				bd = d1, bi = int(i), bFirst = false;
		}
		if (bi >= 0)
		{
			std::vector<edgecore::ArcVertex> B = cands[size_t(bi)].v;
			if (end == 0)
			{
				// B must end where A starts
				if (bFirst)
					B = edgecore::reversedArcs(B);
				B.pop_back();
				A.insert(A.begin(), B.begin(), B.end());
			}
			else
			{
				// B must start where A ends
				if (!bFirst)
					B = edgecore::reversedArcs(B);
				A.back().p = B.front().p;
				A.back().bulge = B.front().bulge;
				A.insert(A.end(), B.begin() + 1, B.end());
			}
			hidden.push_back(cands[size_t(bi)].pl->getUniqueID());
			joined << cands[size_t(bi)].pl->getName();
			continue;
		}
		// 2. near another part of a line: the end is moved onto it (T-junction)
		double best = tol;
		edgecore::Vertex snap = E;
		for (const Cand& C : cands)
		{
			if (used(C))
				continue;
			const std::vector<edgecore::Vertex> D = edgecore::densifyArcs(C.v, C.closed, 0.002);
			for (size_t k = 0; k + 1 < D.size() + (C.closed ? 1 : 0); ++k)
			{
				const auto& a = D[k];
				const auto& b = D[(k + 1) % D.size()];
				const edgecore::Vertex ab = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
				const double l2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
				const double t = l2 > 0 ? std::max(0.0, std::min(1.0, ((E[0] - a[0]) * ab[0] + (E[1] - a[1]) * ab[1] + (E[2] - a[2]) * ab[2]) / l2)) : 0;
				const edgecore::Vertex X = lerp3(a, b, t);
				const double d = dist3(X, E);
				if (d < best)
					best = d, snap = X;
			}
		}
		if (best < tol)
		{
			(end ? A.back().p : A.front().p) = snap;
			joined << QString::fromUtf8("T-spoj");
		}
	}
	// both ends on the same place: a closed line
	if (A.size() > 3 && dist3(A.front().p, A.back().p) <= tol)
	{
		A.pop_back();
		closed = true;
	}
}

void EdgeTool::traceFinish()
{
	if (m_tr.stage < 2 || m_tr.pts.size() < 2)
	{
		traceDiscard();
		return;
	}
	const edgecore::LineTraceParams p = traceParams();
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_lineCounter;
	const size_t nl = m_tr.lines.size();
	auto* holder = nl > 1 ? new ccHObject(QString("Línie %1 (%2)").arg(m_lineCounter).arg(nl)) : nullptr;
	ccHObject* parent = holder ? holder : group;
	ccPolyline* single = nullptr;
	QStringList msg;
	std::vector<unsigned> hidden;
	const bool arcs = m_trShape->currentIndex() == 1;
	const double tol = std::max(0.005, m_trTol->value() / 100.0);
	// vertices clicked by hand stay exactly where they are: the traced parts between them are
	// simplified / fitted with arcs on their own
	auto fitRun = [&](const std::vector<edgecore::Vertex>& run) {
		std::vector<edgecore::ArcVertex> R;
		if (run.size() <= 2)
		{
			for (const auto& v : run)
				R.push_back({v, 0.0});
			return R;
		}
		if (arcs)
			return edgecore::fitLinesArcs(run, tol);
		const std::vector<edgecore::Vertex> L = m_trTol->value() > 0 ? edgecore::simplifyPolyline(run, m_trTol->value() / 100.0) : run;
		for (const auto& v : L)
			R.push_back({v, 0.0});
		return R;
	};
	// painted stripes: dashes are separate pieces (a jump between stations = a gap that was crossed),
	// their ends are put where the paint ends, the outline is measured along them
	edgecore::PointSource* tsrc = traceSource();
	const int paintMode = m_trPaint->currentIndex(); // 0 axis, 1 outline, 2 both
	const double jump = double(p.maxGap) + 2.0 * double(p.step);
	std::vector<std::pair<ccPolyline*, QString>> made;
	m_lastMarkingType.clear();
	for (size_t an = 0; an < nl; ++an)
	{
		const auto& srcLine = m_tr.lines[an];
		if (srcLine.size() < 2)
			continue;
		const edgecore::LineTemplate& T = m_tr.tplF;
		const bool stripe = tsrc && !m_tr.manual && an < T.features.size() && T.features[an].kind == edgecore::FEAT_STRIPE;
		std::vector<bool> hardAll(srcLine.size(), false);
		for (size_t k = 0; k < srcLine.size() && k < m_tr.score.size(); ++k)
			hardAll[k] = m_tr.score[k] < 0;
		// kerb / step height along a line on a corner of two surfaces (stations, chainage)
		QString heightTxt;
		QVariantMap heightMeta;
		if (tsrc && !stripe && !m_tr.manual && an < T.features.size() && T.features[an].kind == edgecore::FEAT_CORNER)
		{
			const std::vector<double> hs = edgecore::stepHeights(*tsrc, srcLine);
			std::vector<double> valid, ch(srcLine.size(), 0.0);
			for (size_t k = 1; k < srcLine.size(); ++k)
				ch[k] = ch[k - 1] + dist3(srcLine[k], srcLine[k - 1]);
			for (double h : hs)
				if (!std::isnan(h))
					valid.push_back(h);
			if (valid.size() >= 5)
			{
				std::sort(valid.begin(), valid.end());
				const double med = valid[valid.size() / 2], lo = valid[valid.size() / 20], hi = valid[valid.size() - 1 - valid.size() / 20];
				if (med >= 0.02 && med <= 0.6)
				{
					// lowered stretches (driveways): well under the usual height for at least 1 m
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
					heightTxt = QString::fromUtf8("výška %1–%2 cm (typ. %3)").arg(lo * 100, 0, 'f', 0).arg(hi * 100, 0, 'f', 0).arg(med * 100, 0, 'f', 0);
					if (!low.isEmpty())
						heightTxt += QString::fromUtf8(", znížené: ") + low.join(", ");
					heightMeta["SN_stepHeight"] = med;
					heightMeta["SN_stepHeightMin"] = lo;
					heightMeta["SN_stepHeightMax"] = hi;
					if (!low.isEmpty())
						heightMeta["SN_lowered"] = low.join("; ");
				}
			}
		}
		const size_t madeBefore = made.size();
		std::vector<double> pieceLen;
		std::vector<std::pair<edgecore::Vertex, edgecore::Vertex>> pieceEnds;
		// pieces
		std::vector<std::pair<size_t, size_t>> pieces; // [first, last]
		{
			size_t p0 = 0;
			for (size_t k = 1; k < srcLine.size(); ++k)
				if (stripe && !hardAll[k] && !hardAll[k - 1] && dist3(srcLine[k], srcLine[k - 1]) > jump)
					pieces.push_back({p0, k - 1}), p0 = k;
			pieces.push_back({p0, srcLine.size() - 1});
		}
		for (size_t pc = 0; pc < pieces.size(); ++pc)
		{
			const size_t i0 = pieces[pc].first, i1 = pieces[pc].second;
			if (i1 <= i0)
				continue;
			std::vector<edgecore::Vertex> base(srcLine.begin() + std::ptrdiff_t(i0), srcLine.begin() + std::ptrdiff_t(i1 + 1));
			std::vector<bool> hard(hardAll.begin() + std::ptrdiff_t(i0), hardAll.begin() + std::ptrdiff_t(i1 + 1));
			// ends of the paint (not at hand-placed vertices, not where the line was cut by hand)
			if (stripe && base.size() >= 4)
			{
				for (int e = 0; e < 2; ++e)
				{
					const bool atLineEnd = e == 0 ? pc == 0 : pc + 1 == pieces.size();
					const std::string& why = m_tr.stop[e];
					if ((e == 0 ? hard.front() : hard.back()) || (atLineEnd && (why == "manual" || why == "hand")))
						continue;
					const size_t n = base.size();
					const size_t in = e ? n - 1 - std::min<size_t>(2, n - 1) : std::min<size_t>(2, n - 1);
					const size_t farIdx = e ? n - 1 - std::min<size_t>(10, n - 1) : std::min<size_t>(10, n - 1);
					const edgecore::Vertex d = {base[in][0] - base[farIdx][0], base[in][1] - base[farIdx][1], base[in][2] - base[farIdx][2]};
					bool found = false;
					const edgecore::Vertex E = edgecore::stripeEnd(*tsrc, T, base[in], d, 0.5, &found);
					if (!found)
						continue;
					// the stations past the inner one are replaced by the exact end
					if (e)
					{
						base.resize(in + 1), hard.resize(in + 1);
						base.push_back(E), hard.push_back(false);
					}
					else
					{
						base.erase(base.begin(), base.begin() + std::ptrdiff_t(in)), hard.erase(hard.begin(), hard.begin() + std::ptrdiff_t(in));
						base.insert(base.begin(), E), hard.insert(hard.begin(), false);
					}
				}
			}
			const double len = polyLength(base);
			if (stripe)
				pieceLen.push_back(len), pieceEnds.push_back({base.front(), base.back()});
			bool closed = pieces.size() == 1 && base.size() > 3 && len > 2.0 && dist3(base.front(), base.back()) < 1.5 * double(p.step);
			const QString pname = pieces.size() > 1 ? QString(" úsek %1").arg(pc + 1) : QString();
			const QString lname = nl > 1 ? QString("Línia %1.%2%3").arg(m_lineCounter).arg(an + 1).arg(pname) : QString("Línia %1%2").arg(m_lineCounter).arg(pname);
			// outline of the paint: width measured at the stations (running median), both edges + the ends
			if (stripe && paintMode > 0 && base.size() >= 2)
			{
				const size_t n = base.size();
				std::vector<double> w(n, T.features[an].width);
				std::vector<double> meas;
				std::vector<int> have(n, 0);
				for (size_t k = 0; k < n; ++k)
				{
					const size_t ka = k ? k - 1 : 0, kb = std::min(n - 1, k + 1);
					const edgecore::Vertex d = {base[kb][0] - base[ka][0], base[kb][1] - base[ka][1], base[kb][2] - base[ka][2]};
					edgecore::Vertex c;
					double wk = 0;
					if (k > 0 && k + 1 < n && edgecore::stripeAt(*tsrc, T, an, base[k], d, c, wk))
						w[k] = wk, have[k] = 1;
				}
				std::vector<double> ws(n);
				for (size_t k = 0; k < n; ++k)
				{
					meas.clear();
					for (size_t j = k >= 10 ? k - 10 : 0; j < std::min(n, k + 11); ++j)
						if (have[j])
							meas.push_back(w[j]);
					if (meas.empty())
						ws[k] = T.features[an].width;
					else
					{
						std::nth_element(meas.begin(), meas.begin() + std::ptrdiff_t(meas.size() / 2), meas.end());
						ws[k] = meas[meas.size() / 2];
					}
				}
				std::vector<edgecore::Vertex> left, right;
				for (size_t k = 0; k < n; ++k)
				{
					const size_t ka = k ? k - 1 : 0, kb = std::min(n - 1, k + 1);
					double tx = base[kb][0] - base[ka][0], ty = base[kb][1] - base[ka][1];
					const double tl = std::hypot(tx, ty);
					if (tl < 1e-9)
						continue;
					tx /= tl, ty /= tl;
					const double h = 0.5 * ws[k];
					left.push_back({base[k][0] - ty * h, base[k][1] + tx * h, base[k][2]});
					right.push_back({base[k][0] + ty * h, base[k][1] - tx * h, base[k][2]});
				}
				if (left.size() >= 2)
				{
					std::vector<edgecore::Vertex> ring = closed ? left : left;
					if (closed)
					{
						// a closed line: two separate closed edges
						for (auto* side : {&left, &right})
						{
							std::vector<edgecore::Vertex> S2 = m_trTol->value() > 0 ? edgecore::simplifyPolyline(*side, m_trTol->value() / 100.0) : *side;
							ccPolyline* pl = makePolyline(S2, true, lname + " – okraj", ccColor::Rgba(255, 220, 0, 255), "ZNACENIE", *m_cloud);
							if (pl)
								made.push_back({pl, QString("okraj %1 m").arg(polyLength(S2), 0, 'f', 2)});
						}
					}
					else
					{
						ring.insert(ring.end(), right.rbegin(), right.rend());
						std::vector<edgecore::Vertex> S2 = ring;
						if (m_trTol->value() > 0)
						{
							// simplify each edge on its own (the four corners stay)
							std::vector<edgecore::Vertex> L2 = edgecore::simplifyPolyline(left, m_trTol->value() / 200.0);
							std::vector<edgecore::Vertex> R2 = edgecore::simplifyPolyline(right, m_trTol->value() / 200.0);
							S2 = L2;
							S2.insert(S2.end(), R2.rbegin(), R2.rend());
						}
						ccPolyline* pl = makePolyline(S2, true, lname + QString(" – obrys (š. %1 cm)").arg(100.0 * ws[n / 2], 0, 'f', 1), ccColor::Rgba(255, 220, 0, 255), "ZNACENIE", *m_cloud);
						if (pl)
							made.push_back({pl, QString("obrys %1 × %2 cm").arg(len, 0, 'f', 2).arg(100.0 * ws[n / 2], 0, 'f', 1)});
					}
				}
				if (paintMode == 1)
					continue;
			}
			if (closed)
				base.push_back(base.front()), hard.push_back(hard.front()); // the fit closes exactly
			std::vector<edgecore::ArcVertex> A;
			size_t r0 = 0;
			for (size_t k = 1; k < base.size(); ++k)
				if (hard[k] || k + 1 == base.size())
				{
					const std::vector<edgecore::Vertex> run(base.begin() + std::ptrdiff_t(r0), base.begin() + std::ptrdiff_t(k + 1));
					std::vector<edgecore::ArcVertex> R = fitRun(run);
					if (!A.empty())
						A.pop_back(); // the shared vertex comes again as the first one of this run
					A.insert(A.end(), R.begin(), R.end());
					r0 = k;
				}
			if (closed && A.size() > 2)
				A.pop_back();
			QStringList joined;
			if (m_trJoinOn->isChecked() && pieces.size() == 1)
				joinToExisting(A, closed, m_trJoinTol->value(), hidden, joined);
			const std::vector<edgecore::Vertex> shown = arcmeta::hasArcs(A) ? edgecore::densifyArcs(A, closed, 0.003) : [&]() {
				std::vector<edgecore::Vertex> v;
				for (const auto& a : A)
					v.push_back(a.p);
				return v;
			}();
			double total = 0;
			for (size_t k = 1; k < shown.size(); ++k)
				total += dist3(shown[k - 1], shown[k]);
			ccPolyline* pl = makePolyline(shown, closed, lname + QString(" (%1 m)").arg(total, 0, 'f', 2) + (heightTxt.isEmpty() ? QString() : "  " + heightTxt),
			                              ccColor::Rgba(255, 140, 0, 255), "LINIE", *m_cloud);
			if (!pl)
				continue;
			for (auto it = heightMeta.begin(); it != heightMeta.end(); ++it)
				pl->setMetaData(it.key(), it.value());
			int nArcs = 0;
			for (const auto& a : A)
				nArcs += a.bulge != 0.0 ? 1 : 0;
			if (nArcs)
				pl->setMetaData("SN_arcs", arcmeta::encode(A));
			made.push_back({pl, QString("%1 m, %2 vrcholov%3%4%5")
			                        .arg(total, 0, 'f', 3)
			                        .arg(A.size())
			                        .arg(nArcs ? QString(", %1 oblúkov").arg(nArcs) : QString())
			                        .arg(closed ? ", uzavretá" : "")
			                        .arg(joined.isEmpty() ? QString() : QString(", napojená: %1").arg(joined.join(", ")))
			                        + (heightTxt.isEmpty() ? QString() : ", " + heightTxt)});
		}
		// type of the marking (idea from MLS road-marking extraction: classify by the dimensions):
		// solid / dashed with dash and gap length, width
		if (stripe && !pieceLen.empty() && made.size() > madeBefore)
		{
			const double width = an < T.features.size() ? T.features[an].width : 0;
			QString type;
			if (pieceLen.size() == 1)
				type = QString::fromUtf8("plná, š. %1 cm").arg(width * 100, 0, 'f', 0);
			else
			{
				std::vector<double> L = pieceLen, G;
				for (size_t k = 1; k < pieceEnds.size(); ++k)
					G.push_back(dist3(pieceEnds[k - 1].second, pieceEnds[k].first));
				std::sort(L.begin(), L.end());
				std::sort(G.begin(), G.end());
				type = QString::fromUtf8("prerušovaná %1 / %2 m, š. %3 cm").arg(L[L.size() / 2], 0, 'f', 1).arg(G[G.size() / 2], 0, 'f', 1).arg(width * 100, 0, 'f', 0);
			}
			for (size_t k = madeBefore; k < made.size(); ++k)
			{
				made[k].first->setMetaData("SN_marking", type);
				if (k == madeBefore)
					made[k].second += ", " + type;
			}
			if (holder)
				holder->setName(holder->getName() + "  " + type);
			else if (made.size() - madeBefore > 1)
				m_lastMarkingType = type;
		}
	}
	if (!holder && made.size() > 1)
	{
		holder = new ccHObject(QString("Línia %1 (%2 častí)").arg(m_lineCounter).arg(made.size()) + (m_lastMarkingType.isEmpty() ? QString() : "  " + m_lastMarkingType));
		parent = holder;
	}
	for (auto& m : made)
	{
		m.first->setWidth(2);
		parent->addChild(m.first);
		single = m.first;
	}
	if (made.size() <= 4)
		for (auto& m : made)
			msg << m.second;
	else if (!made.empty())
		msg << QString("%1 častí").arg(made.size());
	if (msg.isEmpty())
	{
		delete holder;
		if (newGroup)
		{
			delete group;
			m_groupID = 0;
		}
		--m_lineCounter;
		traceDiscard();
		return;
	}
	// joined lines are hidden (removing this result shows them again)
	ccHObject* root = m_app->dbRootObject();
	for (unsigned id : hidden)
		if (ccHObject* o = root ? root->find(id) : nullptr)
			o->setEnabled(false);
	ccHObject* result = holder ? static_cast<ccHObject*>(holder) : static_cast<ccHObject*>(single);
	if (holder)
		group->addChild(holder);
	addResult(result, newGroup, group);
	pushResult({result->getUniqueID()}, 6, hidden);
	m_app->dispToConsole(tag() + QString("Línia %1: %2").arg(m_lineCounter).arg(msg.join("; ")));
	const bool manual = !traceAuto();
	traceDiscard();
	setInfo(QString("Línia %1 uložená (%2). Klikni %3 ďalšej línie.").arg(m_lineCounter).arg(msg.join("; "), manual ? "prvý vrchol" : "<b>prvý bod</b>"));
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// section (profile window)

void EdgeTool::sectionClick(const float click[3])
{
	const edgecore::Vertex Q = {click[0], click[1], click[2]};
	if (m_secStage == 0)
	{
		m_secA = Q;
		m_secStage = 1;
		edgecore::Plane mark;
		mark.members = {m_index->nearest(click)};
		showPreview(0, &mark);
		if (!m_preview.empty() && m_preview[0])
			m_preview[0]->setPointSize(10);
		setInfo("Klikni <b>koniec</b> osi rezu.");
		refresh();
		return;
	}
	m_secStage = 0;
	clearPreviews();
	const double L = std::hypot(Q[0] - m_secA[0], Q[1] - m_secA[1]);
	if (L < 0.1)
	{
		setInfo("Os rezu je príliš krátka – klikni <b>začiatok</b> znova.");
		refresh();
		return;
	}
	const edgecore::Vertex A = m_secA;
	QTimer::singleShot(0, this, [this, A, Q]() { openProfile(A, Q); });
}

void EdgeTool::openProfile(const edgecore::Vertex& a, const edgecore::Vertex& b)
{
	if (!m_cloud)
		return;
	// horizontal frame of the section: u along a -> b, w across; v = height
	const double L = std::hypot(b[0] - a[0], b[1] - a[1]);
	const double tx = (b[0] - a[0]) / L, ty = (b[1] - a[1]) / L;
	const float* X = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	const size_t n = m_cloud->size();
	const bool rgb = m_cloud->hasColors();
	// the permanent clip applies to the profile too (local heights of this cloud)
	const bool clipOn = slamclip::active();
	const double clipLo = (clipOn && slamclip::state().useBottom) ? m_cloud->toLocal3d(CCVector3d(0, 0, slamclip::state().bottom)).z : -1e300;
	const double clipHi = (clipOn && slamclip::state().useTop) ? m_cloud->toLocal3d(CCVector3d(0, 0, slamclip::state().top)).z : 1e300;
	// extent along the section: between the clicks (box) or through the whole cloud (plane)
	double u0 = -0.3, u1 = L + 0.3;
	if (m_secMode && m_secMode->currentIndex() == 1)
	{
		CCVector3 mn, mx;
		m_cloud->getBoundingBox(mn, mx);
		u0 = 1e300, u1 = -1e300;
		for (double cx : {double(mn.x), double(mx.x)})
			for (double cy : {double(mn.y), double(mx.y)})
			{
				const double u = (cx - a[0]) * tx + (cy - a[1]) * ty;
				u0 = std::min(u0, u), u1 = std::max(u1, u);
			}
	}
	auto collect = [&](double slab) {
		std::vector<ProfileView::Pt> out;
		auto take = [&](size_t i) {
			const double dx = X[3 * i] - a[0], dy = X[3 * i + 1] - a[1];
			const double u = dx * tx + dy * ty;
			if (u < u0 || u > u1)
				return;
			if (std::fabs(-dx * ty + dy * tx) > slab || X[3 * i + 2] < clipLo || X[3 * i + 2] > clipHi || slamclip::hiddenByShape(m_cloud, unsigned(i)))
				return;
			unsigned c = 0xD0D0D0u;
			if (rgb)
			{
				const ccColor::Rgba& q = m_cloud->getPointColor(unsigned(i));
				c = (unsigned(q.r) << 16) | (unsigned(q.g) << 8) | unsigned(q.b);
			}
			out.push_back({float(u), X[3 * i + 2], c});
		};
		// only the 6 m tiles along the section (run index of the line tracing source)
		auto* tiles = dynamic_cast<edgecore::TileSource*>(traceSource());
		if (tiles)
		{
			const double ex = slab;
			const double ax = a[0] + u0 * tx, ay = a[1] + u0 * ty, bx = a[0] + u1 * tx, by = a[1] + u1 * ty;
			const double bx0 = std::min(ax, bx) - ex, bx1 = std::max(ax, bx) + ex;
			const double by0 = std::min(ay, by) - ex, by1 = std::max(ay, by) + ex;
			tiles->forEachIn(bx0, by0, bx1, by1, take);
		}
		else
			for (size_t i = 0; i < n; ++i)
				take(i);
		// too many to draw quickly: thinned out evenly
		if (out.size() > 3000000)
		{
			const size_t s = out.size() / 3000000 + 1;
			size_t k = 0;
			for (size_t i = 0; i < out.size(); i += s)
				out[k++] = out[i];
			out.resize(k);
		}
		if (!rgb)
		{
			double lo = 1e300, hi = -1e300;
			for (const auto& p : out)
				lo = std::min(lo, double(p.v)), hi = std::max(hi, double(p.v));
			for (auto& p : out)
				p.rgb = rampColor(hi > lo ? (p.v - lo) / (hi - lo) : 0.5);
		}
		return out;
	};

	QDialog dlg(m_app->getMainWindow());
	dlg.setWindowTitle(QString("Rez %1 – dĺžka %2 m").arg(m_secCounter + 1).arg(L, 0, 'f', 2));
	dlg.resize(1100, 600);
	auto* v = new QVBoxLayout(&dlg);
	auto* view = new ProfileView;
	ccPointCloud* cloud = m_cloud;
	view->setVLabel([cloud, a](double z) { return cloud->toGlobal3d(CCVector3d(a[0], a[1], z)).z; });
	QApplication::setOverrideCursor(Qt::WaitCursor);
	view->setPoints(collect(m_secSlab->value() / 100.0));
	QApplication::restoreOverrideCursor();
	auto* measure = new QRadioButton("Merať (2 kliky)");
	auto* draw = new QRadioButton("Kresliť polylíniu");
	measure->setChecked(true);
	auto* snap = new QCheckBox("Prichytiť na body (8 px)");
	snap->setChecked(true);
	auto* slab = new QDoubleSpinBox;
	slab->setRange(1, 100);
	slab->setSuffix(" cm");
	slab->setValue(m_secSlab->value());
	slab->setToolTip("Polovičná hrúbka rezu");
	auto* btnNext = new QPushButton("Nová polylínia");
	btnNext->setToolTip("Ukončí kreslenú polylíniu a začne ďalšiu (aj Enter)");
	auto* saveAxis = new QCheckBox("Uložiť aj os rezu");
	saveAxis->setChecked(true);
	auto* row = new QHBoxLayout;
	row->addWidget(measure);
	row->addWidget(draw);
	row->addWidget(snap);
	row->addWidget(new QLabel("Hrúbka ±"));
	row->addWidget(slab);
	row->addStretch();
	row->addWidget(btnNext);
	v->addLayout(row);
	v->addWidget(view, 1);
	auto* help = new QLabel("Ľavý klik = bod (meranie / vrchol), pravý klik = odobrať posledný vrchol, koliesko = zväčšiť, ťahanie = posun. "
	                        "Uložiť = nakreslené polylínie do 3D (vrstva REZY).");
	help->setWordWrap(true);
	v->addWidget(help);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	bb->button(QDialogButtonBox::Ok)->setText("Uložiť");
	QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	v->addWidget(bb);
	auto finishCurrent = [view]() {
		if (view->current.size() >= 2)
			view->polylines.push_back(view->current);
		view->current.clear();
		view->update();
	};
	view->onClick = [&, view](double u, double w, Qt::MouseButton btn, Qt::KeyboardModifiers) {
		QPointF q(u, w);
		if (btn == Qt::LeftButton && snap->isChecked())
			view->nearestPoint(u, w, 8.0, q);
		if (measure->isChecked())
		{
			if (btn == Qt::RightButton)
				view->measure.clear();
			else
			{
				if (view->measure.size() >= 2)
					view->measure.clear();
				view->measure.push_back(q);
			}
		}
		else
		{
			if (btn == Qt::RightButton)
			{
				if (!view->current.empty())
					view->current.pop_back();
				else if (!view->polylines.empty())
				{
					view->current = view->polylines.back();
					view->polylines.pop_back();
				}
			}
			else
				view->current.push_back(q);
		}
		view->hud = QString("Polylínie: %1%2").arg(view->polylines.size()).arg(view->current.empty() ? QString() : QString(" + rozkreslená (%1 vrcholov)").arg(view->current.size()));
		view->update();
	};
	QObject::connect(btnNext, &QPushButton::clicked, &dlg, finishCurrent);
	QObject::connect(draw, &QRadioButton::toggled, &dlg, [view](bool) {
		view->measure.clear();
		view->update();
	});
	QObject::connect(slab, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&, view](double s) {
		QApplication::setOverrideCursor(Qt::WaitCursor);
		view->setPoints(collect(s / 100.0), false);
		QApplication::restoreOverrideCursor();
	});
	if (dlg.exec() != QDialog::Accepted)
	{
		setInfo("Rez zatvorený bez uloženia. Klikni <b>začiatok</b> ďalšieho rezu.");
		return;
	}
	m_secSlab->setValue(slab->value());
	finishCurrent();
	auto to3d = [&](const QPointF& q) { return edgecore::Vertex{a[0] + q.x() * tx, a[1] + q.x() * ty, q.y()}; };
	if (view->polylines.empty() && !saveAxis->isChecked())
	{
		setInfo("Nič na uloženie. Klikni <b>začiatok</b> ďalšieho rezu.");
		return;
	}
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_secCounter;
	auto* holder = new ccHObject(QString("Rez %1 (%2 m)").arg(m_secCounter).arg(L, 0, 'f', 2));
	const ccColor::Rgba col(0, 200, 255, 255);
	for (size_t k = 0; k < view->polylines.size(); ++k)
	{
		std::vector<edgecore::Vertex> P3;
		for (const QPointF& q : view->polylines[k])
			P3.push_back(to3d(q));
		if (ccPolyline* pl = makePolyline(P3, false, QString("Profil %1.%2 (%3 m)").arg(m_secCounter).arg(k + 1).arg(polyLength(P3), 0, 'f', 2), col, "REZY", *m_cloud))
			holder->addChild(pl);
	}
	if (saveAxis->isChecked())
		if (ccPolyline* pl = makePolyline({a, {b[0], b[1], a[2]}}, false, QString("Os rezu %1").arg(m_secCounter), ccColor::Rgba(120, 120, 255, 255), "REZY", *m_cloud))
			holder->addChild(pl);
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 9);
	setInfo(QString("Rez %1 uložený (%2 polylínií). Klikni <b>začiatok</b> ďalšieho rezu.").arg(m_secCounter).arg(view->polylines.size()));
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// floor plan

void EdgeTool::makeFloorPlan(const float click[3])
{
	if (!ensureSegmentation())
		return;
	edgecore::FloorPlanParams fp;
	fp.cutAbove = m_planCut->value();
	fp.gap = m_planGap->value();
	fp.joinDist = m_joinDist->value();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::FloorPlan F = edgecore::floorPlan(*m_index, m_seg[0].valid() ? m_seg[0] : m_seg[segSlot()], click, fp);
	QApplication::restoreOverrideCursor();
	if (!F.ok || F.lines.empty())
	{
		setInfo(QString("<font color='#c03030'>%1</font>")
		            .arg(F.error == "click on the floor" ? QString("Klikni na podlahu (vodorovnú plochu s normálou hore).")
		                                                 : (F.error.empty() ? QString("V reze sa nenašli žiadne steny.") : QString::fromStdString(F.error))));
		return;
	}
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	++m_planCounter;
	const CCVector3d gz = m_cloud->toGlobal3d(CCVector3d(click[0], click[1], F.floorZ));
	auto* holder = new ccHObject(QString("Pôdorys %1 (podlaha %2 m, rez +%3 m)").arg(m_planCounter).arg(gz.z, 0, 'f', 2).arg(fp.cutAbove, 0, 'f', 2));
	const ccColor::Rgba col(255, 230, 0, 255);
	double total = 0;
	for (size_t i = 0; i < F.lines.size(); ++i)
	{
		const bool closed = i < F.closed.size() && F.closed[i];
		const double len = lengthOf(F.lines[i], closed);
		total += len;
		if (ccPolyline* pl = makePolyline(F.lines[i], closed, QString("%1 %2 (%3 m)").arg(closed ? "Obrys" : "Stena").arg(i + 1).arg(len, 0, 'f', 2), col, "PODORYS", *m_cloud))
			holder->addChild(pl);
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 8);
	const QString msg = QString("Pôdorys %1: %2 polylínií (%3 úsekov stien, %4 rohov), spolu %5 m, rez vo výške %6 m")
	                        .arg(m_planCounter)
	                        .arg(F.lines.size())
	                        .arg(F.segments)
	                        .arg(F.corners)
	                        .arg(total, 0, 'f', 2)
	                        .arg(m_cloud->toGlobal3d(CCVector3d(click[0], click[1], F.cutZ)).z, 0, 'f', 2);
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + ".<br>Klikni na podlahu ďalšieho podlažia (Backspace = odstrániť).");
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// wireframe of a building

bool EdgeTool::ensureWallScene()
{
	if (!ensureSegmentation() || !m_seg[0].valid())
		return false;
	if (m_wallSceneValid)
		return true;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	m_wallSceneValid = m_wallScene.build(*m_index, m_seg[0]);
	QApplication::restoreOverrideCursor();
	return m_wallSceneValid;
}

int EdgeTool::frameFind(int32_t region) const
{
	for (size_t i = 0; i < m_frameWalls.size(); ++i)
	{
		const std::vector<int32_t>& r = m_frameWalls[i].wall.regions;
		if (std::find(r.begin(), r.end(), region) != r.end())
			return int(i);
	}
	return -1;
}

void EdgeTool::frameClick(const float click[3])
{
	const bool merge = mergeRequested();
	if (merge && m_mergeNext->isChecked())
		m_mergeNext->setChecked(false); // one click only
	if (!ensureWallScene())
		return;
	const int32_t region = edgecore::regionAt(*m_index, m_seg[0], click);
	if (!m_wallScene.isWall(region))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Tu nie je zvislá rovná stena.</font><br>Klikni na rovnú časť steny."));
		return;
	}
	const int known = frameFind(region);
	if (known >= 0)
	{
		m_list->setCurrentRow(known);
		setInfo(QString::fromUtf8("Táto plocha už patrí k stene %1.").arg(known + 1));
		return;
	}
	QString note;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const wallframe::Params wp;
	int row = m_list->currentRow();
	if (merge && !m_frameWalls.empty())
	{
		if (row < 0 || size_t(row) >= m_frameWalls.size())
			row = int(m_frameWalls.size()) - 1;
		FrameWall W = m_frameWalls[size_t(row)];
		W.marked.push_back(region);
		W.wall = wallframe::makeWall(m_wallScene, W.marked, wp);
		if (W.wall.ok)
		{
			m_frameWalls[size_t(row)] = std::move(W);
			note = QString::fromUtf8("Plocha pridaná k stene %1.").arg(row + 1);
		}
		else
			note = QString::fromUtf8("Plocha sa k stene %1 nedala pridať.").arg(row + 1);
	}
	else
	{
		FrameWall W;
		W.marked = {region};
		W.wall = wallframe::makeWall(m_wallScene, W.marked, wp);
		if (W.wall.ok)
		{
			m_frameWalls.push_back(std::move(W));
			row = int(m_frameWalls.size()) - 1;
			if (m_frameWalls.size() == 1 && m_frameAuto->isChecked())
				frameAddNeighbours(0, note);
		}
		else
			note = QString::fromUtf8("<font color='#c03030'>Plocha je na stenu príliš malá.</font>");
	}
	QApplication::restoreOverrideCursor();
	frameChanged(note);
	if (row >= 0 && row < m_list->count())
		m_list->setCurrentRow(row);
}

bool EdgeTool::frameAddNeighbours(size_t from, QString& note)
{
	if (from >= m_frameWalls.size() || !ensureWallScene())
		return false;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const wallframe::Params wp;
	bool closed = false;
	size_t added = 0;
	for (int32_t r : wallframe::chain(m_wallScene, m_frameWalls[from].marked.front(), wp, &closed))
	{
		if (frameFind(r) >= 0)
			continue;
		FrameWall W;
		W.marked = {r};
		W.wall = wallframe::makeWall(m_wallScene, W.marked, wp);
		if (!W.wall.ok)
			continue;
		m_frameWalls.push_back(std::move(W));
		++added;
	}
	QApplication::restoreOverrideCursor();
	note = !added ? QString::fromUtf8("Ďalšie susedné steny sa nenašli, doklikaj ich.")
	              : QString::fromUtf8("Nájdené susedné steny: %1%2.").arg(added).arg(closed ? QString::fromUtf8(", obrys domu je uzavretý") : QString());
	return added > 0;
}

QString EdgeTool::frameHint() const
{
	return m_frameAuto->isChecked() ? QString::fromUtf8("Klikni na jednu <b>stenu</b> domu, susedné steny sa navrhnú.")
	                                : QString::fromUtf8("Klikaj <b>steny</b> budovy, potom <b>Enter</b>.");
}

void EdgeTool::frameChanged(const QString& note)
{
	clearPreviews();
	for (size_t i = 0; i < m_frameWalls.size(); ++i)
	{
		const edgecore::Plane P = m_frameWalls[i].wall.plane();
		showPreview(int(i), &P);
	}
	refreshPlaneList();
	const QString next = m_frameWalls.empty() ? frameHint()
	                                          : QString::fromUtf8("Steny: %1. Skontroluj ich, chýbajúcu doklikni, zlú odober (Delete). <b>Enter</b> = nakresliť.").arg(m_frameWalls.size());
	setInfo(note.isEmpty() ? next : note + "<br>" + next);
	refresh();
}

void EdgeTool::frameRemoveWall(int index)
{
	if (index < 0 || size_t(index) >= m_frameWalls.size())
		return;
	m_frameWalls.erase(m_frameWalls.begin() + index);
	frameChanged();
}

void EdgeTool::frameReset()
{
	m_frameWalls.clear();
	frameChanged();
}

std::vector<unsigned> EdgeTool::addPieces(const std::vector<wallframe::Piece>& pieces, const QString& number, bool edgeLayer)
{
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	std::vector<unsigned> ids;
	std::vector<ccHObject*> created;
	int n = 0;
	for (const wallframe::Piece& P : pieces)
	{
		const char *kind = "Roh", *layer = "ZVISLE_HRANY";
		switch (P.kind)
		{
		case wallframe::Kind::Corner:
			break;
		case wallframe::Kind::Top:
			kind = "Vrch steny", layer = "OBRYS_HORE";
			break;
		case wallframe::Kind::Bottom:
			kind = "Spodok steny", layer = "OBRYS_DOLE";
			break;
		case wallframe::Kind::Foot:
			kind = "Päta steny", layer = "OBRYS_DOLE";
			break;
		}
		if (edgeLayer)
			layer = "HRANY";
		const QString name = QString::fromUtf8("%1 %2.%3 (%4 m%5)")
		                         .arg(QString::fromUtf8(kind), number)
		                         .arg(++n)
		                         .arg(lengthOf(P.p, false), 0, 'f', 3)
		                         .arg(P.estimated ? QString::fromUtf8(", odhad") : QString());
		const ccColor::Rgba col = P.estimated ? ccColor::Rgba(255, 170, 60, 255)
		                          : P.kind == wallframe::Kind::Top    ? ccColor::Rgba(60, 120, 255, 255)
		                          : P.kind == wallframe::Kind::Corner ? ccColor::Rgba(255, 0, 0, 255)
		                                                              : ccColor::Rgba(40, 200, 80, 255);
		ccPolyline* pl = makePolyline(P.p, false, name, col, P.estimated ? "HRANY_ODHAD" : layer, *m_cloud, P.estimated);
		if (!pl)
			continue;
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
		return ids;
	}
	addResults(created, newGroup, group);
	return ids;
}

void EdgeTool::frameFinish()
{
	if (m_frameWalls.empty())
	{
		setInfo(QString::fromUtf8("Najprv klikni aspoň na jednu <b>stenu</b>."));
		return;
	}
	if (!ensureWallScene())
		return;
	wallframe::BottomMode bottom = wallframe::BottomMode::None;
	if (m_frameBottom->currentIndex() == 0)
		bottom = exterior() && m_index->hasGround() ? wallframe::BottomMode::Terrain : wallframe::BottomMode::Points;
	else if (m_frameBottom->currentIndex() == 1)
		bottom = wallframe::BottomMode::Points;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	std::vector<wallframe::Wall> walls;
	for (const FrameWall& W : m_frameWalls)
		walls.push_back(W.wall);
	wallframe::Frame F = wallframe::frame(m_wallScene, walls, wallframe::Params(), bottom);
	QApplication::restoreOverrideCursor();
	if (!m_frameEstimated->isChecked())
		F.pieces.erase(std::remove_if(F.pieces.begin(), F.pieces.end(), [](const wallframe::Piece& P) { return P.estimated; }), F.pieces.end());
	++m_frameCounter;
	const std::vector<unsigned> ids = addPieces(F.pieces, QString::number(m_frameCounter), false);
	if (ids.empty())
	{
		--m_frameCounter;
		setInfo(QString::fromUtf8("<font color='#c03030'>Z označených stien sa nedala nájsť žiadna hrana.</font>"));
		return;
	}
	pushResult(ids, 13);
	m_resultName.back() = QString::fromUtf8("Kostra %1 (steny: %2, rohy: %3)").arg(m_frameCounter).arg(walls.size()).arg(F.corners);
	refreshResults();
	QString msg = QString::fromUtf8("Kostra %1: steny %2, rohy %3, podložené bodmi %4 m")
	                  .arg(m_frameCounter)
	                  .arg(walls.size())
	                  .arg(F.corners)
	                  .arg(F.measured, 0, 'f', 1);
	if (F.estimated > 0.005)
		msg += m_frameEstimated->isChecked() ? QString::fromUtf8(", odhad %1 m (prerušovane)").arg(F.estimated, 0, 'f', 1)
		                                     : QString::fromUtf8(", odhad %1 m sa nekreslí").arg(F.estimated, 0, 'f', 1);
	if (bottom == wallframe::BottomMode::Terrain && !F.feet)
		msg += QString::fromUtf8(", päta sa nenašla (pred stenami nie je terén)");
	m_app->dispToConsole(tag() + msg);
	m_frameLast.swap(m_frameWalls);
	m_frameWalls.clear();
	clearPreviews();
	refreshPlaneList();
	setInfo(msg + QString::fromUtf8(".<br>Klikni na <b>stenu</b> ďalšej budovy (Backspace = späť k stenám tejto)."));
	m_app->updateUI();
	refresh();
}

bool EdgeTool::addWallCorner(const float click[3])
{
	if (m_regionsA.empty() || !ensureWallScene())
		return false;
	const int32_t rB = edgecore::regionAt(*m_index, m_seg[0], click);
	if (!m_wallScene.isWall(rB) || !m_wallScene.isWall(m_regionsA.front()))
		return false;
	const wallframe::Params wp;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const wallframe::Wall A = wallframe::makeWall(m_wallScene, m_regionsA, wp), B = wallframe::makeWall(m_wallScene, {rB}, wp);
	std::vector<wallframe::Line> L;
	wallframe::corner(A, B, wp, L);
	QApplication::restoreOverrideCursor();
	std::vector<wallframe::Piece> P;
	double len[2] = {0, 0};
	for (const wallframe::Line& l : L)
		for (wallframe::Piece& q : wallframe::split(l))
		{
			len[q.estimated ? 1 : 0] += lengthOf(q.p, false);
			P.push_back(std::move(q));
		}
	if (P.empty())
		return false;
	++m_counter;
	const std::vector<unsigned> ids = addPieces(P, QString::number(m_counter), true);
	if (ids.empty())
	{
		--m_counter;
		return false;
	}
	pushResult(ids, 0);
	QString msg = QString::fromUtf8("Roh %1: %2 m podložené bodmi").arg(m_counter).arg(len[0], 0, 'f', 3);
	if (len[1] > 0)
		msg += QString::fromUtf8(", %1 m odhad (prerušovane)").arg(len[1], 0, 'f', 3);
	m_app->dispToConsole(tag() + msg);
	setInfo(msg + QString::fromUtf8(".<br>Klikni na bod <b>prvej</b> roviny ďalšej hrany."));
	return true;
}

// =====================================================================================
// spot heights

void EdgeTool::spotClick(const float click[3])
{
	double z = click[2];
	QString how = "bod";
	if (m_spotFromGround->isChecked() && m_index->hasGround())
	{
		std::vector<uint32_t> nb;
		const double r = m_spotRadius->value();
		m_index->radius(click, float(r + 0.5), nb);
		std::vector<float> zs;
		const float* X = m_index->xyz();
		for (uint32_t j : nb)
			if (m_index->isGround(j) && std::hypot(X[3 * size_t(j)] - click[0], X[3 * size_t(j) + 1] - click[1]) <= r)
				zs.push_back(X[3 * size_t(j) + 2]);
		if (zs.size() >= 3)
		{
			std::nth_element(zs.begin(), zs.begin() + std::ptrdiff_t(zs.size() / 2), zs.end());
			z = zs[zs.size() / 2];
			how = QString("terén, %1 bodov").arg(zs.size());
		}
		else
			how = "bod (v okolí nie je terén)";
	}
	const int dec = m_spotDecimals->value();
	const CCVector3d G = m_cloud->toGlobal3d(CCVector3d(click[0], click[1], z));
	auto* pc = new ccPointCloud(QString::number(G.z, 'f', dec));
	if (!pc->reserve(1))
	{
		delete pc;
		return;
	}
	pc->addPoint(CCVector3(click[0], click[1], PointCoordinateType(z)));
	pc->copyGlobalShiftAndScale(*m_cloud);
	pc->setColor(ccColor::Rgba(255, 255, 0, 255));
	pc->showColors(true);
	pc->setPointSize(8);
	pc->showNameIn3D(true);
	pc->setMetaData("SN_layer", "KOTY");
	pc->setMetaData("SN_decimals", dec);
	// all clicked spot heights of the session under one holder
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	ccHObject* root = m_app->dbRootObject();
	ccHObject* holder = (m_spotHolder && root) ? root->find(m_spotHolder) : nullptr;
	bool newHolder = false;
	if (!holder)
	{
		holder = new ccHObject("Výškové kóty");
		m_spotHolder = holder->getUniqueID();
		newHolder = true;
	}
	holder->addChild(pc);
	if (newHolder)
	{
		group->addChild(holder);
		addResult(holder, newGroup, group);
	}
	else
		slamkit::addToDBShown(m_app, pc, m_cloud, m_associatedWin, false, true, false, true);
	++m_spotCounter;
	pushResult({pc->getUniqueID()}, 10);
	setInfo(QString("Kóta %1: <b>%2</b> m (%3).<br>Klikni ďalší bod (Backspace = odstrániť poslednú).").arg(m_spotCounter).arg(G.z, 0, 'f', dec).arg(how));
	m_app->updateUI();
	refresh();
}

void EdgeTool::spotGridRun()
{
	if (!m_index || !m_cloud)
		return;
	if (!m_index->hasGround())
	{
		setInfo("<font color='#c03030'>Mriežka kót potrebuje terén – spusti „Klasifikácia terénu“ alebo vyber pole s terénom (Nastavenia → Mračno).</font>");
		return;
	}
	const double s = m_spotGrid->value();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const std::vector<edgecore::Vertex> G = edgecore::spotGrid(*m_index, s, m_spotRadius->value());
	QApplication::restoreOverrideCursor();
	if (G.empty())
	{
		setInfo("Na teréne sa nenašli žiadne uzly mriežky.");
		return;
	}
	auto* pc = new ccPointCloud(QString("Mriežka kót %1 m (%2 bodov)").arg(s, 0, 'f', 1).arg(G.size()));
	if (!pc->reserve(unsigned(G.size())))
	{
		delete pc;
		setInfo("Nedostatok pamäte.");
		return;
	}
	std::vector<float> h(G.size());
	for (size_t i = 0; i < G.size(); ++i)
	{
		pc->addPoint(CCVector3(PointCoordinateType(G[i][0]), PointCoordinateType(G[i][1]), PointCoordinateType(G[i][2])));
		h[i] = float(G[i][2]);
	}
	pc->copyGlobalShiftAndScale(*m_cloud);
	ccScalarField* sf = nullptr;
	const int idx = cccompat::setScalarField(pc, "Vyska", h, &sf);
	if (idx >= 0 && sf)
	{
		pc->setCurrentDisplayedScalarField(idx);
		pc->showSF(true);
	}
	pc->setPointSize(6);
	pc->setMetaData("SN_layer", "KOTY");
	pc->setMetaData("SN_decimals", m_spotDecimals->value());
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	group->addChild(pc);
	addResult(pc, newGroup, group);
	pushResult({pc->getUniqueID()}, 11);
	setInfo(QString("Mriežka kót: %1 bodov po %2 m (výška = medián terénu v okruhu %3 m). Export: DXF, vrstva KOTY.")
	            .arg(G.size())
	            .arg(s, 0, 'f', 1)
	            .arg(m_spotRadius->value(), 0, 'f', 2));
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// drawn profiles (ProfileEditor)

void EdgeTool::fillVecProfiles(const QString& select)
{
	const QString keep = select.isEmpty() ? m_trVec->currentText() : select;
	m_trVec->clear();
	m_trVec->addItems(ProfileEditor::libraryNames());
	const int k = m_trVec->findText(keep);
	if (k >= 0)
		m_trVec->setCurrentIndex(k);
}

void EdgeTool::openProfileEditor()
{
	ProfileEditor ed(m_app->getMainWindow());
	edgecore::VecProfile p;
	if (m_trVec->currentIndex() >= 0 && ProfileEditor::libraryLoad(m_trVec->currentText(), p))
	{
		ed.selectName(m_trVec->currentText());
		ed.setProfile(p);
	}
	ed.captureSection = [this](QString& info) {
		std::vector<edgecore::SectionPt> pts;
		edgecore::PointSource* src = traceSource();
		if (!src || !m_hasLastClicks)
		{
			info = QString::fromUtf8("<font color='#c03030'>Najprv v nástroji klikni 2 body na prvku (v režime Sledovať) – rez sa vezme pri 2. kliku.</font>");
			return pts;
		}
		const edgecore::Vertex& a = m_lastClickA;
		const edgecore::Vertex& b = m_lastClickB;
		const edgecore::Vertex dir = unit3({b[0] - a[0], b[1] - a[1], b[2] - a[2]});
		pts = edgecore::sectionPoints(*src, b, dir, 1.0, 0.05);
		info = QString::fromUtf8("Rez pri 2. kliku: %1 bodov (±1 m, hrúbka 10 cm). Smer pohľadu = od 1. k 2. kliku.").arg(pts.size());
		return pts;
	};
	if (ed.exec() != QDialog::Accepted)
	{
		fillVecProfiles();
		return;
	}
	QString name = ed.currentName();
	if (name.isEmpty())
	{
		// used without saving: kept under a working name, so the trace can load it
		name = QString::fromUtf8("(neuložený)");
		ProfileEditor::librarySave(name, ed.profile());
	}
	else
		ProfileEditor::librarySave(name, ed.profile());
	fillVecProfiles(name);
	m_trWhat->setCurrentIndex(5);
	setInfo(QString::fromUtf8("Profil <b>%1</b> pripravený – klikni 2 body pozdĺž prvku (hrubo, do 30 cm od neho).").arg(name));
}

void EdgeTool::traceVecStart(const edgecore::Vertex& a, const edgecore::Vertex& b)
{
	m_lastClickA = a, m_lastClickB = b, m_hasLastClicks = true;
	edgecore::PointSource* src = traceSource();
	edgecore::VecProfile P;
	if (!src || m_trVec->currentIndex() < 0 || !ProfileEditor::libraryLoad(m_trVec->currentText(), P))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Vyber profil</font> alebo ho vytvor tlačidlom <b>Editor…</b>"));
		m_tr.stage = 0;
		traceShow();
		return;
	}
	edgecore::VecTraceParams tp;
	tp.step = m_trStep->value() / 100.0;
	tp.maxGap = m_trGap->value();
	const bool both = m_trDir->currentIndex() == 1;
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::VecTraceResult R = edgecore::traceVecProfile(*src, P, a, b, both, tp);
	QApplication::restoreOverrideCursor();
	m_tr.stage = 0;
	traceShow();
	if (!R.ok)
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Profil „%1“ sa pri 2. kliku nenašiel</font> (pokrytie %2 %). Klikni bližšie k prvku, "
		                          "skontroluj profil (Editor… → Zachytiť rez → Napasovať) alebo zväčši premenlivé rozmery.")
		            .arg(m_trVec->currentText())
		            .arg(R.placeCoverage * 100, 0, 'f', 0));
		return;
	}
	++m_lineCounter;
	const QString name = m_trVec->currentText();
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	auto* holder = new ccHObject(QString::fromUtf8("Profil %1  %2  (%3 m)").arg(m_lineCounter).arg(name).arg(R.length, 0, 'f', 2));
	holder->setMetaData("SN_layer", "PROFILY");
	const double tol = std::max(0.002, m_trTol->value() / 100.0);
	static const ccColor::Rgba cols[] = {ccColor::Rgba(255, 120, 0, 255), ccColor::Rgba(0, 200, 255, 255), ccColor::Rgba(255, 0, 200, 255),
	                                     ccColor::Rgba(120, 255, 0, 255)};
	std::vector<unsigned> ids;
	for (size_t f = 0; f < R.lines.size(); ++f)
	{
		const std::vector<edgecore::Vertex> L = edgecore::simplifyPolyline(R.lines[f], tol);
		const auto& v = P.v[R.followed[f]];
		if (ccPolyline* pl = makePolyline(L, false, QString::fromUtf8("Bod %1 (%2 / %3 cm)").arg(R.followed[f] + 1).arg(v.x * 100, 0, 'f', 1).arg(v.y * 100, 0, 'f', 1),
		                                  cols[f % 4], "PROFILY", *m_cloud))
		{
			pl->setWidth(2);
			holder->addChild(pl);
		}
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	ids.push_back(holder->getUniqueID());
	pushResult(ids, 6);
	// range of the variable dimensions along the object
	QString var;
	for (size_t g = 0; g < P.groups.size(); ++g)
	{
		double lo = 1e9, hi = -1e9;
		const bool yAxis = P.groups[g].dyMax - P.groups[g].dyMin >= P.groups[g].dxMax - P.groups[g].dxMin;
		for (const auto& s : (yAxis ? R.groupDy : R.groupDx))
			if (g < s.size())
				lo = std::min(lo, s[g]), hi = std::max(hi, s[g]);
		if (hi >= lo)
			var += QString::fromUtf8(", %1 %2 %3 … %4 cm")
			           .arg(P.groups[g].name.empty() ? QString::fromUtf8("skupina %1").arg(g + 1) : QString::fromStdString(P.groups[g].name))
			           .arg(yAxis ? "dy" : "dx")
			           .arg(lo * 100, 0, 'f', 1)
			           .arg(hi * 100, 0, 'f', 1);
	}
	auto stopTxt = [](const std::string& s) {
		if (s == "start")
			return QString::fromUtf8("1. klik");
		if (s == "lost")
			return QString::fromUtf8("profil sa stratil");
		if (s == "no points")
			return QString::fromUtf8("koniec bodov");
		if (s == "turn")
			return QString::fromUtf8("ostrá zmena smeru");
		return QString::fromStdString(s);
	};
	const QString msg = QString::fromUtf8("Profil %1 „%2“%3: %4 m, %5 línií%6; konce: %7 / %8")
	                        .arg(m_lineCounter)
	                        .arg(name)
	                        .arg(R.mirrored ? QString::fromUtf8(" (otočený)") : QString())
	                        .arg(R.length, 0, 'f', 2)
	                        .arg(R.lines.size())
	                        .arg(var)
	                        .arg(stopTxt(R.stopA), stopTxt(R.stopB));
	setInfo(msg + QString::fromUtf8("<br>Klikni 2 body na ďalšom prvku (Backspace = odstrániť posledný)."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// pipes

void EdgeTool::makePrism(const float click[3])
{
	edgecore::PrismParams pp;
	pp.maxSide = float(m_pipeMax->value());
	pp.maxGap = float(std::max(0.1, m_pipeGap->value()));
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::Prism P = edgecore::tracePrism(*m_index, click, pp);
	QApplication::restoreOverrideCursor();
	if (!P.ok)
	{
		setInfo(P.error == "no normals" ? QString::fromUtf8("<font color='#c03030'>Mračno nemá normály.</font>")
		                                : QString::fromUtf8("<font color='#c03030'>Na kliknutom mieste sa nenašiel hranatý stĺp (klikni na jeho zvislú stenu).</font>"));
		return;
	}
	++m_pipeCounter;
	const QString dTxt = QString::fromUtf8("%1 × %2 mm").arg(1000 * P.a, 0, 'f', 0).arg(1000 * P.b, 0, 'f', 0);
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	auto* holder = new ccHObject(QString::fromUtf8("Stĺp %1  %2  (výška %3 m)").arg(m_pipeCounter).arg(dTxt).arg(P.z1 - P.z0, 0, 'f', 2));
	holder->setMetaData("SN_sideA", P.a);
	holder->setMetaData("SN_sideB", P.b);
	const ccColor::Rgba col(0, 170, 255, 255);
	std::vector<edgecore::Vertex> top = P.base;
	for (auto& v : top)
		v[2] = P.z1;
	for (const auto& ring : {std::make_pair(P.base, QString::fromUtf8("Päta %1").arg(dTxt)), std::make_pair(top, QString::fromUtf8("Hlava %1").arg(dTxt))})
		if (ccPolyline* pl = makePolyline(ring.first, true, ring.second, col, "STLPY", *m_cloud))
		{
			pl->setWidth(2);
			holder->addChild(pl);
		}
	ccGLMatrix M;
	M.initFromParameters(PointCoordinateType(P.angle), CCVector3(0, 0, 1),
	                     CCVector3(PointCoordinateType(P.cx), PointCoordinateType(P.cy), PointCoordinateType(0.5 * (P.z0 + P.z1))));
	auto* box = new ccBox(CCVector3(PointCoordinateType(P.a), PointCoordinateType(P.b), PointCoordinateType(P.z1 - P.z0)), &M, QString::fromUtf8("Hranol"));
	if (auto* v = dynamic_cast<ccPointCloud*>(box->getAssociatedCloud()))
		v->copyGlobalShiftAndScale(*m_cloud);
	box->setColor(ccColor::Rgba(120, 200, 255, 255));
	box->showColors(true);
	box->setMetaData("SN_layer", "STLPY");
	holder->addChild(box);
	const QString armTxt = addPoleArms(holder, edgecore::Vertex{P.cx, P.cy, P.z0}, edgecore::Vertex{P.cx, P.cy, P.z1}, 0.5 * std::hypot(P.a, P.b));
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 7);
	edgecore::Plane shown;
	shown.members = P.members;
	showPreview(0, &shown);
	const QString msg = QString::fromUtf8("Stĺp %1: %2, výška %3 m (%4 – %5), natočenie %6°, RMS %7 mm")
	                        .arg(m_pipeCounter)
	                        .arg(dTxt)
	                        .arg(P.z1 - P.z0, 0, 'f', 2)
	                        .arg(P.z0, 0, 'f', 2)
	                        .arg(P.z1, 0, 'f', 2)
	                        .arg(P.angle * 180.0 / M_PI, 0, 'f', 1)
	                        .arg(P.rms * 1000.0, 0, 'f', 1);
	setInfo(msg + armTxt + QString::fromUtf8("<br>Klikni na ďalší stĺp (Backspace = odstrániť posledný)."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

QString EdgeTool::addPoleArms(ccHObject* holder, const edgecore::Vertex& base, const edgecore::Vertex& top, double radius)
{
	if (!m_pipeArms || !m_pipeArms->isChecked())
		return QString();
	const double dx = top[0] - base[0], dy = top[1] - base[1], dz = top[2] - base[2];
	if (dz < 1.5 || std::hypot(dx, dy) > 0.15 * dz) // not a standing pole
		return QString();
	edgecore::PointSource* src = traceSource();
	if (!src)
		return QString();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const std::vector<edgecore::PoleArm> arms = edgecore::poleArms(*src, base, top, radius);
	QStringList txt;
	int wires = 0;
	for (size_t k = 0; k < arms.size(); ++k)
	{
		const edgecore::PoleArm& A = arms[k];
		const double tipZ = m_cloud->toGlobal3d(CCVector3d(A.tip[0], A.tip[1], A.tip[2])).z;
		const double lowZ = m_cloud->toGlobal3d(CCVector3d(A.tipLow[0], A.tipLow[1], A.tipLow[2])).z;
		const QString name = QString::fromUtf8("Výložník %1: %2 m, smer %3°, koniec %4 m n. m. (nad pätou %5 m)")
		                         .arg(k + 1)
		                         .arg(A.length, 0, 'f', 2)
		                         .arg(std::fmod(450.0 - A.azimuthDeg, 360.0), 0, 'f', 0) // like a bearing: from north, clockwise
		                         .arg(tipZ, 0, 'f', 2)
		                         .arg(A.tip[2] - base[2], 0, 'f', 2);
		if (ccPolyline* pl = makePolyline(A.path, false, name, ccColor::Rgba(255, 120, 0, 255), "VYLOZNIKY", *m_cloud))
		{
			pl->setWidth(2);
			pl->setMetaData("SN_armLength", A.length);
			pl->setMetaData("SN_armTipHeight", A.tip[2] - base[2]);
			holder->addChild(pl);
		}
		txt << QString::fromUtf8("výložník %1 m (koniec %2 m nad pätou, najnižší bod pri konci %3 m n. m.)")
		           .arg(A.length, 0, 'f', 2)
		           .arg(A.tip[2] - base[2], 0, 'f', 2)
		           .arg(lowZ, 0, 'f', 2);
		if (m_pipeWires && m_pipeWires->isChecked() && A.length > 1.0)
		{
			// wires at the end: from the lowest point (contact wire) and from the highest one near the
			// end (messenger); a wire must run across the arm, not along it
			std::vector<edgecore::TracePt> aroundTip;
			src->query(A.tip, 1.0, aroundTip);
			edgecore::Vertex high = A.tip;
			for (const auto& q : aroundTip)
				if (q.z > high[2] && std::hypot(q.x - A.tip[0], q.y - A.tip[1]) < 0.6)
					high = {q.x, q.y, q.z};
			const double ax = (A.tip[0] - A.root[0]) / std::max(1e-6, A.length), ay = (A.tip[1] - A.root[1]) / std::max(1e-6, A.length);
			std::vector<edgecore::WireResult> got;
			for (const edgecore::Vertex& seed : {A.tipLow, high})
			{
				edgecore::WireParams wp;
				wp.radius = m_wireRadius->value();
				wp.maxGap = m_wireGap->value();
				const edgecore::WireResult W = edgecore::traceWire(*src, seed, wp);
				if (!W.ok || W.curve.size() < 2 || W.sMax - W.sMin < 10.0 || std::fabs(W.dirH[0] * ax + W.dirH[1] * ay) > 0.7)
					continue;
				bool dup = false;
				for (const auto& G : got)
					dup = dup || std::fabs(G.lowest[2] - W.lowest[2]) < 0.15;
				if (dup)
					continue;
				got.push_back(W);
				++m_wireCounter, ++wires;
				const double wz = m_cloud->toGlobal3d(CCVector3d(W.lowest[0], W.lowest[1], W.lowest[2])).z;
				if (ccPolyline* pl = makePolyline(W.curve, false,
				                                  QString::fromUtf8("Vodič %1 (%2 m, najnižší %3 m n. m.)").arg(m_wireCounter).arg(W.sMax - W.sMin, 0, 'f', 1).arg(wz, 0, 'f', 2),
				                                  ccColor::Rgba(0, 160, 255, 255), "VEDENIE", *m_cloud))
					holder->addChild(pl);
			}
		}
	}
	QApplication::restoreOverrideCursor();
	if (txt.isEmpty())
		return QString::fromUtf8("<br>Výložník sa pri vrchu stĺpa nenašiel.");
	holder->setName(holder->getName() + QString::fromUtf8("  + %1 výložník(y)").arg(arms.size()));
	return "<br>" + txt.join("<br>") + (wires ? QString::fromUtf8("<br>Vodičov od výložníkov: %1").arg(wires) : QString());
}

void EdgeTool::makePole(const float click[3])
{
	if (m_pipeShape && m_pipeShape->currentIndex() == 3)
	{
		makePrism(click);
		return;
	}
	edgecore::PoleParams pp;
	pp.shape = m_pipeShape ? m_pipeShape->currentIndex() : 0; // 0 auto, 1 only round, 2 only a box
	pp.maxWidth = float(std::max(1.6, m_pipeMax->value())); // a lattice mast's foot is often wider than a pipe
	pp.maxGap = float(std::max(0.3, m_pipeGap->value()));
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::PoleFit P = edgecore::tracePole(*m_index, click, pp);
	QApplication::restoreOverrideCursor();
	if (!P.ok)
	{
		QString why = QString::fromUtf8("na kliknutom mieste nie je stĺp");
		if (P.error == "not round")
			why = QString::fromUtf8("v kliknutej výške sa nenašla kružnica (Tvar je „Len okrúhly“)");
		else if (P.error == "tilted")
			why = QString::fromUtf8("os je naklonená viac ako 10° (na šikmé rúry je nástroj Potrubie)");
		else if (P.error == "too short")
			why = QString::fromUtf8("stĺp je príliš krátky alebo zakrytý");
		setInfo(QString::fromUtf8("<font color='#c03030'>Stĺp sa nenašiel: %1.</font> Klikni na stĺp 1–2 m nad zemou; plný hranatý stĺp, z ktorého je vidno len stenu – "
		                          "Tvar „Plný hranatý stĺp“.")
		            .arg(why));
		return;
	}
	++m_pipeCounter;
	const double H = P.top[2] - P.base[2];
	auto mm = [](double m) { return QString::number(1000.0 * m, 'f', 0); };
	QStringList sizes;
	for (const auto& q : P.pieces)
	{
		if (P.round)
			sizes << (std::fabs(q.r0 - q.r1) < 0.003 ? QString::fromUtf8("⌀ %1").arg(mm(2 * q.r0)) : QString::fromUtf8("⌀ %1 → %2").arg(mm(2 * q.r0), mm(2 * q.r1)));
		else
			sizes << (std::fabs(q.a0 - q.a1) < 0.005 && std::fabs(q.b0 - q.b1) < 0.005 ? QString::fromUtf8("%1 × %2").arg(mm(q.a0), mm(q.b0))
			                                                                             : QString::fromUtf8("%1 × %2 → %3 × %4").arg(mm(q.a0), mm(q.b0), mm(q.a1), mm(q.b1)));
	}
	const QString kind = P.round ? QString::fromUtf8("okrúhly") : (P.lattice ? QString::fromUtf8("mrežový") : QString::fromUtf8("hranatý"));
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	auto* holder = new ccHObject(QString::fromUtf8("Stĺp %1  %2  %3 mm  (výška %4 m)").arg(m_pipeCounter).arg(kind).arg(sizes.join(" | ")).arg(H, 0, 'f', 2));
	holder->setMetaData("SN_layer", "STLPY");
	holder->setMetaData("SN_poleKind", kind);
	holder->setMetaData("SN_poleHeight", H);
	holder->setMetaData("SN_poleTilt", P.tilt);
	const ccColor::Rgba col(0, 170, 255, 255);
	if (ccPolyline* pl = makePolyline({P.base, P.top}, false, QString::fromUtf8("Os stĺpa %1 (v. %2 m)").arg(m_pipeCounter).arg(H, 0, 'f', 2), col, "STLPY", *m_cloud))
	{
		pl->setWidth(2);
		holder->addChild(pl);
	}
	for (size_t k = 0; k < P.pieces.size(); ++k)
	{
		const edgecore::PolePiece& q = P.pieces[k];
		const double L = dist3(q.c0, q.c1);
		if (L < 1e-3)
			continue;
		const QString pname = QString::fromUtf8("Časť %1: %2 – %3 m  %4 mm").arg(k + 1).arg(q.z0 - P.base[2], 0, 'f', 2).arg(q.z1 - P.base[2], 0, 'f', 2).arg(sizes[int(k)]);
		ccGenericMesh* m = nullptr;
		if (P.round)
		{
			const CCVector3 dir(PointCoordinateType((q.c1[0] - q.c0[0]) / L), PointCoordinateType((q.c1[1] - q.c0[1]) / L), PointCoordinateType((q.c1[2] - q.c0[2]) / L));
			ccGLMatrix M = ccGLMatrix::FromToRotation(CCVector3(0, 0, 1), dir);
			M.setTranslation(CCVector3(PointCoordinateType(0.5 * (q.c0[0] + q.c1[0])), PointCoordinateType(0.5 * (q.c0[1] + q.c1[1])),
			                           PointCoordinateType(0.5 * (q.c0[2] + q.c1[2]))));
			ccGenericPrimitive* prim = std::fabs(q.r0 - q.r1) < 0.003
			                               ? static_cast<ccGenericPrimitive*>(new ccCylinder(PointCoordinateType(0.5 * (q.r0 + q.r1)), PointCoordinateType(L), &M, pname, 32))
			                               : static_cast<ccGenericPrimitive*>(new ccCone(PointCoordinateType(q.r0), PointCoordinateType(q.r1), PointCoordinateType(L), 0, 0, &M, pname, 32));
			if (auto* v = dynamic_cast<ccPointCloud*>(prim->getAssociatedCloud()))
				v->copyGlobalShiftAndScale(*m_cloud);
			prim->setColor(ccColor::Rgba(120, 200, 255, 255));
			prim->showColors(true);
			m = prim;
		}
		else
		{
			// a frustum of a pyramid (a prism when the ends are alike): 8 corners, 12 triangles
			auto* vert = new ccPointCloud("vertices");
			vert->reserve(8);
			const double c = std::cos(P.angle), s = std::sin(P.angle);
			for (int e = 0; e < 2; ++e)
			{
				const edgecore::Vertex& C = e ? q.c1 : q.c0;
				const double ha = 0.5 * (e ? q.a1 : q.a0), hb = 0.5 * (e ? q.b1 : q.b0);
				const double uv[4][2] = {{-ha, -hb}, {ha, -hb}, {ha, hb}, {-ha, hb}};
				for (const auto& w : uv)
					vert->addPoint(CCVector3(PointCoordinateType(C[0] + c * w[0] - s * w[1]), PointCoordinateType(C[1] + s * w[0] + c * w[1]), PointCoordinateType(C[2])));
			}
			vert->copyGlobalShiftAndScale(*m_cloud);
			vert->setEnabled(false);
			auto* mesh = new ccMesh(vert);
			mesh->reserve(12);
			for (unsigned j = 0; j < 4; ++j)
			{
				const unsigned j1 = (j + 1) % 4;
				mesh->addTriangle(j, j1, 4 + j1);
				mesh->addTriangle(j, 4 + j1, 4 + j);
			}
			mesh->addTriangle(0, 2, 1), mesh->addTriangle(0, 3, 2);
			mesh->addTriangle(4, 5, 6), mesh->addTriangle(4, 6, 7);
			mesh->addChild(vert);
			mesh->copyGlobalShiftAndScale(*m_cloud);
			mesh->setName(pname);
			mesh->computeNormals(true);
			vert->setColor(ccColor::Rgba(120, 200, 255, 255));
			mesh->showColors(true);
			m = mesh;
		}
		m->setMetaData("SN_layer", "STLPY");
		holder->addChild(m);
	}
	const double width = P.round ? (P.pieces.empty() ? 0.1 : std::max(P.pieces.back().r1, P.pieces.front().r0))
	                             : (P.pieces.empty() ? 0.1 : 0.5 * std::hypot(P.pieces.back().a1, P.pieces.back().b1));
	const QString armTxt = addPoleArms(holder, P.base, P.top, width);
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 7);
	edgecore::Plane shown;
	shown.members = P.members;
	showPreview(0, &shown);
	const QString msg = QString::fromUtf8("Stĺp %1: %2, %3 mm, výška %4 m, %5 časti, sklon %6 cm, päta %7 m n. m.")
	                        .arg(m_pipeCounter)
	                        .arg(kind)
	                        .arg(sizes.join(" | "))
	                        .arg(H, 0, 'f', 2)
	                        .arg(P.pieces.size())
	                        .arg(100 * P.tilt, 0, 'f', 1)
	                        .arg(m_cloud->toGlobal3d(CCVector3d(P.base[0], P.base[1], P.base[2])).z, 0, 'f', 2);
	setInfo(msg + armTxt + QString::fromUtf8("<br>Klikni na ďalší stĺp (Backspace = odstrániť posledný)."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

void EdgeTool::makeBeam(const float click[3])
{
	const bool two = m_beamTwo && m_beamTwo->isChecked();
	if (two && !m_beamHasFirst)
	{
		m_beamFirst[0] = click[0], m_beamFirst[1] = click[1], m_beamFirst[2] = click[2];
		m_beamHasFirst = true;
		setInfo(QString::fromUtf8("Začiatok je zvolený. Klikni na <b>koniec</b> hranola (Esc = znova)."));
		return;
	}
	edgecore::BeamParams bp;
	bp.maxWidth = float(std::max(0.3, m_pipeMax->value()));
	if (m_beamSize && m_beamSize->currentIndex() == 1)
	{
		bp.fixedA = float(m_beamW->value() / 100.0);
		bp.fixedB = float(m_beamH->value() / 100.0);
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	// 2 clicks: the beam from the first one, its direction towards the second
	const edgecore::BeamFit B = two ? edgecore::traceBeam(*m_index, m_beamFirst, bp, click) : edgecore::traceBeam(*m_index, click, bp);
	QApplication::restoreOverrideCursor();
	m_beamHasFirst = false;
	if (!B.ok)
	{
		QString why = QString::fromUtf8("na kliknutom mieste nie je hranol");
		if (B.error == "no direction")
			why = QString::fromUtf8("smer hranola sa z okolia kliku nedá určiť (spoj, doska) – klikni mimo spoja alebo zapni „2 kliky“");
		else if (B.error == "too short")
			why = QString::fromUtf8("hranol je príliš krátky alebo zakrytý");
		else if (B.error == "clicks too close")
			why = QString::fromUtf8("kliky sú príliš blízko seba");
		else if (B.error == "not a beam")
			why = QString::fromUtf8("prierez je väčší ako Max. šírka alebo sa nenašiel");
		setInfo(QString::fromUtf8("<font color='#c03030'>Hranol sa nenašiel: %1.</font>").arg(why));
		return;
	}
	++m_beamCounter;
	auto mm = [](double m) { return QString::number(1000.0 * m, 'f', 0); };
	QStringList sizes;
	for (const auto& q : B.pieces)
		sizes << (std::fabs(q.a0 - q.a1) < 0.005 && std::fabs(q.b0 - q.b1) < 0.005 ? QString::fromUtf8("%1 × %2").arg(mm(q.a0), mm(q.b0))
		                                                                             : QString::fromUtf8("%1 × %2 → %3 × %4").arg(mm(q.a0), mm(q.b0), mm(q.a1), mm(q.b1)));
	const QString kind = B.lattice ? QString::fromUtf8("mrežový") : QString::fromUtf8("plný");
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	auto* holder = new ccHObject(
	    QString::fromUtf8("Hranol %1  %2  %3 mm  (dĺžka %4 m, sklon %5°)").arg(m_beamCounter).arg(kind).arg(sizes.join(" | ")).arg(B.length, 0, 'f', 2).arg(B.slopeDeg, 0, 'f', 1));
	holder->setMetaData("SN_layer", "HRANOLY");
	holder->setMetaData("SN_beamLength", B.length);
	holder->setMetaData("SN_beamSlope", B.slopeDeg);
	const ccColor::Rgba col(255, 150, 0, 255);
	if (ccPolyline* pl = makePolyline({B.p0, B.p1}, false, QString::fromUtf8("Os hranola %1 (%2 m)").arg(m_beamCounter).arg(B.length, 0, 'f', 2), col, "HRANOLY", *m_cloud))
	{
		pl->setWidth(2);
		holder->addChild(pl);
	}
	for (size_t k = 0; k < B.pieces.size(); ++k)
	{
		const edgecore::BeamPiece& q = B.pieces[k];
		if (dist3(q.c0, q.c1) < 1e-3)
			continue;
		const QString pname = QString::fromUtf8("Časť %1: %2 m  %3 mm").arg(k + 1).arg(dist3(q.c0, q.c1), 0, 'f', 2).arg(sizes[int(k)]);
		// a box (a frustum when the ends differ): 8 corners, 12 triangles
		auto* vert = new ccPointCloud("vertices");
		vert->reserve(8);
		for (int e = 0; e < 2; ++e)
		{
			const edgecore::Vertex& C = e ? q.c1 : q.c0;
			const double ha = 0.5 * (e ? q.a1 : q.a0), hb = 0.5 * (e ? q.b1 : q.b0);
			const double uv[4][2] = {{-ha, -hb}, {ha, -hb}, {ha, hb}, {-ha, hb}};
			for (const auto& w : uv)
				vert->addPoint(CCVector3(PointCoordinateType(C[0] + B.side[0] * w[0] + B.up[0] * w[1]), PointCoordinateType(C[1] + B.side[1] * w[0] + B.up[1] * w[1]),
				                         PointCoordinateType(C[2] + B.side[2] * w[0] + B.up[2] * w[1])));
		}
		vert->copyGlobalShiftAndScale(*m_cloud);
		vert->setEnabled(false);
		auto* mesh = new ccMesh(vert);
		mesh->reserve(12);
		for (unsigned j = 0; j < 4; ++j)
		{
			const unsigned j1 = (j + 1) % 4;
			mesh->addTriangle(j, j1, 4 + j1);
			mesh->addTriangle(j, 4 + j1, 4 + j);
		}
		mesh->addTriangle(0, 2, 1), mesh->addTriangle(0, 3, 2);
		mesh->addTriangle(4, 5, 6), mesh->addTriangle(4, 6, 7);
		mesh->addChild(vert);
		mesh->copyGlobalShiftAndScale(*m_cloud);
		mesh->setName(pname);
		mesh->computeNormals(true);
		vert->setColor(ccColor::Rgba(255, 190, 90, 255));
		mesh->showColors(true);
		mesh->setMetaData("SN_layer", "HRANOLY");
		holder->addChild(mesh);
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 7);
	edgecore::Plane shown;
	shown.members = B.members;
	showPreview(0, &shown);
	const CCVector3d g0 = m_cloud->toGlobal3d(CCVector3d(B.p0[0], B.p0[1], B.p0[2])), g1 = m_cloud->toGlobal3d(CCVector3d(B.p1[0], B.p1[1], B.p1[2]));
	const QString msg = QString::fromUtf8("Hranol %1: %2, %3 mm, dĺžka %4 m, sklon %5°, %6 časti, konce v. %7 / %8 m n. m.")
	                        .arg(m_beamCounter)
	                        .arg(kind)
	                        .arg(sizes.join(" | "))
	                        .arg(B.length, 0, 'f', 2)
	                        .arg(B.slopeDeg, 0, 'f', 1)
	                        .arg(B.pieces.size())
	                        .arg(g0.z, 0, 'f', 2)
	                        .arg(g1.z, 0, 'f', 2);
	setInfo(msg + QString::fromUtf8("<br>Klikni na ďalší hranol (Backspace = odstrániť posledný)."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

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
		setInfo(P.error == "no normals" ? QString("<font color='#c03030'>Mračno nemá normály.</font>")
		                                : QString("<font color='#c03030'>Na kliknutom mieste sa nenašiel valec (rovná plocha, príliš tenká alebo málo viditeľná rúra).</font>"));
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
	// radius along the axis (median of the nearby stations): a tapering column is drawn as cones
	auto radiusAt = [&P](const edgecore::Vertex& v) {
		if (P.radii.size() != P.axis.size() || P.axis.empty())
			return P.radius;
		size_t best = 0;
		double bd = 1e300;
		for (size_t k = 0; k < P.axis.size(); ++k)
		{
			const double d = dist3(P.axis[k], v);
			if (d < bd)
				bd = d, best = k;
		}
		std::vector<double> w;
		for (size_t k = best >= 3 ? best - 3 : 0; k <= std::min(P.axis.size() - 1, best + 3); ++k)
			w.push_back(P.radii[k]);
		std::nth_element(w.begin(), w.begin() + std::ptrdiff_t(w.size() / 2), w.end());
		return w[w.size() / 2];
	};
	const double rA = radiusAt(axis.front()), rB = radiusAt(axis.back());
	const bool cone = std::fabs(rA - rB) > std::max(0.005, 0.05 * P.radius);
	if (cone)
	{
		holder->setName(holder->getName() + QString::fromUtf8("  kužeľ ⌀ %1 → %2 mm").arg(2000 * rA, 0, 'f', 0).arg(2000 * rB, 0, 'f', 0));
		holder->setMetaData("SN_diameterStart", 2 * rA);
		holder->setMetaData("SN_diameterEnd", 2 * rB);
	}
	// cylinders / cones along the axis (visual check)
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
		const double ra = cone ? radiusAt(a) : P.radius, rb = cone ? radiusAt(b) : P.radius;
		ccGenericPrimitive* prim = nullptr;
		if (cone)
			prim = new ccCone(PointCoordinateType(ra), PointCoordinateType(rb), PointCoordinateType(L), 0, 0, &M, QString("Kužeľ %1").arg(k + 1), 24);
		else
			prim = new ccCylinder(PointCoordinateType(P.radius), PointCoordinateType(L), &M, QString("Valec %1").arg(k + 1), 24);
		if (auto* v = dynamic_cast<ccPointCloud*>(prim->getAssociatedCloud()))
			v->copyGlobalShiftAndScale(*m_cloud);
		prim->setColor(ccColor::Rgba(120, 200, 255, 255));
		prim->showColors(true);
		prim->setMetaData("SN_layer", "POTRUBIA");
		holder->addChild(prim);
	}
	// vertical column: arms at its top
	QString armTxt;
	if (axis.size() >= 2)
	{
		const edgecore::Vertex& lo = axis.front()[2] < axis.back()[2] ? axis.front() : axis.back();
		const edgecore::Vertex& hi = axis.front()[2] < axis.back()[2] ? axis.back() : axis.front();
		armTxt = addPoleArms(holder, lo, hi, std::max(rA, rB));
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
	setInfo(msg + armTxt + "<br>Klikni na ďalšiu rúru (Backspace = odstrániť poslednú).");
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// overhead wires

void EdgeTool::wireClick(const float click[3])
{
	edgecore::PointSource* src = traceSource();
	if (!src || !m_cloud)
		return;
	edgecore::WireParams p;
	p.radius = m_wireRadius->value();
	p.maxGap = m_wireGap->value();
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::WireResult W = edgecore::traceWire(*src, {click[0], click[1], click[2]}, p);
	edgecore::Clearance C;
	if (W.ok && m_wireClear->isChecked())
		C = edgecore::wireClearance(*src, W);
	QApplication::restoreOverrideCursor();
	if (!W.ok || W.curve.size() < 2)
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Vodič sa nenašiel: %1.</font> Klikni presne na vodič.").arg(QString::fromStdString(W.error)));
		return;
	}
	++m_wireCounter;
	const double len = W.sMax - W.sMin;
	const double lowZ = m_cloud->toGlobal3d(CCVector3d(W.lowest[0], W.lowest[1], W.lowest[2])).z;
	QString name = QString::fromUtf8("Vodič %1 (%2 m, najnižší %3 m n. m.").arg(m_wireCounter).arg(len, 0, 'f', 1).arg(lowZ, 0, 'f', 2);
	if (C.ok)
		name += QString::fromUtf8(", nad terénom %1 m").arg(C.minClear, 0, 'f', 2);
	name += ")";
	ccPolyline* pl = makePolyline(W.curve, false, name, ccColor::Rgba(0, 160, 255, 255), "VEDENIE", *m_cloud);
	if (!pl)
		return;
	pl->setMetaData("SN_wire_points", qulonglong(W.points));
	pl->setMetaData("SN_wire_rms", W.rms);
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	ccHObject* holder = pl;
	if (C.ok)
	{
		holder = new ccHObject(name);
		holder->addChild(pl);
		ccPolyline* cl = makePolyline({C.wire, C.ground}, false, QString::fromUtf8("Výška nad terénom %1 m").arg(C.minClear, 0, 'f', 2), ccColor::Rgba(255, 60, 60, 255),
		                              "VEDENIE", *m_cloud);
		if (cl)
			holder->addChild(cl);
	}
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 11);
	QString msg = QString::fromUtf8("Vodič %1: %2 m, %3 bodov (odchýlka %4 cm)%5")
	                  .arg(m_wireCounter)
	                  .arg(len, 0, 'f', 1)
	                  .arg(W.points)
	                  .arg(100.0 * W.rms, 0, 'f', 1)
	                  .arg(W.sampleGap.empty() ? QString() : QString::fromUtf8(", %1 m premostených").arg(0.5 * double(W.sampleGap.size()), 0, 'f', 0));
	if (C.ok)
		msg += QString::fromUtf8(", najmenšia výška nad terénom <b>%1 m</b>").arg(C.minClear, 0, 'f', 2);
	setInfo(msg + QString::fromUtf8(".<br>Klikni na ďalší vodič (Backspace = odstrániť posledný)."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// sign boards

ccHObject* EdgeTool::signObject(const edgecore::SignBoard& B, int number)
{
	std::vector<edgecore::Vertex> R(B.corners, B.corners + 4);
	const double bottom = m_cloud->toGlobal3d(CCVector3d(0, 0, B.bottom)).z;
	ccPolyline* pl = makePolyline(R, true,
	                              QString::fromUtf8("Značka %1 (%2 × %3 m, spodok %4 m n. m.)").arg(number).arg(B.width, 0, 'f', 2).arg(B.height, 0, 'f', 2).arg(bottom, 0, 'f', 2),
	                              ccColor::Rgba(255, 255, 255, 255), "ZNACKY", *m_cloud);
	if (pl)
	{
		pl->setMetaData("SN_sign_width", B.width);
		pl->setMetaData("SN_sign_height", B.height);
	}
	return pl;
}

void EdgeTool::signClick(const float click[3])
{
	edgecore::PointSource* src = traceSource();
	if (!src || !m_cloud)
		return;
	edgecore::SignParams p;
	p.minIntensity = float(m_signMinInt->value());
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const edgecore::SignBoard B = edgecore::signAt(*src, {click[0], click[1], click[2]}, p);
	QApplication::restoreOverrideCursor();
	if (!B.ok)
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Tabuľa sa nenašla: %1.</font>%2")
		            .arg(QString::fromStdString(B.error))
		            .arg(m_trIntField->currentIndex() <= 0 ? QString::fromUtf8("<br>Vyber pole intenzity (Nastavenia → Mračno).") : QString()));
		return;
	}
	ccHObject* o = signObject(B, m_signCounter + 1);
	if (!o)
		return;
	++m_signCounter;
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	group->addChild(o);
	addResult(o, newGroup, group);
	pushResult({o->getUniqueID()}, 12);
	const QString msg = QString::fromUtf8("Značka %1: %2 × %3 m, spodná hrana %4 m n. m., %5 bodov.")
	                        .arg(m_signCounter)
	                        .arg(B.width, 0, 'f', 2)
	                        .arg(B.height, 0, 'f', 2)
	                        .arg(m_cloud->toGlobal3d(CCVector3d(0, 0, B.bottom)).z, 0, 'f', 2)
	                        .arg(B.points);
	setInfo(msg + QString::fromUtf8("<br>Klikni na ďalšiu tabuľu."));
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

void EdgeTool::signFindAll()
{
	if (!m_cloud)
		return;
	const QString intName = m_trIntField->currentIndex() > 0 ? m_trIntField->currentText() : QString();
	const int sfIdx = intName.isEmpty() ? -1 : m_cloud->getScalarFieldIndexByName(intName.toStdString());
	CCCoreLib::ScalarField* sf = sfIdx >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(sfIdx)) : nullptr;
	if (!sf)
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Mračno nemá zvolené pole intenzity</font> – vyber ho v Nastavenia → Mračno."));
		return;
	}
	QApplication::setOverrideCursor(Qt::WaitCursor);
	const size_t n = m_cloud->size();
	std::vector<float> I(n);
	float mx = 0;
	for (size_t k = 0; k < n; ++k)
	{
		I[k] = float(sf->getValue(unsigned(k)));
		if (std::isfinite(I[k]))
			mx = std::max(mx, I[k]);
	}
	const float thr = m_signMinInt->value() > 0 ? float(m_signMinInt->value()) : 0.6f * mx;
	const std::vector<edgecore::SignBoard> S =
	    edgecore::findSigns(reinterpret_cast<const float*>(m_cloud->getPoint(0)), n, I.data(), thr, m_signMinArea->value());
	QApplication::restoreOverrideCursor();
	if (S.empty())
	{
		setInfo(QString::fromUtf8("Nenašla sa žiadna reflexná tabuľa (intenzita ≥ %1). Skús nižšiu min. intenzitu.").arg(thr, 0, 'f', 0));
		return;
	}
	auto* holder = new ccHObject(QString::fromUtf8("Značky (%1)").arg(S.size()));
	int k = 0;
	for (const edgecore::SignBoard& B : S)
		if (ccHObject* o = signObject(B, m_signCounter + (++k)))
			holder->addChild(o);
	m_signCounter += k;
	bool newGroup = false;
	ccHObject* group = resultGroup(newGroup);
	group->addChild(holder);
	addResult(holder, newGroup, group);
	pushResult({holder->getUniqueID()}, 12);
	const QString msg = QString::fromUtf8("Nájdených %1 tabúľ značiek (intenzita ≥ %2, plocha ≥ %3 m²).").arg(S.size()).arg(thr, 0, 'f', 0).arg(m_signMinArea->value(), 0, 'f', 2);
	setInfo(msg);
	m_app->dispToConsole(tag() + msg);
	m_app->updateUI();
	refresh();
}

// =====================================================================================
// saved profiles (guardrail, rail, kerb...): the template of a traced line, found again elsewhere

namespace
{
const char* kPresetGroup = "qSlamNormals/Profiles";
}

void EdgeTool::presetFill(const QString& select)
{
	const QString prev = select.isEmpty() ? m_trPreset->currentText() : select;
	QSettings st;
	st.beginGroup(kPresetGroup);
	const QStringList names = st.childKeys();
	st.endGroup();
	m_trPreset->blockSignals(true);
	m_trPreset->clear();
	m_trPreset->addItem(QString::fromUtf8("— bez predlohy (profil z kliknutých bodov) —"));
	int sel = 0;
	for (const QString& n : names)
	{
		m_trPreset->addItem(n);
		if (n == prev)
			sel = m_trPreset->count() - 1;
	}
	m_trPreset->setCurrentIndex(sel);
	m_trPreset->blockSignals(false);
}

bool EdgeTool::presetLoad(edgecore::LineTemplate& t) const
{
	if (m_trPreset->currentIndex() <= 0)
		return false;
	QSettings st;
	st.beginGroup(kPresetGroup);
	const QString txt = st.value(m_trPreset->currentText()).toString();
	st.endGroup();
	return edgecore::templateFromText(txt.toStdString(), t);
}

void EdgeTool::presetSave()
{
	if (m_tr.stage < 2 || !m_tr.tplF.ok || m_tr.manual)
	{
		setInfo(QString::fromUtf8("Najprv nasleduj líniu automaticky (najlepšie s bodmi vybranými v reze – napr. horná a spodná hrana zvodidla), "
		                          "potom jej profil ulož ako predlohu."));
		return;
	}
	bool ok = false;
	const QString name = QInputDialog::getText(this, QString::fromUtf8("Uložiť predlohu profilu"), QString::fromUtf8("Názov (napr. Zvodidlo NH4, Koľajnica 49E1):"),
	                                           QLineEdit::Normal, QString(), &ok)
	                         .trimmed();
	if (!ok || name.isEmpty())
		return;
	QSettings st;
	st.beginGroup(kPresetGroup);
	if (st.contains(name) &&
	    QMessageBox::question(this, QString::fromUtf8("Predloha existuje"), QString::fromUtf8("Predloha „%1“ už existuje. Prepísať?").arg(name)) != QMessageBox::Yes)
		return;
	st.setValue(name, QString::fromStdString(edgecore::templateToText(m_tr.tplF)));
	st.endGroup();
	presetFill(name);
	setInfo(QString::fromUtf8("Predloha „%1“ uložená (%2 sledovaných bodov). Pri ďalšom prvku ju vyber a klikni 2 body pozdĺž neho.")
	            .arg(name)
	            .arg(m_tr.tplF.anchors.size()));
}

void EdgeTool::presetDelete()
{
	if (m_trPreset->currentIndex() <= 0)
		return;
	const QString name = m_trPreset->currentText();
	if (QMessageBox::question(this, QString::fromUtf8("Zmazať predlohu"), QString::fromUtf8("Zmazať predlohu „%1“?").arg(name)) != QMessageBox::Yes)
		return;
	QSettings st;
	st.beginGroup(kPresetGroup);
	st.remove(name);
	st.endGroup();
	presetFill();
}

void EdgeTool::presetExport()
{
	if (m_trPreset->currentIndex() <= 0)
	{
		setInfo(QString::fromUtf8("Vyber predlohu, ktorú chceš exportovať."));
		return;
	}
	const QString name = m_trPreset->currentText();
	const QString file = QFileDialog::getSaveFileName(this, QString::fromUtf8("Exportovať predlohu"), name + ".sntpl", QString::fromUtf8("Predloha profilu (*.sntpl)"));
	if (file.isEmpty())
		return;
	QSettings st;
	st.beginGroup(kPresetGroup);
	const QString txt = st.value(name).toString();
	st.endGroup();
	QFile f(file);
	if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Súbor sa nedá zapísať.</font>"));
		return;
	}
	f.write(("NAME " + name + "\n").toUtf8());
	f.write(txt.toUtf8());
	f.close();
	setInfo(QString::fromUtf8("Predloha „%1“ exportovaná.").arg(name));
}

void EdgeTool::presetImport()
{
	const QString file = QFileDialog::getOpenFileName(this, QString::fromUtf8("Importovať predlohu"), QString(), QString::fromUtf8("Predloha profilu (*.sntpl)"));
	if (file.isEmpty())
		return;
	QFile f(file);
	if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
		return;
	QString all = QString::fromUtf8(f.readAll());
	QString name = QFileInfo(file).completeBaseName();
	if (all.startsWith("NAME "))
	{
		const int nl = all.indexOf('\n');
		name = all.mid(5, nl - 5).trimmed();
		all = all.mid(nl + 1);
	}
	edgecore::LineTemplate t;
	if (!edgecore::templateFromText(all.toStdString(), t))
	{
		setInfo(QString::fromUtf8("<font color='#c03030'>Súbor nie je predloha profilu.</font>"));
		return;
	}
	QSettings st;
	st.beginGroup(kPresetGroup);
	st.setValue(name, all);
	st.endGroup();
	presetFill(name);
	setInfo(QString::fromUtf8("Predloha „%1“ importovaná.").arg(name));
}
