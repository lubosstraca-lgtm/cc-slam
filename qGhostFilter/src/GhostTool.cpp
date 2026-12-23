#include "ShowInView.h"
#include "GhostTool.h"
#include "CCCompat.h"
#include "ScreenPick.h"
#include "SlamClip.h"
#include "JobProfile.h"
#include "CrossMapDialog.h"
#include "ToolWindow.h"
#include "GhostUtil.h"

// CloudCompare
#include <CCConst.h>
#include <ReferenceCloud.h>
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QAbstractSpinBox>
#include <QApplication>
#include <QButtonGroup>
#include <QDialog>
#include <QDialogButtonBox>
#include <limits>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMap>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTextEdit>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <climits>
#include <cmath>
#include <map>

namespace
{
const char* kGhostField = "Ghost";
const char* kClassField = "Classification";
const char* kPrevClassField = "Ghost prev class"; //!< class before a ghost was classified (NaN = not changed)

QString fmtCount(uint64_t n)
{
	return QString("%L1").arg(qulonglong(n));
}

//! the focus is in a text input: keys like Backspace / Delete belong to it
bool isTextInput(const QWidget* w)
{
	if (!w)
		return false;
	if (qobject_cast<const QLineEdit*>(w) || qobject_cast<const QAbstractSpinBox*>(w) || qobject_cast<const QTextEdit*>(w) ||
	    qobject_cast<const QPlainTextEdit*>(w))
		return true;
	const QComboBox* cb = qobject_cast<const QComboBox*>(w);
	return cb && cb->isEditable();
}

QString tag()
{
	return QStringLiteral("[Ghosty] ");
}
} // namespace

namespace win = slamkit::win;

GhostTool::GhostTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle("Ghosty");
	m_content = new QWidget;
	auto* main = new QVBoxLayout(m_content);
	main->setContentsMargins(8, 8, 8, 8);
	main->setSpacing(6);
	auto quiet = [](QPushButton* b) {
		b->setFocusPolicy(Qt::NoFocus); // the keys belong to the tool
		return b;
	};

	// ---- the settings: everything that is set once
	m_settings = new win::SettingsDialog(QString::fromUtf8("Ghosty"), this, [this]() {
		m_window->setValue(1.0);
		m_snap->setChecked(true);
		m_classify->setChecked(false);
		m_class->setValue(7);
	});
	{
		auto* f = m_settings->page(QString::fromUtf8("Rez a zápis"));
		// job profile shared by the SLAM plugins: Interior -> mirrors on walls (vertical, 2 points),
		// the others -> water surfaces (horizontal)
		m_profile = new QComboBox;
		m_profile->addItems(slamkit::profileNames());
		m_profile->setToolTip(QString::fromUtf8("Profil zákazky – spoločný pre všetky SLAM pluginy, uloží sa do mračna.\n"
		                                        "Interiér: zrkadlá na stenách (zvislá rovina), ostatné: vodná hladina (vodorovná)."));
		f->addRow(QString::fromUtf8("Profil zákazky:"), m_profile);
		m_window = new QDoubleSpinBox;
		m_window->setRange(0.2, 50);
		m_window->setDecimals(1);
		m_window->setValue(1.0);
		m_window->setSuffix(" m");
		m_window->setToolTip("Mapa siaha takto ďaleko za koncové body rezu (pri vodorovnej a všeobecnej rovine: polomer okolo bodov)");
		f->addRow("Okraj mapy:", m_window);
		m_snap = new QCheckBox("Prichytiť na stenu");
		m_snap->setChecked(true);
		m_snap->setToolTip("Rovina sa z bodov v páse ±30 cm okolo čiary natočí (±8°) a posunie na líce steny najbližšie k čiare");
		f->addRow(m_snap);
		auto* rowCls = new QHBoxLayout;
		m_classify = new QCheckBox("Zapísať do klasifikácie, trieda:");
		m_classify->setToolTip("Ghosty dostanú v poli Classification túto triedu (7 = low noise, 18 = high noise).\n"
		                       "Ak pole neexistuje, vytvorí sa (ostatné body = 1, unclassified). Späť vráti pôvodnú triedu.");
		m_class = new QSpinBox;
		m_class->setRange(0, 255);
		m_class->setValue(7);
		rowCls->addWidget(m_classify);
		rowCls->addWidget(m_class);
		rowCls->addStretch(1);
		f->addRow(rowCls);
	}

	// ---- head
	main->addWidget(win::head(QString::fromUtf8("Ghosty"), [this]() { openSettings(); },
	                          QString::fromUtf8("Profil zákazky, okraj mapy, prichytenie na stenu, zápis do klasifikácie. Bežne ich netreba meniť.")));
	m_title = new win::Hint(QString());
	main->addWidget(m_title);

	// ---- what the reflection comes from
	m_modes = new QButtonGroup(this);
	{
		auto* row = new QHBoxLayout;
		row->setSpacing(4);
		const char* names[] = {"Zrkadlo", "Voda, podlaha", "Pod terénom"};
		const char* tips[] = {"Zrkadlo, sklo alebo lesklá stena: označ jeho rovinu, v mape prechodov lúčov potom obrys.",
		                      "Vodná hladina alebo lesklá podlaha: stačí klik na jej úroveň.",
		                      "Odrazy v mokrej vozovke, v kaluži alebo v skle pri zemi: body hlbšie pod terénom, bez klikania."};
		for (int k = 0; k < 3; ++k)
		{
			auto* b = win::toggle(QString::fromUtf8(names[k]), QString::fromUtf8(tips[k]));
			m_modes->addButton(b, k);
			row->addWidget(b, 1);
		}
		main->addLayout(row);
	}

	auto* form = new QFormLayout;
	form->setContentsMargins(0, 0, 0, 0);
	m_planeType = new QComboBox;
	m_planeType->addItem(QString::fromUtf8("Čiarou v pôdoryse"), P_LINE);
	m_planeType->addItem(QString::fromUtf8("2 body na stene (zvislá)"), P_VERTICAL);
	m_planeType->addItem(QString::fromUtf8("3 body (šikmá)"), P_GENERAL);
	m_planeType->addItem(QString::fromUtf8("Neviem kde je, kliknem ghosty"), P_GHOSTS);
	m_planeType->setToolTip("Čiarou v pôdoryse: v pohľade zhora 2 kliky pozdĺž steny – okamžité aj pri veľkom mračne\n"
	                        "2 body na stene: zvislá rovina cez 2 body mračna\n"
	                        "3 body: šikmé sklo, strešné okno\n"
	                        "Kliknem ghosty: klikni 1–5 bodov, o ktorých vieš, že sú odraz – ukáže sa lúč od skenera\n"
	                        "a „Nájsť rovinu zrkadla“ odhadne rovinu zrkadla / skla");
	m_planeLabel = new QLabel(QString::fromUtf8("Rovinu označím:"));
	form->addRow(m_planeLabel, m_planeType);
	m_trajCombo = new QComboBox;
	m_trajCombo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
	m_trajCombo->setMinimumContentsLength(14);
	m_trajCombo->setToolTip("Trajektória z toho istého spracovania ako mračno (bod = poloha skenera, pole GPS času)");
	m_trajLabel = new QLabel(QString::fromUtf8("Trajektória:"));
	form->addRow(m_trajLabel, m_trajCombo);
	main->addLayout(form);

	// ---- what to do now, and the buttons for it
	m_info = new win::InfoBox;
	main->addWidget(m_info);
	m_btnTop = quiet(new QPushButton("Pohľad zhora"));
	m_btnTop->setToolTip("Ortografický pohľad zhora (na kreslenie čiary v pôdoryse)");
	main->addWidget(m_btnTop);
	m_btnEstimate = quiet(win::primary("Nájsť rovinu zrkadla"));
	m_btnEstimate->setToolTip("Z kliknutých ghost bodov odhadne rovinu zrkadla (prvý povrch, ktorým ich lúče prechádzajú)\n"
	                          "a otvorí jej mapu prechodov. Najlepšie 2–3 zjavné ghosty (napr. za stenou).");
	main->addWidget(m_btnEstimate);
	m_btnClearRays = quiet(new QPushButton("Vymazať lúče"));
	main->addWidget(m_btnClearRays);
	m_btnBelow = quiet(win::primary(QString::fromUtf8("Nájsť odrazy pod terénom…")));
	m_btnBelow->setToolTip(QString::fromUtf8("Body hlbšie pod terénom (odraz v mokrej vozovke, v kaluži, v skle pri zemi) – bez trajektórie.\n"
	                                         "Treba pole HeightAboveGround z Klasifikácie terénu. Voliteľne len tmavé body\n"
	                                         "(odrazy majú nižšiu intenzitu). Výsledok je ako jedno „zrkadlo“ v zozname (dá sa vrátiť)."));
	connect(m_btnBelow, &QPushButton::clicked, this, &GhostTool::belowGround);
	main->addWidget(m_btnBelow);
	m_hide = new QCheckBox("Skryť ghosty (H)");
	m_hide->setFocusPolicy(Qt::NoFocus);
	m_hide->setToolTip("Ghosty sa v 3D okne skryjú (ako pri nástroji Segment). Mračno sa tým nemení –\n"
	                   "pri uložení obsahuje všetky body; na export použi Rozdeliť alebo klasifikáciu.");
	main->addWidget(m_hide);

	// ---- back, discard, close (a mirror is saved in the map window: „Odfiltrovať“)
	main->addWidget(win::line());
	auto* row = new QHBoxLayout;
	m_btnUndo = quiet(new QPushButton("Vrátiť zrkadlo (Ctrl+Z)"));
	m_btnUndo->setToolTip("Zruší posledné zrkadlo (body sa vrátia, obrys sa zmaže)");
	m_btnDrop = quiet(new QPushButton(QString::fromUtf8("Zahodiť kliky (Esc)")));
	m_btnDrop->setToolTip(QString::fromUtf8("Začne označovať rovinu odznova. Backspace vráti len posledný klik."));
	connect(m_btnDrop, &QPushButton::clicked, this, [this]() { resetClicks(); });
	auto* btnClose = quiet(new QPushButton("Zavrieť"));
	row->addWidget(m_btnUndo);
	row->addWidget(m_btnDrop);
	row->addStretch(1);
	row->addWidget(btnClose);
	main->addLayout(row);

	// ---- mirrors of this cloud
	auto* gList = new QWidget;
	auto* lList = new QVBoxLayout(gList);
	lList->setContentsMargins(0, 0, 0, 0);
	m_mirrorList = new QListWidget;
	m_mirrorList->setSelectionMode(QAbstractItemView::ExtendedSelection);
	m_mirrorList->setFixedHeight(110);
	m_mirrorList->setToolTip("Dvojklik = priblížiť. Výber viacerých: Ctrl / Shift.");
	lList->addWidget(m_mirrorList);
	auto* rowList = new QHBoxLayout;
	m_btnDelete = new QPushButton("Zmazať vybrané");
	m_btnDelete->setToolTip("Body vybraných zrkadiel prestanú byť ghostami (vráti sa aj pôvodná trieda), obrysy sa zmažú");
	m_btnZoom = new QPushButton("Ukázať");
	rowList->addWidget(m_btnDelete);
	rowList->addWidget(m_btnZoom);
	lList->addLayout(rowList);
	auto* rowOut = new QHBoxLayout;
	m_btnSplit = new QPushButton("Rozdeliť");
	m_btnSplit->setToolTip("Vytvorí dve mračná: čisté (Ghost = 0) a ghosty (Ghost > 0); pôvodné skryje");
	m_btnApplySaved = new QPushButton("Použiť uložené obrysy…");
	m_btnApplySaved->setToolTip("Obrysy zrkadiel z iného mračna (napr. zriedeného) aplikuje na toto mračno.\n"
	                            "Použijú sa obrysy vybrané v strome, inak všetky obrysy iných mračien.");
	rowOut->addWidget(m_btnSplit);
	rowOut->addWidget(m_btnApplySaved);
	lList->addLayout(rowOut);
	m_listSec = new win::Section(QString::fromUtf8("Zrkadlá tohto mračna"), gList, "qGhostFilter/open_list", false, [this]() { fitPanel(); });
	main->addWidget(m_listSec);

	// permanent height clip shared with SLAM vectorization (e.g. hide the ceiling above a mirror)
	m_clipPanel = new slamclip::Panel(m_app, [this](int mode) {
		m_clipPick = mode;
		m_app->dispToConsole(tag() + (mode == 3 ? QString::fromUtf8("Klikni na podlahu podlažia – orez sa nastaví okolo nej.")
		                                        : QString::fromUtf8("Klikni bod, ktorého výška bude %1 orezu.").arg(mode == 1 ? "vrch" : "spodok")));
	});
	main->addWidget(new win::Section(QString::fromUtf8("Orez výšky (napr. skryť strop)"), m_clipPanel, "qGhostFilter/open_clip", false, [this]() { fitPanel(); }));

	m_content->setMinimumWidth(win::kWidth);
	m_scroll = win::wrap(this, m_content);

	connect(m_modes, &QButtonGroup::idClicked, this, [this](int) {
		resetClicks();
		applyInteraction();
	});
	connect(m_planeType, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
		resetClicks();
		applyInteraction();
	});
	connect(m_btnTop, &QPushButton::clicked, this, [this]() {
		if (!m_associatedWin)
			return;
		m_associatedWin->setPerspectiveState(false, true);
		m_associatedWin->setView(CC_TOP_VIEW);
		updateInfo();
	});
	connect(m_hide, &QCheckBox::toggled, this, [this](bool) { updateVisibility(); });
	connect(m_classify, &QCheckBox::toggled, m_class, &QWidget::setEnabled);
	connect(m_btnUndo, &QPushButton::clicked, this, &GhostTool::undoLast);
	connect(m_btnSplit, &QPushButton::clicked, this, &GhostTool::splitClouds);
	connect(m_btnApplySaved, &QPushButton::clicked, this, &GhostTool::applySavedOutlines);
	connect(m_btnEstimate, &QPushButton::clicked, this, &GhostTool::estimateFromGhosts);
	connect(m_btnClearRays, &QPushButton::clicked, this, [this]() {
		clearRays();
		updateInfo();
	});
	connect(m_btnDelete, &QPushButton::clicked, this, [this]() {
		std::set<int> ids;
		for (QListWidgetItem* it : m_mirrorList->selectedItems())
			ids.insert(it->data(Qt::UserRole).toInt());
		if (ids.empty())
			return;
		if (QMessageBox::question(m_app->getMainWindow(), "Ghosty", QString("Zmazať %1 zrkadiel? Ich body prestanú byť ghostami.").arg(ids.size())) ==
		    QMessageBox::Yes)
			deleteMirrors(ids);
	});
	connect(m_btnZoom, &QPushButton::clicked, this, [this]() {
		if (QListWidgetItem* it = m_mirrorList->currentItem())
			zoomToMirror(it->data(Qt::UserRole).toInt());
	});
	connect(m_mirrorList, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* it) { zoomToMirror(it->data(Qt::UserRole).toInt()); });
	connect(m_mirrorList, &QListWidget::itemSelectionChanged, this, [this]() {
		m_btnDelete->setEnabled(!m_mirrorList->selectedItems().isEmpty());
		m_btnZoom->setEnabled(m_mirrorList->currentItem() != nullptr);
	});
	connect(btnClose, &QPushButton::clicked, this, [this]() { stop(true); });

	// Escape is also caught by ccOverlayDialog's own filter (it would close the tool)
	addOverriddenShortcut(Qt::Key_Escape);
	connect(this, &ccOverlayDialog::shortcutTriggered, this, [this](int key) {
		if (key == Qt::Key_Escape)
			resetClicks();
	});

	loadSettings();
}

GhostTool::~GhostTool()
{
	if (m_keyFilter)
		qApp->removeEventFilter(this);
	// never owned by the DB tree (only by the window's own DB while running)
	clearRays();
	delete m_marks;
	delete m_preview;
	delete m_rayScanners;
}

int GhostTool::planeType() const
{
	if (m_modes->checkedId() == M_BELOW)
		return P_NONE;
	return m_modes->checkedId() == M_WATER ? int(P_HORIZONTAL) : m_planeType->currentData().toInt();
}

void GhostTool::setPlaneType(int type)
{
	if (type == P_HORIZONTAL)
	{
		m_modes->button(M_WATER)->setChecked(true);
		return;
	}
	m_modes->button(M_MIRROR)->setChecked(true);
	m_planeType->setCurrentIndex(std::max(0, m_planeType->findData(type)));
}

void GhostTool::openSettings()
{
	// modal: the keys of the tool do not take the digits typed here
	saveSettings();
	const int profile = m_profile->currentIndex();
	if (m_settings->run())
	{
		saveSettings();
		if (m_profile->currentIndex() != profile)
		{
			slamkit::setJobProfile(m_cloud, m_profile->currentIndex());
			applyProfile(m_profile->currentIndex());
			resetClicks();
		}
	}
	else
	{
		loadSettings();
		m_profile->setCurrentIndex(profile);
	}
	updateInfo();
}

void GhostTool::fitPanel()
{
	win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void GhostTool::applyProfile(int profile)
{
	setPlaneType(profile == slamkit::PROFILE_INTERIOR ? P_VERTICAL : P_HORIZONTAL);
}

void GhostTool::setCloud(ccPointCloud* pc)
{
	if (pc != m_cloud)
	{
		m_mirrors.clear();
		m_groupID = 0;
		m_trajID = 0; // the trajectory is cached in the local frame of the cloud
	}
	if (pc != m_cloud || (m_cloud && m_runIdx && m_cloud->size() == 0))
		m_runIdx.reset();
	m_cloud = pc;
	m_profile->setCurrentIndex(slamkit::jobProfile(pc));
	if (slamkit::profileChangedFor("qGhostFilter", pc))
		applyProfile(slamkit::jobProfile(pc));
	m_clicks.clear();
}

bool GhostTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		m_associatedWin->signalEmitter()->disconnect(this);
	return ccOverlayDialog::linkWith(win);
}

bool GhostTool::start()
{
	if (!m_associatedWin || !m_cloud)
		return false;
	m_cloudTimeField = slamkit::guessTimeField(m_cloud);
	if (m_cloudTimeField.isEmpty())
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     QString("Mračno '%1' nemá pole GPS času – bez neho sa nedá zistiť poloha skenera pri meraní bodov.").arg(m_cloud->getName()));
		return false;
	}
	fillTrajectories();
	if (m_trajCombo->count() == 0)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     "Nie je otvorená trajektória (mračno s poľom GPS času).\nOtvor trajektóriu z toho istého spracovania a spusti nástroj znova.");
		return false;
	}
	m_title->setText(QString("Mračno: %1 (%2 bodov)").arg(m_cloud->getName(), fmtCount(m_cloud->size())));
	CCVector3 bbMin, bbMax;
	m_cloud->getBoundingBox(bbMin, bbMax);
	m_zRef = 0.5 * (double(bbMin.z) + double(bbMax.z));

	if (!m_marks)
	{
		m_marks = new ccPointCloud("ghost clicks");
		m_marks->setPointSize(9);
		m_marks->showColors(true);
	}
	ccGLWindowSignalEmitter* em = m_associatedWin->signalEmitter();
	Q_UNUSED(em);
	if (!m_clicker)
	{
		m_clicker = new slamkit::ClickDetector(this);
		m_clicker->onClick = [this](int x, int y) { onClick(x, y); };
	}
	m_clicker->attach(m_associatedWin);
	m_associatedWin->setUnclosable(true);
	m_associatedWin->addToOwnDB(m_marks);
	applyInteraction();
	if (!m_keyFilter)
	{
		qApp->installEventFilter(this);
		m_keyFilter = true;
	}
	resetClicks();
	// ghosts of an earlier session are hidden again if the option is on (otherwise the visibility
	// of the cloud is left as it is)
	if (m_hide->isChecked())
		updateVisibility();
	refreshMirrorList();
	return ccOverlayDialog::start();
}

void GhostTool::stop(bool accepted)
{
	saveSettings();
	clearPreview();
	clearRays();
	if (m_keyFilter)
	{
		qApp->removeEventFilter(this);
		m_keyFilter = false;
	}
	if (m_associatedWin)
	{
		m_associatedWin->signalEmitter()->disconnect(this);
		if (m_clicker)
			m_clicker->attach(nullptr);
		if (m_marks)
			m_associatedWin->removeFromOwnDB(m_marks);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->redraw(false, false);
	}
	ccOverlayDialog::stop(accepted);
}

// =====================================================================================
// keyboard

bool GhostTool::eventFilter(QObject* obj, QEvent* e)
{
	const QEvent::Type type = e->type();
	if (m_keyFilter && (type == QEvent::ShortcutOverride || type == QEvent::KeyPress))
	{
		auto* ke = static_cast<QKeyEvent*>(e);
		const int key = ke->key();
		const bool ctrl = (ke->modifiers() & Qt::ControlModifier) != 0;
		const bool del = key == Qt::Key_Delete || key == Qt::Key_Backspace;
		const bool ours = del || key == Qt::Key_H || (ctrl && key == Qt::Key_Z) || key == Qt::Key_Escape;
		if (ours && !isTextInput(QApplication::focusWidget()))
		{
			// keys of other windows (the map dialog, message boxes) belong to them; but the Delete /
			// Backspace shortcut of CloudCompare ("Delete" action) must never fire while the tool runs
			QWidget* w = qobject_cast<QWidget*>(obj);
			const bool otherWindow =
			    QApplication::activeModalWidget() != nullptr || (w && w->window() != m_app->getMainWindow() && w->window() != this);
			if (type == QEvent::ShortcutOverride)
			{
				if (del)
				{
					e->accept(); // = "the focus widget handles this key": no shortcut is triggered
					return !otherWindow;
				}
				if (!otherWindow && !m_mapOpen)
				{
					e->accept();
					return true;
				}
				return false;
			}
			if (otherWindow)
				return false; // e.g. Backspace in the map dialog
			if (m_mapOpen)
				return del; // the main window is frozen while the map is open: swallow Delete / Backspace
			// KeyPress in the main window / 3D view / this panel
			if (key == Qt::Key_Backspace)
				removeLastClick();
			else if (key == Qt::Key_Delete)
				m_app->dispToConsole(tag() + "Delete je počas nástroja Ghosty vypnutý (ochrana pred zmazaním mračna).");
			else if (key == Qt::Key_H)
				m_hide->toggle();
			else if (ctrl && key == Qt::Key_Z)
				undoLast();
			else if (key == Qt::Key_Escape)
				resetClicks();
			return true;
		}
	}
	// the base class filter (installed on the top-level windows by linkWith) emits shown() on Show
	// and handles Escape; as an application-wide filter we must not feed it every widget's events
	if (type == QEvent::Show)
		return obj == m_app->getMainWindow() ? ccOverlayDialog::eventFilter(obj, e) : false;
	if (type == QEvent::KeyPress)
	{
		QWidget* w = qobject_cast<QWidget*>(obj);
		if (w && w->isWindow() && (w == m_app->getMainWindow() || w == this))
			return ccOverlayDialog::eventFilter(obj, e);
	}
	return false;
}

// =====================================================================================
// clicks

int GhostTool::clicksNeeded() const
{
	switch (planeType())
	{
	case P_NONE:
		return INT_MAX; // nothing to click
	case P_HORIZONTAL:
		return 1;
	case P_GENERAL:
		return 3;
	case P_GHOSTS:
		return INT_MAX; // the plane is estimated on request
	default:
		return 2;
	}
}

void GhostTool::applyInteraction()
{
	if (!m_associatedWin)
		return;
	// every mode: screen clicks + depth buffer (no slow point picking of CloudCompare on a big cloud)
	m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA | slamkit::ClickDetector::interactionFlags());
}

void GhostTool::resetClicks()
{
	m_clicks.clear();
	m_clickIdx.clear();
	showMarks();
	updateInfo();
}

void GhostTool::removeLastClick()
{
	if (!m_clicks.empty())
	{
		m_clicks.pop_back();
		if (!m_clickIdx.empty())
			m_clickIdx.pop_back();
		if (planeType() == P_GHOSTS && !m_rays.empty())
		{
			if (m_associatedWin)
				m_associatedWin->removeFromOwnDB(m_rays.back());
			delete m_rays.back();
			m_rays.pop_back();
		}
		showMarks();
		updateInfo();
	}
}

void GhostTool::showMarks()
{
	if (!m_marks)
		return;
	m_marks->clear();
	if (!m_clicks.empty() && m_marks->reserve(unsigned(m_clicks.size())))
	{
		for (const CCVector3d& c : m_clicks)
			m_marks->addPoint(c.toPC());
		m_marks->setColor(ccColor::Rgba(255, 0, 255, 255));
		if (m_cloud)
			m_marks->copyGlobalShiftAndScale(*m_cloud);
	}
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

void GhostTool::updateInfo()
{
	const int need = clicksNeeded(), have = int(m_clicks.size());
	QString what;
	switch (planeType())
	{
	case P_LINE:
		what = have == 0 ? QString("V pohľade zhora klikni <b>začiatok čiary</b> pozdĺž steny (stačí približne).")
		                 : QString("Klikni <b>koniec čiary</b>. Dlhú stenu môžeš pokryť jednou čiarou.");
		if (m_associatedWin)
		{
			CCVector3d P;
			bool above = true;
			if (screenToGround(m_associatedWin->qtWidth() / 2, m_associatedWin->qtHeight() / 2, P, above) && !above)
				what += "<br><span style='color:#c03030'>Nie si v pohľade zhora – klikni „Pohľad zhora“.</span>";
		}
		break;
	case P_NONE:
		what = QString::fromUtf8("Nájde body hlboko pod terénom (mokrá vozovka, kaluž, sklo pri zemi). Netreba klikať do mračna, "
		                         "treba len výšku nad terénom z nástroja <b>Klasifikácia terénu</b>.");
		break;
	case P_HORIZONTAL:
		what = "Klikni na bod <b>na úrovni hladiny</b> (breh, okraj vody).";
		break;
	case P_GENERAL:
		what = QString("Klikni <b>%1. bod</b> roviny (3 body, nie na jednej priamke).").arg(have + 1);
		break;
	case P_GHOSTS:
		what = have == 0 ? QString("Klikni bod, o ktorom vieš, že je <b>odraz</b> (najlepšie zjavný, napr. za stenou). Ukáže sa jeho lúč.")
		                 : QString("Pridaj ďalšie ghosty (2–3 stačia) alebo klikni <b>Nájsť rovinu zrkadla</b>.");
		break;
	default:
		what = have == 0 ? QString("Klikni <b>1. bod</b> na stenu so zrkadlom.") : QString("Klikni <b>2. bod</b> na tú istú stenu.");
		break;
	}
	const int type = planeType();
	if (type != P_NONE)
		what += need == INT_MAX ? QString::fromUtf8("<br><span style='color:#606060'>Kliknuté: %1</span>").arg(have)
		                        : QString::fromUtf8("<br><span style='color:#606060'>Kliknuté: %1 z %2</span>").arg(have).arg(need);
	size_t total = 0;
	for (const Mirror& m : m_mirrors)
		total += m.count;
	if (!m_mirrors.empty())
		what += QString::fromUtf8("<br>Teraz odfiltrované: <b>%1</b>, ghostov: %2").arg(m_mirrors.size()).arg(fmtCount(total));
	m_info->setHtml(what);
	m_planeType->setVisible(m_modes->checkedId() == M_MIRROR);
	m_planeLabel->setVisible(m_modes->checkedId() == M_MIRROR);
	m_trajCombo->setVisible(type != P_NONE);
	m_trajLabel->setVisible(type != P_NONE);
	m_btnBelow->setVisible(type == P_NONE);
	m_btnDrop->setEnabled(have > 0);
	m_btnUndo->setEnabled(!m_mirrors.empty());
	m_btnSplit->setEnabled(m_cloud && m_cloud->getScalarFieldIndexByName(kGhostField) >= 0);
	m_btnTop->setVisible(type == P_LINE);
	m_btnEstimate->setVisible(planeType() == P_GHOSTS);
	m_btnEstimate->setEnabled(planeType() == P_GHOSTS && !m_clicks.empty());
	m_btnClearRays->setVisible(planeType() == P_GHOSTS || !m_rays.empty());
	m_btnClearRays->setEnabled(!m_rays.empty() || m_planeShape != nullptr);
	fitPanel();
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { fitPanel(); });
}

bool GhostTool::screenToGround(int x, int y, CCVector3d& P, bool& fromAbove) const
{
	if (!m_associatedWin)
		return false;
	ccGLCameraParameters cam;
	m_associatedWin->getGLCameraParameters(cam);
	const QPointF g = m_associatedWin->toCornerGLCoordinates(x, y);
	CCVector3d p0, p1;
	if (!cam.unproject(CCVector3d(g.x(), g.y(), 0.0), p0) || !cam.unproject(CCVector3d(g.x(), g.y(), 1.0), p1))
		return false;
	CCVector3d d = p1 - p0;
	const double len = d.norm();
	if (!(len > 0))
		return false;
	d /= len;
	fromAbove = std::abs(d.z) > 0.95;
	if (std::abs(d.z) < 1e-6)
		return false; // looking horizontally: no intersection with the plan
	const double t = (m_zRef - p0.z) / d.z;
	P = p0 + d * t;
	P.z = m_zRef;
	return true;
}

void GhostTool::onClick(int x, int y)
{
	if (!m_cloud || m_mapOpen)
		return;
	if (m_clipPick || slamclip::pendingPick()) // this click sets the height clip
	{
		CCVector3d C;
		if (slamkit::depthPick(m_associatedWin, x, y, C))
		{
			const int mode = m_clipPick ? m_clipPick : slamclip::pendingPick();
			m_clipPick = 0;
			m_clipPanel->takeClick(mode, m_cloud->toGlobal3d(C).z);
		}
		return;
	}
	if (planeType() == P_NONE)
		return;
	if (planeType() == P_LINE)
	{
		CCVector3d P;
		bool above = true;
		if (!screenToGround(x, y, P, above))
		{
			m_app->dispToConsole(tag() + "Klik sa nedá premietnuť do pôdorysu – prepni na pohľad zhora.", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			return;
		}
		addClick(P);
		return;
	}
	// the visible point under the click (depth buffer: instantaneous, also through the height clip)
	CCVector3d P;
	if (!slamkit::depthPick(m_associatedWin, x, y, P))
	{
		m_app->dispToConsole(tag() + "Pod kliknutím nie je žiadny bod – klikni priamo na mračno", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	if (planeType() == P_GHOSTS)
	{
		// the ghost point itself (its GPS time gives the scanner position): nearest cloud point
		if (!m_runIdx)
		{
			QApplication::setOverrideCursor(Qt::WaitCursor);
			m_runIdx = std::make_unique<slamkit::RunIndex>(reinterpret_cast<const float*>(m_cloud->getPoint(0)), m_cloud->size(), 6.0);
			m_runIdx->build();
			QApplication::restoreOverrideCursor();
		}
		const double q[3] = {P.x, P.y, P.z};
		size_t idx = m_runIdx->nearest(q, 0.05);
		if (idx == SIZE_MAX)
			idx = m_runIdx->nearest(q, 0.15);
		if (idx == SIZE_MAX || idx >= m_cloud->size())
		{
			m_app->dispToConsole(tag() + "Klikni na bod mračna, ktoré nástroj spracúva", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			return;
		}
		const CCVector3* Q = m_cloud->getPoint(unsigned(idx));
		m_clicks.push_back(Q->toDouble());
		m_clickIdx.push_back(uint32_t(idx));
		showRay(uint32_t(idx));
		showMarks();
		updateInfo();
		return;
	}
	addClick(P);
}

void GhostTool::addClick(const CCVector3d& P)
{
	m_clicks.push_back(P);
	m_clickIdx.push_back(UINT32_MAX);
	showMarks();
	updateInfo();
	if (int(m_clicks.size()) >= clicksNeeded())
		runPlane();
}

// =====================================================================================
// trajectory

void GhostTool::fillTrajectories()
{
	const unsigned keep = m_trajCombo->count() ? m_trajCombo->currentData().toUInt() : 0;
	QSettings s;
	const QString lastName = s.value("qGhostFilter/trajectory").toString();
	m_trajCombo->clear();
	int sel = -1;
	for (ccPointCloud* pc : ghostui::trajectoryCandidates(m_app, m_cloud))
	{
		m_trajCombo->addItem(QString("%1 (%2 bodov)").arg(pc->getName(), fmtCount(pc->size())), pc->getUniqueID());
		if (sel < 0 && (pc->getUniqueID() == keep || pc->getUniqueID() == m_trajID))
			sel = m_trajCombo->count() - 1;
	}
	if (sel < 0 && !lastName.isEmpty())
		for (int i = 0; i < m_trajCombo->count(); ++i)
			if (m_trajCombo->itemText(i).startsWith(lastName + " ("))
				sel = i;
	if (sel >= 0)
		m_trajCombo->setCurrentIndex(sel);
}

bool GhostTool::ensureTrajectory(QString& error)
{
	const unsigned id = m_trajCombo->currentData().toUInt();
	ccHObject* root = m_app->dbRootObject();
	ccPointCloud* traj = root ? ccHObjectCaster::ToPointCloud(root->find(id)) : nullptr;
	if (!traj)
	{
		error = "Trajektória už nie je otvorená.";
		return false;
	}
	if (id == m_trajID && traj->size() == m_trajSize && m_traj.size() >= 2)
		return true;
	const QString field = slamkit::guessTimeField(traj);
	if (field.isEmpty())
	{
		error = QString("Trajektória '%1' nemá pole GPS času.").arg(traj->getName());
		return false;
	}
	// trajectory in the LOCAL frame of the cloud (both may have different global shifts)
	ghost::Trajectory T;
	if (!slamkit::loadTrajectory(traj, field, m_cloud, T))
	{
		error = QString("Trajektória '%1' má menej ako 2 platné polohy.").arg(traj->getName());
		return false;
	}
	m_traj = std::move(T);
	m_trajID = id;
	m_trajSize = traj->size();
	QSettings().setValue("qGhostFilter/trajectory", traj->getName());
	m_app->dispToConsole(tag() + QString("Trajektória '%1': %2 polôh, pole času '%3', mračno: pole času '%4'")
	                                 .arg(traj->getName())
	                                 .arg(m_traj.size())
	                                 .arg(field, m_cloudTimeField));
	return true;
}

bool GhostTool::makeInput(ghost::Input& in, QString& error)
{
	if (!ensureTrajectory(error))
		return false;
	CCCoreLib::ScalarField* tsf = cccompat::sfByName(m_cloud, m_cloudTimeField.toStdString());
	if (!tsf)
	{
		error = "Mračno nemá pole GPS času.";
		return false;
	}
	in.xyz = reinterpret_cast<const float*>(m_cloud->getPoint(0));
	in.n = m_cloud->size();
	in.time = [tsf](size_t i) { return double(tsf->getValue(i)); };
	in.traj = &m_traj;
	return true;
}

// =====================================================================================
// plane -> map -> outlines -> filter

void GhostTool::runPlane()
{
	const int type = planeType();
	const std::vector<CCVector3d> clicks = m_clicks;
	resetClicks(); // the next clicks start a new section

	QString error;
	ghost::Input in;
	if (!makeInput(in, error))
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", error);
		return;
	}

	// plane
	const double a[3] = {clicks[0].x, clicks[0].y, clicks[0].z};
	ghost::Plane plane;
	QString planeText;
	const double W = m_window->value();
	ghost::MapParams mp;
	CCVector3 bbMin, bbMax;
	m_cloud->getBoundingBox(bbMin, bbMax);
	if (type == P_LINE || type == P_VERTICAL)
	{
		const double b[3] = {clicks[1].x, clicks[1].y, clicks[1].z};
		const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
		if (len < 0.05 || !ghost::Plane::vertical(a, b, plane))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Body sú príliš blízko pri sebe (v pôdoryse). Klikni ich ďalej od seba.");
			return;
		}
		QString snapText;
		if (m_snap->isChecked())
		{
			ghost::SnapInfo si;
			ghost::Plane snapped = plane;
			bool ok = false;
			if (ghostui::runWithProgress(m_app->getMainWindow(), "Prichytenie na stenu",
			                             [&](const ghost::Progress& pr) {
				                             ok = ghost::snapVerticalPlane(in.xyz, in.n, a, b, 0.3, 8.0, snapped, si, 0, pr);
			                             },
			                             error) &&
			    ok)
			{
				if (si.snapped)
				{
					plane = snapped;
					snapText = QString(", prichytený na stenu (posun %1 cm, natočenie %2°)").arg(si.offset * 100, 0, 'f', 1).arg(si.angleDeg, 0, 'f', 1);
				}
				else
					snapText = ", stena sa nenašla – rovina podľa kliknutia";
				m_app->dispToConsole(tag() + QString("Prichytenie: %1, bodov v páse %2, na líci %3, posun %4 m, natočenie %5°")
				                                 .arg(si.snapped ? "áno" : "nie")
				                                 .arg(fmtCount(si.bandPoints), fmtCount(si.facePoints))
				                                 .arg(si.offset, 0, 'f', 3)
				                                 .arg(si.angleDeg, 0, 'f', 2));
			}
		}
		planeText = QString("Zvislý rez %1 m%2. Pohľad na stenu: u vodorovne, v = výška.").arg(len, 0, 'f', 2).arg(snapText);
		mp.uMin = -0.5 * len - W, mp.uMax = 0.5 * len + W;
		// height: the whole cloud (all floors at this wall)
		mp.vMin = double(bbMin.z) - plane.o[2] - 0.1;
		mp.vMax = double(bbMax.z) - plane.o[2] + 0.1;
	}
	else if (type == P_HORIZONTAL)
	{
		plane = ghost::Plane::horizontal(a);
		planeText = QString("Vodorovná rovina vo výške %1 m (pôdorys, u = X, v = Y).").arg(m_cloud->toGlobal3d(clicks[0]).z, 0, 'f', 3);
		mp.uMin = -W - 3, mp.uMax = W + 3, mp.vMin = -W - 3, mp.vMax = W + 3;
	}
	else
	{
		const double b[3] = {clicks[1].x, clicks[1].y, clicks[1].z};
		const double c[3] = {clicks[2].x, clicks[2].y, clicks[2].z};
		if (!ghost::Plane::fromThree(a, b, c, plane))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Body ležia na jednej priamke – rovina sa nedá určiť.");
			return;
		}
		planeText = "Rovina cez 3 body.";
		mp.uMin = -W - 3, mp.uMax = W + 3, mp.vMin = -W - 3, mp.vMax = W + 3;
	}
	const double ext = std::max(mp.uMax - mp.uMin, mp.vMax - mp.vMin);
	mp.cell = std::max(0.02, ext / 2000.0);

	std::vector<std::array<double, 2>> marks;
	for (const CCVector3d& c : clicks)
	{
		const double p[3] = {c.x, c.y, c.z};
		double u, v;
		plane.toUV(p, u, v);
		marks.push_back({u, v});
	}

	openMap(in, plane, mp, marks, planeText);
}

void GhostTool::openMap(ghost::Input& in, const ghost::Plane& plane, const ghost::MapParams& mp, const std::vector<std::array<double, 2>>& marks,
                        const QString& planeText)
{
	QString error;
	ghost::CrossMap map;
	bool built = false;
	if (!ghostui::runWithProgress(m_app->getMainWindow(), "Mapa prechodov lúčov",
	                              [&](const ghost::Progress& pr) { built = ghost::computeMap(in, plane, mp, map, pr); }, error) ||
	    !built)
	{
		m_app->dispToConsole(tag() + "Mapa prechodov sa nevytvorila " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	if (map.posed == 0)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     "Žiadny bod mračna nemá polohu skenera – časy bodov ležia mimo trajektórie.\nJe vybraná správna trajektória?");
		return;
	}
	m_app->dispToConsole(tag() + QString("Mapa %1 × %2 buniek (%3 cm): prechodov %4 / %5, bodov bez polohy skenera %6")
	                                 .arg(map.nu)
	                                 .arg(map.nv)
	                                 .arg(map.cell * 100, 0, 'f', 1)
	                                 .arg(fmtCount(map.crossings[0]), fmtCount(map.crossings[1]), fmtCount(map.noPose)));

	CrossMapDialog* dlg = nullptr;
	CrossMapDialog::Callbacks cb;
	cb.suggest = [&](std::vector<ghost::Suggestion>& mirrors, std::vector<ghost::Suggestion>& openings) {
		bool ok = false;
		QString err;
		if (!ghostui::runWithProgress(dlg, "Hľadanie zrkadiel",
		                              [&](const ghost::Progress& pr) {
			                              ok = ghost::suggestMirrors(in, plane, map, ghost::SuggestParams(), mirrors, &openings, pr);
		                              },
		                              err) ||
		    !ok)
			return false;
		for (const auto& s : mirrors)
			m_app->dispToConsole(tag() + QString("Návrh: zrkadlo, prechodov %1, skóre %2 (%3 vzoriek)")
			                                 .arg(fmtCount(s.crossings))
			                                 .arg(s.support, 0, 'f', 2)
			                                 .arg(fmtCount(s.informative)));
		for (const auto& s : openings)
			m_app->dispToConsole(tag() + QString("Návrh: otvor, prechodov %1, skóre %2 (%3 vzoriek)")
			                                 .arg(fmtCount(s.crossings))
			                                 .arg(s.support, 0, 'f', 2)
			                                 .arg(fmtCount(s.informative)));
		return true;
	};
	cb.preview = [&](const std::vector<ghost::Region>& regions, const ghost::FilterParams& fp) { return showPreview(plane, regions, fp); };
	cb.clearPreview = [this]() { clearPreview(); };

	dlg = new CrossMapDialog(m_app->getMainWindow(), map, marks, planeText, cb);
	dlg->setAttribute(Qt::WA_DeleteOnClose, false);
	// non-modal: the 3D view stays usable (preview); the rest of the UI is frozen meanwhile
	m_mapOpen = true;
	m_app->freezeUI(true);
	QEventLoop loop;
	connect(dlg, &QDialog::finished, &loop, &QEventLoop::quit);
	dlg->show();
	loop.exec();
	m_app->freezeUI(false);
	m_mapOpen = false;
	clearPreview();
	const bool accepted = dlg->result() == QDialog::Accepted;
	const std::vector<ghost::Region> regions = dlg->regions();
	const ghost::FilterParams fp = dlg->filterParams();
	delete dlg;
	if (!accepted || regions.empty() || !started() || !m_cloud)
		return;

	ghost::FilterResult res;
	bool ok = false;
	if (!ghostui::runWithProgress(m_app->getMainWindow(), "Hľadanie ghostov",
	                              [&](const ghost::Progress& pr) { ok = ghost::filterRegions(in, plane, regions, fp, res, pr); }, error) ||
	    !ok)
	{
		m_app->dispToConsole(tag() + "Filtrovanie zrušené " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	applyGhosts(plane, regions, fp, res);
}

long long GhostTool::showPreview(const ghost::Plane& plane, const std::vector<ghost::Region>& regions, const ghost::FilterParams& fp)
{
	QString error;
	ghost::Input in;
	if (!makeInput(in, error) || !m_associatedWin)
		return -1;
	ghost::FilterResult res;
	bool ok = false;
	if (!ghostui::runWithProgress(QApplication::activeWindow(), "Náhľad",
	                              [&](const ghost::Progress& pr) { ok = ghost::filterRegions(in, plane, regions, fp, res, pr); }, error) ||
	    !ok)
		return -1;
	if (!m_preview)
	{
		m_preview = new ccPointCloud("ghost preview");
		m_preview->setPointSize(4);
		m_preview->showColors(true);
	}
	else
		m_associatedWin->removeFromOwnDB(m_preview);
	m_preview->clear();
	if (!res.ghosts.empty() && m_preview->reserve(unsigned(res.ghosts.size())))
	{
		for (uint32_t i : res.ghosts)
			m_preview->addPoint(*m_cloud->getPoint(i));
		m_preview->setColor(ccColor::Rgba(255, 30, 30, 255));
		m_preview->copyGlobalShiftAndScale(*m_cloud);
	}
	m_associatedWin->addToOwnDB(m_preview);
	m_associatedWin->redraw(false, false);
	return (long long)res.ghosts.size();
}

void GhostTool::clearPreview()
{
	if (m_preview && m_associatedWin)
	{
		m_associatedWin->removeFromOwnDB(m_preview);
		m_associatedWin->redraw(false, false);
	}
	if (m_preview)
		m_preview->clear();
}

int GhostTool::nextMirrorId() const
{
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	int maxId = 0;
	if (sf)
		for (size_t i = 0; i < sf->size(); ++i)
		{
			const double v = sf->getValue(i);
			if (std::isfinite(v))
				maxId = std::max(maxId, int(std::lround(v)));
		}
	for (const Mirror& m : m_mirrors)
		maxId = std::max(maxId, m.id);
	return maxId + 1;
}

ccHObject* GhostTool::resultGroup()
{
	ccHObject* root = m_app->dbRootObject();
	ccHObject* group = (m_groupID && root) ? root->find(m_groupID) : nullptr;
	if (!group)
	{
		group = new ccHObject(QString("Ghosty – %1").arg(m_cloud->getName()));
		m_groupID = group->getUniqueID();
		slamkit::addToDBShown(m_app, group, nullptr, m_associatedWin, false, true, false, true);
	}
	return group;
}

ccPolyline* GhostTool::makeOutline(const ghost::Plane& plane, const ghost::Region& region, const ghost::FilterParams& fp, int id, size_t count)
{
	const ghost::Polygon& poly = region.poly;
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(unsigned(poly.size())))
	{
		delete vert;
		return nullptr;
	}
	for (const auto& q : poly)
	{
		double X[3];
		plane.fromUV(q[0], q[1], X);
		vert->addPoint(CCVector3(PointCoordinateType(X[0]), PointCoordinateType(X[1]), PointCoordinateType(X[2])));
	}
	vert->copyGlobalShiftAndScale(*m_cloud);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	if (!pl->reserve(unsigned(poly.size())))
	{
		delete pl;
		delete vert;
		return nullptr;
	}
	pl->addPointIndex(0, unsigned(poly.size()));
	pl->setClosed(true);
	pl->addChild(vert);
	pl->copyGlobalShiftAndScale(*m_cloud);
	pl->setColor(ccColor::Rgba(255, 0, 255, 255));
	pl->showColors(true);
	pl->setWidth(3);
	pl->setName(QString("Zrkadlo %1 (%2 bodov)").arg(id).arg(fmtCount(count)));
	pl->setMetaData("ghost_id", id);
	pl->setMetaData("ghost_points", qulonglong(count));
	pl->setMetaData("ghost_side", region.side);
	pl->setMetaData("ghost_buffer_m", fp.buffer);
	pl->setMetaData("ghost_eps_m", fp.eps);
	pl->setMetaData("ghost_grow_m", fp.growRadius);
	pl->setMetaData("ghost_cloud", m_cloud->getName());
	pl->setMetaData("ghost_cloud_id", m_cloud->getUniqueID());
	const CCVector3d O = m_cloud->toGlobal3d(CCVector3d(plane.o[0], plane.o[1], plane.o[2]));
	pl->setMetaData("ghost_plane", QString("o %1 %2 %3 n %4 %5 %6")
	                                   .arg(O.x, 0, 'f', 4)
	                                   .arg(O.y, 0, 'f', 4)
	                                   .arg(O.z, 0, 'f', 4)
	                                   .arg(plane.n[0], 0, 'f', 8)
	                                   .arg(plane.n[1], 0, 'f', 8)
	                                   .arg(plane.n[2], 0, 'f', 8));
	return pl;
}

void GhostTool::applyGhosts(const ghost::Plane& plane, const std::vector<ghost::Region>& regions, const ghost::FilterParams& fp,
                            const ghost::FilterResult& res)
{
	if (res.ghosts.empty())
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", "Obrysmi neprešiel žiadny lúč k bodu za rovinou – nič sa nezmenilo.");
		return;
	}
	const size_t n = m_cloud->size();
	int idx = m_cloud->getScalarFieldIndexByName(kGhostField);
	if (idx < 0)
		idx = cccompat::addScalarFieldFn(m_cloud, kGhostField, n, [](size_t) { return 0.0; });
	CCCoreLib::ScalarField* sf = idx >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(idx)) : nullptr;
	if (!sf)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte na pole Ghost.");
		return;
	}
	CCCoreLib::ScalarField* cls = nullptr;
	if (m_classify->isChecked())
	{
		int ci = m_cloud->getScalarFieldIndexByName(kClassField);
		if (ci < 0)
		{
			ci = cccompat::addScalarFieldFn(m_cloud, kClassField, n, [](size_t) { return 1.0; });
			if (ci >= 0)
				m_app->dispToConsole(tag() + "Pole Classification vytvorené (ostatné body: 1 = unclassified)");
		}
		cls = ci >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(ci)) : nullptr;
	}
	const double classValue = m_class->value();
	CCCoreLib::ScalarField* prev = nullptr;
	if (cls)
	{
		int pi = m_cloud->getScalarFieldIndexByName(kPrevClassField);
		if (pi < 0)
			pi = cccompat::addScalarFieldFn(m_cloud, kPrevClassField, n, [](size_t) { return double(CCCoreLib::NAN_VALUE); });
		prev = pi >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(pi)) : nullptr;
		if (!prev)
			m_app->dispToConsole(tag() + "Nedostatok pamäte na uloženie pôvodnej triedy – trieda sa nezapíše", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		if (!prev)
			cls = nullptr;
		// the Ghost field stays the displayed one
		idx = m_cloud->getScalarFieldIndexByName(kGhostField);
	}

	// one mirror per region (ids in order)
	const int firstId = nextMirrorId();
	std::vector<Mirror> created(regions.size());
	for (size_t r = 0; r < regions.size(); ++r)
		created[r].id = firstId + int(r);
	for (size_t k = 0; k < res.ghosts.size(); ++k)
	{
		const uint32_t i = res.ghosts[k];
		Mirror& m = created[res.region[k]];
		const double old = sf->getValue(i);
		if (std::isfinite(old) && std::lround(old) != 0)
			continue; // already a ghost of another mirror: keep its id
		sf->setValue(i, double(m.id));
		++m.count;
		if (cls)
		{
			prev->setValue(i, cls->getValue(i));
			cls->setValue(i, classValue);
		}
	}
	sf->computeMinAndMax();
	if (cls)
	{
		cls->computeMinAndMax();
		prev->computeMinAndMax();
	}
	m_cloud->setCurrentDisplayedScalarField(idx);
	m_cloud->showSF(true);
	m_cloud->prepareDisplayForRefresh();

	ccHObject* group = resultGroup();
	size_t total = 0;
	for (size_t r = 0; r < regions.size(); ++r)
	{
		Mirror& m = created[r];
		if (m.count == 0)
			continue;
		if (ccPolyline* pl = makeOutline(plane, regions[r], fp, m.id, m.count))
		{
			group->addChild(pl);
			slamkit::addToDBShown(m_app, pl, nullptr, m_associatedWin, false, true, false, true);
		}
		total += m.count;
		m_app->dispToConsole(tag() + QString("Zrkadlo %1: %2 ghost bodov (dočistených %3)")
		                                 .arg(m.id)
		                                 .arg(fmtCount(m.count))
		                                 .arg(fmtCount(r < res.grownPerRegion.size() ? res.grownPerRegion[r] : 0)));
		m_mirrors.push_back(std::move(m));
	}
	m_app->dispToConsole(tag() + QString("Spolu %1 ghost bodov (%2 % mračna), hĺbka za rovinou medián %3 m, max %4 m; bodov bez polohy skenera %5%6")
	                                 .arg(fmtCount(total))
	                                 .arg(100.0 * double(total) / double(std::max<size_t>(1, n)), 0, 'f', 2)
	                                 .arg(res.depthMedian, 0, 'f', 2)
	                                 .arg(res.depthMax, 0, 'f', 2)
	                                 .arg(fmtCount(res.noPose))
	                                 .arg(cls ? QString(", trieda %1").arg(int(classValue)) : QString()));
	updateVisibility();
	refreshMirrorList();
	updateInfo();
	m_app->updateUI();
	m_app->redrawAll();
}

void GhostTool::belowGround()
{
	if (!m_cloud || m_mapOpen)
		return;
	CCCoreLib::ScalarField* hag = cccompat::sfByName(m_cloud, "HeightAboveGround");
	if (!hag)
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty",
		                         QString::fromUtf8("Mračno nemá pole HeightAboveGround – najprv spusti SLAM → Terén a stromy → Klasifikácia terénu."));
		return;
	}
	CCCoreLib::ScalarField* inten = cccompat::sfByName(m_cloud, "Intensity");
	// parameters
	QDialog dlg(m_app->getMainWindow());
	dlg.setWindowTitle(QString::fromUtf8("Odrazy pod terénom"));
	auto* f = new QFormLayout(&dlg);
	auto* depth = new QDoubleSpinBox;
	depth->setRange(0.02, 5.0), depth->setDecimals(2), depth->setSingleStep(0.05), depth->setSuffix(" m");
	QSettings st;
	st.beginGroup("qGhostFilter/below");
	depth->setValue(st.value("depth", 0.15).toDouble());
	depth->setToolTip(QString::fromUtf8("Body hlbšie pod povrchom terénu sú odrazy (šachty a schody dole majú vlastný terén)"));
	f->addRow(QString::fromUtf8("Hĺbka pod terénom viac ako:"), depth);
	auto* dark = new QCheckBox(QString::fromUtf8("len tmavé body – intenzita pod"));
	auto* factor = new QSpinBox;
	factor->setRange(5, 100), factor->setSuffix(QString::fromUtf8(" % mediánu terénu"));
	factor->setValue(st.value("factor", 60).toInt());
	dark->setChecked(inten && st.value("dark", true).toBool());
	dark->setEnabled(inten != nullptr);
	factor->setEnabled(dark->isChecked());
	connect(dark, &QCheckBox::toggled, factor, &QWidget::setEnabled);
	auto* rd = new QHBoxLayout;
	rd->addWidget(dark), rd->addWidget(factor);
	f->addRow(rd);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	win::slovakButtons(bb, QString::fromUtf8("Spustiť"));
	connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
	f->addRow(bb);
	if (dlg.exec() != QDialog::Accepted)
		return;
	st.setValue("depth", depth->value());
	st.setValue("factor", factor->value());
	st.setValue("dark", dark->isChecked());
	const size_t n = m_cloud->size();
	// reference intensity: median of the terrain (Classification 2, else points near the ground)
	double limitI = std::numeric_limits<double>::max();
	if (dark->isChecked() && inten)
	{
		CCCoreLib::ScalarField* cl = cccompat::sfByName(m_cloud, kClassField);
		std::vector<float> v;
		const size_t stride = std::max<size_t>(1, n / 2000000);
		for (size_t i = 0; i < n; i += stride)
		{
			const double h = hag->getValue(i);
			const bool ground = cl ? std::lround(cl->getValue(i)) == 2 : (std::isfinite(h) && std::fabs(h) < 0.05);
			if (ground)
				v.push_back(float(inten->getValue(i)));
		}
		if (v.size() < 100)
		{
			QMessageBox::information(m_app->getMainWindow(), "Ghosty", QString::fromUtf8("Málo bodov terénu na určenie intenzity – vypni „len tmavé body“."));
			return;
		}
		std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
		limitI = double(v[v.size() / 2]) * factor->value() / 100.0;
	}
	int idx = m_cloud->getScalarFieldIndexByName(kGhostField);
	if (idx < 0)
		idx = cccompat::addScalarFieldFn(m_cloud, kGhostField, n, [](size_t) { return 0.0; });
	CCCoreLib::ScalarField* sf = idx >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(idx)) : nullptr;
	if (!sf)
		return;
	CCCoreLib::ScalarField *cls = nullptr, *prev = nullptr;
	if (m_classify->isChecked())
	{
		int ci = m_cloud->getScalarFieldIndexByName(kClassField);
		if (ci < 0)
			ci = cccompat::addScalarFieldFn(m_cloud, kClassField, n, [](size_t) { return 1.0; });
		cls = ci >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(ci)) : nullptr;
		int pi = m_cloud->getScalarFieldIndexByName(kPrevClassField);
		if (pi < 0)
			pi = cccompat::addScalarFieldFn(m_cloud, kPrevClassField, n, [](size_t) { return double(CCCoreLib::NAN_VALUE); });
		prev = pi >= 0 ? cccompat::rawPtr(m_cloud->getScalarField(pi)) : nullptr;
		if (!prev)
			cls = nullptr;
	}
	Mirror m;
	m.id = nextMirrorId();
	const double lim = -depth->value(), classValue = m_class->value();
	for (size_t i = 0; i < n; ++i)
	{
		const double h = hag->getValue(i);
		if (!std::isfinite(h) || h >= lim)
			continue;
		if (inten && limitI < std::numeric_limits<double>::max() && inten->getValue(i) >= limitI)
			continue;
		const double old = sf->getValue(i);
		if (std::isfinite(old) && std::lround(old) != 0)
			continue;
		sf->setValue(i, double(m.id));
		++m.count;
		if (cls)
			prev->setValue(i, cls->getValue(i)), cls->setValue(i, classValue);
	}
	if (m.count == 0)
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", QString::fromUtf8("Pod terénom (hlbšie ako %1 m) sa nenašli žiadne body.").arg(depth->value(), 0, 'f', 2));
		return;
	}
	sf->computeMinAndMax();
	if (cls)
		cls->computeMinAndMax(), prev->computeMinAndMax();
	// remembered as reflections under the terrain (label in the list)
	QStringList below = m_cloud->getMetaData("ghost_below_ids").toString().split(',', Qt::SkipEmptyParts);
	below << QString::number(m.id);
	m_cloud->setMetaData("ghost_below_ids", below.join(','));
	m_cloud->setCurrentDisplayedScalarField(idx);
	m_cloud->showSF(true);
	m_cloud->prepareDisplayForRefresh();
	m_app->dispToConsole(tag() + QString::fromUtf8("Odrazy pod terénom: %1 bodov (hlbšie ako %2 m%3)%4")
	                                 .arg(fmtCount(m.count))
	                                 .arg(depth->value(), 0, 'f', 2)
	                                 .arg(limitI < std::numeric_limits<double>::max() ? QString::fromUtf8(", intenzita pod %1").arg(limitI, 0, 'f', 0) : QString())
	                                 .arg(cls ? QString(", trieda %1").arg(int(classValue)) : QString()));
	m_mirrors.push_back(m);
	updateVisibility();
	refreshMirrorList();
	updateInfo(); // the buttons Vrátiť / Rozdeliť
	m_app->redrawAll();
}

void GhostTool::undoLast()
{
	if (m_mirrors.empty() || !m_cloud || m_mapOpen)
		return;
	deleteMirrors({m_mirrors.back().id});
}

void GhostTool::updateVisibility()
{
	if (!m_cloud)
		return;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	if (m_hide->isChecked() && sf)
	{
		if (!m_cloud->isVisibilityTableInstantiated() && !m_cloud->resetVisibilityArray())
		{
			m_app->dispToConsole(tag() + "Nedostatok pamäte na skrytie ghostov", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			return;
		}
		auto& vis = m_cloud->getTheVisibilityArray();
		const size_t n = std::min<size_t>(vis.size(), sf->size());
		for (size_t i = 0; i < n; ++i)
		{
			const double v = sf->getValue(i);
			vis[i] = (std::isfinite(v) && std::lround(v) != 0) ? CCCoreLib::POINT_HIDDEN : CCCoreLib::POINT_VISIBLE;
		}
	}
	else if (m_cloud->isVisibilityTableInstantiated())
	{
		m_cloud->unallocateVisibilityArray();
	}
	m_cloud->prepareDisplayForRefresh();
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
	m_app->refreshAll();
}

void GhostTool::splitClouds()
{
	if (!m_cloud || m_mapOpen)
		return;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	if (!sf)
		return;
	CCCoreLib::ReferenceCloud clean(m_cloud), ghosts(m_cloud);
	for (unsigned i = 0; i < m_cloud->size(); ++i)
	{
		const double v = sf->getValue(i);
		const bool g = std::isfinite(v) && std::lround(v) != 0;
		if (!(g ? ghosts : clean).addPointIndex(i))
		{
			QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte.");
			return;
		}
	}
	if (ghosts.size() == 0)
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", "Mračno zatiaľ nemá žiadne ghosty.");
		return;
	}
	ccPointCloud* a = m_cloud->partialClone(&clean);
	ccPointCloud* b = m_cloud->partialClone(&ghosts);
	if (!a || !b)
	{
		delete a;
		delete b;
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", "Nedostatok pamäte na rozdelenie.");
		return;
	}
	a->unallocateVisibilityArray();
	b->unallocateVisibilityArray();
	a->setName(m_cloud->getName() + " – čisté");
	b->setName(m_cloud->getName() + " – ghosty");
	ccHObject* parent = m_cloud->getParent();
	if (parent)
	{
		parent->addChild(a);
		parent->addChild(b);
	}
	slamkit::addToDBShown(m_app, a, nullptr, m_associatedWin, false, true, false, true);
	slamkit::addToDBShown(m_app, b, nullptr, m_associatedWin, false, true, false, true);
	m_cloud->setEnabled(false);
	m_app->dispToConsole(tag() + QString("Rozdelené: čisté %1 bodov, ghosty %2 bodov (pôvodné mračno skryté)")
	                                 .arg(fmtCount(clean.size()), fmtCount(ghosts.size())));
	m_app->updateUI();
	m_app->redrawAll();
}

// =====================================================================================
// saved outlines -> this cloud

void GhostTool::applySavedOutlines()
{
	if (!m_cloud || m_mapOpen)
		return;
	// outlines: the selected ones (or inside selected groups), otherwise all outlines of other clouds
	auto isOutline = [](ccHObject* o) { return o && o->isA(CC_TYPES::POLY_LINE) && o->hasMetaData("ghost_plane"); };
	std::vector<ccPolyline*> outlines;
	auto collect = [&](ccHObject* from) {
		ccHObject::Container polys;
		if (isOutline(from))
			polys.push_back(from);
		from->filterChildren(polys, true, CC_TYPES::POLY_LINE, true);
		for (ccHObject* o : polys)
			if (isOutline(o) && std::find(outlines.begin(), outlines.end(), static_cast<ccPolyline*>(o)) == outlines.end())
				outlines.push_back(static_cast<ccPolyline*>(o));
	};
	for (ccHObject* e : m_app->getSelectedEntities())
		if (e)
			collect(e);
	const bool fromSelection = !outlines.empty();
	if (!fromSelection)
	{
		if (ccHObject* root = m_app->dbRootObject())
			collect(root);
		std::vector<ccPolyline*> others;
		for (ccPolyline* p : outlines)
			if (p->getMetaData("ghost_cloud_id").toUInt() != m_cloud->getUniqueID())
				others.push_back(p);
		outlines.swap(others);
	}
	if (outlines.empty())
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty",
		                         "Nenašli sa žiadne obrysy zrkadiel iného mračna.\nVyber v strome skupinu „Ghosty – …“ alebo jednotlivé obrysy.");
		return;
	}
	QStringList sources;
	for (ccPolyline* p : outlines)
	{
		const QString s = p->getMetaData("ghost_cloud").toString();
		if (!sources.contains(s))
			sources << s;
	}
	if (QMessageBox::question(m_app->getMainWindow(), "Ghosty",
	                          QString("Použiť %1 obrysov zrkadiel (%2) na mračno '%3'?\nParametre (rezerva, odstup, strana, dočistenie) sa prevezmú z obrysov.")
	                              .arg(outlines.size())
	                              .arg(fromSelection ? QString("vybrané") : QString("z: ") + sources.join(", "))
	                              .arg(m_cloud->getName())) != QMessageBox::Yes)
		return;

	QString error;
	ghost::Input in;
	if (!makeInput(in, error))
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", error);
		return;
	}
	// group outlines with the same plane and parameters: one pass over the cloud per group
	QMap<QString, std::vector<ccPolyline*>> groups;
	for (ccPolyline* p : outlines)
	{
		const QString key = p->getMetaData("ghost_plane").toString() + QString("|%1|%2|%3")
		                                                                    .arg(p->getMetaData("ghost_buffer_m").toDouble())
		                                                                    .arg(p->getMetaData("ghost_eps_m").toDouble())
		                                                                    .arg(p->getMetaData("ghost_grow_m").toDouble());
		groups[key].push_back(p);
	}
	int applied = 0, skipped = 0;
	for (auto it = groups.begin(); it != groups.end(); ++it)
	{
		const std::vector<ccPolyline*>& ps = it.value();
		const QStringList tok = ps.front()->getMetaData("ghost_plane").toString().split(' ', Qt::SkipEmptyParts);
		if (tok.size() != 8)
		{
			skipped += int(ps.size());
			continue;
		}
		const CCVector3d O = m_cloud->toLocal3d(CCVector3d(tok[1].toDouble(), tok[2].toDouble(), tok[3].toDouble()));
		const double o[3] = {O.x, O.y, O.z}, nrm[3] = {tok[5].toDouble(), tok[6].toDouble(), tok[7].toDouble()};
		ghost::Plane plane;
		if (!ghost::Plane::fromPointNormal(o, nrm, plane))
		{
			skipped += int(ps.size());
			continue;
		}
		ghost::FilterParams fp;
		fp.buffer = ps.front()->getMetaData("ghost_buffer_m").toDouble();
		fp.eps = ps.front()->getMetaData("ghost_eps_m").toDouble();
		fp.growRadius = ps.front()->getMetaData("ghost_grow_m").toDouble();
		if (!(fp.eps > 0))
			fp.eps = 0.03;
		std::vector<ghost::Region> regions;
		for (ccPolyline* p : ps)
		{
			ghost::Region r;
			r.side = p->hasMetaData("ghost_side") ? p->getMetaData("ghost_side").toInt() : -1;
			for (unsigned k = 0; k < p->size(); ++k)
			{
				const CCVector3d L = m_cloud->toLocal3d(p->toGlobal3d(*p->getPoint(k)));
				const double X[3] = {L.x, L.y, L.z};
				double u, v;
				plane.toUV(X, u, v);
				r.poly.push_back({u, v});
			}
			if (r.poly.size() >= 3)
				regions.push_back(r);
			else
				++skipped;
		}
		if (regions.empty())
			continue;
		ghost::FilterResult res;
		bool ok = false;
		if (!ghostui::runWithProgress(m_app->getMainWindow(), "Obrysy na mračno",
		                              [&](const ghost::Progress& pr) { ok = ghost::filterRegions(in, plane, regions, fp, res, pr); }, error) ||
		    !ok)
		{
			m_app->dispToConsole(tag() + "Prerušené " + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
			break;
		}
		applyGhosts(plane, regions, fp, res);
		applied += int(regions.size());
	}
	m_app->dispToConsole(tag() + QString("Použité obrysy: %1%2").arg(applied).arg(skipped ? QString(", preskočené %1").arg(skipped) : QString()));
}

// =====================================================================================
// ghost points -> rays and the mirror plane

void GhostTool::showRay(uint32_t index)
{
	if (!m_associatedWin || !m_cloud || index >= m_cloud->size())
		return;
	QString error;
	if (!ensureTrajectory(error))
	{
		m_app->dispToConsole(tag() + error, ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	CCCoreLib::ScalarField* tsf = cccompat::sfByName(m_cloud, m_cloudTimeField.toStdString());
	if (!tsf)
		return;
	size_t hint = 0;
	double S[3];
	const double t = tsf->getValue(index);
	if (!m_traj.poseAt(t, hint, S))
	{
		m_app->dispToConsole(tag() + "Bod nemá polohu skenera (čas mimo trajektórie) – lúč sa nedá ukázať", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	const CCVector3& P = *m_cloud->getPoint(index);
	auto* v = new ccPointCloud("ray");
	if (!v->reserve(2))
	{
		delete v;
		return;
	}
	v->addPoint(CCVector3(PointCoordinateType(S[0]), PointCoordinateType(S[1]), PointCoordinateType(S[2])));
	v->addPoint(P);
	v->copyGlobalShiftAndScale(*m_cloud);
	auto* pl = new ccPolyline(v);
	if (!pl->reserve(2))
	{
		delete pl;
		delete v;
		return;
	}
	pl->addPointIndex(0, 2);
	pl->addChild(v);
	pl->setColor(ccColor::Rgba(255, 220, 0, 255));
	pl->showColors(true);
	pl->setWidth(2);
	m_associatedWin->addToOwnDB(pl);
	m_rays.push_back(pl);

	if (!m_rayScanners)
	{
		m_rayScanners = new ccPointCloud("scanner positions");
		m_rayScanners->setPointSize(10);
		m_rayScanners->showColors(true);
	}
	else
		m_associatedWin->removeFromOwnDB(m_rayScanners);
	if (m_rayScanners->reserve(m_rayScanners->size() + 1))
	{
		m_rayScanners->addPoint(CCVector3(PointCoordinateType(S[0]), PointCoordinateType(S[1]), PointCoordinateType(S[2])));
		m_rayScanners->setColor(ccColor::Rgba(0, 200, 255, 255));
		m_rayScanners->copyGlobalShiftAndScale(*m_cloud);
	}
	m_associatedWin->addToOwnDB(m_rayScanners);
	const double L = std::sqrt((P.x - S[0]) * (P.x - S[0]) + (P.y - S[1]) * (P.y - S[1]) + (P.z - S[2]) * (P.z - S[2]));
	m_app->dispToConsole(tag() + QString("Lúč: skener → bod %1 m").arg(L, 0, 'f', 2));
	m_associatedWin->redraw(false, false);
}

void GhostTool::clearRays()
{
	for (ccPolyline* pl : m_rays)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(pl);
		delete pl;
	}
	m_rays.clear();
	if (m_rayScanners)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(m_rayScanners);
		m_rayScanners->clear();
	}
	if (m_planeShape)
	{
		if (m_associatedWin)
			m_associatedWin->removeFromOwnDB(m_planeShape);
		delete m_planeShape;
		m_planeShape = nullptr;
	}
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

void GhostTool::showPlaneShape(const ghost::Plane& plane, double u0, double u1, double v0, double v1)
{
	if (!m_associatedWin)
		return;
	if (m_planeShape)
	{
		m_associatedWin->removeFromOwnDB(m_planeShape);
		delete m_planeShape;
		m_planeShape = nullptr;
	}
	auto* v = new ccPointCloud("plane");
	if (!v->reserve(4))
	{
		delete v;
		return;
	}
	const double uv[4][2] = {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
	for (const auto& q : uv)
	{
		double X[3];
		plane.fromUV(q[0], q[1], X);
		v->addPoint(CCVector3(PointCoordinateType(X[0]), PointCoordinateType(X[1]), PointCoordinateType(X[2])));
	}
	v->copyGlobalShiftAndScale(*m_cloud);
	auto* pl = new ccPolyline(v);
	if (!pl->reserve(4))
	{
		delete pl;
		delete v;
		return;
	}
	pl->addPointIndex(0, 4);
	pl->setClosed(true);
	pl->addChild(v);
	pl->setColor(ccColor::Rgba(0, 220, 255, 255));
	pl->showColors(true);
	pl->setWidth(3);
	m_planeShape = pl;
	m_associatedWin->addToOwnDB(pl);
	m_associatedWin->redraw(false, false);
}

void GhostTool::estimateFromGhosts()
{
	if (!m_cloud || m_mapOpen)
		return;
	std::vector<uint32_t> seeds;
	for (uint32_t i : m_clickIdx)
		if (i != UINT32_MAX)
			seeds.push_back(i);
	if (seeds.empty())
	{
		QMessageBox::information(m_app->getMainWindow(), "Ghosty", "Najprv klikni aspoň jeden bod, o ktorom vieš, že je odraz.");
		return;
	}
	QString error;
	ghost::Input in;
	if (!makeInput(in, error))
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty", error);
		return;
	}
	ghost::PlaneEstimate e;
	bool ok = false;
	if (!ghostui::runWithProgress(m_app->getMainWindow(), "Hľadanie roviny zrkadla",
	                              [&](const ghost::Progress& pr) { ok = ghost::estimateMirrorPlane(in, seeds, ghost::EstimateParams(), e, pr); }, error))
		return;
	if (!ok || !e.ok)
	{
		QMessageBox::warning(m_app->getMainWindow(), "Ghosty",
		                     e.samples < 3 ? QString("Kliknuté body nemajú polohu skenera (čas mimo trajektórie).")
		                                   : QString("Medzi skenerom a kliknutými bodmi sa nenašiel žiadny povrch, na ktorom by mohlo byť zrkadlo.\n"
		                                             "Sú to naozaj odrazy? Skús kliknúť 2–3 zjavné ghosty (napr. za stenou)."));
		return;
	}
	const double W = m_window->value();
	m_app->dispToConsole(tag() + QString("Rovina z %1 ghost bodov (%2 vzoriek, %3 pred rovinou): %4, pokrytie %5 %, druhá najlepšia %6 %, normála %7 %8 %9")
	                                 .arg(seeds.size())
	                                 .arg(fmtCount(e.samples), fmtCount(e.confirmed))
	                                 .arg(e.horizontal ? "vodorovná" : "zvislá")
	                                 .arg(e.score * 100, 0, 'f', 0)
	                                 .arg(e.second * 100, 0, 'f', 0)
	                                 .arg(e.plane.n[0], 0, 'f', 3)
	                                 .arg(e.plane.n[1], 0, 'f', 3)
	                                 .arg(e.plane.n[2], 0, 'f', 3));
	showPlaneShape(e.plane, e.u0 - 0.3, e.u1 + 0.3, e.v0 - 0.3, e.v1 + 0.3);
	const bool weak = e.score < 0.15 || e.second > 0.9 * e.score;
	if (weak &&
	    QMessageBox::question(m_app->getMainWindow(), "Ghosty",
	                          QString("Odhad roviny je neistý (pokrytie %1 %, iná rovina %2 %).\nRovina je v 3D okne vyznačená tyrkysovo. Otvoriť jej mapu prechodov aj tak?\n\n"
	                                  "Tip: pridaj ďalšie zjavné ghosty a skús znova.")
	                              .arg(e.score * 100, 0, 'f', 0)
	                              .arg(e.second * 100, 0, 'f', 0)) != QMessageBox::Yes)
	{
		updateInfo();
		return;
	}

	// crossings of the clicked ghosts' rays = marks in the map
	std::vector<std::array<double, 2>> marks;
	CCCoreLib::ScalarField* tsf = cccompat::sfByName(m_cloud, m_cloudTimeField.toStdString());
	size_t hint = 0;
	for (uint32_t i : seeds)
	{
		double S[3];
		if (!tsf || !m_traj.poseAt(tsf->getValue(i), hint, S))
			continue;
		const CCVector3& P = *m_cloud->getPoint(i);
		const double G[3] = {P.x, P.y, P.z};
		const double ds = e.plane.dist(S), dg = e.plane.dist(G);
		if (ds * dg >= 0)
			continue;
		const double l = ds / (ds - dg);
		const double X[3] = {S[0] + (G[0] - S[0]) * l, S[1] + (G[1] - S[1]) * l, S[2] + (G[2] - S[2]) * l};
		double u, v;
		e.plane.toUV(X, u, v);
		marks.push_back({u, v});
	}
	ghost::MapParams mp;
	mp.uMin = e.u0 - W - 1, mp.uMax = e.u1 + W + 1, mp.vMin = e.v0 - W - 1, mp.vMax = e.v1 + W + 1;
	mp.cell = std::max(0.02, std::max(mp.uMax - mp.uMin, mp.vMax - mp.vMin) / 2000.0);
	const QString planeText = QString("%1 rovina zrkadla odhadnutá z %2 ghost bodov (pokrytie %3 %, iná rovina %4 %). "
	                                  "Krížiky = kde lúče kliknutých bodov pretínajú rovinu.")
	                              .arg(e.horizontal ? "Vodorovná" : "Zvislá")
	                              .arg(seeds.size())
	                              .arg(e.score * 100, 0, 'f', 0)
	                              .arg(e.second * 100, 0, 'f', 0);
	resetClicks();
	openMap(in, e.plane, mp, marks, planeText);
}

// =====================================================================================
// list of mirrors

std::vector<ccPolyline*> GhostTool::outlinesOfCloud() const
{
	std::vector<ccPolyline*> out;
	ccHObject* root = m_app->dbRootObject();
	if (!root || !m_cloud)
		return out;
	ccHObject::Container polys;
	root->filterChildren(polys, true, CC_TYPES::POLY_LINE, true);
	for (ccHObject* o : polys)
	{
		if (!o->hasMetaData("ghost_plane") || !o->hasMetaData("ghost_id"))
			continue;
		const bool mine = o->getMetaData("ghost_cloud_id").toUInt() == m_cloud->getUniqueID() ||
		                  o->getMetaData("ghost_cloud").toString() == m_cloud->getName();
		if (mine)
			out.push_back(static_cast<ccPolyline*>(o));
	}
	return out;
}

void GhostTool::refreshMirrorList()
{
	m_mirrorList->clear();
	if (!m_cloud)
		return;
	std::map<int, uint64_t> counts;
	if (CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField))
		for (size_t i = 0; i < sf->size(); ++i)
		{
			const double v = sf->getValue(i);
			if (std::isfinite(v) && std::lround(v) != 0)
				++counts[int(std::lround(v))];
		}
	std::map<int, ccPolyline*> outline;
	for (ccPolyline* p : outlinesOfCloud())
		outline[p->getMetaData("ghost_id").toInt()] = p;
	std::set<int> ids;
	for (const auto& c : counts)
		ids.insert(c.first);
	for (const auto& o : outline)
		ids.insert(o.first);
	for (int id : ids)
	{
		QString size, type;
		const auto it = outline.find(id);
		if (it != outline.end())
		{
			const ccBBox bb = it->second->getOwnBB();
			const CCVector3 d = bb.maxCorner() - bb.minCorner();
			const double horiz = std::sqrt(double(d.x) * d.x + double(d.y) * d.y);
			if (d.z < 0.05f)
			{
				size = QString("%1 × %2 m").arg(double(d.x), 0, 'f', 2).arg(double(d.y), 0, 'f', 2);
				type = "vodorovné";
			}
			else
				size = QString("%1 × %2 m").arg(horiz, 0, 'f', 2).arg(double(d.z), 0, 'f', 2);
		}
		const auto c = counts.find(id);
		const bool below = m_cloud->getMetaData("ghost_below_ids").toString().split(',').contains(QString::number(id));
		QString txt = below ? QString::fromUtf8("Odrazy pod terénom %1 · %2 b.").arg(id).arg(fmtCount(c == counts.end() ? 0 : c->second))
		                    : QString("Zrkadlo %1 · %2 b.").arg(id).arg(fmtCount(c == counts.end() ? 0 : c->second));
		if (!size.isEmpty())
			txt += " · " + size;
		if (!type.isEmpty())
			txt += " · " + type;
		if (it == outline.end() && !below)
			txt += " · bez obrysu";
		auto* item = new QListWidgetItem(txt);
		item->setData(Qt::UserRole, id);
		m_mirrorList->addItem(item);
	}
	m_btnDelete->setEnabled(false);
	m_btnZoom->setEnabled(false);
	m_listSec->setTitle(QString::fromUtf8("Zrkadlá tohto mračna (%1)").arg(m_mirrorList->count()));
}

void GhostTool::deleteMirrors(const std::set<int>& ids)
{
	if (!m_cloud || ids.empty() || m_mapOpen)
		return;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(m_cloud, kGhostField);
	CCCoreLib::ScalarField* cls = cccompat::sfByName(m_cloud, kClassField);
	CCCoreLib::ScalarField* prev = cccompat::sfByName(m_cloud, kPrevClassField);
	uint64_t n = 0, restored = 0;
	if (sf)
	{
		for (size_t i = 0; i < sf->size(); ++i)
		{
			const double v = sf->getValue(i);
			if (!std::isfinite(v) || !ids.count(int(std::lround(v))))
				continue;
			sf->setValue(i, 0.0);
			++n;
			if (prev && cls && i < prev->size() && i < cls->size())
			{
				const double pc = prev->getValue(i);
				if (std::isfinite(pc))
				{
					cls->setValue(i, pc);
					prev->setValue(i, double(CCCoreLib::NAN_VALUE));
					++restored;
				}
			}
		}
		sf->computeMinAndMax();
		if (cls && restored)
			cls->computeMinAndMax();
		if (prev && restored)
			prev->computeMinAndMax();
	}
	for (ccPolyline* p : outlinesOfCloud())
		if (ids.count(p->getMetaData("ghost_id").toInt()))
			m_app->removeFromDB(p, true);
	m_mirrors.erase(std::remove_if(m_mirrors.begin(), m_mirrors.end(), [&](const Mirror& m) { return ids.count(m.id) > 0; }), m_mirrors.end());
	QStringList list;
	for (int id : ids)
		list << QString::number(id);
	m_app->dispToConsole(tag() + QString("Zmazané zrkadlá %1: %2 bodov už nie sú ghosty%3")
	                                 .arg(list.join(", "))
	                                 .arg(fmtCount(n))
	                                 .arg(restored ? QString(", trieda vrátená %1 bodom").arg(fmtCount(restored)) : QString()));
	m_cloud->prepareDisplayForRefresh();
	updateVisibility();
	refreshMirrorList();
	updateInfo();
	m_app->updateUI();
	m_app->redrawAll();
}

void GhostTool::zoomToMirror(int id)
{
	if (!m_associatedWin)
		return;
	for (ccPolyline* p : outlinesOfCloud())
		if (p->getMetaData("ghost_id").toInt() == id)
		{
			const ccBBox bb = p->getOwnBB();
			const CCVector3 m(1.5f, 1.5f, 1.5f);
			const ccBBox box(bb.minCorner() - m, bb.maxCorner() + m, true);
			m_associatedWin->updateConstellationCenterAndZoom(&box);
			m_associatedWin->redraw(false, false);
			return;
		}
	m_app->dispToConsole(tag() + QString("Zrkadlo %1 nemá obrys").arg(id), ccMainAppInterface::WRN_CONSOLE_MESSAGE);
}

// =====================================================================================

void GhostTool::loadSettings()
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	setPlaneType(std::max(0, std::min(4, s.value("sectionType", 0).toInt())));
	m_window->setValue(s.value("mapMargin", 1.0).toDouble());
	m_snap->setChecked(s.value("snap", true).toBool());
	m_hide->setChecked(s.value("hide", false).toBool());
	m_classify->setChecked(s.value("classify", false).toBool());
	m_class->setValue(s.value("classValue", 7).toInt());
	m_class->setEnabled(m_classify->isChecked());
	s.endGroup();
}

void GhostTool::saveSettings() const
{
	QSettings s;
	s.beginGroup("qGhostFilter");
	s.setValue("sectionType", planeType() == P_NONE ? m_planeType->currentData().toInt() : planeType());
	s.setValue("mapMargin", m_window->value());
	s.setValue("snap", m_snap->isChecked());
	s.setValue("hide", m_hide->isChecked());
	s.setValue("classify", m_classify->isChecked());
	s.setValue("classValue", m_class->value());
	s.endGroup();
}
