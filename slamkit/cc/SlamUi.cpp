#include "SlamUi.h"

#include "CCCompat.h"
#include "CloudUtil.h"
#include "DgnExport.h"
#include "JobProfile.h"
#include "ToolWindow.h"

#include <ccHObject.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDockWidget>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMenu>
#include <QMenuBar>
#include <QPointer>
#include <QScrollArea>
#include <QSettings>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <map>

namespace slamkit
{
namespace ui
{
namespace
{
const char* kMenu = "slamkit_menu";
const char* kToolbar = "slamkit_toolbar";
const char* kDock = "slamkit_dock";
const char* kRegistry = "slamkit_registry";
const char* kApp = "slamkit_app";
const char* kPending = "slamkit_pending";
const char* kKeepSetting = "slamkit/ui/keepPluginToolbars";
const char* kAllIcons = "slamkit/ui/toolbarAllIcons";
const char* kLastTool = "slamkit/ui/lastTool/";

struct Entry
{
	QString group;
	int order = 0; //!< of the group
	int sub = 0;   //!< in the group
	QAction* action = nullptr;
};

QString groupName(int g)
{
	switch (g)
	{
	case G_VIEW: return QString::fromUtf8("Zobrazenie");
	case G_PREPARE: return QString::fromUtf8("Príprava mračna");
	case G_TERRAIN: return QString::fromUtf8("Terén a stromy");
	case G_DRAW: return QString::fromUtf8("Vektorizácia a meranie");
	case G_CHECK: return QString::fromUtf8("Kontrola presnosti");
	case G_EXPORT: return QString::fromUtf8("Export výsledkov");
	default: return QString();
	}
}

//! short name for the toolbar (the row of toolbars is full)
QString shortName(const QString& name, int g)
{
	switch (g)
	{
	case G_PREPARE: return QString::fromUtf8("Príprava");
	case G_TERRAIN: return QString::fromUtf8("Terén");
	case G_DRAW: return QString::fromUtf8("Vektorizácia");
	case G_CHECK: return QString::fromUtf8("Kontrola");
	case G_EXPORT: return QString::fromUtf8("Export");
	default: return name;
	}
}

std::vector<Entry> registry(QMainWindow* mw)
{
	std::vector<Entry> out;
	for (const QVariant& v : mw->property(kRegistry).toList())
	{
		const QVariantMap m = v.toMap();
		auto* a = qobject_cast<QAction*>(m.value("action").value<QObject*>());
		if (a)
			out.push_back({m.value("group").toString(), m.value("order").toInt(), m.value("sub").toInt(), a});
	}
	std::stable_sort(out.begin(), out.end(), [](const Entry& a, const Entry& b) { return a.order != b.order ? a.order < b.order : a.sub < b.sub; });
	return out;
}

ccMainAppInterface* appOf(QMainWindow* mw)
{
	return reinterpret_cast<ccMainAppInterface*>(mw->property(kApp).value<quintptr>());
}

//! an action of CloudCompare itself by its text (e.g. the GL filter "X-ray", "Remove Filter")
QAction* ccAction(QMainWindow* mw, const QString& text)
{
	for (QAction* a : mw->findChildren<QAction*>())
		if (a->text().compare(text, Qt::CaseInsensitive) == 0 && !a->menu())
			return a;
	return nullptr;
}

struct ToolGroup
{
	int id = 0;
	QString name;
	std::vector<std::vector<QAction*>> parts; //!< separated by a line
};

//! the tools by group, with CloudCompare's own X-ray actions in the view group
std::vector<ToolGroup> grouped(QMainWindow* mw)
{
	std::vector<ToolGroup> out;
	int part = -1;
	for (const Entry& e : registry(mw))
	{
		if (out.empty() || out.back().id != e.order)
		{
			out.push_back({e.order, e.group, {}});
			part = -1;
		}
		if (out.back().parts.empty() || e.sub / 10 != part)
			out.back().parts.push_back({});
		part = e.sub / 10;
		out.back().parts.back().push_back(e.action);
	}
	std::vector<QAction*> xray;
	for (const char* t : {"X-ray", "Remove Filter"})
		if (QAction* a = ccAction(mw, t))
			xray.push_back(a);
	if (xray.size() == 2) // the X-ray plugin is there
	{
		auto it = std::find_if(out.begin(), out.end(), [](const ToolGroup& g) { return g.id >= G_VIEW; });
		if (it == out.end() || it->id != G_VIEW)
			it = out.insert(it, {G_VIEW, groupName(G_VIEW), {}});
		it->parts.insert(it->parts.begin(), xray);
	}
	return out;
}

void refreshState(QMainWindow* mw)
{
	auto* label = mw->findChild<QLabel*>("slamkit_state");
	auto* combo = mw->findChild<QComboBox*>("slamkit_profile");
	ccMainAppInterface* app = appOf(mw);
	if (!label || !combo)
		return;
	const std::vector<ccPointCloud*> clouds = app ? selectedClouds(app) : std::vector<ccPointCloud*>();
	combo->blockSignals(true);
	combo->setCurrentIndex(jobProfile(clouds.empty() ? nullptr : clouds.front()));
	combo->blockSignals(false);
	if (clouds.empty())
	{
		label->setText(QString::fromUtf8("<i>Vyber mračno v DB strome.</i>"));
		return;
	}
	const ccPointCloud* pc = clouds.front();
	auto mark = [](bool ok) { return ok ? QString::fromUtf8("<span style='color:#2a2'>✓</span>") : QString::fromUtf8("<span style='color:#c33'>✗</span>"); };
	const bool time = !guessTimeField(pc).isEmpty();
	const bool traj = app && !trajectoryCandidates(app, {pc}).empty();
	const bool ground = pc->hasMetaData("Ground.Source");
	const bool cls = pc->getScalarFieldIndexByName("Classification") >= 0;
	QString t = QString("<b>%1</b>%2 – %3 mil. bodov<br>")
	                .arg(pc->getName().toHtmlEscaped())
	                .arg(clouds.size() > 1 ? QString::fromUtf8(" (+%1)").arg(clouds.size() - 1) : QString())
	                .arg(pc->size() / 1e6, 0, 'f', 1);
	t += QString::fromUtf8("%1 GPS čas &nbsp; %2 trajektória &nbsp; %3 intenzita<br>")
	         .arg(mark(time), mark(traj), mark(cccompat::sfByName(pc, "Intensity") != nullptr));
	t += QString::fromUtf8("%1 normály &nbsp; %2 terén%3 &nbsp; %4 profil")
	         .arg(mark(pc->hasNormals()), mark(ground), ground ? QString() : (cls ? QString::fromUtf8(" (len Classification)") : QString()),
	              mark(hasJobProfile(pc)));
	label->setText(t);
}

QWidget* buildPanel(QMainWindow* mw)
{
	auto* w = new QWidget;
	auto* v = new QVBoxLayout(w);
	v->setContentsMargins(6, 6, 6, 6);

	// job profile of the selected cloud(s)
	auto* prow = new QHBoxLayout;
	prow->addWidget(new QLabel(QString::fromUtf8("Profil zákazky:")));
	auto* combo = new QComboBox;
	combo->setObjectName("slamkit_profile");
	combo->addItems(profileNames());
	combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon); // the panel may be narrow
	combo->setMinimumContentsLength(8);
	combo->setToolTip(QString::fromUtf8("Profil vybraného mračna (uloží sa do mračna) – predvoľby všetkých SLAM pluginov"));
	QObject::connect(combo, QOverload<int>::of(&QComboBox::activated), combo, [mw](int k) {
		ccMainAppInterface* app = appOf(mw);
		const std::vector<ccPointCloud*> clouds = app ? selectedClouds(app) : std::vector<ccPointCloud*>();
		if (clouds.empty())
			setJobProfile(nullptr, k);
		for (ccPointCloud* pc : clouds)
			setJobProfile(pc, k);
		refreshState(mw);
	});
	prow->addWidget(combo, 1);
	v->addLayout(prow);
	auto* state = new QLabel;
	state->setObjectName("slamkit_state");
	state->setWordWrap(true);
	state->setTextFormat(Qt::RichText);
	state->setFrameShape(QFrame::StyledPanel);
	state->setMargin(4);
	v->addWidget(state);

	// the tools by group; a group opens / closes by its title
	auto button = [](QAction* a) {
		auto* b = new QToolButton;
		b->setDefaultAction(a);
		b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
		b->setAutoRaise(true);
		b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
		b->setIconSize(QSize(20, 20));
		return b;
	};
	for (const ToolGroup& g : grouped(mw))
	{
		auto* box = new QWidget;
		auto* bl = new QVBoxLayout(box);
		bl->setContentsMargins(8, 0, 0, 4);
		bl->setSpacing(1);
		bool first = true;
		for (const auto& part : g.parts)
		{
			if (!first)
				bl->addWidget(win::line());
			first = false;
			for (QAction* a : part)
				bl->addWidget(button(a));
		}
		v->addWidget(new win::Section(g.name, box, QString("slamkit/ui/open_%1").arg(g.id), g.id == G_DRAW));
	}
	// layers of the results (sublayers "SLAM – cloud / LINIE – …" tagged SN_sublayer by the tools)
	auto* layBox = new QGroupBox(QString::fromUtf8("Vrstvy výsledkov"));
	layBox->setToolTip(QString::fromUtf8("Všetky výsledky SLAM nástrojov po vrstvách DXF (zo všetkých skupín „SLAM – …“).\n"
	                                     "Vypnutá vrstva sa nezobrazí a neexportuje sa do DXF."));
	auto* layGrid = new QVBoxLayout(layBox);
	layGrid->setSpacing(1);
	auto* layInner = new QWidget;
	layGrid->addWidget(layInner);
	auto* layEmpty = new QLabel(QString::fromUtf8("<i>Zatiaľ žiadne výsledky.</i>"));
	layGrid->addWidget(layEmpty);
	v->addWidget(layBox);
	auto* layKey = new QString;
	QObject::connect(layBox, &QObject::destroyed, [layKey]() { delete layKey; });
	auto layRefresh = [mw, layInner, layEmpty, layKey]() {
		ccMainAppInterface* app = appOf(mw);
		ccHObject* root = app ? app->dbRootObject() : nullptr;
		struct L
		{
			QString name;
			int order = 99;
			int count = 0;
			bool visible = false;
			std::vector<ccHObject*> subs;
		};
		std::map<QString, L> layers;
		if (root)
		{
			ccHObject::Container all;
			root->filterChildren(all, true, CC_TYPES::HIERARCHY_OBJECT, false);
			for (ccHObject* o : all)
			{
				const QString k = o->getMetaData("SN_sublayer").toString();
				if (k.isEmpty())
					continue;
				L& l = layers[k];
				l.name = o->getName().section(QString::fromUtf8(" – "), 1);
				l.order = o->getMetaData("SN_sublayerOrder").isValid() ? o->getMetaData("SN_sublayerOrder").toInt() : 99;
				l.count += int(o->getChildrenNumber());
				l.visible |= o->isEnabled();
				l.subs.push_back(o);
			}
		}
		QString key;
		for (auto& kv : layers)
			key += QString("%1:%2:%3:%4;").arg(kv.first).arg(kv.second.count).arg(kv.second.visible).arg(kv.second.subs.size());
		if (key == *layKey)
			return;
		*layKey = key;
		delete layInner->layout();
		for (QWidget* c : layInner->findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly))
			delete c;
		auto* g = new QVBoxLayout(layInner);
		g->setContentsMargins(0, 0, 0, 0);
		g->setSpacing(0);
		std::vector<std::pair<QString, L>> sorted(layers.begin(), layers.end());
		std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.second.order < b.second.order; });
		for (auto& kv : sorted)
		{
			auto* cb = new QCheckBox(QString("%1 (%2)").arg(kv.first).arg(kv.second.count));
			cb->setToolTip(kv.second.name);
			cb->setChecked(kv.second.visible);
			const QString layer = kv.first;
			QObject::connect(cb, &QCheckBox::toggled, cb, [mw, layer](bool on) {
				ccMainAppInterface* app = appOf(mw);
				ccHObject* root = app ? app->dbRootObject() : nullptr;
				if (!root)
					return;
				ccHObject::Container all;
				root->filterChildren(all, true, CC_TYPES::HIERARCHY_OBJECT, false);
				for (ccHObject* o : all)
					if (o->getMetaData("SN_sublayer").toString() == layer)
						o->setEnabled(on);
				app->updateUI();
				app->refreshAll();
			});
			g->addWidget(cb);
		}
		layEmpty->setVisible(sorted.empty());
	};
	auto* layTimer = new QTimer(layBox);
	QObject::connect(layTimer, &QTimer::timeout, layBox, [layBox, layRefresh]() {
		if (layBox->isVisible())
			layRefresh();
	});
	layTimer->start(1500);
	layRefresh();

	auto* keep = new QCheckBox(QString::fromUtf8("Ikony aj v pôvodných lištách pluginov"));
	keep->setToolTip(QString::fromUtf8("Prejaví sa po reštarte CloudCompare"));
	keep->setChecked(QSettings().value(kKeepSetting, false).toBool());
	QObject::connect(keep, &QCheckBox::toggled, keep, [](bool on) { QSettings().setValue(kKeepSetting, on); });
	v->addWidget(keep);
	v->addStretch();
	return win::plainScroll(w);
}

//! the toolbar and the dock exist from the first plugin on (before CloudCompare restores the
//! positions of toolbars and docks when the window is shown: so they come back where the user left them)
void ensureContainers(QMainWindow* mw, QToolBar*& tb, QDockWidget*& dock)
{
	tb = mw->findChild<QToolBar*>(kToolbar);
	if (!tb)
	{
		tb = new QToolBar("SLAM", mw);
		tb->setObjectName(kToolbar);
		mw->addToolBar(Qt::TopToolBarArea, tb);
	}
	dock = mw->findChild<QDockWidget*>(kDock);
	if (!dock)
	{
		dock = new QDockWidget("SLAM", mw);
		dock->setObjectName(kDock);
		mw->addDockWidget(Qt::LeftDockWidgetArea, dock);
		if (auto* db = mw->findChild<QDockWidget*>("DockableDBTree"))
		{
			mw->tabifyDockWidget(db, dock);
			db->raise();
		}
		// raise() (here, or a click on the tab) moves a dock to the end of the main window's children, behind
		// CloudCompare's DB tree model: the model is then deleted before the view that shows it = crash when
		// CloudCompare quits. lower() moves the docks to the front again, so the views are deleted first.
		QObject::connect(qApp, &QCoreApplication::aboutToQuit, mw, [mw]() {
			for (const char* name : {"DockableDBTree", "DockableProperties"})
				if (auto* d = mw->findChild<QDockWidget*>(name))
					d->lower();
		});
	}
}

void fillMenu(QMenu* m, const ToolGroup& g)
{
	for (const auto& part : g.parts)
	{
		if (!m->isEmpty())
			m->addSeparator();
		for (QAction* a : part)
			m->addAction(a);
	}
}

void rebuild(QMainWindow* mw)
{
	mw->setProperty(kPending, false);
	const std::vector<Entry> reg = registry(mw);
	if (reg.empty())
		return;

	// ---- toolbar
	QToolBar* tb = nullptr;
	QDockWidget* dock = nullptr;
	ensureContainers(mw, tb, dock);
	tb->clear();
	for (QToolButton* b : tb->findChildren<QToolButton*>("slamkit_group"))
		b->deleteLater();
	const std::vector<ToolGroup> groups = grouped(mw);
	const bool allIcons = QSettings().value(kAllIcons, false).toBool();
	for (const ToolGroup& g : groups)
	{
		if (allIcons)
		{
			if (&g != &groups.front())
				tb->addSeparator();
			for (const auto& part : g.parts)
				for (QAction* a : part)
					tb->addAction(a);
			continue;
		}
		auto* b = new QToolButton;
		b->setObjectName("slamkit_group");
		b->setText(shortName(g.name, g.id));
		b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
		b->setFocusPolicy(Qt::NoFocus);
		auto* m = new QMenu(b);
		fillMenu(m, g);
		b->setMenu(m);
		// a click = the tool used last; until there is one, the list
		const QString key = kLastTool + QString::number(g.id);
		auto use = [b, name = g.name](QAction* a) {
			b->setProperty("slamkit_last", QVariant::fromValue<QObject*>(a));
			b->setIcon(a->icon());
			b->setPopupMode(QToolButton::MenuButtonPopup);
			b->setToolTip(QString::fromUtf8("%1: klik spustí „%2“, šípka ukáže všetky nástroje skupiny").arg(name, a->text()));
		};
		b->setPopupMode(QToolButton::InstantPopup);
		b->setToolTip(QString::fromUtf8("Nástroje skupiny %1").arg(g.name));
		const QString last = QSettings().value(key).toString();
		for (const auto& part : g.parts)
			for (QAction* a : part)
			{
				if (!last.isEmpty() && a->text() == last)
					use(a);
				QObject::connect(a, &QAction::triggered, b, [a, key, use]() {
					QSettings().setValue(key, a->text());
					use(a);
				});
			}
		QObject::connect(b, &QToolButton::clicked, b, [b]() {
			if (auto* a = qobject_cast<QAction*>(b->property("slamkit_last").value<QObject*>()))
			{
				if (a->isEnabled())
					a->trigger();
				else
					b->showMenu();
			}
		});
		tb->addWidget(b);
	}

	// ---- dock panel, tabbed next to the DB tree
	if (QWidget* old = dock->widget())
		old->deleteLater();
	dock->setWidget(buildPanel(mw));
	refreshState(mw);

	// ---- menu "SLAM" before Help
	auto* menu = mw->findChild<QMenu*>(kMenu);
	if (!menu)
	{
		menu = new QMenu("SLAM", mw);
		menu->setObjectName(kMenu);
		QAction* before = nullptr;
		for (QAction* a : mw->menuBar()->actions())
			if (a->menu() && (a->menu()->objectName() == "menuHelp" || a->text().remove('&').compare("Help", Qt::CaseInsensitive) == 0))
				before = a;
		mw->menuBar()->insertMenu(before, menu);
	}
	menu->clear();
	QMenu* exportMenu = nullptr;
	for (const ToolGroup& g : groups)
	{
		QMenu* sub = menu->addMenu(g.name);
		fillMenu(sub, g);
		if (g.id == G_EXPORT)
			exportMenu = sub;
	}
	// DGN V8 export (shared by all plugins: settings in QSettings)
	if (exportMenu)
		exportMenu->addSeparator();
	else
		exportMenu = menu->addMenu(groupName(G_EXPORT));
	QAction* dgnSet = exportMenu->addAction(QString::fromUtf8("DGN V8: seed a priradenie hladín…"));
	QObject::connect(dgnSet, &QAction::triggered, mw, [mw]() { dgnui::settingsDialog(mw); });
	QAction* dgnConv = exportMenu->addAction(QString::fromUtf8("DGN V8: previesť z DXF…"));
	QObject::connect(dgnConv, &QAction::triggered, mw, [mw]() { dgnui::convertCommand(mw, appOf(mw)); });
	QAction* dgnAlso = exportMenu->addAction(QString::fromUtf8("Pri exporte DXF uložiť aj DGN V8"));
	dgnAlso->setCheckable(true);
	QObject::connect(exportMenu, &QMenu::aboutToShow, dgnAlso, [dgnAlso]() { dgnAlso->setChecked(dgnui::alsoDgn()); });
	QObject::connect(dgnAlso, &QAction::toggled, dgnAlso, [](bool on) { dgnui::setAlsoDgn(on); });
	menu->addSeparator();
	QAction* dockAct = dock->toggleViewAction();
	dockAct->setText(QString::fromUtf8("Panel SLAM"));
	menu->addAction(dockAct);
	QAction* tbAct = tb->toggleViewAction();
	tbAct->setText(QString::fromUtf8("Lišta SLAM"));
	menu->addAction(tbAct);
	QAction* iconsAct = menu->addAction(QString::fromUtf8("Lišta SLAM: všetky ikony v rade"));
	iconsAct->setCheckable(true);
	iconsAct->setChecked(allIcons);
	QObject::connect(iconsAct, &QAction::toggled, mw, [mw](bool on) {
		QSettings().setValue(kAllIcons, on);
		QTimer::singleShot(0, mw, [mw]() { rebuild(mw); }); // not while the menu is still open
	});

	// ---- the separate toolbars of the plugins: our icons only in the SLAM toolbar
	if (!QSettings().value(kKeepSetting, false).toBool())
		for (QToolBar* other : mw->findChildren<QToolBar*>())
		{
			if (other == tb)
				continue;
			int ours = 0;
			const QList<QAction*> acts = other->actions();
			for (QAction* a : acts)
				for (const Entry& e : reg)
					if (e.action == a)
						++ours;
			if (!ours)
				continue;
			if (ours == acts.size())
				other->hide(); // a plugin's own toolbar
			else
				for (const Entry& e : reg)
					other->removeAction(e.action); // the shared "Plugins" toolbar: only our icons go
		}
}
} // namespace

QMainWindow* mainWindow()
{
	for (QWidget* w : QApplication::topLevelWidgets())
		if (auto* mw = qobject_cast<QMainWindow*>(w))
			return mw;
	return nullptr;
}

void addActions(ccMainAppInterface* app, QMainWindow* mw, Group group, int order, const QList<QAction*>& actions)
{
	if (!mw && app)
		mw = app->getMainWindow();
	if (!mw)
		mw = mainWindow();
	if (!mw)
		return;
	if (app)
		mw->setProperty(kApp, QVariant::fromValue<quintptr>(reinterpret_cast<quintptr>(app)));
	QVariantList reg = mw->property(kRegistry).toList();
	for (QAction* a : actions)
	{
		if (!a)
			continue;
		bool known = false;
		for (const QVariant& v : reg)
			known |= v.toMap().value("action").value<QObject*>() == a;
		if (known)
			continue;
		QVariantMap m;
		m["group"] = groupName(group);
		m["order"] = int(group);
		m["sub"] = order;
		m["action"] = QVariant::fromValue<QObject*>(a);
		reg.push_back(m);
	}
	mw->setProperty(kRegistry, reg);
	QToolBar* tb = nullptr;
	QDockWidget* dock = nullptr;
	ensureContainers(mw, tb, dock);
	// CloudCompare puts the actions into its own menus / toolbars after getActions(): rebuild once
	// the event loop runs (one rebuild for all the plugins loaded together)
	if (!mw->property(kPending).toBool())
	{
		mw->setProperty(kPending, true);
		QPointer<QMainWindow> guard(mw);
		QTimer::singleShot(0, mw, [guard]() {
			if (guard)
				rebuild(guard);
		});
	}
}

void selectionChanged(ccMainAppInterface* app)
{
	QMainWindow* mw = app ? app->getMainWindow() : mainWindow();
	if (!mw)
		return;
	if (app)
		mw->setProperty(kApp, QVariant::fromValue<quintptr>(reinterpret_cast<quintptr>(app)));
	refreshState(mw);
}
} // namespace ui
} // namespace slamkit
