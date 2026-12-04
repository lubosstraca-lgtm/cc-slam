#include "SlamUi.h"

#include "CCCompat.h"
#include "CloudUtil.h"
#include "DgnExport.h"
#include "JobProfile.h"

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

struct Entry
{
	QString group;
	int order = 0;
	QAction* action = nullptr;
};

std::vector<Entry> registry(QMainWindow* mw)
{
	std::vector<Entry> out;
	for (const QVariant& v : mw->property(kRegistry).toList())
	{
		const QVariantMap m = v.toMap();
		auto* a = qobject_cast<QAction*>(m.value("action").value<QObject*>());
		if (a)
			out.push_back({m.value("group").toString(), m.value("order").toInt(), a});
	}
	std::stable_sort(out.begin(), out.end(), [](const Entry& a, const Entry& b) { return a.order < b.order; });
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

QWidget* buildPanel(QMainWindow* mw, const std::vector<Entry>& reg)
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

	// the tools, one box per plugin
	std::map<int, std::pair<QString, std::vector<QAction*>>> groups;
	for (const Entry& e : reg)
	{
		auto& g = groups[e.order];
		g.first = e.group;
		g.second.push_back(e.action);
	}
	auto button = [](QAction* a) {
		auto* b = new QToolButton;
		b->setDefaultAction(a);
		b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
		b->setAutoRaise(true);
		b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
		b->setIconSize(QSize(20, 20));
		return b;
	};
	for (auto& kv : groups)
	{
		auto* box = new QGroupBox(kv.second.first);
		auto* bl = new QVBoxLayout(box);
		bl->setSpacing(1);
		for (QAction* a : kv.second.second)
			bl->addWidget(button(a));
		if (kv.first == 70) // display: CloudCompare's own shader actions
			for (const char* t : {"X-ray", "Remove Filter"})
				if (QAction* a = ccAction(mw, t))
					bl->addWidget(button(a));
		v->addWidget(box);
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
	auto* scroll = new QScrollArea;
	scroll->setWidget(w);
	scroll->setWidgetResizable(true);
	scroll->setFrameShape(QFrame::NoFrame);
	return scroll;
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
	int last = -1;
	for (const Entry& e : reg)
	{
		if (last >= 0 && e.order != last)
			tb->addSeparator();
		tb->addAction(e.action);
		last = e.order;
	}

	// ---- dock panel, tabbed next to the DB tree
	if (QWidget* old = dock->widget())
		old->deleteLater();
	dock->setWidget(buildPanel(mw, reg));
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
	std::map<int, QMenu*> subs;
	for (const Entry& e : reg)
	{
		QMenu*& sub = subs[e.order];
		if (!sub)
			sub = menu->addMenu(e.group);
		sub->addAction(e.action);
		if (e.order == 70 && sub->actions().size() == 1)
			for (const char* t : {"X-ray", "Remove Filter"})
				if (QAction* a = ccAction(mw, t))
					sub->addAction(a);
	}
	menu->addSeparator();
	// DGN V8 export (shared by all plugins: settings in QSettings)
	QMenu* dgnMenu = menu->addMenu(QString::fromUtf8("Export DGN V8"));
	QAction* dgnSet = dgnMenu->addAction(QString::fromUtf8("Seed a priradenie hladín…"));
	QObject::connect(dgnSet, &QAction::triggered, mw, [mw]() { dgnui::settingsDialog(mw); });
	QAction* dgnConv = dgnMenu->addAction(QString::fromUtf8("Previesť DXF → DGN V8…"));
	QObject::connect(dgnConv, &QAction::triggered, mw, [mw]() { dgnui::convertCommand(mw, appOf(mw)); });
	QAction* dgnAlso = dgnMenu->addAction(QString::fromUtf8("Pri exporte DXF uložiť aj DGN V8"));
	dgnAlso->setCheckable(true);
	QObject::connect(dgnMenu, &QMenu::aboutToShow, dgnAlso, [dgnAlso]() { dgnAlso->setChecked(dgnui::alsoDgn()); });
	QObject::connect(dgnAlso, &QAction::toggled, dgnAlso, [](bool on) { dgnui::setAlsoDgn(on); });
	menu->addSeparator();
	QAction* dockAct = dock->toggleViewAction();
	dockAct->setText(QString::fromUtf8("Panel SLAM"));
	menu->addAction(dockAct);
	QAction* tbAct = tb->toggleViewAction();
	tbAct->setText(QString::fromUtf8("Lišta SLAM"));
	menu->addAction(tbAct);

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

void addActions(ccMainAppInterface* app, QMainWindow* mw, const QString& group, int order, const QList<QAction*>& actions)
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
		m["group"] = group;
		m["order"] = order;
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
