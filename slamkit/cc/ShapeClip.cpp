#include "ShapeClip.h"

#include "CCCompat.h"
#include "KeyGuard.h"
#include "ScreenPick.h"
#include "SlamClip.h"
#include "ToolWindow.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccGLWindowSignalEmitter.h>
#include <ccGenericMesh.h>
#include <ccGenericPointCloud.h>
#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccOverlayDialog.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>

// Qt
#include <QAction>
#include <QApplication>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLocale>
#include <QMainWindow>
#include <QMenu>
#include <QMouseEvent>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

// std
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>

namespace slamclip
{
namespace
{
using Outline = std::vector<std::array<double, 2>>;
using slamkit::ClipPrism;
using slamkit::ClipRegion;

const char* kClassField = "Classification";
constexpr int kNoiseClass = 7; //!< ASPRS low point (noise)

QString T(const char* s)
{
	return QString::fromUtf8(s);
}

QString modeName(bool mask)
{
	return mask ? QStringLiteral("mask") : QStringLiteral("boundary");
}

// ------------------------------------------------------------------ outline from the lines of the DB

struct Lines
{
	struct Ring
	{
		std::vector<CCVector3d> p; //!< global
		bool closed = false;
	};
	std::vector<Ring> rings;
	std::vector<CCVector3d> all; //!< every point (also of meshes)
};

void collect(ccHObject* o, Lines& out)
{
	if (auto* pl = dynamic_cast<ccPolyline*>(o))
	{
		if (!pl->is2DMode() && pl->size() >= 2)
		{
			Lines::Ring r;
			for (unsigned i = 0; i < pl->size(); ++i)
				r.p.push_back(pl->toGlobal3d(*pl->getPoint(i)));
			r.closed = pl->isClosed() || (r.p.size() > 3 && (r.p.front() - r.p.back()).norm() < 0.001);
			out.all.insert(out.all.end(), r.p.begin(), r.p.end());
			out.rings.push_back(std::move(r));
		}
		return;
	}
	if (o->isKindOf(CC_TYPES::MESH))
	{
		if (ccGenericPointCloud* v = static_cast<ccGenericMesh*>(o)->getAssociatedCloud())
			for (unsigned i = 0, s = std::max(1u, v->size() / 100000); i < v->size(); i += s)
				out.all.push_back(v->toGlobal3d(*v->getPoint(i)));
		return;
	}
	for (unsigned i = 0; i < o->getChildrenNumber(); ++i)
		collect(o->getChild(i), out);
}

//! prism straight up and down over an outline on the map; numbers near the outline (S-JTSK is around 1e6)
ClipPrism footprint(const Outline& xy, double margin)
{
	ClipPrism p;
	const double x0 = xy.front()[0], y0 = xy.front()[1];
	p.m = {{1, 0, 0, -x0, 0, 1, 0, -y0, 0, 0, 0, 1}};
	for (const auto& q : xy)
		p.poly.push_back({q[0] - x0, q[1] - y0});
	p.margin = margin;
	p.prepare();
	return p;
}

//! an upright outline (drawn on a facade) goes through the wall horizontally, any other straight up and down
bool prismOf(const std::vector<CCVector3d>& ring, double margin, ClipPrism& out)
{
	if (ring.size() < 3)
		return false;
	CCVector3d n(0, 0, 0);
	const CCVector3d o = ring.front();
	for (size_t i = 1; i + 1 < ring.size(); ++i)
		n += (ring[i] - o).cross(ring[i + 1] - o);
	const double L = n.norm();
	if (L < 1e-4)
		return false;
	if (std::fabs(n.z) > 0.35 * L)
	{
		Outline xy;
		for (const CCVector3d& p : ring)
			xy.push_back({p.x, p.y});
		out = footprint(xy, margin);
		return true;
	}
	const double h = std::hypot(n.x, n.y), dx = -n.y / h, dy = n.x / h;
	out = ClipPrism();
	out.m = {{dx, dy, 0, -(dx * o.x + dy * o.y), 0, 0, 1, -o.z, 0, 0, 0, 1}};
	for (const CCVector3d& p : ring)
		out.poly.push_back({dx * (p.x - o.x) + dy * (p.y - o.y), p.z - o.z});
	out.margin = margin;
	out.prepare();
	return true;
}

Outline mapHull(const std::vector<CCVector3d>& pts)
{
	Outline xy;
	for (const CCVector3d& p : pts)
		xy.push_back({p.x, p.y});
	return slamkit::convexHull(std::move(xy));
}

//! one selected object: its closed line, or the ground plan of everything in it (edges of a house, a model)
bool prismOfEntity(const Lines& l, double margin, ClipPrism& out)
{
	if (l.rings.size() == 1 && l.all.size() == l.rings[0].p.size())
		return prismOf(l.rings[0].p, margin, out);
	const Outline hull = mapHull(l.all);
	const double hullArea = hull.size() >= 3 ? slamkit::polygonArea(hull) : 0;
	const Lines::Ring* best = nullptr;
	double bestArea = 0;
	for (const auto& r : l.rings)
	{
		if (!r.closed)
			continue;
		Outline xy;
		for (const CCVector3d& p : r.p)
			xy.push_back({p.x, p.y});
		const double a = slamkit::polygonArea(xy);
		if (a > bestArea)
			bestArea = a, best = &r;
	}
	if (best && bestArea > 0.6 * hullArea)
		return prismOf(best->p, margin, out);
	if (hullArea < 1e-4)
		return false;
	out = footprint(hull, margin);
	return true;
}

// ------------------------------------------------------------------ window

class ShapeClipWindow : public ccOverlayDialog
{
public:
	explicit ShapeClipWindow(ccMainAppInterface* app);
	~ShapeClipWindow() override;
	void open();
	void reject() override {} // Esc belongs to the drawing, the window has its own button
	std::function<void()> onChanged;
	void refreshList();

protected:
	bool eventFilter(QObject* obj, QEvent* e) override;
	void showEvent(QShowEvent* e) override;

private:
	enum Draw
	{
		D_NONE,
		D_POLYGON,
		D_RECT,
		D_CIRCLE
	};
	void closeWindow();
	void startDraw(Draw d);
	void endDraw();
	void key(int k);
	void addVertex(const QPoint& p, bool twice);
	void finish();
	void updateRubber();
	//! the outline in window coordinates (GL, y up), with the cursor as the last point
	Outline screenOutline(bool withCursor);
	Outline screenVertices();
	bool camera(ccGLCameraParameters& c);
	void takeSelected();
	//! adds the clips to the list; false = there are no points in them
	//! (drawn: over what is seen now, so inside the clips that are on)
	bool add(const std::vector<std::pair<QString, ClipPrism>>& prisms, bool drawn);
	void zoomTo(int id);
	//! the points of a clip that are seen (or that only this mask hides) get the class noise
	void toNoise(int id);
	void undoNoise();
	//! box of the points of the enabled clouds inside a clip (local coordinates), invalid = none
	ccBBox boxOf(const ClipRegion& region) const;
	int currentId() const;
	void say(const QString& html);
	void sayAdded(const QString& boundaryText);
	void hintIdle();
	void place();
	ccPointCloud* reference() const;

	ccMainAppInterface* m_app;
	QWidget* m_content;
	QScrollArea* m_scroll;
	QToolButton* m_boundary;
	QToolButton* m_mask;
	QToolButton* m_shape[3];
	QDoubleSpinBox* m_margin;
	slamkit::win::InfoBox* m_info;
	QToolButton* m_whole;
	QTreeWidget* m_list;
	QPushButton* m_zoom;
	QPushButton* m_rename;
	QPushButton* m_delete;
	QPushButton* m_noise;
	QPushButton* m_undo;
	bool m_sync = false;

	//! one use of toNoise in one cloud
	struct Reclassified
	{
		unsigned cloud = 0;
		unsigned size = 0;
		bool created = false; //!< the cloud had no classes before
		std::vector<unsigned> index;
		std::vector<ScalarType> old;
	};
	std::vector<std::vector<Reclassified>> m_noiseSteps;

	// drawing
	Draw m_draw = D_NONE;
	ccGLWindowInterface* m_win = nullptr;
	QPointer<QObject> m_view; //!< the object that gets the mouse events of the 3D view
	std::vector<CCVector3d> m_pts; //!< in the plane of the screen, so that they stay in place when the view is moved
	QPointF m_cursor;
	bool m_hasCursor = false;
	Qt::MouseButton m_btn = Qt::NoButton;
	QPoint m_from;
	bool m_drag = false, m_replay = false, m_twice = false;
	ccPointCloud* m_rubberPts = nullptr;
	ccPolyline* m_rubber = nullptr;
	slamkit::KeyCatcher* m_keys;
	QMetaObject::Connection m_closing;
};

ShapeClipWindow::ShapeClipWindow(ccMainAppInterface* app)
    : ccOverlayDialog(app->getMainWindow())
    , m_app(app)
    , m_keys(new slamkit::KeyCatcher(this))
{
	namespace win = slamkit::win;
	setWindowTitle(T("Orez útvarom"));
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);
	v->addWidget(win::head(T("Orez útvarom"), {}, QString(), [this]() { closeWindow(); },
	                       T("Zavrie toto okno. Zapnuté orezy platia ďalej, vypnúť sa dajú aj šípkou pri tlačidle „Orez útvarom“ v lište.")));

	auto* modes = new QHBoxLayout;
	modes->setSpacing(4);
	m_boundary = win::toggle(T("Boundary: nechať vnútro"), T("Ostane len to, čo je v obryse. Zapnutých môže byť viac naraz (napr. dva domy)."));
	m_mask = win::toggle(T("Mask: skryť vnútro"), T("Skryje sa to, čo je v obryse (napr. strom pred domom)."));
	modes->addWidget(m_boundary);
	modes->addWidget(m_mask);
	v->addLayout(modes);
	auto setMode = [this](bool mask) {
		m_boundary->setChecked(!mask);
		m_mask->setChecked(mask);
		if (m_rubber)
			m_rubber->setColor(mask ? ccColor::Rgb(255, 120, 0) : ccColor::Rgb(80, 230, 80));
	};
	setMode(false);
	QObject::connect(m_boundary, &QToolButton::clicked, this, [setMode]() { setMode(false); });
	QObject::connect(m_mask, &QToolButton::clicked, this, [setMode]() { setMode(true); });

	auto* shapesRow = new QHBoxLayout;
	shapesRow->setSpacing(4);
	const struct
	{
		const char *text, *tip;
	} S[3] = {{"Polygón", "Klikaj rohy, pravý klik alebo Enter obrys uzavrie"},
	          {"Obdĺžnik", "Dva kliky: protiľahlé rohy"},
	          {"Kruh", "Dva kliky: stred a okraj (stĺp, strom)"}};
	for (int i = 0; i < 3; ++i)
	{
		m_shape[i] = win::toggle(T(S[i].text), T(S[i].tip) + T("\nOreže sa všetko, čo je v obryse na obrazovke, do celej hĺbky pohľadu."));
		shapesRow->addWidget(m_shape[i]);
		QObject::connect(m_shape[i], &QToolButton::clicked, this, [this, i](bool on) {
			if (on)
				startDraw(Draw(D_POLYGON + i));
			else
				endDraw(), hintIdle();
		});
	}
	v->addLayout(shapesRow);

	auto* sel = new QHBoxLayout;
	auto* take = new QPushButton(T("Z vybranej čiary"));
	take->setAutoDefault(false);
	take->setFocusPolicy(Qt::NoFocus);
	take->setToolTip(T("Obrys sa vezme z čiary, útvaru alebo skupiny vybranej v DB strome.\n"
	                   "Pôdorys oreže zvislo, obrys nakreslený na stene oreže vodorovne cez stenu."));
	m_margin = new QDoubleSpinBox;
	m_margin->setRange(0, 20);
	m_margin->setDecimals(2);
	m_margin->setSingleStep(0.1);
	m_margin->setSuffix(" m");
	m_margin->setValue(QSettings().value("slamkit/shapeclip/margin", 0.2).toDouble());
	m_margin->setToolTip(T("Presah za čiaru, aby na nej body steny neostali rozrezané napoly"));
	sel->addWidget(take, 1);
	sel->addWidget(new QLabel(T("Presah")));
	sel->addWidget(m_margin);
	v->addLayout(sel);
	QObject::connect(take, &QPushButton::clicked, this, [this]() { takeSelected(); });

	m_info = new win::InfoBox;
	v->addWidget(m_info);
	v->addWidget(win::line());

	auto* listHead = new QHBoxLayout;
	listHead->addWidget(new QLabel("<b>" + T("Zoznam orezov") + "</b>"));
	listHead->addStretch();
	m_whole = win::toggle(T("Celé mračno"), T("Na chvíľu ukáže celé mračno. Zaškrtnutie v zozname sa nezmení, druhý klik orezy vráti."));
	m_whole->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
	listHead->addWidget(m_whole);
	v->addLayout(listHead);
	QObject::connect(m_whole, &QToolButton::clicked, this, [this](bool whole) {
		Shapes s = shapes();
		s.on = !whole;
		setShapes(m_app, s);
		refreshList();
	});

	m_list = new QTreeWidget;
	m_list->setColumnCount(2);
	m_list->setHeaderHidden(true);
	m_list->setRootIsDecorated(false);
	m_list->setUniformRowHeights(true);
	m_list->setEditTriggers(QAbstractItemView::NoEditTriggers);
	m_list->setContextMenuPolicy(Qt::CustomContextMenu);
	m_list->header()->setStretchLastSection(false);
	m_list->header()->setSectionResizeMode(0, QHeaderView::Stretch);
	m_list->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
	m_list->setFixedHeight(130);
	m_list->setToolTip(T("Zaškrtnutie orez zapne a vypne. Dvojklik na názov = premenovať, dvojklik na boundary / mask = prepnúť."));
	v->addWidget(m_list);
	QObject::connect(m_list, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* it, int col) {
		if (m_sync || col != 0)
			return;
		const int id = it->data(0, Qt::UserRole).toInt();
		Shapes s = shapes();
		for (ShapeClip& c : s.clips)
			if (c.id == id)
			{
				const bool on = it->checkState(0) == Qt::Checked;
				const QString name = it->text(0).trimmed();
				if (on != c.on)
					s.on = true; // a click into the list means the clips are wanted again
				c.on = on;
				if (!name.isEmpty())
					c.name = name;
			}
		setShapes(m_app, s);
		QTimer::singleShot(0, this, [this]() { refreshList(); }); // not while the list still handles the item
	});
	auto rename = [this]() {
		if (QTreeWidgetItem* it = m_list->currentItem())
			m_list->editItem(it, 0);
	};
	auto flip = [this](int id) {
		Shapes s = shapes();
		for (ShapeClip& c : s.clips)
			if (c.id == id)
				c.mask = !c.mask;
		setShapes(m_app, s);
		refreshList();
	};
	auto remove = [this](int id) {
		Shapes s = shapes();
		s.clips.erase(std::remove_if(s.clips.begin(), s.clips.end(), [id](const ShapeClip& c) { return c.id == id; }), s.clips.end());
		if (s.clips.empty())
			s.on = true;
		setShapes(m_app, s);
		refreshList();
	};
	QObject::connect(m_list, &QTreeWidget::itemDoubleClicked, this, [this, rename, flip](QTreeWidgetItem*, int col) {
		if (col == 1)
		{
			const int id = currentId();
			QTimer::singleShot(0, this, [flip, id]() { flip(id); });
		}
		else
			rename();
	});
	QObject::connect(m_list, &QTreeWidget::customContextMenuRequested, this, [this, rename, flip, remove](const QPoint& p) {
		if (!m_list->itemAt(p))
			return;
		const int id = currentId();
		QMenu m;
		QAction* z = m.addAction(T("Priblížiť"));
		QAction* r = m.addAction(T("Premenovať"));
		QAction* f = m.addAction(T("Prepnúť boundary / mask"));
		QAction* n = m.addAction(T("Body orezu do triedy šum (7)"));
		QAction* d = m.addAction(T("Zmazať"));
		QAction* a = m.exec(m_list->viewport()->mapToGlobal(p));
		if (a == z)
			zoomTo(id);
		else if (a == r)
			rename();
		else if (a == f)
			flip(id);
		else if (a == n)
			toNoise(id);
		else if (a == d)
			remove(id);
	});
	QObject::connect(m_list, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* it, QTreeWidgetItem*) {
		for (QPushButton* b : {m_zoom, m_rename, m_delete, m_noise})
			b->setEnabled(it != nullptr);
	});
	auto* row = new QHBoxLayout;
	auto button = [&](const char* text, const char* tip) {
		auto* b = new QPushButton(T(text));
		b->setToolTip(T(tip));
		b->setAutoDefault(false);
		b->setFocusPolicy(Qt::NoFocus);
		b->setEnabled(false);
		row->addWidget(b);
		return b;
	};
	m_zoom = button("Priblížiť", "Priblíži pohľad na body vybraného orezu");
	m_rename = button("Premenovať", "Premenuje vybraný orez");
	m_delete = button("Zmazať", "Zmaže vybraný orez zo zoznamu. Body mračna sa nemenia.");
	v->addLayout(row);
	QObject::connect(m_zoom, &QPushButton::clicked, this, [this]() { zoomTo(currentId()); });
	QObject::connect(m_rename, &QPushButton::clicked, this, rename);
	QObject::connect(m_delete, &QPushButton::clicked, this, [this, remove]() { remove(currentId()); });

	row = new QHBoxLayout;
	m_noise = button("Body orezu do triedy šum (7)", "Body vybraného orezu dostanú v poli Classification triedu 7 (šum):\n"
	                                                 "pri mask tie, ktoré skryl, pri boundary tie, ktoré z neho vidno.\n"
	                                                 "Body skryté inými orezmi alebo orezom výšky sa nezmenia.");
	m_undo = button("Vrátiť", "Vráti body posledného preradenia do pôvodných tried");
	row->setStretch(0, 1);
	v->addLayout(row);
	QObject::connect(m_noise, &QPushButton::clicked, this, [this]() { toNoise(currentId()); });
	QObject::connect(m_undo, &QPushButton::clicked, this, [this]() { undoNoise(); });

	v->addWidget(new win::Hint(T("Zapnuté orezy platia vo všetkých nástrojoch aj po zavretí okna. Body sa len skryjú, mení ich iba preradenie do šumu.")));

	m_content->setMinimumWidth(win::kWidth - 40);
	m_scroll = win::wrap(this, m_content);
	hintIdle();
}

ShapeClipWindow::~ShapeClipWindow()
{
	// CloudCompare is closing: its 3D views may be gone already
	m_win = nullptr;
	delete m_rubber;
	delete m_rubberPts;
}

void ShapeClipWindow::open()
{
	refreshList();
	if (!isVisible())
	{
		m_app->registerOverlayDialog(this, Qt::TopLeftCorner);
		show();
		m_app->updateOverlayDialogsPlacement();
	}
	raise();
	place();
}

void ShapeClipWindow::showEvent(QShowEvent* e)
{
	ccOverlayDialog::showEvent(e);
	// widgets shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this]() { place(); });
}

void ShapeClipWindow::closeWindow()
{
	endDraw();
	QSettings().setValue("slamkit/shapeclip/margin", m_margin->value());
	hide();
	m_app->unregisterOverlayDialog(this);
}

void ShapeClipWindow::place()
{
	ccGLWindowInterface* w = m_app->getActiveGLWindow();
	const QPoint at = pos(); // fit() keeps the right edge, this window sits on the left
	slamkit::win::fit(this, m_scroll, m_content, w ? w->qtHeight() : 0);
	if (pos() != at)
		move(at);
}

void ShapeClipWindow::say(const QString& html)
{
	m_info->setHtml(html);
	if (isVisible())
		place();
}

void ShapeClipWindow::sayAdded(const QString& boundaryText)
{
	const Shapes s = shapes();
	if (s.clips.empty() || !s.clips.back().mask)
		say(T("<b>Orez pridaný.</b> ") + boundaryText);
	else
		say(T("<b>Mask pridaný%1.</b> Skryté body prípadne preradíš tlačidlom „Body orezu do triedy šum“.")
		        .arg(s.clips.back().region.within.empty() ? QString() : T(", platí len vnútri zapnutého boundary")));
}

void ShapeClipWindow::hintIdle()
{
	say(T("Vyber tvar a obkresli v 3D pohľade, čo chceš orezať. Pohľad si najprv natoč, napr. zhora na dom alebo stĺp."));
}

int ShapeClipWindow::currentId() const
{
	const QTreeWidgetItem* it = m_list->currentItem();
	return it ? it->data(0, Qt::UserRole).toInt() : 0;
}

void ShapeClipWindow::refreshList()
{
	const int keep = currentId();
	const Shapes s = shapes();
	m_sync = true;
	m_list->clear();
	for (const ShapeClip& c : s.clips)
	{
		auto* it = new QTreeWidgetItem(m_list, {c.name, modeName(c.mask)});
		it->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsUserCheckable | Qt::ItemIsEditable);
		it->setCheckState(0, c.on ? Qt::Checked : Qt::Unchecked);
		it->setData(0, Qt::UserRole, c.id);
		if (c.id == keep)
			m_list->setCurrentItem(it);
	}
	const bool have = m_list->currentItem() != nullptr;
	for (QPushButton* b : {m_zoom, m_rename, m_delete, m_noise})
		b->setEnabled(have);
	m_whole->setChecked(!s.on);
	m_whole->setEnabled(!s.clips.empty());
	m_sync = false;
	if (onChanged)
		onChanged();
}

ccPointCloud* ShapeClipWindow::reference() const
{
	// what is on the screen is in the shifted coordinates of the clouds: the selected one, else the first shown
	for (ccHObject* o : m_app->getSelectedEntities())
		if (auto* pc = dynamic_cast<ccPointCloud*>(o))
			return pc;
	ccHObject::Container all;
	if (ccHObject* root = m_app->dbRootObject())
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	ccPointCloud* any = nullptr;
	for (ccHObject* o : all)
		if (auto* pc = dynamic_cast<ccPointCloud*>(o); pc && pc->size())
		{
			if (pc->isEnabled() && pc->isVisible())
				return pc;
			any = any ? any : pc;
		}
	return any;
}

bool ShapeClipWindow::add(const std::vector<std::pair<QString, ClipPrism>>& prisms, bool drawn)
{
	Shapes s = shapes();
	const bool mask = m_mask->isChecked();
	if (!s.on)
	{
		// the outline was drawn over the whole cloud: the clips that were set aside stay off
		for (ShapeClip& c : s.clips)
			c.on = false;
		s.on = true;
	}
	// a boundary drawn while others are on takes a part of what they left; they are switched off, so that
	// the part is what is seen (each stays in the list and can be switched on again). A mask holds only in the
	// boundaries that are on: weeds under one tree, not everything behind them. They stay on.
	std::vector<ClipRegion> within;
	QStringList of;
	if (mask || drawn)
		for (ShapeClip& c : s.clips)
			if (c.on && !c.mask)
			{
				within.push_back(c.region);
				of << c.name;
				c.on = mask;
			}
	int last = 0;
	for (const auto& p : prisms)
	{
		ShapeClip c;
		c.region.prism = p.second;
		c.region.within = within;
		if (!boxOf(c.region).isValid())
			continue; // there are no points in it
		c.id = last = s.nextId++;
		c.name = p.first.isEmpty() ? T("Orez %1").arg(c.id) : p.first;
		if (!of.isEmpty())
			c.name += QString(" (%1)").arg(of.size() == 1 ? of.first().section(" (", 0, 0) : T("z %1 orezov").arg(of.size()));
		c.mask = mask;
		s.clips.push_back(c);
	}
	if (!last)
		return false;
	setShapes(m_app, s);
	refreshList();
	for (int i = 0; i < m_list->topLevelItemCount(); ++i)
		if (m_list->topLevelItem(i)->data(0, Qt::UserRole).toInt() == last)
			m_list->setCurrentItem(m_list->topLevelItem(i));
	return true;
}

void ShapeClipWindow::takeSelected()
{
	endDraw();
	const double margin = m_margin->value();
	std::vector<std::pair<QString, ClipPrism>> out;
	Lines rest;
	for (ccHObject* o : m_app->getSelectedEntities())
	{
		Lines l;
		collect(o, l);
		if (l.all.empty())
			continue;
		ClipPrism p;
		if (prismOfEntity(l, margin, p))
			out.emplace_back(o->getName(), p);
		else
			rest.all.insert(rest.all.end(), l.all.begin(), l.all.end()); // single edges: together they may enclose something
	}
	if (out.empty() && !rest.all.empty())
	{
		const Outline hull = mapHull(rest.all);
		if (hull.size() >= 3 && slamkit::polygonArea(hull) > 1e-4)
			out.emplace_back(QString(), footprint(hull, margin));
	}
	if (out.empty())
		say(T("<font color='#c06000'>V DB strome vyber uzavretú čiaru, útvar alebo skupinu čiar, ktoré ohraničujú plochu.</font>"));
	else if (!add(out, false))
		say(T("<font color='#c06000'>Vo vybranom obryse nie sú žiadne body, orez sa nepridal.</font>"));
	else
		sayAdded(T("V zozname ho vypneš a zapneš."));
}

ccBBox ShapeClipWindow::boxOf(const ClipRegion& region) const
{
	ccBBox box;
	ccHObject::Container all;
	if (ccHObject* root = m_app->dbRootObject())
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	const int threads = std::max(1, std::min(32, int(std::thread::hardware_concurrency())));
	for (ccHObject* o : all)
	{
		auto* pc = dynamic_cast<ccPointCloud*>(o);
		if (!pc || !pc->size() || !pc->isEnabled() || (pc->getParent() && pc->getParent()->isKindOf(CC_TYPES::POLY_LINE)))
			continue;
		const CCVector3d sh = pc->getGlobalShift();
		const double shift[3] = {-sh.x, -sh.y, -sh.z};
		slamkit::ClipSet one;
		one.keep.push_back(region.forLocal(1.0 / pc->getGlobalScale(), shift));
		std::vector<uint8_t> flags(pc->size(), 0);
		const slamkit::ClipCount c = slamkit::markClipped(reinterpret_cast<const float*>(pc->getPoint(0)), pc->size(), one, 1, flags.data(), threads);
		if (c.visible)
		{
			box.add(CCVector3(c.lo[0], c.lo[1], c.lo[2]));
			box.add(CCVector3(c.hi[0], c.hi[1], c.hi[2]));
		}
	}
	return box;
}

void ShapeClipWindow::zoomTo(int id)
{
	ccGLWindowInterface* w = m_app->getActiveGLWindow();
	const Shapes s = shapes();
	const auto it = std::find_if(s.clips.begin(), s.clips.end(), [id](const ShapeClip& c) { return c.id == id; });
	if (it == s.clips.end() || !w)
		return;
	const ccBBox box = boxOf(it->region);
	if (!box.isValid())
		return;
	w->updateConstellationCenterAndZoom(&box);
	w->redraw();
}

void ShapeClipWindow::toNoise(int id)
{
	endDraw();
	const Shapes s = shapes();
	const auto it = std::find_if(s.clips.begin(), s.clips.end(), [id](const ShapeClip& c) { return c.id == id; });
	if (it == s.clips.end())
		return;
	const int threads = std::max(1, std::min(32, int(std::thread::hardware_concurrency())));
	std::vector<Reclassified> step;
	size_t done = 0, already = 0;
	bool memory = true;
	ccHObject::Container all;
	if (ccHObject* root = m_app->dbRootObject())
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	for (ccHObject* o : all)
	{
		auto* pc = dynamic_cast<ccPointCloud*>(o);
		if (!pc || !pc->size() || !pc->isVisible() || !pc->isBranchEnabled() || verticesOfLine(pc))
			continue;
		const CCVector3d sh = pc->getGlobalShift();
		const double shift[3] = {-sh.x, -sh.y, -sh.z}, scale = 1.0 / pc->getGlobalScale();
		// what would be seen without this mask, and of that what is in the clip
		slamkit::ClipSet others, region;
		region.keep.push_back(it->region.forLocal(scale, shift));
		for (const ShapeClip& c : s.clips)
			if (s.on && c.on && c.id != id && (c.mask || it->mask))
				(c.mask ? others.hide : others.keep).push_back(c.region.forLocal(scale, shift));
		const auto* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		const unsigned n = pc->size();
		Reclassified r;
		r.cloud = pc->getUniqueID();
		r.size = n;
		try
		{
			std::vector<uint8_t> flags(n, 0);
			slamkit::markClipped(xyz, n, others, 1, flags.data(), threads);
			slamkit::markClipped(xyz, n, region, 2, flags.data(), threads);
			const auto& vis = pc->getTheVisibilityArray();
			const bool table = vis.size() == n, heights = active();
			const CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
			for (unsigned i = 0; i < n; ++i)
			{
				if (flags[i] || (table && (vis[i] & ~kHiddenBit)) || (heights && !passes(pc->toGlobal3d(*pc->getPoint(i)).z)))
					continue;
				const ScalarType v = sf ? sf->getValue(i) : ScalarType(1);
				if (std::isfinite(v) && std::lround(v) == kNoiseClass)
				{
					++already;
					continue;
				}
				r.index.push_back(i);
				r.old.push_back(v);
			}
		}
		catch (const std::bad_alloc&)
		{
			memory = false;
			continue;
		}
		if (r.index.empty())
			continue;
		CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
		if (!sf)
		{
			r.created = true;
			cccompat::addScalarFieldFn(pc, kClassField, n, [](size_t) { return 1.0; }); // 1 = unclassified
			sf = cccompat::sfByName(pc, kClassField);
			if (!sf)
			{
				memory = false;
				continue;
			}
		}
		for (unsigned i : r.index)
			sf->setValue(i, ScalarType(kNoiseClass));
		sf->computeMinAndMax();
		pc->prepareDisplayForRefresh();
		done += r.index.size();
		step.push_back(std::move(r));
	}
	const QString name = it->name.toHtmlEscaped(), count = QLocale(QLocale::Slovak).toString(qulonglong(done));
	if (!step.empty())
	{
		m_app->dispToConsole(QString("[SLAM] ") + T("Orez „%1“: %2 bodov dostalo triedu %3 (šum), mračien %4").arg(it->name, count).arg(kNoiseClass).arg(step.size()));
		m_noiseSteps.push_back(std::move(step));
		m_undo->setEnabled(true);
		m_app->updateUI();
		m_app->refreshAll();
	}
	if (!memory)
		say(T("<font color='#c06000'>Nedostatok pamäte.</font> Do triedy šum bolo preradených %1 bodov.").arg(count));
	else if (done)
		say(T("<b>%1 bodov</b> z orezu „%2“ má teraz triedu 7 (šum) v poli Classification. „Vrátiť“ im dá pôvodné triedy.").arg(count, name));
	else if (already)
		say(T("Body orezu „%1“ už sú v triede šum.").arg(name));
	else
		say(T("<font color='#c06000'>V oreze „%1“ nie sú žiadne body, ktoré by sa dali preradiť.</font> Skryté inými orezmi sa nemenia.").arg(name));
}

void ShapeClipWindow::undoNoise()
{
	if (m_noiseSteps.empty())
		return;
	const std::vector<Reclassified> step = std::move(m_noiseSteps.back());
	m_noiseSteps.pop_back();
	m_undo->setEnabled(!m_noiseSteps.empty());
	ccHObject::Container all;
	if (ccHObject* root = m_app->dbRootObject())
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, false);
	size_t done = 0;
	bool missing = false;
	for (const Reclassified& r : step)
	{
		const auto it = std::find_if(all.begin(), all.end(), [&r](const ccHObject* o) { return o->getUniqueID() == r.cloud; });
		auto* pc = it != all.end() ? dynamic_cast<ccPointCloud*>(*it) : nullptr;
		CCCoreLib::ScalarField* sf = pc && pc->size() == r.size ? cccompat::sfByName(pc, kClassField) : nullptr;
		if (!sf)
		{
			missing = true; // removed, or its points changed: the numbers of the points no longer hold
			continue;
		}
		for (size_t k = 0; k < r.index.size(); ++k)
		{
			const ScalarType v = sf->getValue(r.index[k]);
			if (!std::isfinite(v) || std::lround(v) != kNoiseClass)
				continue; // another tool has given the point its own class since
			sf->setValue(r.index[k], r.old[k]);
			++done;
		}
		bool all1 = r.created;
		for (unsigned i = 0; all1 && i < r.size; ++i)
			all1 = sf->getValue(i) == ScalarType(1);
		if (all1)
			pc->deleteScalarField(pc->getScalarFieldIndexByName(kClassField));
		else
			sf->computeMinAndMax();
		pc->prepareDisplayForRefresh();
	}
	m_app->updateUI();
	m_app->refreshAll();
	say(T("%1 bodov má znova pôvodnú triedu.").arg(QLocale(QLocale::Slovak).toString(qulonglong(done))) +
	    (missing ? T(" <font color='#c06000'>Niektoré mračno sa medzitým zmenilo alebo zmazalo, jeho body sa nevrátili.</font>") : QString()));
}

// ------------------------------------------------------------------ drawing in the 3D view

bool ShapeClipWindow::camera(ccGLCameraParameters& c)
{
	if (!m_win)
		return false;
	m_win->getGLCameraParameters(c);
	return c.viewport[2] > 0 && c.viewport[3] > 0;
}

void ShapeClipWindow::startDraw(Draw d)
{
	endDraw();
	m_win = m_app->getActiveGLWindow();
	if (!m_win || !reference())
	{
		m_win = nullptr;
		for (QToolButton* b : m_shape)
			b->setChecked(false);
		say(T("<font color='#c06000'>Najprv otvor mračno.</font>"));
		return;
	}
	m_draw = d;
	m_shape[d - D_POLYGON]->setChecked(true);
	m_pts.clear();
	m_btn = Qt::NoButton;
	m_drag = m_replay = m_twice = m_hasCursor = false;
	setPendingPick(kDrawing);
	m_view = m_win->asQObject();
	m_view->installEventFilter(this);
	if (auto* w = qobject_cast<QWidget*>(m_view.data()))
		w->setMouseTracking(true);
	m_closing = QObject::connect(m_win->signalEmitter(), &ccGLWindowSignalEmitter::aboutToClose, this, [this](ccGLWindowInterface*) {
		endDraw();
		hintIdle();
	});
	if (!m_rubber)
	{
		m_rubberPts = new ccPointCloud("vertices");
		m_rubber = new ccPolyline(m_rubberPts);
		m_rubber->set2DMode(true);
		m_rubber->setForeground(true);
		m_rubber->showColors(true);
		m_rubber->setWidth(2);
	}
	m_rubberPts->clear();
	m_rubber->clear();
	m_rubber->setColor(m_mask->isChecked() ? ccColor::Rgb(255, 120, 0) : ccColor::Rgb(80, 230, 80));
	m_win->addToOwnDB(m_rubber);
	m_keys->engage({Qt::Key_Escape, Qt::Key_Return, Qt::Key_Enter, Qt::Key_Backspace}, [this](int k) {
		QTimer::singleShot(0, this, [this, k]() { key(k); });
	});
	const QString how = d == D_POLYGON ? T("klikaj rohy, <b>pravý klik</b> alebo Enter uzavrie obrys, Backspace zruší posledný bod")
	                    : d == D_RECT  ? T("klikni dva protiľahlé rohy")
	                                   : T("klikni stred a potom okraj");
	say(T("<b>%1:</b> %2. Esc = zrušiť. Pred prvým bodom sa dá pohľad normálne otáčať.").arg(m_shape[d - D_POLYGON]->text(), how));
}

void ShapeClipWindow::endDraw()
{
	for (QToolButton* b : m_shape)
		b->setChecked(false);
	if (m_draw == D_NONE)
		return;
	m_draw = D_NONE;
	m_keys->release();
	if (pendingPick() == kDrawing)
		setPendingPick(0);
	QObject::disconnect(m_closing);
	if (m_view)
		m_view->removeEventFilter(this);
	m_view = nullptr;
	if (m_win)
	{
		m_win->removeFromOwnDB(m_rubber);
		m_win->redraw(true, false);
	}
	m_win = nullptr;
	m_pts.clear();
}

void ShapeClipWindow::key(int k)
{
	if (m_draw == D_NONE)
		return;
	if (k == Qt::Key_Escape)
	{
		endDraw();
		hintIdle();
	}
	else if (k == Qt::Key_Backspace)
	{
		if (!m_pts.empty())
			m_pts.pop_back();
		updateRubber();
	}
	else
		finish();
}

bool ShapeClipWindow::eventFilter(QObject* obj, QEvent* e)
{
	if (m_draw == D_NONE || obj != m_view || m_replay)
		return ccOverlayDialog::eventFilter(obj, e);
	if (pendingPick() != kDrawing)
	{
		// the height clip was asked for in the toolbar meanwhile: the next click is for it
		QTimer::singleShot(0, this, [this]() {
			endDraw();
			hintIdle();
		});
		return false;
	}
	const QEvent::Type t = e->type();
	auto movable = [this]() {
		ccGLCameraParameters c;
		return m_pts.empty() || (camera(c) && !c.perspective); // the drawn points keep their place only in a parallel view
	};
	if (t == QEvent::Wheel)
	{
		if (!movable())
			return true;
		QTimer::singleShot(0, this, [this]() { updateRubber(); });
		return false;
	}
	if (t != QEvent::MouseButtonPress && t != QEvent::MouseButtonDblClick && t != QEvent::MouseButtonRelease && t != QEvent::MouseMove)
		return false;
	auto* m = static_cast<QMouseEvent*>(e);
	const QPoint p = m->pos();
	if (t == QEvent::MouseButtonPress || t == QEvent::MouseButtonDblClick)
	{
		if (m_drag)
			return false;
		m_btn = m->button();
		m_from = p;
		m_twice = t == QEvent::MouseButtonDblClick;
		return true;
	}
	if (t == QEvent::MouseMove)
	{
		m_cursor = p;
		m_hasCursor = true;
		if (m_btn != Qt::NoButton && !m_drag && (p - m_from).manhattanLength() > 5 && movable() && (m_btn != Qt::LeftButton || m_pts.empty()))
		{
			// not a click but a rotation / a shift of the view: CloudCompare gets the press it has not seen
			m_drag = true;
			m_replay = true;
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
			QMouseEvent press(QEvent::MouseButtonPress, QPointF(m_from), m->globalPosition() - QPointF(p - m_from), m_btn, m_btn, m->modifiers());
#else
			QMouseEvent press(QEvent::MouseButtonPress, QPointF(m_from), QPointF(m->globalPos() - (p - m_from)), m_btn, m_btn, m->modifiers());
#endif
			QCoreApplication::sendEvent(obj, &press);
			m_replay = false;
		}
		if (m_drag)
		{
			QTimer::singleShot(0, this, [this]() { updateRubber(); });
			return false;
		}
		updateRubber();
		return true;
	}
	// release
	const Qt::MouseButton b = m_btn;
	m_btn = Qt::NoButton;
	if (m_drag)
	{
		m_drag = false;
		QTimer::singleShot(0, this, [this]() { updateRubber(); });
		return false;
	}
	if (b == Qt::LeftButton)
	{
		const bool twice = m_twice;
		QTimer::singleShot(0, this, [this, p, twice]() { addVertex(p, twice); });
	}
	else if (b == Qt::RightButton)
		QTimer::singleShot(0, this, [this]() { finish(); });
	return true;
}

void ShapeClipWindow::addVertex(const QPoint& p, bool twice)
{
	ccGLCameraParameters c;
	if (m_draw == D_NONE || !camera(c))
		return;
	const QPointF g = m_win->toCenteredGLCoordinates(p.x(), p.y());
	const CCVector3d at(g.x() + c.viewport[2] / 2.0, g.y() + c.viewport[3] / 2.0, 0.5);
	const Outline have = screenVertices();
	const bool same = !have.empty() && std::hypot(have.back()[0] - at.x, have.back()[1] - at.y) < 6 * m_win->getDevicePixelRatio();
	if (same)
	{
		if (twice && m_draw == D_POLYGON)
			finish(); // a double click closes the outline
		return;
	}
	CCVector3d P;
	if (!c.unproject(at, P))
		return;
	m_pts.push_back(P);
	if (m_draw != D_POLYGON && m_pts.size() == 2)
		finish();
	else
		updateRubber();
}

Outline ShapeClipWindow::screenVertices()
{
	Outline out;
	ccGLCameraParameters c;
	if (camera(c))
		for (const CCVector3d& P : m_pts)
		{
			CCVector3d Q;
			c.project(P, Q);
			out.push_back({Q.x, Q.y});
		}
	return out;
}

Outline ShapeClipWindow::screenOutline(bool withCursor)
{
	Outline v = screenVertices();
	ccGLCameraParameters c;
	if (withCursor && m_hasCursor && camera(c))
	{
		const QPointF g = m_win->toCenteredGLCoordinates(int(m_cursor.x()), int(m_cursor.y()));
		v.push_back({g.x() + c.viewport[2] / 2.0, g.y() + c.viewport[3] / 2.0});
	}
	if (m_draw == D_POLYGON || v.size() < 2)
		return v;
	const auto a = v[0], b = v[1];
	if (m_draw == D_RECT)
		return {{a[0], a[1]}, {b[0], a[1]}, {b[0], b[1]}, {a[0], b[1]}};
	Outline ring;
	const double r = std::hypot(b[0] - a[0], b[1] - a[1]);
	for (int k = 0; k < 64; ++k)
	{
		const double t = k * 6.283185307179586 / 64;
		ring.push_back({a[0] + r * std::cos(t), a[1] + r * std::sin(t)});
	}
	return ring;
}

void ShapeClipWindow::updateRubber()
{
	ccGLCameraParameters c;
	if (m_draw == D_NONE || !camera(c))
		return;
	const Outline o = m_pts.empty() ? Outline() : screenOutline(true);
	m_rubber->clear();
	m_rubberPts->clear();
	const unsigned n = unsigned(o.size());
	if (n >= 2 && m_rubberPts->reserve(n) && m_rubber->reserve(n))
	{
		for (const auto& p : o)
			m_rubberPts->addPoint(CCVector3(PointCoordinateType(p[0] - c.viewport[2] / 2.0), PointCoordinateType(p[1] - c.viewport[3] / 2.0), 0));
		m_rubber->addPointIndex(0, n);
		m_rubber->setClosed(n > 2);
	}
	m_rubberPts->invalidateBoundingBox();
	m_win->redraw(true, false);
}

void ShapeClipWindow::finish()
{
	if (m_draw == D_NONE)
		return;
	const Outline o = screenOutline(false);
	ccGLCameraParameters c;
	if (o.size() < 3 || slamkit::polygonArea(o) < 9 || !camera(c))
	{
		if (m_draw == D_POLYGON)
			say(T("<font color='#c06000'>Obrys potrebuje aspoň 3 body.</font> Klikaj ďalej, pravý klik ho uzavrie, Esc = zrušiť."));
		return;
	}
	// the outline in normalised screen coordinates and the way from a (global) point to them
	const ccGLMatrixd MVP = c.projectionMat * c.modelViewMat;
	const double* M = MVP.data(); // by columns
	ClipPrism local;
	for (size_t r = 0; r < 3; ++r)
		for (size_t k = 0; k < 4; ++k)
			local.m[4 * r + k] = M[4 * k + (r == 2 ? 3 : r)];
	for (const auto& p : o)
		local.poly.push_back({2 * (p[0] - c.viewport[0]) / c.viewport[2] - 1, 2 * (p[1] - c.viewport[1]) / c.viewport[3] - 1});
	const ccPointCloud* ref = reference();
	endDraw();
	if (!ref)
		return;
	// local = (global + shift) * scale
	const double scale = ref->getGlobalScale();
	const CCVector3d s = ref->getGlobalShift() * scale;
	const double shift[3] = {s.x, s.y, s.z};
	if (!add({{QString(), local.forLocal(scale, shift)}}, true))
		say(T("<font color='#c06000'>V obryse nie sú žiadne body, orez sa nepridal.</font>"));
	else
		sayAdded(T("Platí vo všetkých nástrojoch, kým ho v zozname nevypneš. Ďalší obrys oreže to, čo je teraz vidno."));
}
} // namespace

// ------------------------------------------------------------------ toolbar button

void installShapeClip(ccMainAppInterface* app, QToolBar* tb)
{
	auto* window = new QPointer<ShapeClipWindow>;
	QObject::connect(tb, &QObject::destroyed, [window]() { delete window; });
	auto* act = new QAction(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/shapeclip.png")), T("Orez útvarom"), tb);
	act->setObjectName(QString::fromLatin1(kShapeAction));
	act->setToolTip(T("Dočasne oreže mračno polygónom, kruhom alebo vybranou čiarou (napr. len jeden stĺp alebo dom).\n"
	                  "Šípka: zoznam orezov, každý sa dá zapnúť a vypnúť."));
	auto* b = new QToolButton;
	b->setDefaultAction(act);
	b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
	b->setPopupMode(QToolButton::MenuButtonPopup);
	b->setFocusPolicy(Qt::NoFocus);
	auto* menu = new QMenu(b);
	b->setMenu(menu);
	tb->addWidget(b);

	auto label = [act]() {
		const Shapes s = shapes();
		int on = 0;
		for (const ShapeClip& c : s.clips)
			on += s.on && c.on;
		const QString t = on ? T("Orez útvarom (%1)").arg(on) : T("Orez útvarom");
		if (act->text() != t)
			act->setText(t);
	};
	auto changed = [label, window]() {
		label();
		if (*window && (*window)->isVisible())
			(*window)->refreshList();
	};
	auto open = [app, window, label]() {
		if (!*window)
		{
			*window = new ShapeClipWindow(app);
			(*window)->onChanged = label;
		}
		(*window)->open();
	};
	QObject::connect(act, &QAction::triggered, tb, open);
	QObject::connect(menu, &QMenu::aboutToShow, menu, [menu, app, changed, open]() {
		menu->clear();
		const Shapes s = shapes();
		for (const ShapeClip& c : s.clips)
		{
			QAction* a = menu->addAction(QString("%1   [%2]").arg(QString(c.name).replace('&', "&&"), modeName(c.mask)));
			a->setCheckable(true);
			a->setChecked(c.on);
			QObject::connect(a, &QAction::triggered, menu, [app, id = c.id, changed](bool on) {
				Shapes q = shapes();
				q.on = true;
				for (ShapeClip& k : q.clips)
					if (k.id == id)
						k.on = on;
				setShapes(app, q);
				changed();
			});
		}
		if (!s.clips.empty())
		{
			menu->addSeparator();
			QAction* w = menu->addAction(T("Celé mračno (orezy na chvíľu vypnúť)"));
			w->setCheckable(true);
			w->setChecked(!s.on);
			QObject::connect(w, &QAction::triggered, menu, [app, changed](bool whole) {
				Shapes q = shapes();
				q.on = !whole;
				setShapes(app, q);
				changed();
			});
		}
		QAction* n = menu->addAction(T("Nový orez a zoznam…"));
		QObject::connect(n, &QAction::triggered, menu, open);
	});
}
} // namespace slamclip
