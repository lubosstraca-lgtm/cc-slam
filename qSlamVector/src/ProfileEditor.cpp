#include "ProfileEditor.h"

#include "ProfilePresets.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardItemModel>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace
{
const char* kLib = "qSlamVector/vecProfiles";

QColor groupColor(int g)
{
	static const QColor c[] = {QColor(30, 90, 200), QColor(220, 110, 20), QColor(150, 60, 190), QColor(20, 150, 120), QColor(200, 40, 90), QColor(120, 120, 20)};
	return g <= 0 ? c[0] : c[1 + (g - 1) % 5];
}
} // namespace

// =====================================================================================
// canvas

class ProfileCanvas : public QWidget
{
public:
	edgecore::VecProfile* p = nullptr;
	const std::vector<edgecore::SectionPt>* section = nullptr;
	std::vector<std::array<double, 2>> fitted; //!< test fit overlay
	int selected = -1;
	bool draw = false;
	std::function<void()> onChanged;
	std::function<void(int)> onSelect;

	explicit ProfileCanvas(QWidget* parent = nullptr)
	    : QWidget(parent)
	{
		setMinimumSize(420, 360);
		setFocusPolicy(Qt::StrongFocus);
		setMouseTracking(true);
	}

	void fit()
	{
		double x0 = -0.3, x1 = 0.3, y0 = -0.1, y1 = 0.3;
		if (p && !p->v.empty())
		{
			x0 = y0 = 1e300, x1 = y1 = -1e300;
			for (const auto& q : p->v)
				x0 = std::min(x0, q.x), x1 = std::max(x1, q.x), y0 = std::min(y0, q.y), y1 = std::max(y1, q.y);
		}
		const double w = std::max(0.1, x1 - x0), h = std::max(0.1, y1 - y0);
		m_scale = std::min(width() / (w * 1.5), height() / (h * 1.5));
		m_centre = QPointF(0.5 * (x0 + x1), 0.5 * (y0 + y1));
		update();
	}

protected:
	QPointF toScreen(double x, double y) const { return QPointF(width() / 2.0 + (x - m_centre.x()) * m_scale, height() / 2.0 - (y - m_centre.y()) * m_scale); }
	QPointF toWorld(const QPointF& s) const { return QPointF(m_centre.x() + (s.x() - width() / 2.0) / m_scale, m_centre.y() - (s.y() - height() / 2.0) / m_scale); }

	//! the vertices joined in order, but where the profile has a gap (two rails)
	QPainterPath outline(const std::vector<std::array<double, 2>>& V) const
	{
		QPainterPath path;
		for (size_t k = 0; k < V.size(); ++k)
		{
			const QPointF q = toScreen(V[k][0], V[k][1]);
			if (k == 0 || (p && k <= p->v.size() && p->v[k - 1].gap))
				path.moveTo(q);
			else
				path.lineTo(q);
		}
		if (p && p->closed && !V.empty())
			path.lineTo(toScreen(V[0][0], V[0][1]));
		return path;
	}

	int vertexAt(const QPointF& s) const
	{
		if (!p)
			return -1;
		int best = -1;
		double bd = 9;
		for (size_t k = 0; k < p->v.size(); ++k)
		{
			const QPointF q = toScreen(p->v[k].x, p->v[k].y);
			const double d = std::hypot(q.x() - s.x(), q.y() - s.y());
			if (d < bd)
				bd = d, best = int(k);
		}
		return best;
	}

	void paintEvent(QPaintEvent*) override
	{
		QPainter g(this);
		g.setRenderHint(QPainter::Antialiasing);
		g.fillRect(rect(), Qt::white);
		// grid: 1 / 5 / 10 cm ... chosen for ~25 px
		double step = 0.01;
		for (double s : {0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0})
			if (s * m_scale >= 25)
			{
				step = s;
				break;
			}
		const QPointF w0 = toWorld(QPointF(0, height())), w1 = toWorld(QPointF(width(), 0));
		g.setFont(QFont(font().family(), 8));
		for (double x = std::floor(w0.x() / step) * step; x <= w1.x(); x += step)
		{
			const bool major = std::fabs(std::remainder(x, step * 5)) < step * 0.01;
			g.setPen(QPen(major ? QColor(200, 200, 200) : QColor(235, 235, 235)));
			g.drawLine(toScreen(x, w0.y()), toScreen(x, w1.y()));
			if (major)
			{
				g.setPen(QColor(140, 140, 140));
				g.drawText(toScreen(x, w0.y()) + QPointF(2, -3), QString::number(x * 100, 'f', 0));
			}
		}
		for (double y = std::floor(w0.y() / step) * step; y <= w1.y(); y += step)
		{
			const bool major = std::fabs(std::remainder(y, step * 5)) < step * 0.01;
			g.setPen(QPen(major ? QColor(200, 200, 200) : QColor(235, 235, 235)));
			g.drawLine(toScreen(w0.x(), y), toScreen(w1.x(), y));
			if (major)
			{
				g.setPen(QColor(140, 140, 140));
				g.drawText(toScreen(w0.x(), y) + QPointF(3, -2), QString::number(y * 100, 'f', 0));
			}
		}
		// origin = followed point of the line
		g.setPen(QPen(QColor(220, 0, 0), 1));
		const QPointF o = toScreen(0, 0);
		g.drawLine(o + QPointF(-12, 0), o + QPointF(12, 0));
		g.drawLine(o + QPointF(0, -12), o + QPointF(0, 12));
		// section of the cloud
		if (section)
		{
			g.setPen(Qt::NoPen);
			g.setBrush(QColor(120, 120, 120));
			for (const auto& q : *section)
				g.drawEllipse(toScreen(q.a, q.b), 1.3, 1.3);
		}
		// test fit
		if (fitted.size() >= 2)
		{
			const QPainterPath path = outline(fitted);
			g.setBrush(Qt::NoBrush);
			g.setPen(QPen(QColor(0, 170, 60), 2, Qt::DashLine));
			g.drawPath(path);
		}
		if (!p || p->v.empty())
		{
			g.setPen(QColor(120, 120, 120));
			g.drawText(rect().adjusted(10, 10, -10, -10), Qt::AlignTop | Qt::AlignLeft,
			           QString::fromUtf8("Zapni „Kresliť“ a klikaj body profilu (počiatok = červený krížik = sledovaný bod línie),\n"
			                             "alebo zadaj body do tabuľky, alebo importuj DXF."));
			return;
		}
		// profile
		std::vector<std::array<double, 2>> own;
		for (const auto& q : p->v)
			own.push_back({q.x, q.y});
		const QPainterPath path = outline(own);
		g.setBrush(Qt::NoBrush);
		g.setPen(QPen(QColor(30, 90, 200), 2));
		g.drawPath(path);
		for (size_t k = 0; k < p->v.size(); ++k)
		{
			const auto& q = p->v[k];
			const QPointF s = toScreen(q.x, q.y);
			const QColor c = groupColor(q.group);
			// variable range of a group: a box of where the vertex may go
			if (q.group > 0 && size_t(q.group) <= p->groups.size())
			{
				const auto& G = p->groups[size_t(q.group - 1)];
				const QPointF a = toScreen(q.x + G.dxMin, q.y + G.dyMax), b = toScreen(q.x + G.dxMax, q.y + G.dyMin);
				g.setPen(QPen(c, 1, Qt::DotLine));
				g.setBrush(QColor(c.red(), c.green(), c.blue(), 25));
				g.drawRect(QRectF(a, b).normalized().adjusted(-1, -1, 1, 1));
			}
			g.setPen(QPen(int(k) == selected ? Qt::black : c, int(k) == selected ? 2 : 1));
			g.setBrush(q.follow ? QColor(255, 150, 0) : Qt::white);
			if (q.follow)
				g.drawEllipse(s, 6, 6);
			else
				g.drawRect(QRectF(s.x() - 4, s.y() - 4, 8, 8));
			g.setPen(QColor(60, 60, 60));
			g.drawText(s + QPointF(7, -6), QString::number(k + 1));
		}
		if (draw)
		{
			g.setPen(QColor(200, 90, 0));
			g.drawText(QPointF(8, height() - 8), QString::fromUtf8("Kreslenie: klik = nový bod na koniec, Shift = prichytiť na bod rezu"));
		}
	}

	void wheelEvent(QWheelEvent* e) override
	{
		const QPointF pos = e->position();
		const QPointF before = toWorld(pos);
		m_scale *= std::pow(1.0015, e->angleDelta().y());
		m_scale = std::max(20.0, std::min(20000.0, m_scale));
		const QPointF after = toWorld(pos);
		m_centre += before - after;
		update();
	}

	void mousePressEvent(QMouseEvent* e) override
	{
		m_press = e->pos();
		m_pressCentre = m_centre;
		m_button = e->button();
		m_drag = -1;
		if (e->button() != Qt::LeftButton || !p)
			return;
		const int k = vertexAt(e->pos());
		if (k >= 0)
		{
			selected = m_drag = k;
			if (onSelect)
				onSelect(k);
			update();
			return;
		}
		if (draw)
		{
			QPointF w = toWorld(e->pos());
			if ((e->modifiers() & Qt::ShiftModifier) && section && !section->empty())
			{
				double bd = 1e300;
				for (const auto& q : *section)
				{
					const double d = std::hypot(q.a - w.x(), q.b - w.y());
					if (d < bd)
						bd = d, w = QPointF(q.a, q.b);
				}
			}
			else
				w = QPointF(std::round(w.x() * 200) / 200, std::round(w.y() * 200) / 200); // 5 mm
			edgecore::VecVertex v;
			v.x = w.x(), v.y = w.y();
			p->v.push_back(v);
			selected = int(p->v.size()) - 1;
			if (onChanged)
				onChanged();
			if (onSelect)
				onSelect(selected);
			update();
		}
	}

	void mouseMoveEvent(QMouseEvent* e) override
	{
		if (m_button == Qt::LeftButton && m_drag >= 0 && p && size_t(m_drag) < p->v.size())
		{
			const QPointF w = toWorld(e->pos());
			p->v[size_t(m_drag)].x = std::round(w.x() * 1000) / 1000;
			p->v[size_t(m_drag)].y = std::round(w.y() * 1000) / 1000;
			if (onChanged)
				onChanged();
			update();
		}
		else if (m_button == Qt::RightButton || m_button == Qt::MiddleButton || (m_button == Qt::LeftButton && m_drag < 0 && !draw))
		{
			const QPointF d = QPointF(e->pos() - m_press) / m_scale;
			m_centre = m_pressCentre + QPointF(-d.x(), d.y());
			update();
		}
	}

	void mouseReleaseEvent(QMouseEvent*) override
	{
		m_button = Qt::NoButton;
		m_drag = -1;
	}

	void keyPressEvent(QKeyEvent* e) override
	{
		if ((e->key() == Qt::Key_Delete || e->key() == Qt::Key_Backspace) && p && selected >= 0 && size_t(selected) < p->v.size())
		{
			p->v.erase(p->v.begin() + selected);
			selected = std::min(selected, int(p->v.size()) - 1);
			if (onChanged)
				onChanged();
			update();
			return;
		}
		QWidget::keyPressEvent(e);
	}

private:
	double m_scale = 800;
	QPointF m_centre;
	QPoint m_press;
	QPointF m_pressCentre;
	Qt::MouseButton m_button = Qt::NoButton;
	int m_drag = -1;
};

// =====================================================================================
// library

QStringList ProfileEditor::libraryNames()
{
	QSettings st;
	st.beginGroup(kLib);
	QStringList n = st.childKeys();
	n.sort(Qt::CaseInsensitive);
	return n;
}

bool ProfileEditor::libraryLoad(const QString& name, edgecore::VecProfile& p)
{
	QSettings st;
	st.beginGroup(kLib);
	const QString t = st.value(name).toString();
	if (t.isEmpty() || !edgecore::vecProfileFromText(t.toStdString(), p))
		return false;
	p.name = name.toStdString();
	return true;
}

void ProfileEditor::librarySave(const QString& name, const edgecore::VecProfile& p)
{
	QSettings st;
	st.beginGroup(kLib);
	st.setValue(name, QString::fromStdString(edgecore::vecProfileToText(p)));
}

void ProfileEditor::libraryRemove(const QString& name)
{
	QSettings st;
	st.beginGroup(kLib);
	st.remove(name);
}

// =====================================================================================
// list with pictures

QPixmap ProfileEditor::picture(const edgecore::VecProfile& P, const QSize& size, const QColor& color)
{
	const qreal dpr = 2; // sharp also on a scaled display
	QPixmap pm(size * int(dpr));
	pm.setDevicePixelRatio(dpr);
	pm.fill(Qt::transparent);
	if (P.v.size() < 2)
		return pm;
	double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
	for (const auto& q : P.v)
		x0 = std::min(x0, q.x), x1 = std::max(x1, q.x), y0 = std::min(y0, q.y), y1 = std::max(y1, q.y);
	QPainter g(&pm);
	g.setRenderHint(QPainter::Antialiasing);
	const double m = 3, w = size.width() - 2 * m, h = size.height() - 2 * m;
	const double sc = std::min(w / std::max(0.05, x1 - x0), h / std::max(0.05, y1 - y0));
	std::vector<QPointF> at;
	for (const auto& q : P.v)
		at.push_back(QPointF(m + w / 2 + (q.x - 0.5 * (x0 + x1)) * sc, m + h / 2 - (q.y - 0.5 * (y0 + y1)) * sc));
	// small parts far apart (two rails) would be dots: each of them drawn larger, where it is
	for (size_t a = 0, b = 0; a < P.v.size(); a = b)
	{
		for (b = a + 1; b < P.v.size() && !P.v[b - 1].gap; ++b)
			;
		QRectF r(at[a], QSizeF(0, 0));
		for (size_t k = a; k < b; ++k)
			r = r.united(QRectF(at[k], QSizeF(0.01, 0.01)));
		const double f = b - a > 1 ? std::max(1.0, 11.0 / std::max(r.width(), r.height())) : 1.0;
		if (b - a == P.v.size())
			break;
		QPointF c = r.center();
		const QPointF to(std::clamp(c.x(), m + f * r.width() / 2, m + w - f * r.width() / 2), m + h / 2);
		for (size_t k = a; k < b; ++k)
			at[k] = to + f * (at[k] - c);
	}
	QPainterPath path;
	for (size_t k = 0; k < P.v.size(); ++k)
		if (k == 0 || P.v[k - 1].gap)
			path.moveTo(at[k]);
		else
			path.lineTo(at[k]);
	if (P.closed)
		path.lineTo(at[0]);
	g.setPen(QPen(color, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
	g.drawPath(path);
	// what becomes a line
	g.setPen(Qt::NoPen);
	g.setBrush(QColor(255, 140, 0));
	for (const size_t k : P.followed())
		g.drawEllipse(at[k], 1.8, 1.8);
	return pm;
}

void ProfileEditor::fillList(QComboBox* box, bool ready)
{
	box->setIconSize(QSize(44, 26));
	const QColor ink = box->palette().color(QPalette::Text);
	auto heading = [box](const QString& text) {
		box->addItem(text);
		if (auto* M = qobject_cast<QStandardItemModel*>(box->model()))
			if (QStandardItem* it = M->item(box->count() - 1))
			{
				it->setFlags(Qt::NoItemFlags);
				QFont f = box->font();
				f.setBold(true);
				it->setFont(f);
			}
	};
	const QStringList own = libraryNames();
	if (!own.isEmpty() && ready)
		heading(QString::fromUtf8("Moje profily"));
	for (const QString& n : own)
	{
		edgecore::VecProfile p;
		libraryLoad(n, p);
		box->addItem(QIcon(picture(p, box->iconSize(), ink)), n, "own:" + n);
	}
	if (!ready)
		return;
	std::string group;
	for (const auto& q : edgecore::profilePresets())
	{
		if (q.group != group)
			heading(QString::fromStdString(q.group));
		group = q.group;
		box->addItem(QIcon(picture(q.P, box->iconSize(), ink)), QString::fromStdString(q.name), "preset:" + QString::fromStdString(q.id));
		box->setItemData(box->count() - 1, QString::fromStdString(q.note), Qt::ToolTipRole);
	}
}

bool ProfileEditor::loadKey(const QString& key, edgecore::VecProfile& p)
{
	if (key.startsWith("own:"))
		return libraryLoad(key.mid(4), p);
	const edgecore::ProfilePreset* q = key.startsWith("preset:") ? edgecore::findPreset(key.mid(7).toStdString()) : nullptr;
	if (q)
		p = q->P;
	return q != nullptr;
}

// =====================================================================================
// dialog

ProfileEditor::ProfileEditor(QWidget* parent, bool templates)
    : QDialog(parent)
    , m_templates(templates)
{
	setWindowTitle(QString::fromUtf8("Editor profilu"));
	auto* split = new QSplitter;
	m_canvas = new ProfileCanvas;
	m_canvas->p = &m_p;
	m_canvas->section = &m_section;
	split->addWidget(m_canvas);

	auto* side = new QWidget;
	auto* sv = new QVBoxLayout(side);
	sv->setContentsMargins(0, 0, 0, 0);

	// ---- library
	auto* libBox = new QGroupBox(QString::fromUtf8("Knižnica profilov"));
	auto* lv = new QHBoxLayout(libBox);
	m_lib = new QComboBox;
	fillLibrary();
	if (m_templates)
		m_lib->setToolTip(QString::fromUtf8("Hotový prvok sa dá vziať ako základ: uprav ho a ulož pod vlastným názvom."));
	auto* bSave = new QPushButton(QString::fromUtf8("Uložiť"));
	auto* bSaveAs = new QPushButton(QString::fromUtf8("Uložiť ako…"));
	auto* bDel = new QToolButton;
	bDel->setText(QString::fromUtf8("✕"));
	bDel->setToolTip(QString::fromUtf8("Zmazať profil z knižnice"));
	lv->addWidget(m_lib, 1);
	lv->addWidget(bSave);
	lv->addWidget(bSaveAs);
	lv->addWidget(bDel);
	sv->addWidget(libBox);
	connect(m_lib, QOverload<int>::of(&QComboBox::activated), this, [this](int k) {
		edgecore::VecProfile p;
		if (k > 0 && loadKey(m_lib->itemData(k).toString(), p))
			setProfile(p);
		else if (k == 0)
			setProfile(edgecore::VecProfile{});
	});
	auto saveAs = [this]() {
		bool ok = false;
		const QString n = QInputDialog::getText(this, QString::fromUtf8("Uložiť profil"), QString::fromUtf8("Názov profilu:"), QLineEdit::Normal,
		                                        !currentName().isEmpty()                                     ? currentName()
		                                        : m_lib->currentData().toString().startsWith("preset:") ? m_lib->currentText() + QString::fromUtf8(" – môj")
		                                                                                                : QString::fromUtf8("Obrubník"),
		                                        &ok)
		                      .trimmed();
		if (!ok || n.isEmpty())
			return;
		m_p.name = n.toStdString();
		librarySave(n, m_p);
		fillLibrary();
		selectName(n);
	};
	connect(bSaveAs, &QPushButton::clicked, this, saveAs);
	connect(bSave, &QPushButton::clicked, this, [this, saveAs]() {
		if (currentName().isEmpty())
			saveAs();
		else
			librarySave(currentName(), m_p);
	});
	connect(bDel, &QToolButton::clicked, this, [this]() {
		const QString n = currentName();
		if (n.isEmpty() || QMessageBox::question(this, QString::fromUtf8("Zmazať profil"), QString::fromUtf8("Zmazať „%1“ z knižnice?").arg(n)) != QMessageBox::Yes)
			return;
		libraryRemove(n);
		m_lib->removeItem(m_lib->currentIndex());
		m_lib->setCurrentIndex(0);
	});

	// ---- vertices
	auto* vBox = new QGroupBox(QString::fromUtf8("Body profilu (x naprieč, y hore, m; [0, 0] = sledovaný bod)"));
	auto* vv = new QVBoxLayout(vBox);
	m_table = new QTableWidget(0, 4);
	m_table->setHorizontalHeaderLabels({"x", "y", QString::fromUtf8("Sledovať"), QString::fromUtf8("Skupina")});
	m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
	m_table->setMinimumHeight(170);
	m_table->setToolTip(QString::fromUtf8("Sledovať = z bodu vznikne 3D línia (päta, hrana, vrch…).\n"
	                                      "Skupina 0 = pevný tvar; body jednej skupiny sa môžu spolu posúvať v jej rozsahu (tabuľka nižšie)."));
	vv->addWidget(m_table);
	auto* vb = new QHBoxLayout;
	auto* bDraw = new QPushButton(QString::fromUtf8("Kresliť"));
	bDraw->setCheckable(true);
	bDraw->setToolTip(QString::fromUtf8("Klik do obrázka pridá bod na koniec (Shift = na bod rezu). Body sa dajú ťahať, Delete = zmazať vybraný."));
	auto* bAdd = new QPushButton(QString::fromUtf8("+ bod"));
	auto* bRem = new QPushButton(QString::fromUtf8("− bod"));
	m_closed = new QCheckBox(QString::fromUtf8("Uzavretý"));
	vb->addWidget(bDraw);
	vb->addWidget(bAdd);
	vb->addWidget(bRem);
	vb->addWidget(m_closed);
	vb->addStretch();
	vv->addLayout(vb);
	sv->addWidget(vBox);
	connect(bDraw, &QPushButton::toggled, this, [this](bool on) {
		m_canvas->draw = on;
		m_canvas->update();
	});
	connect(bAdd, &QPushButton::clicked, this, [this]() {
		edgecore::VecVertex v;
		if (!m_p.v.empty())
			v = m_p.v.back(), v.x += 0.05, v.follow = false, v.gap = false, v.name.clear();
		m_p.v.push_back(v);
		changed(false);
	});
	connect(bRem, &QPushButton::clicked, this, [this]() {
		const int r = m_table->currentRow();
		if (r >= 0 && size_t(r) < m_p.v.size())
			m_p.v.erase(m_p.v.begin() + r), changed(false);
	});
	connect(m_closed, &QCheckBox::toggled, this, [this](bool on) {
		m_p.closed = on;
		m_canvas->update();
	});
	connect(m_table, &QTableWidget::itemChanged, this, [this](QTableWidgetItem*) {
		if (!m_sync)
			fromTable();
	});
	connect(m_table, &QTableWidget::currentCellChanged, this, [this](int r, int, int, int) {
		m_canvas->selected = r;
		m_canvas->update();
	});

	// ---- groups (variable dimensions)
	auto* gBox = new QGroupBox(QString::fromUtf8("Premenlivé rozmery (skupiny bodov)"));
	auto* gv = new QVBoxLayout(gBox);
	m_groups = new QTableWidget(0, 5);
	m_groups->setHorizontalHeaderLabels({QString::fromUtf8("Názov"), QString::fromUtf8("dx od"), QString::fromUtf8("dx do"), QString::fromUtf8("dy od"), QString::fromUtf8("dy do")});
	m_groups->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
	m_groups->setMaximumHeight(110);
	m_groups->setToolTip(QString::fromUtf8("Skupina k (riadok k) – body so skupinou k sa smú spolu posunúť o dx, dy v týchto medziach (m).\n"
	                                       "Obrubník: vrchné body skupina 1, dy od −0,13 do +0,05 → výška sa mení (vjazdy), šírka nie.\n"
	                                       "Jersey s nábehom: body nábehu v skupine s rozsahom dy."));
	gv->addWidget(m_groups);
	auto* gb = new QHBoxLayout;
	auto* bgAdd = new QPushButton(QString::fromUtf8("+ skupina"));
	auto* bgRem = new QPushButton(QString::fromUtf8("− skupina"));
	gb->addWidget(bgAdd);
	gb->addWidget(bgRem);
	gb->addStretch();
	gv->addLayout(gb);
	sv->addWidget(gBox);
	connect(bgAdd, &QPushButton::clicked, this, [this]() {
		edgecore::VecGroup g;
		g.dyMin = -0.05, g.dyMax = 0.05;
		g.name = QString::fromUtf8("výška").toStdString();
		m_p.groups.push_back(g);
		changed(false);
	});
	connect(bgRem, &QPushButton::clicked, this, [this]() {
		const int r = m_groups->currentRow();
		if (r < 0 || size_t(r) >= m_p.groups.size())
			return;
		m_p.groups.erase(m_p.groups.begin() + r);
		if (m_p.cutGroup == r + 1)
			m_p.cutGroup = 0;
		else if (m_p.cutGroup > r + 1)
			--m_p.cutGroup;
		for (auto& v : m_p.v)
			v.group = v.group == r + 1 ? 0 : (v.group > r + 1 ? v.group - 1 : v.group);
		changed(false);
	});
	connect(m_groups, &QTableWidget::itemChanged, this, [this](QTableWidgetItem*) {
		if (!m_sync)
			groupsFromTable();
	});

	// ---- transforms
	auto* tBox = new QGroupBox(QString::fromUtf8("Úpravy celého profilu"));
	auto* tg = new QFormLayout(tBox);
	auto* dx = new QDoubleSpinBox;
	auto* dy = new QDoubleSpinBox;
	for (QDoubleSpinBox* s : {dx, dy})
		s->setRange(-5, 5), s->setDecimals(3), s->setSingleStep(0.01), s->setSuffix(" m");
	auto* ang = new QDoubleSpinBox;
	ang->setRange(-180, 180), ang->setDecimals(1), ang->setSuffix(QString::fromUtf8(" °"));
	auto* scale = new QDoubleSpinBox;
	scale->setRange(1, 10000), scale->setDecimals(1), scale->setValue(100), scale->setSuffix(" %");
	auto* moveRow = new QHBoxLayout;
	moveRow->addWidget(dx), moveRow->addWidget(dy);
	auto* bMove = new QPushButton(QString::fromUtf8("Posunúť"));
	moveRow->addWidget(bMove);
	tg->addRow(QString::fromUtf8("Posun x, y:"), moveRow);
	auto* rotRow = new QHBoxLayout;
	rotRow->addWidget(ang);
	auto* bRot = new QPushButton(QString::fromUtf8("Otočiť okolo počiatku"));
	rotRow->addWidget(bRot);
	tg->addRow(QString::fromUtf8("Uhol:"), rotRow);
	auto* scRow = new QHBoxLayout;
	scRow->addWidget(scale);
	auto* bScale = new QPushButton(QString::fromUtf8("Zmeniť mierku"));
	scRow->addWidget(bScale);
	tg->addRow(QString::fromUtf8("Mierka:"), scRow);
	auto* misc = new QHBoxLayout;
	auto* bMirror = new QPushButton(QString::fromUtf8("Zrkadliť ↔"));
	auto* bOrigin = new QPushButton(QString::fromUtf8("Počiatok do vybraného bodu"));
	misc->addWidget(bMirror), misc->addWidget(bOrigin);
	tg->addRow(misc);
	sv->addWidget(tBox);
	connect(bMove, &QPushButton::clicked, this, [this, dx, dy]() {
		for (auto& v : m_p.v)
			v.x += dx->value(), v.y += dy->value();
		for (auto& e : m_p.empty)
			e[0] += dx->value(), e[1] += dx->value(), e[2] += dy->value(), e[3] += dy->value();
		changed(false);
	});
	connect(bRot, &QPushButton::clicked, this, [this, ang]() {
		const double a = ang->value() * 3.14159265358979323846 / 180.0, c = std::cos(a), s = std::sin(a);
		for (auto& v : m_p.v)
		{
			const double x = c * v.x - s * v.y, y = s * v.x + c * v.y;
			v.x = x, v.y = y;
		}
		if (std::fabs(a) > 1e-6)
			m_p.empty.clear(); // (upright rectangles)
		changed(false);
	});
	connect(bScale, &QPushButton::clicked, this, [this, scale]() {
		const double f = scale->value() / 100.0;
		for (auto& v : m_p.v)
			v.x *= f, v.y *= f;
		for (auto& e : m_p.empty)
			for (double& q : e)
				q *= f;
		changed(false);
	});
	connect(bMirror, &QPushButton::clicked, this, [this]() {
		m_p = m_p.mirrored();
		changed(false);
	});
	connect(bOrigin, &QPushButton::clicked, this, [this]() {
		const int r = m_canvas->selected;
		if (r < 0 || size_t(r) >= m_p.v.size())
			return;
		const double ox = m_p.v[size_t(r)].x, oy = m_p.v[size_t(r)].y;
		for (auto& v : m_p.v)
			v.x -= ox, v.y -= oy;
		for (auto& e : m_p.empty)
			e[0] -= ox, e[1] -= ox, e[2] -= oy, e[3] -= oy;
		changed(false);
	});

	// ---- import / section / fit
	auto* io = new QHBoxLayout;
	auto* bDxf = new QPushButton(QString::fromUtf8("Import DXF…"));
	bDxf->setToolTip(QString::fromUtf8("Prvá polylínia (LWPOLYLINE / POLYLINE / reťaz LINE) výkresu: x DXF = naprieč, y DXF = hore.\n"
	                                   "Počiatok sa dá do najnižšieho bodu (zmeníš ho tlačidlom vyššie); mm sa rozpoznajú."));
	auto* bSec = new QPushButton(QString::fromUtf8("Zachytiť rez z mračna"));
	bSec->setToolTip(QString::fromUtf8("Na pozadie sa vloží priečny rez mračna pri posledných 2 klikoch sledovania (najprv klikni 2 body na prvku)"));
	auto* bFit = new QPushButton(QString::fromUtf8("Napasovať na rez"));
	bFit->setToolTip(QString::fromUtf8("Skúšobné napasovanie profilu na zachytený rez (zelená prerušovaná): posun + premenlivé rozmery"));
	io->addWidget(bDxf), io->addWidget(bSec), io->addWidget(bFit);
	sv->addLayout(io);
	connect(bDxf, &QPushButton::clicked, this, &ProfileEditor::importDxf);
	connect(bSec, &QPushButton::clicked, this, [this]() {
		if (!captureSection)
			return;
		QString info;
		m_section = captureSection(info);
		m_canvas->fitted.clear();
		m_info->setText(info);
		m_canvas->update();
	});
	connect(bFit, &QPushButton::clicked, this, &ProfileEditor::testFit);
	m_info = new QLabel;
	m_info->setWordWrap(true);
	sv->addWidget(m_info);
	sv->addStretch();
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	bb->button(QDialogButtonBox::Ok)->setText(QString::fromUtf8("Použiť"));
	connect(bb, &QDialogButtonBox::accepted, this, [this]() {
		if (m_p.v.size() < 2)
		{
			QMessageBox::warning(this, windowTitle(), QString::fromUtf8("Profil potrebuje aspoň 2 body."));
			return;
		}
		accept();
	});
	connect(bb, &QDialogButtonBox::rejected, this, &QDialog::reject);
	sv->addWidget(bb);
	split->addWidget(side);
	split->setStretchFactor(0, 3);
	split->setStretchFactor(1, 2);
	auto* top = new QVBoxLayout(this);
	top->addWidget(split);
	resize(1100, 700);

	m_canvas->onChanged = [this]() { changed(true); };
	m_canvas->onSelect = [this](int k) {
		m_sync = true;
		m_table->setCurrentCell(k, 0);
		m_sync = false;
	};
	toTable();
	groupsToTable();
}

QString ProfileEditor::currentName() const
{
	const QString key = m_lib->currentData().toString();
	return key.startsWith("own:") ? key.mid(4) : QString(); // (a ready-made one is only a template)
}

void ProfileEditor::fillLibrary()
{
	m_lib->clear();
	m_lib->addItem(QString::fromUtf8("(nový)"));
	fillList(m_lib, m_templates);
}

void ProfileEditor::selectName(const QString& name)
{
	m_lib->setCurrentIndex(std::max(0, m_lib->findData("own:" + name)));
}

void ProfileEditor::selectPreset(const QString& id)
{
	m_lib->setCurrentIndex(std::max(0, m_lib->findData("preset:" + id)));
}

void ProfileEditor::setProfile(const edgecore::VecProfile& p)
{
	m_p = p;
	m_closed->setChecked(p.closed);
	m_canvas->fitted.clear();
	toTable();
	groupsToTable();
	m_canvas->fit();
}

void ProfileEditor::changed(bool fromCanvas)
{
	Q_UNUSED(fromCanvas);
	m_canvas->fitted.clear();
	toTable();
	groupsToTable();
	m_canvas->update();
}

void ProfileEditor::toTable()
{
	m_sync = true;
	m_table->setRowCount(int(m_p.v.size()));
	for (int r = 0; r < int(m_p.v.size()); ++r)
	{
		const auto& v = m_p.v[size_t(r)];
		m_table->setItem(r, 0, new QTableWidgetItem(QString::number(v.x, 'f', 3)));
		m_table->setItem(r, 1, new QTableWidgetItem(QString::number(v.y, 'f', 3)));
		auto* f = new QTableWidgetItem;
		f->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled | Qt::ItemIsSelectable);
		f->setCheckState(v.follow ? Qt::Checked : Qt::Unchecked);
		m_table->setItem(r, 2, f);
		m_table->setItem(r, 3, new QTableWidgetItem(QString::number(v.group)));
		m_table->item(r, 3)->setForeground(groupColor(v.group));
	}
	m_sync = false;
}

void ProfileEditor::fromTable()
{
	for (int r = 0; r < m_table->rowCount() && size_t(r) < m_p.v.size(); ++r)
	{
		auto& v = m_p.v[size_t(r)];
		auto num = [&](int c, double def) {
			bool ok = false;
			const double x = m_table->item(r, c) ? m_table->item(r, c)->text().replace(',', '.').toDouble(&ok) : 0;
			return ok ? x : def;
		};
		v.x = num(0, v.x);
		v.y = num(1, v.y);
		v.follow = m_table->item(r, 2) && m_table->item(r, 2)->checkState() == Qt::Checked;
		v.group = std::max(0, std::min(int(m_p.groups.size()), int(num(3, v.group))));
	}
	m_canvas->fitted.clear();
	m_canvas->update();
}

void ProfileEditor::groupsToTable()
{
	m_sync = true;
	m_groups->setRowCount(int(m_p.groups.size()));
	QStringList vh;
	for (int r = 0; r < int(m_p.groups.size()); ++r)
	{
		const auto& g = m_p.groups[size_t(r)];
		m_groups->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(g.name)));
		const double vals[4] = {g.dxMin, g.dxMax, g.dyMin, g.dyMax};
		for (int c = 0; c < 4; ++c)
			m_groups->setItem(r, c + 1, new QTableWidgetItem(QString::number(vals[c], 'f', 3)));
		vh << QString::number(r + 1);
		m_groups->item(r, 0)->setForeground(groupColor(r + 1));
	}
	m_groups->setVerticalHeaderLabels(vh);
	m_sync = false;
}

void ProfileEditor::groupsFromTable()
{
	for (int r = 0; r < m_groups->rowCount() && size_t(r) < m_p.groups.size(); ++r)
	{
		auto& g = m_p.groups[size_t(r)];
		g.name = m_groups->item(r, 0) ? m_groups->item(r, 0)->text().simplified().replace(' ', '_').toStdString() : std::string();
		double* vals[4] = {&g.dxMin, &g.dxMax, &g.dyMin, &g.dyMax};
		for (int c = 0; c < 4; ++c)
		{
			bool ok = false;
			const double x = m_groups->item(r, c + 1) ? m_groups->item(r, c + 1)->text().replace(',', '.').toDouble(&ok) : 0;
			if (ok)
				*vals[c] = x;
		}
		if (g.dxMin > g.dxMax)
			std::swap(g.dxMin, g.dxMax);
		if (g.dyMin > g.dyMax)
			std::swap(g.dyMin, g.dyMax);
	}
	m_canvas->fitted.clear();
	m_canvas->update();
}

void ProfileEditor::importDxf()
{
	const QString f = QFileDialog::getOpenFileName(this, QString::fromUtf8("Import profilu z DXF"), QString(), "DXF (*.dxf)");
	if (f.isEmpty())
		return;
	edgecore::VecProfile p;
	std::string err;
	if (!edgecore::vecProfileFromDxf(f.toLocal8Bit().toStdString(), p, err))
	{
		QMessageBox::warning(this, windowTitle(), QString::fromUtf8("DXF sa nepodarilo načítať: %1").arg(QString::fromStdString(err)));
		return;
	}
	m_lib->setCurrentIndex(0);
	setProfile(p);
	m_info->setText(QString::fromUtf8("Načítaných %1 bodov z %2. Označ sledované body a prípadne posuň počiatok.").arg(p.v.size()).arg(QFileInfo(f).fileName()));
}

void ProfileEditor::testFit()
{
	if (m_section.empty() || m_p.v.size() < 2)
	{
		m_info->setText(QString::fromUtf8("Najprv zachyť rez z mračna a nakresli profil."));
		return;
	}
	edgecore::VecFit best;
	double bestCov = -1;
	bool mirrored = false;
	for (int m = 0; m < 2; ++m)
	{
		const edgecore::VecProfile Q = m ? m_p.mirrored() : m_p;
		const edgecore::VecFit f = edgecore::fitVecProfile(m_section, Q, edgecore::VecFit{}, 0.3, 0.3, 0.015, true);
		if (f.ok && f.coverage > bestCov)
			bestCov = f.coverage, best = f, mirrored = m == 1;
	}
	if (!best.ok)
	{
		m_info->setText(QString::fromUtf8("<font color='#c03030'>Profil sa na rez nenapasoval.</font>"));
		m_canvas->fitted.clear();
		m_canvas->update();
		return;
	}
	m_canvas->fitted = edgecore::vecApply(mirrored ? m_p.mirrored() : m_p, best);
	QString g;
	for (size_t k = 0; k < best.gx.size(); ++k)
		g += QString::fromUtf8("<br>skupina %1: dx %2 cm, dy %3 cm").arg(k + 1).arg(best.gx[k] * 100, 0, 'f', 1).arg(best.gy[k] * 100, 0, 'f', 1);
	m_info->setText(QString::fromUtf8("Napasované%1: posun %2 / %3 cm, pokrytie %4 %, RMS %5 mm%6")
	                    .arg(mirrored ? QString::fromUtf8(" (zrkadlovo)") : QString())
	                    .arg(best.da * 100, 0, 'f', 1)
	                    .arg(best.db * 100, 0, 'f', 1)
	                    .arg(best.coverage * 100, 0, 'f', 0)
	                    .arg(best.rms * 1000, 0, 'f', 1)
	                    .arg(g));
	m_canvas->update();
}
