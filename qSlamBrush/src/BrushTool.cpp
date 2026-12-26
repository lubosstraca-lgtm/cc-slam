#include "BrushTool.h"

#include "CCCompat.h"
#include "EdgeExport.h"
#include "ScreenPick.h"
#include "ShowInView.h"
#include "SlamClip.h"
#include "ToolWindow.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>
#include <ccPolyline.h>
#include <ccScalarField.h>

// Qt
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <thread>

using brush::Found;
using brush::Line;
using edgecore::Vertex;

namespace
{
QString T(const char* s)
{
	return QString::fromUtf8(s);
}
QString num(double v, int decimals)
{
	return QString::number(v, 'f', decimals).replace('.', ',');
}

struct Look
{
	const char* layer;
	ccColor::Rgba color;
};
Look lookOf(int kind)
{
	switch (kind)
	{
	case brush::K_EDGE:
		return {"HRANY", ccColor::Rgba(230, 30, 30, 255)};
	case brush::K_WIRE:
		return {"VEDENIE", ccColor::Rgba(250, 220, 40, 255)};
	case brush::K_PIPE:
		return {"POTRUBIA", ccColor::Rgba(0, 170, 255, 255)};
	case brush::K_MARKING:
		return {"ZNACENIE", ccColor::Rgba(255, 220, 0, 255)};
	default: // kerbs, borders of surfaces
		return {"LINIE", ccColor::Rgba(255, 140, 0, 255)};
	}
}

double lengthOf(const std::vector<Vertex>& p)
{
	double s = 0;
	for (size_t i = 1; i < p.size(); ++i)
		s += std::sqrt(std::pow(p[i][0] - p[i - 1][0], 2) + std::pow(p[i][1] - p[i - 1][1], 2) + std::pow(p[i][2] - p[i - 1][2], 2));
	return s;
}

ccPolyline* makePolyline(const std::vector<Vertex>& L, const QString& name, const ccColor::Rgba& color, const ccPointCloud& ref)
{
	if (L.size() < 2)
		return nullptr;
	auto* vert = new ccPointCloud("vertices");
	if (!vert->reserve(unsigned(L.size())))
	{
		delete vert;
		return nullptr;
	}
	for (const Vertex& p : L)
		vert->addPoint(CCVector3(PointCoordinateType(p[0]), PointCoordinateType(p[1]), PointCoordinateType(p[2])));
	vert->copyGlobalShiftAndScale(ref);
	vert->setEnabled(false);
	auto* pl = new ccPolyline(vert);
	pl->addChild(vert);
	if (!pl->reserve(unsigned(L.size())))
	{
		delete pl;
		return nullptr;
	}
	pl->addPointIndex(0, unsigned(L.size()));
	pl->setClosed(false);
	pl->copyGlobalShiftAndScale(ref);
	pl->setColor(color);
	pl->showColors(true);
	pl->setWidth(2);
	pl->setName(name);
	return pl;
}
} // namespace

//! Drawn over the 3D view: the stroke like a highlighter on paper, the circle of the brush, the name of what
//! was recognised. A widget of its own, so that painting does not redraw a large cloud.
class StrokeView : public QWidget
{
public:
	explicit StrokeView(QWidget* view)
	    : QWidget(view)
	{
		setAttribute(Qt::WA_TransparentForMouseEvents);
		setAttribute(Qt::WA_NoSystemBackground);
		setFocusPolicy(Qt::NoFocus);
		resize(view->size());
	}
	std::vector<QPointF> path;
	double radius = 12;
	bool cursorOn = false;
	QPointF cursor;
	//! a found line, in the coordinates of the cloud
	struct Shown
	{
		std::vector<std::vector<Vertex>> lines;
		QColor color;
		QString label;
		Vertex labelAt{0, 0, 0};
	};
	std::vector<Shown> shown;
	ccGLWindowInterface* win = nullptr;

	//! the camera has moved since the last painting
	bool moved() const
	{
		ccGLCameraParameters c;
		win->getGLCameraParameters(c);
		return !shown.empty() && (!std::equal(c.modelViewMat.data(), c.modelViewMat.data() + 16, m_cam.modelViewMat.data()) ||
		                          !std::equal(c.projectionMat.data(), c.projectionMat.data() + 16, m_cam.projectionMat.data()));
	}

protected:
	void paintEvent(QPaintEvent*) override
	{
		QPainter p(this);
		p.setRenderHint(QPainter::Antialiasing);
		if (win)
			win->getGLCameraParameters(m_cam);
		// over the points, so that they never hide it
		for (const Shown& v : shown)
			drawLines(p, v);
		p.setBrush(Qt::NoBrush);
		if (!path.empty())
		{
			QPainterPath q(path.front());
			for (size_t i = 1; i < path.size(); ++i)
				q.lineTo(path[i]);
			if (path.size() == 1)
				q.lineTo(path.front() + QPointF(0.1, 0));
			p.strokePath(q, QPen(QColor(255, 235, 0, 110), 2 * radius, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
		}
		if (cursorOn)
		{
			p.setPen(QPen(QColor(0, 0, 0, 120), 3));
			p.drawEllipse(cursor, radius, radius);
			p.setPen(QPen(QColor(255, 235, 0), 1.5));
			p.drawEllipse(cursor, radius, radius);
		}
		QFont f = font();
		f.setBold(true);
		f.setPointSizeF(std::max(9.0, f.pointSizeF()));
		p.setFont(f);
		std::vector<QRectF> used;
		for (const Shown& v : shown)
		{
			QPointF at;
			if (v.label.isEmpty() || !onScreen(v.labelAt, at))
				continue;
			QRectF r = QFontMetricsF(f).boundingRect(v.label).adjusted(-8, -5, 8, 5);
			r.moveCenter(at + QPointF(0, -radius - r.height()));
			r.moveLeft(std::clamp(r.left(), 4.0, std::max(4.0, width() - r.width() - 4)));
			r.moveTop(std::clamp(r.top(), 4.0, std::max(4.0, height() - r.height() - 4)));
			// under the ones already there
			for (size_t i = 0; i < used.size(); ++i)
				for (const QRectF& u : used)
					if (u.intersects(r))
						r.moveTop(u.bottom() + 2);
			used.push_back(r);
			p.setPen(Qt::NoPen);
			p.setBrush(QColor(20, 20, 20, 200));
			p.drawRoundedRect(r, 5, 5);
			p.setPen(QColor(255, 235, 0));
			p.drawText(r, Qt::AlignCenter, v.label);
		}
	}

private:
	void drawLines(QPainter& p, const Shown& s) const
	{
		for (const auto& l : s.lines)
			for (size_t i = 1; i < l.size(); ++i)
			{
				// in parts: what is behind the camera is left out
				QPointF a, b;
				bool have = false;
				const int n = 24;
				QPainterPath q;
				for (int k = 0; k <= n; ++k)
				{
					Vertex v;
					for (size_t c = 0; c < 3; ++c)
						v[c] = l[i - 1][c] + (l[i][c] - l[i - 1][c]) * k / n;
					const bool ok = onScreen(v, b);
					if (ok && have)
						q.moveTo(a), q.lineTo(b);
					a = b, have = ok;
				}
				p.strokePath(q, QPen(QColor(0, 0, 0, 150), 4.5));
				p.strokePath(q, QPen(s.color, 2.5));
			}
		p.setPen(QPen(QColor(0, 0, 0, 180), 1));
		p.setBrush(s.color);
		for (const auto& l : s.lines)
			for (const Vertex& v : l)
			{
				QPointF a;
				if (onScreen(v, a))
					p.drawRect(QRectF(a.x() - 3, a.y() - 3, 6, 6));
			}
	}
	bool onScreen(const Vertex& v, QPointF& at) const
	{
		CCVector3d o;
		if (!win || !m_cam.project(CCVector3d(v[0], v[1], v[2]), o) || o.z < 0 || o.z > 1)
			return false;
		const double dpr = win->getDevicePixelRatio();
		at = QPointF(o.x / dpr, (win->glHeight() - 1 - o.y) / dpr);
		return std::fabs(at.x()) < 1e5 && std::fabs(at.y()) < 1e5;
	}
	ccGLCameraParameters m_cam;
};

// ------------------------------------------------------------------------------------------- panel

BrushTool::BrushTool(ccMainAppInterface* app, QWidget* parent)
    : ccOverlayDialog(parent)
    , m_app(app)
{
	setWindowTitle(T("Zvýrazňovač"));
	m_content = new QWidget;
	auto* v = new QVBoxLayout(m_content);
	v->setContentsMargins(8, 8, 8, 8);
	v->setSpacing(6);

	m_settings = new slamkit::win::SettingsDialog(windowTitle(), this, [this] {
		const std::function<void()> keep = slamkit::win::snapshot(m_content, false); // what is chosen in the panel itself stays
		loadSettings(true);
		keep();
	});
	v->addWidget(slamkit::win::head(windowTitle(), [this] { openSettings(); }, T("Presnosť čiary, medzery, spájanie ťahov. Bežne ich netreba meniť."), [this] { stop(true); },
	                                T("Ukončí nástroj, rozpracovaná čiara sa uloží.")));

	{
		auto* f = new QFormLayout;
		f->setContentsMargins(0, 0, 0, 0);
		f->setLabelAlignment(Qt::AlignRight);
		m_kind = new QComboBox;
		m_kind->addItem(T("Automaticky"), ~0u);
		for (int k = brush::K_KERB; k < brush::K_COUNT; ++k)
			m_kind->addItem(QString::fromUtf8(brush::kindName(k)), 1u << k);
		m_kind->setToolTip(T("Automaticky: plugin sám spozná, čo je pod štetcom.\nInak hľadá len vybraný druh čiary – keď sa automatika na nejakom mieste mýli."));
		f->addRow(T("Hľadať:"), m_kind);
		m_kerb = new QComboBox;
		m_kerb->addItem(T("obe hrany"));
		m_kerb->addItem(T("len spodnú hranu"));
		m_kerb->addItem(T("len hornú hranu"));
		m_kerb->setToolTip(T("Čo sa nakreslí z obrubníka."));
		f->addRow(T("Obrubník:"), m_kerb);
		m_width = new QSpinBox;
		m_width->setRange(8, 120);
		m_width->setSingleStep(4);
		m_width->setSuffix(" px");
		m_width->setToolTip(T("Šírka štetca na obrazovke (klávesy + a −). Čiara musí byť pod štetcom; úzky štetec lepšie rozlíši\nčiary blízko seba, široký znesie väčšiu nepresnosť ruky."));
		f->addRow(T("Šírka štetca:"), m_width);
		v->addLayout(f);
	}

	m_info = new slamkit::win::InfoBox;
	v->addWidget(m_info);

	m_optBox = new QWidget;
	m_optLay = new QVBoxLayout(m_optBox);
	m_optLay->setContentsMargins(0, 0, 0, 0);
	m_optLay->setSpacing(3);
	m_optLay->addWidget(new slamkit::win::Hint(T("Ak to má byť iná čiara (Tab alebo číslo), <b>+</b> pridá ďalšiu:")));
	v->addWidget(m_optBox);

	v->addWidget(slamkit::win::line());
	m_bSave = slamkit::win::primary(T("Uložiť (Enter)"), T("Uloží nájdenú čiaru. Uloží sa aj sama, keď začneš ďalší ťah."));
	m_bSave->setMinimumHeight(27);
	v->addWidget(m_bSave);
	auto* r = new QHBoxLayout;
	m_bUndo = new QPushButton(T("Späť (⌫)"));
	m_bUndo->setToolTip(T("Zahodí nájdenú čiaru; keď nie je žiadna, odstráni naposledy uloženú."));
	m_bDrop = new QPushButton(T("Zahodiť (Esc)"));
	m_bPause = new QPushButton(T("Pauza (medzerník)"));
	m_bPause->setToolTip(T("Štetec nekreslí, ľavým tlačidlom sa voľne otáča."));
	r->addWidget(m_bUndo), r->addWidget(m_bDrop), r->addWidget(m_bPause);
	v->addLayout(r);
	for (QPushButton* b : {m_bSave, m_bUndo, m_bDrop, m_bPause})
		b->setFocusPolicy(Qt::NoFocus);
	connect(m_bSave, &QPushButton::clicked, this, [this] { onKey(Qt::Key_Return); });
	connect(m_bUndo, &QPushButton::clicked, this, [this] { onKey(Qt::Key_Backspace); });
	connect(m_bDrop, &QPushButton::clicked, this, [this] { onKey(Qt::Key_Escape); });
	connect(m_bPause, &QPushButton::clicked, this, [this] { onKey(Qt::Key_Space); });

	// ---- settings
	auto spin = [](double lo, double hi, int dec, double st, const char* tip) {
		auto* s = new QDoubleSpinBox;
		s->setRange(lo, hi);
		s->setDecimals(dec);
		s->setSingleStep(st);
		s->setSuffix(" m");
		s->setToolTip(QString::fromUtf8(tip));
		return s;
	};
	QFormLayout* f = m_settings->page(T("Kreslenie"));
	m_tol = spin(0.002, 0.10, 3, 0.005, "O koľko sa smie nakreslená čiara líšiť od nameranej. Väčšia hodnota = menej vrcholov.");
	f->addRow(T("Odchýlka čiary do:"), m_tol);
	m_gap = spin(0.0, 20.0, 1, 0.5, "Zakryté miesto (auto pri obrubníku) do tejto dĺžky sa preklenie, dlhšie čiaru rozdelí.");
	f->addRow(T("Preklenúť zakryté do:"), m_gap);
	m_minKerb = spin(0.01, 0.15, 3, 0.005, "Nižší schodík sa za obrubník nepovažuje.");
	f->addRow(T("Najnižší obrubník:"), m_minKerb);
	m_dashes = new QCheckBox(T("Prerušovaná čiara: každá čiarka zvlášť"));
	m_dashes->setToolTip(T("Vypnuté: jedna súvislá čiara aj cez medzery."));
	f->addRow(m_dashes);
	m_join = new QCheckBox(T("Nadväzujúci ťah predĺži predošlú čiaru"));
	m_join->setToolTip(T("Keď ďalší ťah pokračuje na konci uloženej čiary toho istého druhu (aj za rohom), spoja sa do jednej.\nVypnuté: každý ťah je samostatná čiara."));
	f->addRow(m_join);

	m_content->setMinimumWidth(slamkit::win::kWidth);
	m_scroll = slamkit::win::wrap(this, m_content);

	for (int k : {int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter), int(Qt::Key_Backspace), int(Qt::Key_Tab)})
		addOverriddenShortcut(Qt::Key(k));
	connect(this, &ccOverlayDialog::shortcutTriggered, this, &BrushTool::onKey);
	m_keys = new slamkit::KeyCatcher(this);

	loadSettings();
	connect(m_width, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int w) {
		if (m_over)
			m_over->radius = 0.5 * w, m_over->update();
	});
	connect(m_kerb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { if (active()) showChosen(); });
	updateUi();
}

BrushTool::~BrushTool()
{
	clearPreview();
	delete m_over;
}

void BrushTool::fitPanel()
{
	slamkit::win::fit(this, m_scroll, m_content, m_associatedWin ? m_associatedWin->qtHeight() : 0);
}

void BrushTool::setInfo(const QString& html)
{
	m_info->setHtml(html);
	updateUi();
	fitPanel();
	// buttons shown for the first time get their final size only once they are on the screen
	QTimer::singleShot(0, this, [this] { fitPanel(); });
}

QString BrushTool::hintText() const
{
	return T("<b>Prejdi štetcom</b> (ľavé tlačidlo) po obrubníku, rohu, vodiči, rúre alebo čiare na ceste. Stačí zhruba."
	         "<br><span style='color:#606060'>Otáčanie: Ctrl + ľavé tlačidlo. Posun a priblíženie ako vždy.</span>");
}

void BrushTool::updateUi()
{
	const bool on = active();
	m_bSave->setEnabled(on);
	m_bDrop->setEnabled(on);
	m_bUndo->setEnabled(on || !m_done.empty());
	m_optBox->setVisible(on && m_options.size() > 1);
}

void BrushTool::openSettings()
{
	saveSettings();
	if (m_settings->run())
		saveSettings();
	else
		loadSettings();
}

void BrushTool::loadSettings(bool defaults)
{
	QSettings s;
	// the defaults: a group nothing is ever written to
	s.beginGroup(defaults ? "qSlamBrushDefaults" : "qSlamBrush");
	m_kind->setCurrentIndex(std::max(0, m_kind->findData(s.value("kinds", ~0u).toUInt())));
	m_kerb->setCurrentIndex(std::clamp(s.value("kerb", 0).toInt(), 0, 2));
	m_width->setValue(s.value("width", 28).toInt());
	m_tol->setValue(s.value("tol", 0.01).toDouble());
	m_gap->setValue(s.value("gap", 3.0).toDouble());
	m_minKerb->setValue(s.value("minKerb", 0.02).toDouble());
	m_dashes->setChecked(s.value("dashes", true).toBool());
	m_join->setChecked(s.value("join", true).toBool());
}

void BrushTool::saveSettings() const
{
	QSettings s;
	s.beginGroup("qSlamBrush");
	s.setValue("kinds", m_kind->currentData().toUInt());
	s.setValue("kerb", m_kerb->currentIndex());
	s.setValue("width", m_width->value());
	s.setValue("tol", m_tol->value());
	s.setValue("gap", m_gap->value());
	s.setValue("minKerb", m_minKerb->value());
	s.setValue("dashes", m_dashes->isChecked());
	s.setValue("join", m_join->isChecked());
}

brush::Params BrushTool::params() const
{
	brush::Params p;
	p.kinds = m_kind->currentData().toUInt();
	p.tolerance = m_tol->value();
	p.maxGap = m_gap->value();
	p.minKerb = m_minKerb->value();
	p.dashes = m_dashes->isChecked();
	return p;
}

// ------------------------------------------------------------------------------------------- start, stop

void BrushTool::setCloud(ccPointCloud* pc)
{
	const unsigned id = pc ? pc->getUniqueID() : 0;
	if (id != m_cloudId)
	{
		discard();
		m_done.clear();
		m_groupId = 0;
	}
	m_cloudId = id;
	// the points may have changed since (another tool, a transformation)
	for (int k = 0; k < 2; ++k)
		m_src[k].reset(), m_srcKey[k].clear();
}

ccPointCloud* BrushTool::cloud() const
{
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	ccHObject* o = root && m_cloudId ? root->find(m_cloudId) : nullptr;
	return o && o->isA(CC_TYPES::POINT_CLOUD) ? static_cast<ccPointCloud*>(o) : nullptr;
}

bool BrushTool::linkWith(ccGLWindowInterface* win)
{
	if (m_associatedWin && m_associatedWin != win)
		clearPreview();
	return ccOverlayDialog::linkWith(win);
}

bool BrushTool::start()
{
	if (!m_associatedWin || !cloud())
		return false;
	m_view = m_associatedWin->asWidget();
	if (!m_view)
		return false;
	m_associatedWin->setUnclosable(true);
	m_associatedWin->setPickingMode(ccGLWindowInterface::NO_PICKING);
	m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
	m_view->installEventFilter(this);
	m_view->setMouseTracking(true);
	delete m_over;
	m_over = new StrokeView(m_view);
	m_over->win = m_associatedWin;
	m_over->radius = 0.5 * m_width->value();
	m_over->show();
	m_painting = m_paused = false;
	m_delGuard.engage(m_app->getMainWindow());
	if (!ccOverlayDialog::start())
		return false;
	QSet<int> keys;
	for (int k : {int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter), int(Qt::Key_Backspace), int(Qt::Key_Space), int(Qt::Key_Tab), int(Qt::Key_Plus),
	              int(Qt::Key_Minus), int(Qt::Key_1), int(Qt::Key_2), int(Qt::Key_3), int(Qt::Key_4), int(Qt::Key_5)})
		keys.insert(k);
	m_keys->engage(keys, [this](int k) { onKey(k); });
	setInfo(hintText());
	return true;
}

void BrushTool::stop(bool accepted)
{
	if (m_busy)
		return;
	m_keys->release();
	if (m_paused)
		setPaused(false);
	saveSettings();
	m_delGuard.release();
	commit(); // closing keeps the line that is shown (as Enter)
	discard();
	if (m_view)
	{
		m_view->removeEventFilter(this);
		m_view->unsetCursor();
	}
	delete m_over;
	m_view = nullptr;
	for (int k = 0; k < 2; ++k)
		m_src[k].reset(), m_srcKey[k].clear();
	if (m_associatedWin)
	{
		m_associatedWin->setInteractionMode(ccGLWindowInterface::MODE_TRANSFORM_CAMERA);
		m_associatedWin->setPickingMode(ccGLWindowInterface::DEFAULT_PICKING);
		m_associatedWin->setUnclosable(false);
		m_associatedWin->redraw(false, false);
	}
	ccOverlayDialog::stop(accepted);
}

// ------------------------------------------------------------------------------------------- the stroke

bool BrushTool::eventFilter(QObject* obj, QEvent* e)
{
	if (e->type() == QEvent::Enter || e->type() == QEvent::Leave)
		for (size_t i = 0; i < m_optRow.size(); ++i)
			if (obj == m_optRow[i]) // the mouse over an option: it is shown in the view
				showPreview(e->type() == QEvent::Enter ? int(i) : -1);
	if (obj != m_view || !m_over)
		return ccOverlayDialog::eventFilter(obj, e);
	switch (e->type())
	{
	case QEvent::Resize:
		m_over->resize(m_view->size());
		break;
	case QEvent::Leave:
		m_over->cursorOn = false;
		m_over->update();
		break;
	case QEvent::Wheel:
		if (m_painting)
			return true;
		break;
	case QEvent::Paint:
		// the line follows the view, however it was moved
		if (m_over->moved())
			QTimer::singleShot(0, m_over, [this] {
				if (m_over)
					m_over->update();
			});
		break;
	case QEvent::MouseButtonPress:
	case QEvent::MouseButtonRelease:
	case QEvent::MouseMove:
		return mouse(static_cast<QMouseEvent*>(e));
	default:
		break;
	}
	return false;
}

bool BrushTool::mouse(QMouseEvent* m)
{
	const QPointF p(m->pos());
	const bool drawing = !m_paused && !m_busy && !slamclip::pendingPick(); // else the click belongs to the clip toolbar
	const bool turning = m->modifiers() & Qt::ControlModifier;
	if (m_busy)
		return true;
	m_over->cursor = p;
	m_over->cursorOn = m_painting || (drawing && !turning && m->buttons() == Qt::NoButton);
	m_over->update();
	if (m_painting)
	{
		if (m->type() == QEvent::MouseMove)
		{
			if (!(m->buttons() & Qt::LeftButton)) // released outside of the window
				m_painting = false, m_path.clear(), m_over->path.clear();
			else if ((p - m_path.back()).manhattanLength() >= 2)
				m_path.push_back(p), m_over->path = m_path;
		}
		else if (m->type() == QEvent::MouseButtonRelease && m->button() == Qt::LeftButton)
		{
			m_painting = false;
			QTimer::singleShot(0, this, [this] { finishStroke(); });
		}
		return true;
	}
	if (drawing && !turning && m->type() == QEvent::MouseButtonPress && m->button() == Qt::LeftButton)
	{
		m_painting = true;
		m_path = {p};
		m_over->path = m_path;
		return true;
	}
	return false; // turning, shifting: CloudCompare
}

brush::Stroke BrushTool::strokeOf(const std::vector<QPointF>& path) const
{
	brush::Stroke S;
	const double dpr = m_associatedWin->getDevicePixelRatio();
	for (const QPointF& p : path)
		S.px.push_back({p.x() * dpr, p.y() * dpr});
	S.radiusPx = 0.5 * m_width->value() * dpr;

	ccGLCameraParameters cam;
	m_associatedWin->getGLCameraParameters(cam);
	const double H = m_associatedWin->glHeight();
	S.project = [cam, H](const Vertex& q, double& x, double& y) {
		CCVector3d o;
		if (!cam.project(CCVector3d(q[0], q[1], q[2]), o) || o.z < 0 || o.z > 1)
			return false;
		x = o.x, y = H - 1 - o.y;
		return true;
	};
	{
		const auto& m = S.px[S.px.size() / 2];
		CCVector3d a, b;
		if (cam.unproject(CCVector3d(m[0], H - 1 - m[1], 0.0), a) && cam.unproject(CCVector3d(m[0], H - 1 - m[1], 1.0), b))
		{
			CCVector3d d = b - a;
			d.normalize();
			S.view = {d.x, d.y, d.z};
		}
	}

	// the visible points under the brush: a grid of pixels of the depth buffer
	double L = 0, x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
	for (size_t i = 0; i < S.px.size(); ++i)
	{
		if (i)
			L += std::hypot(S.px[i][0] - S.px[i - 1][0], S.px[i][1] - S.px[i - 1][1]);
		x0 = std::min(x0, S.px[i][0]), x1 = std::max(x1, S.px[i][0]), y0 = std::min(y0, S.px[i][1]), y1 = std::max(y1, S.px[i][1]);
	}
	const double R = S.radiusPx, area = 2 * R * L + 3.14 * R * R;
	const int step = std::max(int(std::lround(2 * dpr)), int(std::ceil(std::sqrt(area / 4000))));
	const int W = m_associatedWin->glWidth();
	const int cols = int((x1 - x0 + 2 * R) / step) + 1, rows = int((y1 - y0 + 2 * R) / step) + 1;
	std::vector<char> under(size_t(cols) * size_t(rows), 0);
	for (size_t i = 0; i < S.px.size(); ++i)
	{
		const auto &a = S.px[i ? i - 1 : 0], &b = S.px[i];
		const double dx = b[0] - a[0], dy = b[1] - a[1], q = dx * dx + dy * dy;
		const int c0 = std::max(0, int((std::min(a[0], b[0]) - x0) / step)), c1 = std::min(cols - 1, int((std::max(a[0], b[0]) - x0 + 2 * R) / step));
		const int r0 = std::max(0, int((std::min(a[1], b[1]) - y0) / step)), r1 = std::min(rows - 1, int((std::max(a[1], b[1]) - y0 + 2 * R) / step));
		for (int r = r0; r <= r1; ++r)
			for (int c = c0; c <= c1; ++c)
			{
				const double x = x0 - R + c * step, y = y0 - R + r * step;
				const double t = q > 0 ? std::clamp(((x - a[0]) * dx + (y - a[1]) * dy) / q, 0.0, 1.0) : 0;
				if (std::hypot(x - a[0] - t * dx, y - a[1] - t * dy) <= R)
					under[size_t(r) * size_t(cols) + size_t(c)] = 1;
			}
	}
	auto read = [&](int x, int y, std::vector<brush::Stroke::Hit>& to) {
		CCVector3d P;
		if (x < 0 || y < 0 || x >= W || y >= int(H) || !slamkit::depthAt(m_associatedWin, x, y, P))
			return false;
		to.push_back({{P.x, P.y, P.z}, double(x), double(y)});
		return true;
	};
	std::vector<size_t> empty;
	size_t asked = 0;
	for (int r = 0; r < rows; ++r)
		for (int c = 0; c < cols; ++c)
		{
			const size_t k = size_t(r) * size_t(cols) + size_t(c);
			if (!under[k])
				continue;
			++asked;
			if (!read(int(std::lround(x0 - R + c * step)), int(std::lround(y0 - R + r * step)), S.hits))
				empty.push_back(k);
		}
	// mostly the sky: a thin wire slips through the grid, so the pixels between are read too
	if (step > 1 && double(empty.size()) > 0.6 * double(asked))
	{
		size_t left = 16000;
		for (size_t k : empty)
		{
			bool have = false;
			for (int o = 1; o < step * step && !have && left; ++o, --left)
				have = read(int(std::lround(x0 - R + double(k % size_t(cols)) * step)) + o % step, int(std::lround(y0 - R + double(k / size_t(cols)) * step)) + o / step, S.thin);
		}
	}
	return S;
}

std::shared_ptr<edgecore::TileSource> BrushTool::source(bool withoutHidden)
{
	ccPointCloud* pc = cloud();
	if (!pc || !pc->size())
		return nullptr;
	const size_t k = withoutHidden ? 1 : 0;
	// the brightness: a field called like intensity, else the colours
	int sf = -1;
	for (unsigned i = 0; sf < 0 && i < pc->getNumberOfScalarFields(); ++i)
		if (QString::fromStdString(std::string(pc->getScalarFieldName(int(i)))).contains("intens", Qt::CaseInsensitive))
			sf = int(i);
	const QString key = QString("%1|%2|%3|%4|%5").arg(pc->getUniqueID()).arg(pc->size()).arg(sf).arg(pc->hasColors()).arg(
	    withoutHidden ? QString("%1/%2").arg(slamclip::revision()).arg(slamclip::shapesRevision()) : QString());
	if (m_src[k] && m_srcKey[k] == key)
		return m_src[k];
	edgecore::TileSource::Access a;
	a.xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	a.n = pc->size();
	if (sf >= 0)
		if (CCCoreLib::ScalarField* f = cccompat::rawPtr(pc->getScalarField(sf)))
			a.intensity = [f](size_t i) { return float(f->getValue(unsigned(i))); };
	if (pc->hasColors())
		a.color = [pc](size_t i, uint8_t c[3]) {
			const ccColor::Rgba& q = pc->getPointColor(unsigned(i));
			c[0] = q.r, c[1] = q.g, c[2] = q.b;
		};
	if (withoutHidden)
		a.skip = [pc](size_t i) { return slamclip::hiddenByShape(pc, unsigned(i)) || !slamclip::passes(pc->toGlobal3d(*pc->getPoint(unsigned(i))).z); };
	m_src[k] = std::make_shared<edgecore::TileSource>(a, 0.01, 6.0, 60);
	m_srcKey[k] = key;
	return m_src[k];
}

void BrushTool::finishStroke()
{
	const std::vector<QPointF> path = std::move(m_path);
	m_path.clear();
	if (m_busy || !m_over || !m_associatedWin)
		return;
	double L = 0;
	for (size_t i = 1; i < path.size(); ++i)
		L += std::hypot(path[i].x() - path[i - 1].x(), path[i].y() - path[i - 1].y());
	auto done = [this] {
		if (m_over)
			m_over->path.clear(), m_over->update();
	};
	if (path.empty() || L < std::max(12.0, 0.7 * m_width->value()))
	{
		// a click, not a stroke: the line that is shown stays
		done();
		if (active())
			showChosen();
		else
			setInfo(T("<b>Klik nestačí.</b> Drž ľavé tlačidlo a prejdi po čiare aspoň krátky kus."));
		return;
	}
	// what was shown is right when the work goes on
	commit();
	if (!cloud())
	{
		done();
		setInfo(T("<font color='#c03030'>Mračno už nie je otvorené.</font> Ukonči nástroj a spusti ho na inom."));
		return;
	}
	m_busy = true;
	m_info->setHtml(T("Rozpoznávam…"));
	QApplication::setOverrideCursor(Qt::WaitCursor);
	brush::Result R;
	QString error;
	{
		const brush::Stroke S = strokeOf(path);
		const brush::Params P = params();
		const bool clipped = slamclip::active() || slamclip::shapesActive();
		// all the points first: the border of a clip is not an edge. Only when something hidden is in the way
		// (a bush in front of the kerb), the visible points alone
		for (int pass = 0; pass < (clipped ? 2 : 1) && R.options.empty() && error.isEmpty(); ++pass)
		{
			std::atomic<bool> ready{false};
			std::shared_ptr<edgecore::TileSource> src;
			std::thread work([&] {
				try
				{
					src = source(pass == 1);
					if (src)
						R = brush::recognise(*src, S, P);
				}
				catch (const std::bad_alloc&)
				{
					error = T("Nedostatok pamäte.");
				}
				catch (const std::exception& x)
				{
					error = QString::fromUtf8(x.what());
				}
				ready = true;
			});
			// the window stays alive, clicks wait
			while (!ready)
			{
				QApplication::processEvents(QEventLoop::ExcludeUserInputEvents, 20);
				QThread::msleep(5);
			}
			work.join();
			if (pass == 1)
				R.options.erase(std::remove_if(R.options.begin(), R.options.end(), [](const Found& f) { return f.what == "okraj plochy"; }), R.options.end());
		}
	}
	QApplication::restoreOverrideCursor();
	m_busy = false;
	done();
	if (!error.isEmpty())
	{
		setInfo(T("<font color='#c03030'>Rozpoznávanie sa nepodarilo.</font> ") + error);
		return;
	}
	m_options = std::move(R.options);
	if (m_options.size() > 5)
		m_options.resize(5);
	if (m_options.empty())
	{
		m_option = -1;
		QString why;
		if (R.error == "no points")
			why = T("<font color='#c03030'><b>Pod štetcom nie sú body mračna.</b></font> Prejdi priamo po čiare, alebo zväčši štetec (+).");
		else if (R.error == "short")
			why = T("<font color='#c03030'><b>Príliš krátky ťah.</b></font> Prejdi po čiare dlhší kus.");
		else
			why = T("<font color='#c03030'><b>Nič som nespoznal, preto som nič nenakreslil.</b></font> Priblíž pohľad a prejdi ešte raz, alebo vyber druh čiary v „Hľadať“.");
		setInfo(why);
		return;
	}
	choose(0);
}

// ------------------------------------------------------------------------------------------- what was found

QString BrushTool::textOf(const Found& f) const
{
	QString s = f.kind == brush::K_KERB ? QString::fromUtf8(brush::kindName(f.kind)) : QString::fromStdString(f.what);
	if (!s.isEmpty())
		s[0] = s[0].toUpper();
	if (f.kind == brush::K_KERB)
		s += T(", v. %1 cm").arg(num(100 * f.size, 1));
	else if (f.kind == brush::K_PIPE)
		s += T(", ⌀ %1 cm").arg(num(100 * f.size, 1));
	else if (f.kind == brush::K_MARKING)
		s += T(", š. %1 cm").arg(num(100 * f.size, 0));
	return s + QString(", %1 m").arg(num(f.length, 2));
}

std::vector<Line> BrushTool::linesOf(const Found& f) const
{
	std::vector<Line> out;
	const int want = m_kerb->currentIndex();
	for (const Line& l : f.lines)
		if (f.kind != brush::K_KERB || want == 0 || (want == 1) == (l.role == brush::R_FOOT))
			out.push_back(l);
	return out;
}

void BrushTool::choose(int option, bool also)
{
	if (option < 0 || size_t(option) >= m_options.size())
	{
		updateUi();
		return;
	}
	const size_t k = size_t(option);
	if (!also)
	{
		m_on.assign(m_options.size(), 0);
		m_on[k] = 1;
	}
	else if (!m_on[k] || std::count(m_on.begin(), m_on.end(), char(1)) > 1) // one stays always
		m_on[k] = !m_on[k];
	m_option = m_on[k] ? option : int(std::find(m_on.begin(), m_on.end(), char(1)) - m_on.begin());
	showChosen();
}

void BrushTool::showChosen()
{
	for (QWidget* w : m_optRow)
		m_optLay->removeWidget(w), w->hide(), w->deleteLater();
	m_optRow.clear();
	for (size_t i = 0; m_options.size() > 1 && i < m_options.size(); ++i)
	{
		auto* row = new QWidget;
		auto* h = new QHBoxLayout(row);
		h->setContentsMargins(0, 0, 0, 0);
		h->setSpacing(3);
		QToolButton* b = slamkit::win::toggle(QString("%1   %2").arg(i + 1).arg(textOf(m_options[i])));
		b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
		b->setChecked(m_on[i]);
		connect(b, &QToolButton::clicked, this, [this, i] {
			const bool also = QApplication::keyboardModifiers() & Qt::ControlModifier;
			QTimer::singleShot(0, this, [this, i, also] { choose(int(i), also); });
		});
		h->addWidget(b, 1);
		QToolButton* p = slamkit::win::toggle(m_on[i] ? T("✓") : QString("+"), m_on[i] ? T("Túto čiaru neuložiť") : T("Uložiť aj túto čiaru, spolu s vybranými"));
		p->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
		p->setFixedWidth(30);
		p->setChecked(m_on[i]);
		connect(p, &QToolButton::clicked, this, [this, i] { QTimer::singleShot(0, this, [this, i] { choose(int(i), true); }); });
		h->addWidget(p);
		row->installEventFilter(this);
		m_optLay->addWidget(row);
		m_optRow.push_back(row);
	}
	const std::vector<Found> all = chosen();
	QString s;
	for (const Found& f : all)
		s += QString("%1<b>%2</b>").arg(s.isEmpty() ? "" : "<br>").arg(textOf(f));
	s += all.size() > 1 ? T("<br>Rovno ďalší ťah ich uloží všetky. <b>Esc</b> ich zahodí.") : T("<br>Nová čiara: rovno ďalší ťah, táto sa uloží sama. <b>Esc</b> ju zahodí.");
	if (all.size() == 1 && all.front().coverage < 0.8)
		s += T("<br><span style='color:#606060'>Zreteľná je na %1 % ťahu, skontroluj ju.</span>").arg(int(std::lround(100 * all.front().coverage)));
	showPreview();
	setInfo(s);
}

std::vector<Found> BrushTool::chosen() const
{
	std::vector<Found> out;
	for (size_t i = 0; i < m_options.size() && i < m_on.size(); ++i)
		if (m_on[i])
			out.push_back(m_options[i]);
	return out;
}

void BrushTool::showPreview(int hint)
{
	clearPreview();
	if (!m_over || !active())
		return;
	auto add = [this](const Found& f, bool onlyHint) {
		StrokeView::Shown v;
		const ccColor::Rgba c = lookOf(f.kind).color;
		v.color = onlyHint ? QColor(255, 255, 255) : QColor(c.r, c.g, c.b);
		for (const Line& l : linesOf(f))
		{
			v.lines.insert(v.lines.end(), l.pieces.begin(), l.pieces.end());
			if (!l.stations.empty())
				v.label = textOf(f), v.labelAt = l.stations[l.stations.size() / 2];
		}
		m_over->shown.push_back(std::move(v));
	};
	for (const Found& f : chosen())
		add(f, false);
	if (hint >= 0 && size_t(hint) < m_options.size())
		add(m_options[size_t(hint)], true);
	m_over->update();
}

void BrushTool::clearPreview()
{
	if (m_over)
		m_over->shown.clear(), m_over->update();
}

// ------------------------------------------------------------------------------------------- saving

unsigned BrushTool::addToDb(const Found& f, int number)
{
	ccPointCloud* pc = cloud();
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	if (!pc || !root)
		return 0;
	const Look look = lookOf(f.kind);
	QString kind = f.kind == brush::K_KERB ? QString::fromUtf8(brush::kindName(f.kind)) : QString::fromStdString(f.what);
	if (!kind.isEmpty())
		kind[0] = kind[0].toUpper();
	auto* holder = new ccHObject;
	double total = 0;
	int parts = 0;
	for (const Line& l : f.lines)
	{
		double len = 0;
		int k = 0;
		for (const auto& piece : l.pieces)
		{
			++k;
			QString name = l.role == brush::R_FOOT ? T("spodná hrana") : l.role == brush::R_TOP ? T("horná hrana") : kind;
			if (l.pieces.size() > 1)
				name += QString(" %1").arg(k);
			if (ccPolyline* pl = makePolyline(piece, name, look.color, *pc))
			{
				pl->setMetaData("SN_layer", look.layer);
				if (f.kind == brush::K_PIPE)
					pl->setMetaData("SN_diameter", f.size);
				holder->addChild(pl);
				len += lengthOf(piece);
				++parts;
			}
		}
		total = std::max(total, len);
	}
	if (!parts)
	{
		delete holder;
		return 0;
	}
	holder->setMetaData("SN_layer", look.layer);
	if (f.kind == brush::K_KERB)
		holder->setMetaData("SN_kerbHeight", f.size);
	else if (f.kind == brush::K_PIPE)
		holder->setMetaData("SN_diameter", f.size);
	else if (f.kind == brush::K_MARKING)
		holder->setMetaData("SN_markingWidth", f.size);
	Found g = f;
	g.length = total;
	holder->setName(QString("%1 %2  (%3)").arg(kind).arg(number).arg(textOf(g).section(", ", 1)));

	// the group of the results of this cloud: the one of the other tools when there is one
	const QString groupName = QString::fromUtf8("SLAM – %1").arg(pc->getName());
	ccHObject* group = m_groupId ? root->find(m_groupId) : nullptr;
	if (!group)
		for (ccHObject* g2 : edgeexport::resultGroups(m_app))
			if (!group && g2->getName() == groupName)
				group = g2;
	const bool groupNew = !group;
	if (groupNew)
	{
		group = new ccHObject(groupName);
		group->setMetaData("SN_results", true);
	}
	m_groupId = group->getUniqueID();
	bool subNew = false;
	ccHObject* sub = edgeexport::sublayer(group, look.layer, subNew);
	ccHObject* target = sub ? sub : group;
	target->addChild(holder);
	for (ccHObject* g3 = target; g3 && g3 != root; g3 = g3->getParent())
		g3->setEnabled(true);
	slamkit::addToDBShown(m_app, groupNew ? group : subNew ? sub : holder, pc, m_associatedWin, false, true, false, true);
	return holder->getUniqueID();
}

void BrushTool::commit()
{
	if (!active())
		return;
	const std::vector<Found> all = chosen();
	m_options.clear();
	m_option = -1;
	clearPreview();
	++m_batch;
	QString s;
	for (const Found& f : all)
		s += save(f);
	if (s.isEmpty())
	{
		updateUi();
		return;
	}
	setInfo(s + hintText());
	m_app->updateUI();
}

QString BrushTool::save(const Found& f)
{
	Done d;
	d.batch = m_batch;
	d.what = f;
	d.what.lines = linesOf(d.what);
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	if (d.what.lines.empty() || !root || !cloud())
		return QString();
	// does it go on from a line saved before? (the last ones first)
	int from = -1;
	Found joined;
	for (int i = int(m_done.size()) - 1; m_join->isChecked() && i >= 0 && from < 0 && i > int(m_done.size()) - 30; --i)
	{
		const Found& o = m_done[size_t(i)].what;
		if (m_done[size_t(i)].batch == m_batch || o.kind != d.what.kind || o.lines.size() != d.what.lines.size() || !root->find(m_done[size_t(i)].id))
			continue;
		if ((o.kind == brush::K_KERB || o.kind == brush::K_PIPE || o.kind == brush::K_MARKING) && std::fabs(o.size - d.what.size) > 0.02 + 0.35 * std::max(o.size, d.what.size))
			continue;
		joined = d.what;
		bool ok = true;
		for (size_t l = 0; ok && l < o.lines.size(); ++l)
		{
			const auto &a = o.lines[l].pieces, &b = d.what.lines[l].pieces;
			// at the first or the last piece of each
			bool hit = false;
			std::vector<Vertex> one;
			for (size_t x : {a.size() - 1, size_t(0)})
				for (size_t y : {size_t(0), b.size() - 1})
				{
					if (hit || a.empty() || b.empty() || o.lines[l].role != d.what.lines[l].role || !brush::joinPieces(a[x], b[y], one))
						continue;
					hit = true;
					std::vector<std::vector<Vertex>> p;
					for (size_t k = 0; k < a.size(); ++k)
						if (k != x)
							p.push_back(a[k]);
					p.push_back(one);
					for (size_t k = 0; k < b.size(); ++k)
						if (k != y)
							p.push_back(b[k]);
					joined.lines[l].pieces = p;
				}
			ok = hit;
		}
		if (ok)
			from = i;
	}
	const QString text = textOf(d.what);
	if (from >= 0)
	{
		const Done old = m_done[size_t(from)];
		joined.length = 0;
		for (const auto& p : joined.lines.front().pieces)
			joined.length += lengthOf(p);
		joined.size = (old.what.size * old.what.length + d.what.size * d.what.length) / std::max(1e-9, old.what.length + d.what.length);
		if (const unsigned id = addToDb(joined, old.number))
		{
			if (ccHObject* o = root->find(old.id))
				m_app->removeFromDB(o);
			d.what = joined, d.number = old.number, d.id = id;
			d.before = std::make_shared<Done>(old);
			m_done.erase(m_done.begin() + from);
			m_done.push_back(d);
			return T("Predĺžené: <b>%1</b>.<br>").arg(textOf(d.what));
		}
	}
	d.number = ++m_counter;
	d.id = addToDb(d.what, d.number);
	if (!d.id)
		return QString();
	m_done.push_back(d);
	return T("Uložené: <b>%1</b>.<br>").arg(text);
}

void BrushTool::discard()
{
	m_options.clear();
	m_option = -1;
	clearPreview();
	updateUi();
}

void BrushTool::undo()
{
	if (active())
	{
		discard();
		setInfo(T("Zahodené.<br>") + hintText());
		return;
	}
	ccHObject* root = m_app ? m_app->dbRootObject() : nullptr;
	// all the lines saved together
	QString s;
	int batch = 0;
	std::vector<Done> back;
	while (root && !m_done.empty() && (!batch || m_done.back().batch == batch))
	{
		const Done d = m_done.back();
		m_done.pop_back();
		ccHObject* o = root->find(d.id);
		if (!o)
			continue; // deleted by hand meanwhile
		batch = d.batch;
		const QString name = o->getName();
		m_app->removeFromDB(o);
		if (d.before)
		{
			Done b = *d.before;
			b.id = addToDb(b.what, b.number);
			if (b.id)
				back.push_back(b);
			s += T("Predĺženie vrátené: <b>%1</b>.<br>").arg(textOf(b.what));
		}
		else
			s += T("Odstránené: %1.<br>").arg(name);
	}
	std::sort(back.begin(), back.end(), [](const Done& a, const Done& b) { return a.batch < b.batch; });
	m_done.insert(m_done.end(), back.begin(), back.end());
	if (!batch)
	{
		updateUi();
		return;
	}
	setInfo(s + hintText());
	m_app->updateUI();
	if (m_associatedWin)
		m_associatedWin->redraw(false, false);
}

void BrushTool::setPaused(bool on)
{
	m_paused = on;
	m_painting = false;
	m_path.clear();
	if (m_over)
		m_over->path.clear(), m_over->cursorOn = false, m_over->update();
	slamkit::pauseMessage(m_associatedWin, on);
	m_bPause->setText(on ? T("Kresliť (medzerník)") : T("Pauza (medzerník)"));
	setInfo(on ? T("<b>Pauza</b> – štetec nekreslí. Otáčaj ľavým tlačidlom, dvojklik = stred otáčania.") : hintText());
	if (!on && active())
		showChosen();
}

void BrushTool::onKey(int key)
{
	if (m_busy || m_painting)
		return;
	if (key == Qt::Key_Space)
		setPaused(!m_paused);
	else if (key == Qt::Key_Return || key == Qt::Key_Enter)
		commit();
	else if (key == Qt::Key_Backspace)
		undo();
	else if (key == Qt::Key_Escape)
	{
		if (active())
			undo();
		else
			stop(true);
	}
	else if (key == Qt::Key_Tab)
	{
		if (m_options.size() > 1)
			choose((m_option + 1) % int(m_options.size()));
	}
	else if (key >= Qt::Key_1 && key <= Qt::Key_5)
	{
		if (size_t(key - Qt::Key_1) < m_options.size())
			choose(key - Qt::Key_1);
	}
	else if (key == Qt::Key_Plus || key == Qt::Key_Minus)
		m_width->setValue(m_width->value() + (key == Qt::Key_Plus ? 4 : -4));
}
