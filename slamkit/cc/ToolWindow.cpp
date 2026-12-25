#include "ToolWindow.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLayout>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QSpinBox>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <vector>

#include <QApplication>

namespace slamkit
{
namespace win
{
namespace
{
const char* kHeadName = "slamkit_head";

QString hintStyle(const QWidget* w)
{
	return dark(w) ? QStringLiteral("color: #a3adb8;") : QStringLiteral("color: #606060;");
}

bool styleEvent(const QEvent* e)
{
	return e->type() == QEvent::StyleChange || e->type() == QEvent::PaletteChange;
}
} // namespace

bool dark(const QWidget* w)
{
	// the dark style is a style sheet of the application: its text colour reaches the palette of a
	// widget once the widget is polished
	if (w)
		w->ensurePolished();
	const QPalette p = w ? w->palette() : QApplication::palette();
	return p.color(QPalette::WindowText).lightness() > p.color(QPalette::Window).lightness();
}

QString themed(QString html, const QWidget* w)
{
	if (dark(w))
		html.replace(QLatin1String("#c03030"), QLatin1String("#ff8a80")).replace(QLatin1String("#c06000"), QLatin1String("#ffb74d")).replace(QLatin1String("#606060"), QLatin1String("#a3adb8"));
	return html;
}

Hint::Hint(const QString& text, QWidget* parent)
    : QLabel(text, parent)
{
	setWordWrap(true);
	QFont f = font();
	f.setPointSizeF(f.pointSizeF() * 0.92);
	setFont(f);
	restyle();
}

void Hint::restyle()
{
	// asked of the parent: the own palette already holds the grey
	const QString s = hintStyle(parentWidget());
	if (styleSheet() != s)
		setStyleSheet(s);
}

void Hint::changeEvent(QEvent* e)
{
	QLabel::changeEvent(e);
	if (styleEvent(e) || e->type() == QEvent::ParentChange)
		restyle();
}

InfoBox::InfoBox(QWidget* parent)
    : QLabel(parent)
{
	setWordWrap(true);
	setTextFormat(Qt::RichText);
	setObjectName("slamkit_info");
	setStyleSheet("QLabel#slamkit_info { border: 1px solid #8a94a0; border-radius: 4px; padding: 6px; }");
}

void InfoBox::setHtml(const QString& html)
{
	m_html = html;
	setText(themed(html, this));
}

void InfoBox::changeEvent(QEvent* e)
{
	QLabel::changeEvent(e);
	if (styleEvent(e) && !m_html.isEmpty())
	{
		const QString t = themed(m_html, this);
		if (t != text())
			setText(t);
	}
}

QToolButton* toggle(const QString& text, const QString& tip)
{
	auto* b = new QToolButton;
	b->setText(text);
	b->setToolTip(tip);
	b->setCheckable(true);
	b->setToolButtonStyle(Qt::ToolButtonTextOnly);
	b->setFocusPolicy(Qt::NoFocus);
	b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
	b->setMinimumHeight(28);
	b->setStyleSheet("QToolButton:checked { background-color: #2f7fd0; color: white; font-weight: bold; border: 1px solid #1f5f9f; border-radius: 3px; }");
	return b;
}

QPushButton* primary(const QString& text, const QString& tip)
{
	auto* b = new QPushButton(text);
	b->setToolTip(tip);
	b->setStyleSheet("QPushButton:enabled { background-color: #2e8b57; color: white; font-weight: bold; border: 1px solid #1f6a40; border-radius: 3px; padding: 5px 10px; }");
	return b;
}

QWidget* line()
{
	auto* l = new QFrame;
	l->setFrameShape(QFrame::HLine);
	l->setFrameShadow(QFrame::Sunken);
	return l;
}

QPushButton* endButton(const std::function<void()>& end, const QString& tip)
{
	auto* b = new QPushButton(QString::fromUtf8("✕ Ukončiť"));
	b->setToolTip(tip.isEmpty() ? QString::fromUtf8("Ukončí nástroj a zavrie toto okno.") : tip);
	b->setFocusPolicy(Qt::NoFocus);
	b->setAutoDefault(false);
	b->setStyleSheet("QPushButton { background-color: #b8433c; color: white; font-weight: bold; border: 1px solid #8a2f2a; border-radius: 3px; padding: 5px 10px; }"
	                 "QPushButton:hover { background-color: #cf5148; }"
	                 "QPushButton:pressed { background-color: #97352f; }");
	QObject::connect(b, &QPushButton::clicked, b, [end] { end(); });
	return b;
}

QWidget* head(const QString& name, const std::function<void()>& openSettings, const QString& tip, const std::function<void()>& end, const QString& endTip)
{
	auto* w = new QWidget;
	w->setObjectName(kHeadName);
	auto* h = new QHBoxLayout(w);
	h->setContentsMargins(0, 0, 0, 0);
	h->addWidget(new QLabel("<b>" + name.toHtmlEscaped() + "</b>"));
	h->addStretch();
	if (openSettings)
	{
		auto* b = new QPushButton(QString::fromUtf8("Nastavenia…"));
		b->setFocusPolicy(Qt::NoFocus);
		b->setToolTip(tip);
		QObject::connect(b, &QPushButton::clicked, b, [openSettings] { openSettings(); });
		h->addWidget(b);
	}
	if (end)
		h->addWidget(endButton(end, endTip));
	return w;
}

Section::Section(const QString& title, QWidget* body, const QString& key, bool openDefault, std::function<void()> resized)
    : m_head(new QToolButton)
    , m_body(body)
{
	auto* l = new QVBoxLayout(this);
	l->setContentsMargins(0, 0, 0, 0);
	l->setSpacing(2);
	m_head->setText(title);
	m_head->setCheckable(true);
	m_head->setFocusPolicy(Qt::NoFocus);
	m_head->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
	m_head->setStyleSheet("QToolButton { border: none; background: transparent; font-weight: bold; }");
	const bool open = QSettings().value(key, openDefault).toBool();
	m_head->setChecked(open);
	m_head->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
	l->addWidget(m_head);
	l->addWidget(body);
	body->setVisible(open);
	QObject::connect(m_head, &QToolButton::toggled, this, [this, key, resized](bool on) {
		m_head->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
		m_body->setVisible(on);
		QSettings().setValue(key, on);
		if (resized)
		{
			resized();
			// once more when Qt has laid everything out
			QTimer::singleShot(0, this, [resized] { resized(); });
		}
	});
}

void Section::setTitle(const QString& title)
{
	m_head->setText(title);
}

bool Section::isOpen() const
{
	return m_head->isChecked();
}

SettingsDialog::SettingsDialog(const QString& name, QWidget* panel, const std::function<void()>& defaults)
    : QDialog(panel)
    , m_panel(panel)
    , m_tabs(new QTabWidget)
{
	setWindowTitle(QString::fromUtf8("Nastavenia – ") + name);
	auto* v = new QVBoxLayout(this);
	v->addWidget(m_tabs);
	auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	slovakButtons(box, QString::fromUtf8("Použiť"));
	QObject::connect(box, &QDialogButtonBox::accepted, this, &QDialog::accept);
	QObject::connect(box, &QDialogButtonBox::rejected, this, &QDialog::reject);
	if (defaults)
	{
		auto* def = box->addButton(QString::fromUtf8("Predvolené hodnoty"), QDialogButtonBox::ResetRole);
		QObject::connect(def, &QPushButton::clicked, this, [defaults] { defaults(); });
	}
	v->addWidget(box);
}

QFormLayout* SettingsDialog::page(const QString& title)
{
	auto* w = new QWidget;
	auto* f = new QFormLayout(w);
	f->setLabelAlignment(Qt::AlignRight);
	m_tabs->addTab(w, title);
	return f;
}

void SettingsDialog::addPage(QWidget* w, const QString& title)
{
	m_tabs->addTab(w, title);
}

void SettingsDialog::showPage(int index, bool on)
{
	m_tabs->setTabVisible(index, on);
}

void SettingsDialog::selectPage(int index)
{
	m_tabs->setCurrentIndex(index);
}

bool SettingsDialog::run()
{
	adjustSize();
	const QPoint at = m_panel->mapToGlobal(QPoint(0, 0));
	if (at.x() - width() - 24 > 0)
		move(at.x() - width() - 24, at.y());
	return exec() == QDialog::Accepted;
}

std::function<void()> snapshot(QWidget* root, bool all)
{
	std::vector<std::function<void()>> put;
	const QList<QWidget*> ws = root->findChildren<QWidget*>();
	for (QWidget* w : ws)
	{
		if (!all && w->property("slamkit_skip").toBool())
			continue;
		if (auto* d = qobject_cast<QDoubleSpinBox*>(w))
			put.push_back([d, x = d->value()] { d->setValue(x); });
		else if (auto* i = qobject_cast<QSpinBox*>(w))
			put.push_back([i, x = i->value()] { i->setValue(x); });
		else if (auto* c = qobject_cast<QComboBox*>(w))
			put.push_back([c, x = c->currentIndex()] { c->setCurrentIndex(x); });
		else if (auto* b = qobject_cast<QCheckBox*>(w))
			put.push_back([b, x = b->isChecked()] { b->setChecked(x); });
		else if (auto* r = qobject_cast<QRadioButton*>(w); r && r->isChecked())
			put.push_back([r] { r->setChecked(true); });
	}
	return [put] {
		for (const auto& f : put)
			f();
	};
}

void slovakButtons(QDialogButtonBox* box, const QString& ok)
{
	const struct
	{
		QDialogButtonBox::StandardButton b;
		QString t;
	} texts[] = {{QDialogButtonBox::Ok, ok},
	             {QDialogButtonBox::Cancel, QString::fromUtf8("Zrušiť")},
	             {QDialogButtonBox::Close, QString::fromUtf8("Zavrieť")},
	             {QDialogButtonBox::RestoreDefaults, QString::fromUtf8("Predvolené hodnoty")}};
	for (const auto& t : texts)
		if (QPushButton* p = box->button(t.b); p && !t.t.isEmpty())
			p->setText(t.t);
}

QScrollArea* plainScroll(QWidget* content)
{
	auto* s = new QScrollArea;
	s->setObjectName("slamkit_scroll");
	s->setWidget(content);
	s->setWidgetResizable(true);
	s->setFrameShape(QFrame::NoFrame);
	// the dark / light style sheets of CloudCompare add a border and a padding: the content would not
	// fit into a window of its own size
	s->setStyleSheet("QScrollArea#slamkit_scroll { border: none; padding: 0px; margin: 0px; }");
	return s;
}

QScrollArea* wrap(QWidget* window, QWidget* content)
{
	auto* s = plainScroll(content);
	auto* outer = new QVBoxLayout(window);
	outer->setContentsMargins(0, 0, 0, 0);
	outer->setSpacing(0);
	// the head does not scroll away in a low window: "Ukončiť" is always there
	QLayout* in = content->layout();
	if (QWidget* top = in && in->count() ? in->itemAt(0)->widget() : nullptr; top && top->objectName() == kHeadName)
	{
		in->removeWidget(top);
		QMargins m = in->contentsMargins();
		top->layout()->setContentsMargins(m.left(), m.top(), m.right(), 0);
		m.setTop(in->spacing());
		in->setContentsMargins(m);
		outer->addWidget(top);
	}
	outer->addWidget(s, 1);
	return s;
}

void fit(QWidget* window, QScrollArea* scroll, QWidget* content, int viewHeight)
{
	if (!window || !scroll || !content)
		return;
	content->ensurePolished();
	// what was hidden just now (a closed section): the layouts above it hear of it only with the next
	// event, until then they would give the former size. From the innermost widgets up.
	const QList<QWidget*> inner = content->findChildren<QWidget*>();
	for (auto it = inner.crbegin(); it != inner.crend(); ++it)
		if ((*it)->layout())
			(*it)->updateGeometry();
	if (content->layout())
		content->layout()->activate();
	QSize want = content->sizeHint().expandedTo(content->minimumSizeHint()).expandedTo(content->minimumSize());
	if (QLayout* l = content->layout(); l && l->hasHeightForWidth())
		want.setHeight(l->totalHeightForWidth(want.width() + 2)); // the wrapped text as high as it really is (width as below)
	if (const QWidget* top = window->findChild<QWidget*>(kHeadName, Qt::FindDirectChildrenOnly))
		want = QSize(std::max(want.width(), top->sizeHint().width()), want.height() + top->sizeHint().height());
	const int maxH = viewHeight > 0 ? std::max(200, viewHeight - 16) : 4000;
	const bool bar = want.height() + 2 > maxH;
	const int right = window->x() + window->width();
	window->setMinimumSize(0, 0);
	window->setMaximumSize(QWIDGETSIZE_MAX, maxH);
	window->resize(want.width() + (bar ? scroll->verticalScrollBar()->sizeHint().width() : 0) + 2, std::min(want.height() + 2, maxH));
	// the window sits in the right corner: it grows to the left (the scroll bar)
	if (window->isVisible() && window->x() + window->width() != right)
		window->move(right - window->width(), window->y());
}
} // namespace win
} // namespace slamkit
