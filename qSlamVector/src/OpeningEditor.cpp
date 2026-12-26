#include "OpeningEditor.h"
#include "ToolWindow.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QPushButton>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

using edgecore::Opening;
using edgecore::WallImage;

namespace
{
//! Enter, Esc, Delete... belong to the window whatever has the focus
class Window : public QDialog
{
public:
	using QDialog::QDialog;
	std::function<bool(QKeyEvent*)> onKey;

protected:
	void keyPressEvent(QKeyEvent* e) override
	{
		if (!onKey || !onKey(e))
			QDialog::keyPressEvent(e);
	}
};
} // namespace

bool editOpenings(QWidget* parent, const WallImage& img, std::vector<ProfileView::Pt> wall, std::vector<ProfileView::Pt> around, double lift, double minSize,
                  std::vector<Opening>& list)
{
	namespace win = slamkit::win;
	Window dlg(parent);
	dlg.setWindowTitle(QString::fromUtf8("Otvory v stene – %1 × %2 m").arg(img.u1() - img.u0(), 0, 'f', 2).arg(img.v1() - img.v0(), 0, 'f', 2));
	dlg.resize(1100, 640);
	auto* v = new QVBoxLayout(&dlg);
	auto* view = new ProfileView;
	view->fatPoints = true;

	auto* btnDraw = win::toggle(QString::fromUtf8("Nakresliť obdĺžnik"),
	                            QString::fromUtf8("Ťahaním z rohu do rohu. Pre otvor, ktorý klik nenájde (zakrytý kríkom, bez okraja)."));
	auto* btnKind = new QPushButton(QString::fromUtf8("Dvere / okno"));
	btnKind->setToolTip(QString::fromUtf8("Zmení druh označeného otvoru. Inak sú dvere to, čo siaha po spodok steny."));
	auto* btnDel = new QPushButton(QString::fromUtf8("Zmazať (Delete)"));
	btnDel->setToolTip(QString::fromUtf8("Zmaže označený otvor"));
	auto* btnUndo = new QPushButton(QString::fromUtf8("Späť (⌫)"));
	btnUndo->setToolTip(QString::fromUtf8("Vráti poslednú zmenu (Backspace alebo Ctrl + Z)"));
	auto* snap = new QCheckBox(QString::fromUtf8("Prichytiť na okraj steny"));
	snap->setChecked(true);
	snap->setToolTip(QString::fromUtf8("Pustená strana alebo roh preskočí na okraj bodov steny, ak je do 5 cm"));
	auto* behind = new QCheckBox(QString::fromUtf8("Aj body pred a za stenou"));
	behind->setChecked(!around.empty());
	behind->setEnabled(!around.empty());
	behind->setToolTip(QString::fromUtf8("Modré: do 60 cm za stenou (rám okna, ostenie). Oranžové: do 60 cm pred stenou (krík, zvod)."));
	auto* row = new QHBoxLayout;
	btnDraw->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
	row->addWidget(btnDraw);
	row->addWidget(btnKind);
	row->addWidget(btnDel);
	row->addWidget(btnUndo);
	row->addSpacing(12);
	row->addWidget(snap);
	row->addWidget(behind);
	row->addStretch();
	v->addLayout(row);
	v->addWidget(view, 1);
	auto* info = new QLabel;
	info->setWordWrap(true);
	info->setMinimumHeight(2 * info->fontMetrics().lineSpacing() + 4);
	v->addWidget(info);
	auto* bottom = new QHBoxLayout;
	bottom->addWidget(new win::Hint(QString::fromUtf8("Koliesko = zväčšiť, ťahanie mimo otvorov = posun, Delete = zmazať, ⌫ = späť")));
	bottom->addStretch();
	auto* ok = win::primary(QString::fromUtf8("Hotovo (Enter)"), QString::fromUtf8("Nakreslí otvory do mračna"));
	ok->setMinimumHeight(27);
	auto* cancel = new QPushButton(QString::fromUtf8("Zrušiť (Esc)"));
	bottom->addWidget(ok);
	bottom->addWidget(cancel);
	v->addLayout(bottom);
	for (QPushButton* b : {btnKind, btnDel, btnUndo, ok, cancel})
		b->setFocusPolicy(Qt::NoFocus), b->setAutoDefault(false);
	for (QCheckBox* c : {snap, behind})
		c->setFocusPolicy(Qt::NoFocus);

	std::vector<Opening> now = list;
	std::vector<std::vector<Opening>> undo;
	int sel = -1;
	// what is being dragged: the sides that move with the cursor
	struct Drag
	{
		int item = -1; //!< -2 = a new rectangle
		bool side[4] = {false, false, false, false}; //!< WallImage::Side
		std::vector<Opening> before;
		double u = 0, v = 0; //!< new rectangle: the first corner
	} drag;
	Opening draft;

	auto show = [&](const QString& text = QString()) {
		view->rects.clear();
		int doors = 0, windows = 0;
		for (size_t i = 0; i < now.size(); ++i)
		{
			const Opening& o = now[i];
			ProfileView::Rect r;
			r.r = QRectF(QPointF(o.u0, o.v0), QPointF(o.u1, o.v1));
			r.selected = int(i) == sel;
			r.label = QString::fromUtf8("%1\n%2 × %3 m").arg(QString::fromUtf8(o.door ? "dvere" : "okno")).arg(o.width, 0, 'f', 2).arg(o.height, 0, 'f', 2);
			view->rects.push_back(r);
			++(o.door ? doors : windows);
		}
		if (drag.item == -2)
		{
			ProfileView::Rect r;
			r.r = QRectF(QPointF(draft.u0, draft.v0), QPointF(draft.u1, draft.v1));
			r.draft = true;
			view->rects.push_back(r);
		}
		const bool has = sel >= 0 && size_t(sel) < now.size();
		btnKind->setEnabled(has);
		btnDel->setEnabled(has);
		btnUndo->setEnabled(!undo.empty());
		QString t = text;
		if (t.isEmpty() && has)
			t = QString::fromUtf8("Označené: %1 %2 × %3 m, spodok %4 m nad spodkom steny. Ťahaj <b>roh</b> alebo <b>stranu</b>.")
			        .arg(QString::fromUtf8(now[size_t(sel)].door ? "dvere" : "okno"))
			        .arg(now[size_t(sel)].width, 0, 'f', 3)
			        .arg(now[size_t(sel)].height, 0, 'f', 3)
			        .arg(now[size_t(sel)].sill, 0, 'f', 3);
		if (t.isEmpty())
			t = btnDraw->isChecked() ? QString::fromUtf8("Ťahaj myšou z jedného <b>rohu</b> otvoru do druhého.")
			                         : QString::fromUtf8("Klikni <b>do otvoru</b> a nakreslí sa. Klik na nakreslený otvor ho označí na úpravu.");
		info->setText(t + QString::fromUtf8("<br>Dvere: %1, okná: %2.").arg(doors).arg(windows));
		view->update();
	};
	auto remember = [&](const std::vector<Opening>& before) {
		undo.push_back(before);
		if (undo.size() > 100)
			undo.erase(undo.begin());
	};
	auto stepBack = [&]() {
		if (undo.empty())
			return;
		now = undo.back();
		undo.pop_back();
		sel = -1;
		show();
	};
	auto erase = [&]() {
		if (sel < 0 || size_t(sel) >= now.size())
			return;
		remember(now);
		now.erase(now.begin() + sel);
		sel = -1;
		show();
	};
	auto inside = [&](double a, double b) {
		// the smallest one under the cursor
		int best = -1;
		double area = 1e300;
		for (size_t i = 0; i < now.size(); ++i)
		{
			const Opening& o = now[i];
			if (a >= o.u0 && a <= o.u1 && b >= o.v0 && b <= o.v1 && o.width * o.height < area)
				area = o.width * o.height, best = int(i);
		}
		return best;
	};
	// the sides of the opening `i` under the cursor (two = a corner)
	auto grip = [&](int i, double a, double b, bool side[4]) {
		const Opening& o = now[size_t(i)];
		const double r = 8.0 * view->pixel();
		const bool inU = a > o.u0 - r && a < o.u1 + r, inV = b > o.v0 - r && b < o.v1 + r;
		side[WallImage::S_LEFT] = inV && std::fabs(a - o.u0) < r;
		side[WallImage::S_RIGHT] = inV && std::fabs(a - o.u1) < r && !side[WallImage::S_LEFT];
		side[WallImage::S_BOTTOM] = inU && std::fabs(b - o.v0) < r;
		side[WallImage::S_TOP] = inU && std::fabs(b - o.v1) < r && !side[WallImage::S_BOTTOM];
		return side[0] || side[1] || side[2] || side[3];
	};
	auto gripAny = [&](double a, double b, bool side[4]) {
		if (sel >= 0 && size_t(sel) < now.size() && grip(sel, a, b, side))
			return sel;
		for (size_t i = 0; i < now.size(); ++i)
			if (grip(int(i), a, b, side))
				return int(i);
		return -1;
	};

	view->onPress = [&](double a, double b) {
		drag = Drag{};
		if (btnDraw->isChecked())
		{
			drag.item = -2, drag.u = a, drag.v = b;
			draft = Opening{};
			draft.u0 = draft.u1 = a, draft.v0 = draft.v1 = b;
			return true;
		}
		bool side[4];
		const int i = gripAny(a, b, side);
		if (i < 0)
			return false;
		drag.item = i;
		std::copy(side, side + 4, drag.side);
		drag.before = now;
		return true;
	};
	view->onDrag = [&](double a, double b) {
		if (drag.item == -2)
		{
			draft.u0 = std::min(drag.u, a), draft.u1 = std::max(drag.u, a), draft.v0 = std::min(drag.v, b), draft.v1 = std::max(drag.v, b);
			show(QString::fromUtf8("%1 × %2 m").arg(draft.u1 - draft.u0, 0, 'f', 2).arg(draft.v1 - draft.v0, 0, 'f', 2));
			return;
		}
		if (drag.item < 0 || size_t(drag.item) >= now.size())
			return;
		sel = drag.item;
		Opening& o = now[size_t(sel)];
		const Opening& s = drag.before[size_t(sel)];
		const double least = 0.05; // a side does not cross the opposite one
		if (drag.side[WallImage::S_LEFT])
			o.u0 = std::min(a, s.u1 - least);
		if (drag.side[WallImage::S_RIGHT])
			o.u1 = std::max(a, s.u0 + least);
		if (drag.side[WallImage::S_BOTTOM])
			o.v0 = std::min(b, s.v1 - least);
		if (drag.side[WallImage::S_TOP])
			o.v1 = std::max(b, s.v0 + least);
		const bool door = o.door;
		img.finish(o);
		if (!drag.side[WallImage::S_BOTTOM])
			o.door = door;
		show();
	};
	view->onDrop = [&](double, double) {
		const int item = drag.item;
		drag.item = -1;
		if (item == -2)
		{
			btnDraw->setChecked(false);
			if (draft.u1 - draft.u0 < 0.05 || draft.v1 - draft.v0 < 0.05)
			{
				show();
				return;
			}
			remember(now);
			if (snap->isChecked())
				img.snapAll(draft, 0.05);
			img.finish(draft);
			now.push_back(draft);
			sel = int(now.size()) - 1;
			show();
			return;
		}
		if (item < 0 || size_t(item) >= now.size())
			return;
		remember(drag.before);
		Opening& o = now[size_t(item)];
		if (snap->isChecked())
		{
			const Opening q = o;
			if (drag.side[WallImage::S_LEFT])
				o.u0 = img.snap(WallImage::S_LEFT, q.u0, q.v0, q.v1, 0.05);
			if (drag.side[WallImage::S_RIGHT])
				o.u1 = img.snap(WallImage::S_RIGHT, q.u1, q.v0, q.v1, 0.05);
			if (drag.side[WallImage::S_BOTTOM])
				o.v0 = img.snap(WallImage::S_BOTTOM, q.v0, q.u0, q.u1, 0.05);
			if (drag.side[WallImage::S_TOP])
				o.v1 = img.snap(WallImage::S_TOP, q.v1, q.u0, q.u1, 0.05);
		}
		const bool door = o.door;
		img.finish(o);
		if (!drag.side[WallImage::S_BOTTOM])
			o.door = door;
		show();
	};
	view->onClick = [&](double a, double b, Qt::MouseButton button, Qt::KeyboardModifiers) {
		drag.item = -1;
		if (button != Qt::LeftButton || btnDraw->isChecked())
			return;
		bool side[4];
		int hit = gripAny(a, b, side);
		if (hit < 0)
			hit = inside(a, b);
		if (hit >= 0)
		{
			sel = hit;
			show();
			return;
		}
		Opening o;
		QApplication::setOverrideCursor(Qt::WaitCursor);
		const bool found = img.holeAt(a, b, std::min(0.2, minSize), o);
		QApplication::restoreOverrideCursor();
		if (!found)
		{
			sel = -1;
			show(QString::fromUtf8("<font color='#c03030'>Tu ohraničený otvor nevidno.</font> Klikni do prázdneho miesta v stene alebo zapni <b>Nakresliť obdĺžnik</b>."));
			return;
		}
		remember(now);
		now.push_back(o);
		sel = int(now.size()) - 1;
		show();
	};
	view->onMove = [&](double a, double b) {
		if (btnDraw->isChecked())
			return;
		bool side[4];
		if (drag.item >= 0)
			return;
		if (gripAny(a, b, side) < 0)
		{
			view->setCursor(inside(a, b) >= 0 ? Qt::PointingHandCursor : Qt::CrossCursor);
			return;
		}
		const bool h = side[WallImage::S_LEFT] || side[WallImage::S_RIGHT], w = side[WallImage::S_BOTTOM] || side[WallImage::S_TOP];
		const bool falling = (side[WallImage::S_LEFT] && side[WallImage::S_TOP]) || (side[WallImage::S_RIGHT] && side[WallImage::S_BOTTOM]);
		view->setCursor(h && w ? (falling ? Qt::SizeFDiagCursor : Qt::SizeBDiagCursor) : h ? Qt::SizeHorCursor : Qt::SizeVerCursor);
	};

	auto points = [&](bool refit) {
		std::vector<ProfileView::Pt> all;
		if (behind->isChecked())
			all = around;
		all.insert(all.end(), wall.begin(), wall.end()); // the wall over the rest
		view->setPoints(std::move(all), refit);
	};
	view->setVLabel([lift](double h) { return h + lift; });
	points(true);
	QObject::connect(behind, &QCheckBox::toggled, &dlg, [&](bool) { points(false); });
	QObject::connect(btnDraw, &QToolButton::toggled, &dlg, [&](bool) {
		view->setCursor(Qt::CrossCursor);
		sel = -1;
		show();
	});
	QObject::connect(btnDel, &QPushButton::clicked, &dlg, erase);
	QObject::connect(btnUndo, &QPushButton::clicked, &dlg, stepBack);
	QObject::connect(btnKind, &QPushButton::clicked, &dlg, [&]() {
		if (sel < 0 || size_t(sel) >= now.size())
			return;
		remember(now);
		now[size_t(sel)].door = !now[size_t(sel)].door;
		show();
	});
	QObject::connect(ok, &QPushButton::clicked, &dlg, &QDialog::accept);
	QObject::connect(cancel, &QPushButton::clicked, &dlg, &QDialog::reject);
	dlg.onKey = [&](QKeyEvent* e) {
		switch (e->key())
		{
		case Qt::Key_Return:
		case Qt::Key_Enter:
			dlg.accept();
			return true;
		case Qt::Key_Delete:
			erase();
			return true;
		case Qt::Key_Backspace:
			stepBack();
			return true;
		case Qt::Key_Z:
			if (!(e->modifiers() & Qt::ControlModifier))
				return false;
			stepBack();
			return true;
		case Qt::Key_Escape:
			if (btnDraw->isChecked()) // first out of the drawing
			{
				btnDraw->setChecked(false);
				return true;
			}
			return false; // the dialog closes
		default:
			return false;
		}
	};
	show();
	view->setFocus();
	if (dlg.exec() != QDialog::Accepted)
		return false;
	std::sort(now.begin(), now.end(), [](const Opening& a, const Opening& b) { return a.u0 < b.u0; });
	for (Opening& o : now)
		o.uncertain = false; // looked at by the user
	list = std::move(now);
	return true;
}
