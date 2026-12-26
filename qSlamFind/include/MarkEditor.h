#pragma once
// SLAM find: the mark of the example in the 3D view, changed by dragging its handles, and the brush that
// takes points out of it or adds them. Painted in a transparent widget over the view: nothing of a big cloud
// has to be drawn again while the mouse moves.

#include "PatternFind.h"

#include <QObject>
#include <QPointF>

#include <array>
#include <functional>
#include <vector>

class ccGLWindowInterface;
class QMouseEvent;
class QWidget;

class MarkEditor : public QObject
{
public:
	using Line = std::vector<std::array<double, 3>>;
	enum Mode
	{
		M_HANDLES = 0,
		M_RUB_OUT = 1,
		M_ADD = 2
	};

	explicit MarkEditor(QObject* parent = nullptr);
	~MarkEditor() override;

	//! works in this view (null = ends)
	void attach(ccGLWindowInterface* win);
	//! the mark to be shown and changed (null = none) and lines drawn with it (what would be drawn)
	void show(const patfind::Region* region, const std::vector<Line>& figure = {});
	void setMode(int mode);
	int mode() const { return m_mode; }
	void setBrush(double diameterPx);
	double brush() const { return m_brush; }

	//! the mark was changed; done = the button was released
	std::function<void(const patfind::Region&, bool done)> onChange;
	//! a stroke of the brush (Qt logical pixels)
	std::function<void(const std::vector<QPointF>&)> onStroke;
	//! the brush was changed by the wheel
	std::function<void(double)> onBrush;
	//! the clicks belong to somebody else now
	std::function<bool()> paused;

protected:
	bool eventFilter(QObject* obj, QEvent* e) override;

private:
	enum What
	{
		H_NONE = -1,
		H_MOVE,
		H_LENGTH_MORE, //!< the side in the direction of the length
		H_LENGTH_LESS,
		H_WIDTH_MORE,
		H_WIDTH_LESS,
		H_RADIUS,
		H_TOP,
		H_BOTTOM,
		H_TURN
	};
	struct Handle
	{
		int what;
		std::array<double, 3> at, axis; //!< axis: the direction it can be pulled in (MOVE, TURN: none)
	};
	class Over;

	void frame(std::array<double, 3>& a, std::array<double, 3>& b) const;
	std::vector<Handle> handles() const;
	std::vector<Line> wires() const;
	bool mouse(QMouseEvent* m);
	int hit(const QPointF& p, Handle& h) const;
	void drag(const QPointF& p);
	bool onScreen(const std::array<double, 3>& v, QPointF& p) const;
	bool ray(const QPointF& p, double from[3], double dir[3]) const;
	void refresh();

	ccGLWindowInterface* m_win = nullptr;
	QWidget* m_view = nullptr;
	Over* m_over = nullptr;
	bool m_on = false;
	patfind::Region m_region, m_start;
	std::vector<Line> m_figure;
	int m_mode = M_HANDLES;
	double m_brush = 26;
	Handle m_grab{H_NONE, {0, 0, 0}, {0, 0, 0}};
	QPointF m_from;
	int m_hover = H_NONE;
	std::array<double, 3> m_hoverAt{{0, 0, 0}};
	bool m_painting = false, m_cursorOn = false;
	QPointF m_cursor;
	std::vector<QPointF> m_path;
};
