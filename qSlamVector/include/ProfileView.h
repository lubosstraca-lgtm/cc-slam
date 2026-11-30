#pragma once
// 2D view of a cut through the cloud (cross-section of a line, longitudinal profile of a section):
// points in metres (u to the right, v up, same scale on both axes), zoom with the wheel, pan by
// dragging, clicks reported in metres. Overlays: markers, polylines, a measured segment, a box.

#include <QPointF>
#include <QRectF>
#include <QWidget>

#include <functional>
#include <vector>

class ProfileView : public QWidget
{
public:
	struct Pt
	{
		float u, v;
		unsigned rgb; //!< 0xRRGGBB
	};

	explicit ProfileView(QWidget* parent = nullptr);

	void setPoints(std::vector<Pt> pts, bool refit = true);
	const std::vector<Pt>& points() const { return m_pts; }
	void fit();
	//! label of the vertical axis (e.g. global height) from v
	void setVLabel(std::function<double(double)> f) { m_vLabel = std::move(f); update(); }

	// overlays
	std::vector<QPointF> markers;                 //!< numbered points (picked anchors)
	std::vector<std::vector<QPointF>> polylines;  //!< finished polylines
	std::vector<QPointF> current;                 //!< polyline being drawn
	std::vector<QPointF> measure;                 //!< 0 - 2 points
	QRectF box;                                   //!< optional rectangle (null = none)
	QString hud;                                  //!< text in the top-left corner

	//! nearest point of the cloud within `px` screen pixels of (u, v); false if none
	bool nearestPoint(double u, double v, double px, QPointF& out) const;

	//! left click (not a drag) and right click, in metres
	std::function<void(double u, double v, Qt::MouseButton b, Qt::KeyboardModifiers m)> onClick;
	std::function<void(double u, double v)> onMove;

protected:
	void paintEvent(QPaintEvent*) override;
	void wheelEvent(QWheelEvent* e) override;
	void mousePressEvent(QMouseEvent* e) override;
	void mouseMoveEvent(QMouseEvent* e) override;
	void mouseReleaseEvent(QMouseEvent* e) override;
	void resizeEvent(QResizeEvent*) override;

private:
	QPointF toScreen(double u, double v) const;
	QPointF toWorld(const QPointF& s) const;

	std::vector<Pt> m_pts;
	double m_scale = 100;     //!< pixels per metre
	QPointF m_centre;         //!< world point in the middle of the widget
	QRectF m_extent;
	bool m_fitPending = true;
	std::function<double(double)> m_vLabel;
	// mouse
	QPoint m_press;
	QPointF m_pressCentre;
	bool m_dragging = false;
	Qt::MouseButton m_button = Qt::NoButton;
	QPointF m_mouseWorld;
	bool m_mouseIn = false;
};
