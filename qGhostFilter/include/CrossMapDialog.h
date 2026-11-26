#pragma once

#include "GhostCore.h"

#include <QDialog>
#include <QImage>
#include <QPointF>
#include <QWidget>

#include <array>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QRadioButton;

//! the ray-crossing map of a plane, drawn as an image; the user draws the mirror polygon on it
class MapView : public QWidget
{
	Q_OBJECT

public:
	enum Tool
	{
		AUTO = 0, //!< click into the bright area -> region found automatically
		RECT,     //!< drag a rectangle
		POLY      //!< click vertices, double-click / Enter closes
	};

	explicit MapView(QWidget* parent = nullptr);

	void setMap(const ghost::CrossMap* map, const std::vector<std::array<double, 2>>& marks);
	void setTool(Tool t);
	void setPolygon(const ghost::Polygon& poly);
	const ghost::Polygon& polygon() const { return m_poly; }
	void clearPolygon();
	//! closes the polygon being clicked (POLY tool); false if fewer than 3 vertices
	bool closePolygon();
	void removeLastVertex();
	void fitView();

Q_SIGNALS:
	void polygonChanged();
	void autoClicked(double u, double v);
	void cursorMoved(double u, double v);

protected:
	void paintEvent(QPaintEvent*) override;
	void mousePressEvent(QMouseEvent* e) override;
	void mouseMoveEvent(QMouseEvent* e) override;
	void mouseReleaseEvent(QMouseEvent* e) override;
	void mouseDoubleClickEvent(QMouseEvent* e) override;
	void wheelEvent(QWheelEvent* e) override;
	void resizeEvent(QResizeEvent*) override;

private:
	QPointF toScreen(double u, double v) const;
	void toPlane(const QPointF& p, double& u, double& v) const;
	void buildImage();

	const ghost::CrossMap* m_map = nullptr;
	std::vector<std::array<double, 2>> m_marks;
	QImage m_img;
	Tool m_tool = AUTO;
	ghost::Polygon m_poly;          //!< finished polygon
	ghost::Polygon m_draft;         //!< polygon being clicked
	bool m_dragRect = false;
	QPointF m_dragStart, m_mouse;
	bool m_panning = false;
	QPointF m_panStart;
	double m_cu = 0, m_cv = 0;  //!< view center (plane coordinates)
	double m_scale = 100;       //!< pixels per metre
	bool m_fitted = false;
};

//! modal dialog: crossing map + polygon tools + filter parameters
class CrossMapDialog : public QDialog
{
	Q_OBJECT

public:
	CrossMapDialog(QWidget* parent, const ghost::CrossMap& map, const std::vector<std::array<double, 2>>& marks, const QString& planeText);

	const ghost::Polygon& polygon() const;
	ghost::FilterParams filterParams() const;

protected:
	void keyPressEvent(QKeyEvent* e) override;

private:
	void onAutoClick(double u, double v);
	void updateInfo();
	int chosenSide() const;
	void loadSettings();
	void saveSettings() const;

	const ghost::CrossMap& m_map;
	MapView* m_view = nullptr;
	QRadioButton* m_toolAuto = nullptr;
	QRadioButton* m_toolRect = nullptr;
	QRadioButton* m_toolPoly = nullptr;
	QCheckBox* m_autoRect = nullptr;
	QDoubleSpinBox* m_autoThr = nullptr;
	QComboBox* m_side = nullptr;
	QDoubleSpinBox* m_buffer = nullptr;
	QDoubleSpinBox* m_eps = nullptr;
	QLabel* m_info = nullptr;
	QLabel* m_cursor = nullptr;
	QPushButton* m_ok = nullptr;
	double m_lastAutoU = 0, m_lastAutoV = 0;
	bool m_hasAuto = false;
};
