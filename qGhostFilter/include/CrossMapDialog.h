#pragma once

#include "GhostCore.h"

#include <QDialog>
#include <QImage>
#include <QPointF>
#include <QWidget>

#include <array>
#include <functional>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QRadioButton;

//! the ray-crossing map of a plane, drawn as an image; the user draws mirror outlines on it
class MapView : public QWidget
{
	Q_OBJECT

public:
	enum Tool
	{
		AUTO = 0, //!< click into the bright area -> region found automatically (click inside an outline selects it)
		RECT,     //!< drag a rectangle
		POLY      //!< click vertices, double-click / Enter closes
	};

	explicit MapView(QWidget* parent = nullptr);

	void setMap(const ghost::CrossMap* map, const std::vector<std::array<double, 2>>& marks);
	void setTool(Tool t);
	//! outlines to draw (owned by the dialog), which of them are axis-aligned rectangles, the selected one (-1 none)
	void setOutlines(const std::vector<ghost::Polygon>* outlines, const std::vector<bool>* rects, const std::vector<ghost::Polygon>* openings,
	                 int selected);
	bool hasDraft() const { return !m_draft.empty(); }
	void cancelDraft();
	//! closes the polygon being clicked (POLY tool); false if fewer than 3 vertices
	bool closeDraft();
	void removeLastVertex();
	void fitView();

Q_SIGNALS:
	void outlineDrawn(const ghost::Polygon& poly);
	//! a vertex / edge of the selected outline was dragged
	void outlineEdited(int index, const ghost::Polygon& poly);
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
	//! handles of the selected outline: vertices (and edge midpoints of a rectangle)
	std::vector<QPointF> handles() const;
	void applyDrag(double u, double v);

	const ghost::CrossMap* m_map = nullptr;
	std::vector<std::array<double, 2>> m_marks;
	QImage m_img;
	Tool m_tool = AUTO;
	const std::vector<ghost::Polygon>* m_outlines = nullptr;
	const std::vector<bool>* m_rects = nullptr;
	const std::vector<ghost::Polygon>* m_openings = nullptr;
	int m_selected = -1;
	int m_dragHandle = -1;   //!< handle being dragged (see handles())
	ghost::Polygon m_editPoly; //!< the selected outline while it is dragged
	ghost::Polygon m_draft; //!< polygon being clicked
	bool m_dragRect = false;
	QPointF m_dragStart, m_mouse;
	bool m_panning = false;
	QPointF m_panStart;
	double m_cu = 0, m_cv = 0; //!< view center (plane coordinates)
	double m_scale = 100;      //!< pixels per metre
	bool m_fitted = false;
};

//! crossing map + outline tools + filter parameters (shown non-modally: the 3D view stays usable)
class CrossMapDialog : public QDialog
{
	Q_OBJECT

public:
	struct Callbacks
	{
		//! automatic suggestions (mirrors, rejected openings); false = cancelled / failed
		std::function<bool(std::vector<ghost::Suggestion>&, std::vector<ghost::Suggestion>&)> suggest;
		//! preview of the ghosts in the 3D view; returns the number of ghost points (-1 = failed)
		std::function<long long(const std::vector<ghost::Region>&, const ghost::FilterParams&)> preview;
		std::function<void()> clearPreview;
	};

	CrossMapDialog(QWidget* parent, const ghost::CrossMap& map, const std::vector<std::array<double, 2>>& marks, const QString& planeText,
	               Callbacks callbacks);

	//! outlines with their sides resolved (automatic -> dominant side)
	std::vector<ghost::Region> regions() const;
	ghost::FilterParams filterParams() const;

protected:
	void keyPressEvent(QKeyEvent* e) override;
	void closeEvent(QCloseEvent* e) override;

private:
	struct Item
	{
		ghost::Polygon poly;
		bool rect = true; //!< axis-aligned rectangle (u0 v0, u1 v0, u1 v1, u0 v1)
		int sideMode = 0; //!< 0 auto, 1 orange (side 0), 2 blue (side 1), 3 both
		bool suggested = false;
		double support = -1;
	};

	void addOutline(const ghost::Polygon& poly, bool rect, bool suggested = false, double support = -1);
	void newOutline();
	void removeSelected();
	void onAutoClick(double u, double v);
	void onSuggest();
	void onPreview();
	void refresh();
	int resolvedSide(const Item& it) const;
	void loadSettings();
	void saveSettings() const;

	const ghost::CrossMap& m_map;
	Callbacks m_cb;
	std::vector<Item> m_items;
	std::vector<ghost::Polygon> m_outlinePolys; //!< mirror of m_items for the view
	std::vector<bool> m_outlineRects;
	std::vector<ghost::Polygon> m_openings;     //!< rejected suggestions (drawn for information)
	int m_selected = -1;

	MapView* m_view = nullptr;
	QListWidget* m_list = nullptr;
	QRadioButton* m_toolAuto = nullptr;
	QRadioButton* m_toolRect = nullptr;
	QRadioButton* m_toolPoly = nullptr;
	QCheckBox* m_autoRect = nullptr;
	QDoubleSpinBox* m_autoThr = nullptr;
	QComboBox* m_side = nullptr;
	QDoubleSpinBox* m_buffer = nullptr;
	QDoubleSpinBox* m_eps = nullptr;
	QCheckBox* m_grow = nullptr;
	QDoubleSpinBox* m_growRadius = nullptr;
	QLabel* m_info = nullptr;
	QLabel* m_cursor = nullptr;
	QPushButton* m_ok = nullptr;
	QPushButton* m_btnPreview = nullptr;
	QPushButton* m_btnRemove = nullptr;
	QPushButton* m_btnNew = nullptr;
	QLabel* m_hint = nullptr;
	bool m_blockSide = false;
};
