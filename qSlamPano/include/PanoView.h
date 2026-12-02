#pragma once
// SLAM panorámy - widget s perspektívnym pohľadom do panorámy a s prekrytím čiar a bodov mračna

#include "PanoCore.h"

#include <QColor>
#include <QImage>
#include <QWidget>

#include <memory>
#include <vector>

class QTimer;

//! panoráma v pamäti v niekoľkých rozlíšeniach (plné, 1/2, 1/4), Format_RGB32
struct PanoLevels
{
	std::vector<QImage> level;
	bool valid() const { return !level.empty() && !level[0].isNull(); }
};

class PanoView : public QWidget
{
	Q_OBJECT
public:
	explicit PanoView(QWidget* parent = nullptr);

	//! zobrazí stanovisko; img môže byť null (načítava sa)
	void setStation(const panocore::Station& st, std::shared_ptr<const PanoLevels> img);
	void setImage(std::shared_ptr<const PanoLevels> img);
	void setMessage(const QString& msg);

	//! smer a zorné pole (svet; rad)
	void setDirection(double yaw, double pitch);
	void setFov(double fov);
	double yaw() const { return m_view.yaw; }
	double pitch() const { return m_view.pitch; }
	double fov() const { return m_view.fov; }
	//! vodorovné zorné pole (rad)
	double hfov() const;
	//! svetový smer lúča pod bodom widgetu
	panocore::Vec3 rayAt(const QPointF& pos) const;

	//! čiary (globálne súradnice) rozdelené podľa zákrytu + štýl každej čiary
	struct LineStyle
	{
		QColor color;
		float width = 2;
	};
	enum HiddenMode
	{
		HIDDEN_DASHED = 0,
		HIDDEN_OFF = 1,
		HIDDEN_SOLID = 2
	};
	void setLines(std::vector<panocore::VisPiece> pieces, std::vector<LineStyle> styles);
	void setHiddenMode(int mode);
	void setLinesVisible(bool on);
	//! body mračna (vektor od stanoviska + farba)
	struct Dot
	{
		float d[3];
		QRgb c;
	};
	void setDots(std::vector<Dot> dots);
	void setDotsVisible(bool on);

	//! značky meraní (globálne súradnice)
	struct Marker
	{
		panocore::Vec3 P;
		QString label;
	};
	void setMarkers(const std::vector<Marker>& m);
	void setHud(const QString& topLeft, const QString& bottom);

Q_SIGNALS:
	void viewChanged();
	void clicked(QPointF pos, Qt::KeyboardModifiers mods);
	void doubleClicked(QPointF pos);
	void contextMenuAt(QPointF pos, QPoint globalPos);
	void navigate(int key); //!< Qt::Key_Left / Right / Up / Down

protected:
	void paintEvent(QPaintEvent*) override;
	void mousePressEvent(QMouseEvent*) override;
	void mouseMoveEvent(QMouseEvent*) override;
	void mouseReleaseEvent(QMouseEvent*) override;
	void mouseDoubleClickEvent(QMouseEvent*) override;
	void wheelEvent(QWheelEvent*) override;
	void keyPressEvent(QKeyEvent*) override;
	void contextMenuEvent(QContextMenuEvent*) override;

private:
	panocore::View logicalView() const;
	void interacted();

	panocore::Station m_st;
	bool m_hasStation = false;
	std::shared_ptr<const PanoLevels> m_img;
	panocore::View m_view;
	QString m_msg;
	QImage m_frame;

	std::vector<panocore::VisPiece> m_pieces;
	std::vector<LineStyle> m_styles;
	int m_hiddenMode = HIDDEN_DASHED;
	bool m_linesOn = true;
	std::vector<Dot> m_dots;
	bool m_dotsOn = false;
	std::vector<Marker> m_markers;
	QString m_hudTop, m_hudBottom;

	bool m_dragging = false, m_moved = false;
	QPointF m_pressPos, m_lastPos;
	bool m_interacting = false;
	QTimer* m_settle = nullptr;
};
