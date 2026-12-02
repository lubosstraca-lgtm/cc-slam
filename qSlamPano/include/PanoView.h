#pragma once
// SLAM panorámy - widget s perspektívnym pohľadom do panorámy: fotka a / alebo mračno zo stanoviska,
// čiary (zákryt, odchýlky od mračna), kresba, objekty pasportu, GCP, merania, rozmazanie, mapka

#include "PanoCore.h"

#include <QColor>
#include <QImage>
#include <QWidget>

#include <functional>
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

	// ---- stanovisko a vrstvy
	void setStation(const panocore::Station& st, std::shared_ptr<const PanoLevels> img);
	void setImage(std::shared_ptr<const PanoLevels> img);
	void setCloudImage(std::shared_ptr<const panocore::CloudImage> img);
	void setMessage(const QString& msg);
	void setPhoto(bool on, double opacity);
	void setCloudLayer(bool on, double opacity);
	//! maska nosiča: pixely pod sklonom lat (rad, súradnice kamery); off = vypnutá
	void setMask(bool on, double lat);
	bool hasStation() const { return m_hasStation; }
	const panocore::Station& station() const { return m_st; }

	// ---- smer
	void setDirection(double yaw, double pitch);
	void setFov(double fov);
	double yaw() const { return m_view.yaw; }
	double pitch() const { return m_view.pitch; }
	double fov() const { return m_view.fov; }
	double hfov() const;
	panocore::View logicalView() const;
	//! svetový smer lúča pod bodom widgetu
	panocore::Vec3 rayAt(const QPointF& pos) const;
	//! svetový bod -> pixel widgetu
	bool project(const panocore::Vec3& P, QPointF& px) const;

	// ---- čiary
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
	//! farba čiar podľa odchýlky od mračna (tol1 / tol2 v m)
	void setDeviationMode(bool on, double tol1, double tol2);

	// ---- značky, objekty, GCP, kresba
	struct Marker
	{
		panocore::Vec3 P;
		QString label;
		QColor color = QColor(255, 220, 0);
		int shape = 0; //!< 0 krížik, 1 kruh (objekt), 2 trojuholník (GCP), 3 malý bod
	};
	void setMarkers(const std::vector<Marker>& m);       //!< merania
	void setObjects(const std::vector<Marker>& m);       //!< pasport + GCP
	void setDraft(const std::vector<panocore::Vec3>& pts, bool hasPreview, const panocore::Vec3& preview, bool closed);
	void setHandles(const std::vector<panocore::Vec3>& pts, int hot);
	void setBrush(bool on, double radiusPx);
	void setRectPreview(bool on, const QRectF& r);

	// ---- rozmazanie: polygóny vo svete (všetky stanoviská) a v kamere (len toto stanovisko)
	void setBlur(bool on, const std::vector<std::vector<panocore::Vec3>>& world, const std::vector<std::vector<panocore::Vec3>>& camDirs);

	// ---- mapka
	struct MapData
	{
		std::vector<panocore::Vec3> stations;
		std::vector<panocore::Vec3> objects;
		std::vector<QColor> objectColors;
		int cur = -1;
	};
	void setMap(bool on, std::shared_ptr<const MapData> map);
	void setHud(const QString& topLeft, const QString& bottom);

	// ---- export
	struct ExportOptions
	{
		bool overlays = true, blur = true, mask = false, caption = true;
		QString captionText;
	};
	//! obraz pohľadu w x h (bez HUD, mapky a kurzorov)
	QImage renderImage(int w, int h, const ExportOptions& opt);

	//! zachytenie myši nástrojom: vráti true = ťahanie patrí nástroju (nie rozhliadanie)
	std::function<bool(QPointF, Qt::MouseButton, Qt::KeyboardModifiers)> onPress;

Q_SIGNALS:
	void viewChanged();
	void clicked(QPointF pos, Qt::KeyboardModifiers mods);
	void doubleClicked(QPointF pos);
	void hovered(QPointF pos, Qt::KeyboardModifiers mods);
	void dragged(QPointF pos, Qt::KeyboardModifiers mods);
	void released(QPointF pos, Qt::KeyboardModifiers mods);
	void contextMenuAt(QPointF pos, QPoint globalPos);
	void navigate(int key);                   //!< šípky, PgUp / PgDn
	void command(int key, Qt::KeyboardModifiers mods); //!< Enter, Esc, Backspace, Delete, C, Z, F11
	void mapClicked(double x, double y);

protected:
	void paintEvent(QPaintEvent*) override;
	void mousePressEvent(QMouseEvent*) override;
	void mouseMoveEvent(QMouseEvent*) override;
	void mouseReleaseEvent(QMouseEvent*) override;
	void mouseDoubleClickEvent(QMouseEvent*) override;
	void wheelEvent(QWheelEvent*) override;
	void keyPressEvent(QKeyEvent*) override;
	void contextMenuEvent(QContextMenuEvent*) override;
	void leaveEvent(QEvent*) override;

private:
	//! obraz (fotka + mračno + maska + rozmazanie) w x h px pre pohľad v
	void composeFrame(QImage& frame, const panocore::View& v, bool blur, bool mask);
	//! čiary, značky, objekty v logických súradniciach pohľadu lv
	void drawOverlays(QPainter& p, const panocore::View& lv, bool tools);
	void drawMap(QPainter& p);
	QRectF mapRect() const;
	void interacted();

	panocore::Station m_st;
	bool m_hasStation = false;
	std::shared_ptr<const PanoLevels> m_img;
	std::shared_ptr<const panocore::CloudImage> m_cloud;
	panocore::View m_view;
	QString m_msg;
	QImage m_frame;
	bool m_photoOn = true, m_cloudOn = false;
	double m_photoOpacity = 1.0, m_cloudOpacity = 1.0;
	bool m_maskOn = false;
	double m_maskLat = -0.6;

	std::vector<panocore::VisPiece> m_pieces;
	std::vector<LineStyle> m_styles;
	int m_hiddenMode = HIDDEN_DASHED;
	bool m_linesOn = true;
	bool m_devOn = false;
	double m_tol1 = 0.03, m_tol2 = 0.10;
	std::vector<Marker> m_markers, m_objects;
	std::vector<panocore::Vec3> m_draft;
	bool m_draftPreview = false, m_draftClosed = false;
	panocore::Vec3 m_preview{0, 0, 0};
	std::vector<panocore::Vec3> m_handles;
	int m_hot = -1;
	bool m_brushOn = false;
	double m_brushR = 20;
	bool m_rectOn = false;
	QRectF m_rect;
	bool m_blurOn = true;
	std::vector<std::vector<panocore::Vec3>> m_blurWorld, m_blurCam;
	bool m_mapOn = true;
	std::shared_ptr<const MapData> m_map;
	double m_mapRange = 60;
	QString m_hudTop, m_hudBottom;

	bool m_dragging = false, m_moved = false, m_toolDrag = false;
	QPointF m_pressPos, m_lastPos, m_hover;
	bool m_hasHover = false;
	bool m_interacting = false;
	QTimer* m_settle = nullptr;
};
