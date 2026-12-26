#pragma once
// The highlighter in the 3D view: a rough stroke with the left button -> what is under it is recognised
// (core/BrushCore) and its exact line shown. The next stroke or Enter keeps it ("SLAM – cloud", the DXF
// layer by its kind), Tab / 1..5 = another reading of the stroke (more of them with "+"), Esc throws it away, Backspace undoes.
// A stroke that goes on from a saved line makes that line longer instead of adding another one.
// Turning the view: Ctrl + left button (or the pause); shifting and zooming as always.

#include "BrushCore.h"
#include "KeyGuard.h"

#include <ccOverlayDialog.h>

#include <QPointF>
#include <QPointer>

#include <memory>
#include <vector>

namespace slamkit
{
namespace win
{
class InfoBox;
class SettingsDialog;
} // namespace win
} // namespace slamkit
class StrokeView;
class ccHObject;
class ccMainAppInterface;
class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QMouseEvent;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QVBoxLayout;

class BrushTool : public ccOverlayDialog
{
	Q_OBJECT

public:
	BrushTool(ccMainAppInterface* app, QWidget* parent);
	~BrushTool() override;

	void setCloud(ccPointCloud* pc);

	bool linkWith(ccGLWindowInterface* win) override;
	bool start() override;
	void stop(bool accepted) override;

protected:
	bool eventFilter(QObject* obj, QEvent* e) override;

private:
	//! a saved line; `before` = what it was made longer from (undo puts it back)
	struct Done
	{
		brush::Found what;
		int number = 0;
		int batch = 0;   //!< saved together, undone together
		unsigned id = 0; //!< its object in the DB
		std::shared_ptr<Done> before;
	};

	bool mouse(QMouseEvent* m);
	void finishStroke();
	void onKey(int key);
	void setPaused(bool on);

	ccPointCloud* cloud() const; //!< still in the DB, else nullptr
	std::shared_ptr<edgecore::TileSource> source(bool withoutHidden);
	brush::Stroke strokeOf(const std::vector<QPointF>& path) const;
	brush::Params params() const;

	void choose(int option, bool also = false); //!< also = added to / taken from the chosen ones
	void showChosen();
	std::vector<brush::Found> chosen() const;
	bool active() const { return m_option >= 0 && size_t(m_option) < m_options.size(); }
	void commit();
	QString save(const brush::Found& f); //!< what was done, empty = nothing
	void discard();
	void undo();
	unsigned addToDb(const brush::Found& f, int number);
	QString textOf(const brush::Found& f) const;    //!< "Obrubník, v. 5 cm, 6,72 m"
	std::vector<brush::Line> linesOf(const brush::Found& f) const; //!< the ones chosen in the panel (kerb edges)

	void showPreview(int hint = -1); //!< hint = an option under the mouse, shown in white
	void clearPreview();
	void updateUi();
	void setInfo(const QString& html);
	QString hintText() const;
	void fitPanel();
	void openSettings();
	void loadSettings(bool defaults = false);
	void saveSettings() const;

	ccMainAppInterface* m_app = nullptr;
	unsigned m_cloudId = 0;
	std::shared_ptr<edgecore::TileSource> m_src[2]; //!< all the points / without the ones hidden by a clip
	QString m_srcKey[2];

	QPointer<QWidget> m_view;
	QPointer<StrokeView> m_over; //!< the stroke, the brush and the found line drawn over the 3D view
	std::vector<QPointF> m_path;
	bool m_painting = false;
	bool m_busy = false;
	bool m_paused = false;

	std::vector<brush::Found> m_options;
	int m_option = -1;
	std::vector<char> m_on; //!< the options that will be saved (more of them when wanted)
	std::vector<Done> m_done;
	unsigned m_groupId = 0;
	int m_counter = 0;
	int m_batch = 0;

	slamkit::DeleteGuard m_delGuard;
	slamkit::KeyCatcher* m_keys = nullptr;

	// panel
	QScrollArea* m_scroll = nullptr;
	QWidget* m_content = nullptr;
	QComboBox* m_kind = nullptr;
	QComboBox* m_kerb = nullptr;
	QSpinBox* m_width = nullptr;
	slamkit::win::InfoBox* m_info = nullptr;
	QWidget* m_optBox = nullptr;
	QVBoxLayout* m_optLay = nullptr;
	std::vector<QWidget*> m_optRow;
	QPushButton* m_bSave = nullptr;
	QPushButton* m_bUndo = nullptr;
	QPushButton* m_bDrop = nullptr;
	QPushButton* m_bPause = nullptr;
	slamkit::win::SettingsDialog* m_settings = nullptr;
	QDoubleSpinBox* m_tol = nullptr;
	QDoubleSpinBox* m_gap = nullptr;
	QDoubleSpinBox* m_minKerb = nullptr;
	QCheckBox* m_dashes = nullptr;
	QCheckBox* m_join = nullptr;
};
