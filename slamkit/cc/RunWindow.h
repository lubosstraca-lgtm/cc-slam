#pragma once
// slamkit: window of the tools that are set up and run (normals, terrain, intensity): head, cloud,
// the few choices of every run, what is missing or what came out, Spustiť; Ukončiť is in the head. It stays open in
// the corner of the 3D view and blocks nothing, so the clouds are kept by their unique IDs and
// looked up again before every use. No class here needs moc.

#include "ToolWindow.h"

#include <ccOverlayDialog.h>

#include <QComboBox>

#include <vector>

class ccGLWindowInterface;
class ccMainAppInterface;
class ccPointCloud;
class QDoubleSpinBox;
class QVBoxLayout;

namespace slamkit
{
namespace win
{
QDoubleSpinBox* spin(double lo, double hi, int dec, double step, const QString& suffix, const QString& tip);
//! long texts do not widen the window
void narrow(QComboBox* c);
QString red(const QString& text);
QString orange(const QString& text);
//! "3.2 mil. bodov"
QString millions(size_t points);

//! choice of the trajectory cloud
class TrajectoryCombo : public QComboBox
{
public:
	//! optional: the first item is "bez trajektórie"
	TrajectoryCombo(ccMainAppInterface* app, bool optional);
	//! fills it with the other clouds of the DB tree and keeps the choice; without one: the cloud
	//! named `last`, else one with "traj" in its name, else (guessBySize) a much smaller cloud with GPS time
	void refresh(const std::vector<ccPointCloud*>& own, const QString& last, bool needFields, bool guessBySize);
	//! other clouds: guess again
	void forget() { m_byHand = false; }
	ccPointCloud* cloud() const;
	//! the chosen cloud was removed from the DB tree since
	bool closed() const;

private:
	ccMainAppInterface* m_app;
	bool m_optional;
	bool m_byHand = false;
};

class RunWindow : public ccOverlayDialog
{
public:
	//! opens the window for these clouds (an open window changes to them); false: no 3D view
	bool openFor(const std::vector<ccPointCloud*>& clouds);
	//! clouds may have been loaded, removed or changed since (from onNewSelection)
	void refresh();
	void stop(bool accepted) override;

protected:
	RunWindow(ccMainAppInterface* app, const QString& name, const QString& settingsTip);

	//! `other`: not the clouds of the last time
	virtual void cloudsSet(const std::vector<ccPointCloud*>& clouds, bool other) = 0;
	//! fills the lists of clouds
	virtual void refreshLists() = 0;
	virtual void updateInfo() = 0;
	//! something chosen in the window was closed meanwhile
	virtual bool inputClosed() const { return false; }
	//! runs and returns the text to show
	virtual QString runNow(const std::vector<ccPointCloud*>& clouds) = 0;
	virtual void loadSettings(bool defaults) = 0;
	virtual void saveSettings() const = 0;
	virtual void openSettings();

	//! the clouds that still exist
	std::vector<ccPointCloud*> clouds() const;
	ccPointCloud* find(unsigned id) const;
	//! a choice was changed: the text of the last run no longer applies
	void changed();
	//! text of the info box; ok: can be run
	void setState(bool ok, const QString& html);
	void fitPanel();

	ccMainAppInterface* m_app;
	QVBoxLayout* m_body = nullptr;        //!< the choices, between the head and the info box
	SettingsDialog* m_settings = nullptr;
	QString m_result;                     //!< of the last run, until something is changed

private:
	void setClouds(const std::vector<ccPointCloud*>& clouds);
	void run();

	std::vector<unsigned> m_ids;
	QWidget* m_content = nullptr;
	QScrollArea* m_scroll = nullptr;
	Hint* m_cloudInfo = nullptr;
	InfoBox* m_info = nullptr;
	QPushButton* m_run = nullptr;
};
} // namespace win
} // namespace slamkit
