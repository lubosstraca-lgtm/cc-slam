#pragma once
// Editor of drawn profiles (kerb, jersey barrier, guardrail...): draw with the mouse, type into a
// table or import from DXF; move / rotate / mirror / scale; followed vertices; groups of vertices
// whose position may vary along the object within limits (kerb height at driveways); a library of
// named profiles (QSettings); the current section of the cloud in the background and a test fit.

#include "ProfileCore.h"

#include <QDialog>

#include <functional>
#include <vector>

class QCheckBox;
class QColor;
class QComboBox;
class QLabel;
class QTableWidget;
class ProfileCanvas;

class ProfileEditor : public QDialog
{
public:
	//! `templates`: the ready-made profiles are offered too, to start a new one from
	explicit ProfileEditor(QWidget* parent = nullptr, bool templates = false);

	void setProfile(const edgecore::VecProfile& p);
	edgecore::VecProfile profile() const { return m_p; }
	//! name in the library of the profile being edited (empty = not saved)
	QString currentName() const;
	void selectName(const QString& name);
	void selectPreset(const QString& id);

	//! section of the cloud for the background ("Zachytiť rez"): points in the section frame;
	//! empty function = no button
	std::function<std::vector<edgecore::SectionPt>(QString& info)> captureSection;

	// ---- library (QSettings "qSlamVector/vecProfiles")
	static QStringList libraryNames();
	static bool libraryLoad(const QString& name, edgecore::VecProfile& p);
	static void librarySave(const QString& name, const edgecore::VecProfile& p);
	static void libraryRemove(const QString& name);

	// ---- a list of profiles to choose from: under headings, with small pictures
	//! own profiles (item data "own:<name>") and the ready-made ones ("preset:<id>")
	static void fillList(QComboBox* box, bool ready);
	//! the profile of an item of such a list
	static bool loadKey(const QString& key, edgecore::VecProfile& p);
	static QPixmap picture(const edgecore::VecProfile& p, const QSize& size, const QColor& color);

private:
	void toTable();
	void fromTable();
	void groupsToTable();
	void groupsFromTable();
	void changed(bool table = true);
	void transform(int what);
	void importDxf();
	void testFit();
	void fillLibrary();

	edgecore::VecProfile m_p;
	std::vector<edgecore::SectionPt> m_section;
	ProfileCanvas* m_canvas = nullptr;
	QTableWidget* m_table = nullptr;
	QTableWidget* m_groups = nullptr;
	QComboBox* m_lib = nullptr;
	QCheckBox* m_closed = nullptr;
	QLabel* m_info = nullptr;
	bool m_sync = false;
	bool m_templates = false;
};
