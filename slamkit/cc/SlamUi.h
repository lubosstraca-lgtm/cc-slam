#pragma once
// slamkit: one place for all SLAM plugins in CloudCompare's main window. The tools are grouped by the
// steps of a job, not by plugin, and the groups are the same everywhere:
//  - menu "SLAM" (before Help) with a submenu per group,
//  - toolbar "SLAM" with a button per group: a click starts the tool used last, the arrow opens the
//    list (or every icon in one row, see the menu); the separate plugin toolbars are hidden,
//  - dockable panel "SLAM" tabbed next to the DB tree: job profile, state of the selected cloud, the
//    tools by group and the layers of the results.
// Whichever plugin DLL loads first creates them; every plugin adds its actions (shared through the
// main window: object names + a registry property), so any subset of the DLLs works, also together
// with older DLLs (their tools then show under their former group names).

#include <QList>
#include <QString>

class QAction;
class QMainWindow;
class ccMainAppInterface;

namespace slamkit
{
namespace ui
{
//! steps of a job (the values are above the orders of the older DLLs, which had a group per plugin)
enum Group
{
	G_VIEW = 105,    //!< X-ray view, panoramas, height clip
	G_PREPARE = 110, //!< normals, intensity, ghosts
	G_TERRAIN = 120, //!< ground and trees
	G_DRAW = 130,    //!< buildings, lines, objects, measuring
	G_CHECK = 140,   //!< GCP, deviations
	G_EXPORT = 150   //!< DXF, DGN, tables, images
};
//! adds actions of a plugin to a group; `order` = position in the group: a separator is drawn
//! between different tens (10, 11 | 20 …). app may be null (GL plugins): mainWindow is used
void addActions(ccMainAppInterface* app, QMainWindow* mainWindow, Group group, int order, const QList<QAction*>& actions);
//! refreshes the panel for the current selection (call from onNewSelection)
void selectionChanged(ccMainAppInterface* app);
//! CloudCompare's main window (for plugins without ccMainAppInterface)
QMainWindow* mainWindow();
} // namespace ui
} // namespace slamkit
