#pragma once
// slamkit: one place for all SLAM plugins in CloudCompare's main window:
//  - menu "SLAM" (before Help) with a submenu per plugin,
//  - toolbar "SLAM" with every icon in one row (the separate plugin toolbars are hidden),
//  - dockable panel "SLAM" tabbed next to the DB tree: job profile, state of the selected cloud,
//    the tools grouped by plugin, X-ray on / off and export.
// Whichever plugin DLL loads first creates them; every plugin adds its actions (shared through the
// main window: object names + a registry property), so any subset of the DLLs works.

#include <QList>
#include <QString>

class QAction;
class QMainWindow;
class ccMainAppInterface;

namespace slamkit
{
namespace ui
{
//! adds the actions of a plugin (group = title, order = position: 10 normals, 20 ground, 30 ghosts,
//! 40 vectorisation, 50 trees, 60 check, 65 panoramas, 70 display). app may be null (GL plugins): mainWindow is used
void addActions(ccMainAppInterface* app, QMainWindow* mainWindow, const QString& group, int order, const QList<QAction*>& actions);
//! refreshes the panel for the current selection (call from onNewSelection)
void selectionChanged(ccMainAppInterface* app);
//! CloudCompare's main window (for plugins without ccMainAppInterface)
QMainWindow* mainWindow();
} // namespace ui
} // namespace slamkit
