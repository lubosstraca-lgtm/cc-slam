#pragma once
// New results always shown in a 3D view.
//
// CloudCompare's addToDB gives a new entity the display of the *active* 3D view only when it has none;
// when no 3D view is active at that moment (the focus is in a tool panel, a dialog, another window) the
// entity stays without a display ("Current display: None") and is never drawn. Here the display comes
// first from the entity's parent in the DB, then from a reference entity (the cloud worked on), then from
// the given / active 3D view.

#include <ccGLWindowInterface.h>
#include <ccHObject.h>
#include <ccMainAppInterface.h>

// the OpenGL headers pull in windows.h on MSVC: its legacy "near" / "far" macros break later headers
// (members named near / far)
#ifdef near
#undef near
#endif
#ifdef far
#undef far
#endif

namespace slamkit
{
inline void addToDBShown(ccMainAppInterface* app, ccHObject* obj, const ccHObject* ref = nullptr, ccGLWindowInterface* win = nullptr, bool updateZoom = false,
                         bool autoExpandDBTree = true, bool checkDimensions = false, bool autoRedraw = true)
{
	if (!app || !obj)
		return;
	ccGenericGLDisplay* disp = nullptr;
	for (const ccHObject* p = obj->getParent(); p && !disp; p = p->getParent())
		disp = p->getDisplay();
	if (!disp && ref)
		disp = ref->getDisplay();
	if (!disp && win)
		disp = win;
	if (!disp)
		disp = app->getActiveGLWindow();
	if (disp)
		obj->setDisplay_recursive(disp);
	app->addToDB(obj, updateZoom, autoExpandDBTree, checkDimensions, autoRedraw);
}
} // namespace slamkit
