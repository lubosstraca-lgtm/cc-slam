#pragma once
// slamkit: window "Orez útvarom" - draws an outline in the 3D view (polygon, rectangle, circle) or takes it
// from the selected lines, and shows the list of all clips. The clips themselves live in SlamClip.h; they
// stay on after the window is closed and while other tools run. The window sits in the left corner of the
// view (the tools have the right one).

class ccMainAppInterface;
class QToolBar;

namespace slamclip
{
//! button "Orez útvarom" of the clip toolbar: a click opens the window, the arrow the list of the clips
void installShapeClip(ccMainAppInterface* app, QToolBar* toolbar);
//! object name of its action (for menus of the plugins)
constexpr const char* kShapeAction = "slamkit_shapeclip";
} // namespace slamclip
