#pragma once
// A wall from the front in its own window: openings are marked by a click into the hole, drawn as a rectangle, and
// adjusted by dragging their corners and sides.

#include "ProfileView.h"
#include "WallHoles.h"

#include <vector>

class QWidget;

//! `list` = the openings to start with (rectangles in the frame of `img`), changed when the result is true.
//! `lift` = global height of the origin of v (for the scale on the left)
bool editOpenings(QWidget* parent, const edgecore::WallImage& img, std::vector<ProfileView::Pt> wall, std::vector<ProfileView::Pt> around, double lift,
                  double minSize, std::vector<edgecore::Opening>& list);
