#pragma once
// A drawn profile put onto the points by hand: a window with the cross-section of the cloud, the profile in it is
// dragged and turned until it sits, in one section or in more of them along the object.

#include "TraceV2.h"

#include <QString>

#include <functional>
#include <vector>

class QWidget;

namespace handfit
{
struct Input
{
	const edgecore::PointSource* src = nullptr;
	edgecore::VecProfile P;                    //!< as it lies along the object (turned round when `turned`)
	QString name;                              //!< for the title
	std::function<v2::HandPlace(double)> path; //!< where the profile is expected at a distance along the object
	double from = 0, to = 1;                   //!< the distances offered
	double start = 0;                          //!< the first section shown
	std::vector<double> marks;                 //!< distances where the profile was already placed by hand
	QString zero;                              //!< what the distances are measured from
	bool mayTurn = true;                       //!< the button "turn round" (not on a followed object)
};
struct Output
{
	std::vector<v2::HandPlace> places; //!< in the direction of travel
	bool turned = false;               //!< the profile was turned round
};
//! false: cancelled
bool run(QWidget* parent, const Input& in, Output& out);
} // namespace handfit
