#pragma once

#include <vector>

class ccHObject;
class ccMainAppInterface;
class QWidget;

namespace edgeexport
{

//! asks for a file + options and writes every visible polyline under `roots` to DXF (R12) with the
//! layers of the edge tool (HRANY, OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY, ...), in global coordinates
bool exportDxfDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccHObject*>& roots);

//! result groups of the edge tool in the DB (objects tagged SN_results)
std::vector<ccHObject*> resultGroups(ccMainAppInterface* app);

} // namespace edgeexport
