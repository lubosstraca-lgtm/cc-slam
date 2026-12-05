#pragma once

#include <QString>

#include <vector>

class ccHObject;
class ccMainAppInterface;
class QWidget;

namespace edgeexport
{

//! asks for a file + options and writes every visible polyline under `roots` to DXF (R12) with the
//! layers of the edge tool (HRANY, OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY, ...) and of the terrain breaklines
//! (HRANA_SVAHU, PATA_SVAHU, PRIEKOPA_OS, HREBEN, UDOLNICA), in global coordinates
bool exportDxfDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccHObject*>& roots);

//! result groups of the edge tool in the DB (objects tagged SN_results)
std::vector<ccHObject*> resultGroups(ccMainAppInterface* app);

//! description of a DXF layer ("Hrany (priesečníky rovín)"), empty if unknown
QString layerLabel(const QString& layer);
//! the DXF layer of a result: SN_layer of the object or of its first descendant that has one ("INE" if none)
QString layerOfTree(const ccHObject* obj);
//! the sublayer group of `layer` inside a result group (created and added as its child when missing;
//! `created` tells the caller to add it to the DB). Sorted in the order of the DXF layers.
ccHObject* sublayer(ccHObject* group, const QString& layer, bool& created);

} // namespace edgeexport
