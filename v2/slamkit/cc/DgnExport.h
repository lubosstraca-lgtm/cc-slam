#pragma once
// slamkit: DGN V8 export of the SLAM plugins (CloudCompare / Qt side of DgnV8 + DxfDgn).
//  - the seed (an empty 3D DGN V8 from the user's template) is chosen once,
//  - every DXF layer of the plugins is assigned to a DGN level: an existing level of the seed or a name
//    typed by the user (such a level is created in the DGN); the table is stored per seed,
//  - "also DGN": after every DXF export a .dgn with the same name is written next to it,
//  - "DXF -> DGN V8": any DXF file(s) converted on demand.
// Settings live in QSettings ("slamkit/dgn/..."), so they are shared by all the plugin DLLs.

#include <QString>
#include <QStringList>

class QWidget;
class ccMainAppInterface;

namespace slamkit
{
namespace dgnui
{
//! seed + level table dialog; extraLayers: DXF layers to show on top (e.g. found in a file to convert)
bool settingsDialog(QWidget* parent, const QStringList& extraLayers = {}, const QString& note = {});
//! DXF -> DGN with the stored seed and level table (asks for layers without a level first); true = written
bool convertDxf(QWidget* parent, ccMainAppInterface* app, const QString& dxfPath, const QString& dgnPath, QString* summary = nullptr);
//! call after a plugin wrote a DXF: writes <same name>.dgn when "also DGN" is on (does nothing otherwise)
void afterDxfExport(QWidget* parent, ccMainAppInterface* app, const QString& dxfPath);
//! command: choose DXF file(s), write .dgn next to each
void convertCommand(QWidget* parent, ccMainAppInterface* app);
bool alsoDgn();
void setAlsoDgn(bool on);
QString seedPath();
} // namespace dgnui
} // namespace slamkit
