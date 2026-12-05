#pragma once
// Terrain breaklines (terénne hrany): settings dialog, detection (breakcore), results in the DB and the
// review window (accept / reject / change type / join, DXF export).

class ccMainAppInterface;
class ccPointCloud;

namespace breaktool
{

//! asks for the settings, detects the breaklines of the terrain (Classification = 2) of `pc` and opens the review
void run(ccMainAppInterface* app, ccPointCloud* pc);

} // namespace breaktool
