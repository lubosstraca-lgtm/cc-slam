#pragma once
// SLAM check: GCP list - text file import (any separator, column mapping, S-JTSK signs) and exports

#include <QString>
#include <QStringList>

#include <vector>

class QWidget;

namespace gcpio
{
//! mapping of the file coordinates (c1, c2) to the cloud (x, y): swap and sign of each axis
struct Mapping
{
	int colName = 0, col1 = 1, col2 = 2, colZ = 3; //!< columns (-1 = none)
	bool swap = false;    //!< x = c2, y = c1 (otherwise x = c1, y = c2)
	bool negate = false;  //!< x = -.., y = -.. (positive S-JTSK -> the negative EPSG:5514 of the cloud)
	QString name1 = "Y", name2 = "X"; //!< axis names of the file (residuals are reported in them)

	void toCloud(double c1, double c2, double& x, double& y) const;
	void fromCloud(double x, double y, double& c1, double& c2) const;
};

struct Row
{
	QString name;
	double c1 = 0, c2 = 0, z = 0;
	bool hasZ = true;
};

//! lines of the file split into fields (separator ; , tab or spaces; comments # skipped)
std::vector<QStringList> readTable(const QString& path, QString& error);

//! dialog: columns, axis order, signs (preselected so that the points fall inside the clouds' extent)
//! cloudBox: global XY extent of the clouds (x0, y0, x1, y1)
bool importDialog(QWidget* parent, const QString& path, const double cloudBox[4], std::vector<Row>& rows, Mapping& map);
} // namespace gcpio
