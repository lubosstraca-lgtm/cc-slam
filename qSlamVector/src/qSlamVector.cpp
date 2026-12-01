#include "qSlamVector.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "EdgeCore.h"
#include "EdgeExport.h"
#include "EdgeTool.h"
#include "RunProgress.h"
#include "SlamClip.h"
#include "Voxel.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>

// Qt
#include <QAction>
#include <QDialog>
#include <QMainWindow>
#include <QMessageBox>
#include <QPointer>
#include <QVBoxLayout>
#include <QVariant>

// std
#include <memory>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamVector expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamVector expects packed CCVector3");

namespace
{
QString kTag()
{
	return QStringLiteral("[SLAM vektorizácia] ");
}
using slamkit::runWithProgress;
using slamkit::selectedClouds;
} // namespace

qSlamVector::qSlamVector(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamVector/info.json")
{
}

void qSlamVector::onNewSelection(const ccHObject::Container& selectedEntities)
{
	slamkit::ui::selectionChanged(m_app);
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	for (QAction* a : {m_edgeAction, m_lineAction, m_pipeAction, m_devAction})
		if (a)
			a->setEnabled(hasCloud);
}

QList<QAction*> qSlamVector::getActions()
{
	if (!m_edgeAction)
	{
		m_edgeAction = new QAction("Roviny a útvary", this);
		m_edgeAction->setToolTip("Hrana z 2 rovín, útvar z viacerých rovín, miestnosť jedným klikom, otvory v stene, pôdorys podlažia.\n"
		                         "Mračno musí mať normály (napr. zo SLAM normál).");
		m_edgeAction->setIcon(getIcon());
		connect(m_edgeAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_PLANES); });
		m_lineAction = new QAction("Sledovanie línie, rezy, kóty", this);
		m_lineAction->setToolTip("Automatické / ručné sledovanie línií (obrubníky, päty stien, značenie), rez s profilom, výškové kóty");
		m_lineAction->setIcon(getIcon());
		connect(m_lineAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_LINES); });
		m_pipeAction = new QAction("Potrubia a valce", this);
		m_pipeAction->setToolTip("Klik na rúru, stĺp, zábradlie → os valca s priemerom");
		m_pipeAction->setIcon(getIcon());
		connect(m_pipeAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_PIPES); });
		m_devAction = new QAction("Odchýlky od roviny", this);
		m_devAction->setToolTip("Klik na stenu / podlahu → farebná mapa odchýlok od roviny + protokol");
		m_devAction->setIcon(getIcon());
		connect(m_devAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_DEV); });
		m_clipAction = new QAction("Orez výšky (stály)…", this);
		m_clipAction->setToolTip("Skryje body nad / pod zadanou výškou vo všetkých mračnách (strecha, strop) a nechá ich skryté,\n"
		                         "kým orez nevypneš – aj počas nástrojov hrán a línií (tam je aj v paneli)");
		m_clipAction->setIcon(getIcon());
		connect(m_clipAction, &QAction::triggered, this, [this]() {
			static QPointer<QDialog> dlg;
			if (!dlg)
			{
				dlg = new QDialog(m_app->getMainWindow(), Qt::Tool);
				dlg->setWindowTitle("Orez výšky");
				auto* v = new QVBoxLayout(dlg);
				auto* panel = new slamclip::Panel(m_app, {}, dlg);
				v->addWidget(panel);
				dlg->setProperty("panel", QVariant::fromValue(static_cast<QObject*>(panel)));
			}
			if (auto* panel = static_cast<slamclip::Panel*>(qvariant_cast<QObject*>(dlg->property("panel"))))
				panel->syncFromState();
			dlg->show();
			dlg->raise();
		});

		m_dxfAction = new QAction("Export do DXF…", this);
		m_dxfAction->setToolTip("Hrany a útvary (vybrané objekty, inak všetky skupiny „Hrany – …“) do DXF s vrstvami");
		m_dxfAction->setIcon(getIcon());
		connect(m_dxfAction, &QAction::triggered, this, [this]() {
			std::vector<ccHObject*> roots;
			for (ccHObject* e : m_app->getSelectedEntities())
				if (e && !e->isA(CC_TYPES::POINT_CLOUD))
					roots.push_back(e);
			if (roots.empty())
				roots = edgeexport::resultGroups(m_app);
			edgeexport::exportDxfDialog(m_app->getMainWindow(), m_app, roots);
		});
		m_edgeAction->setToolTip(m_edgeAction->toolTip() + "\n" + slamkit::buildInfo());
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, QString::fromUtf8("Vektorizácia"), 40, {m_edgeAction, m_lineAction, m_pipeAction, m_devAction, m_clipAction, m_dxfAction});
	return {m_edgeAction, m_lineAction, m_pipeAction, m_devAction, m_clipAction, m_dxfAction};
}

void qSlamVector::doEdgeTool(int family)
{
	if (!m_app)
		return;
	const std::vector<ccPointCloud*> clouds = selectedClouds(m_app);
	if (clouds.empty())
	{
		m_app->dispToConsole(kTag() + "Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ccPointCloud* pc = clouds.front();
	if (!pc->hasNormals() && EdgeTool::familyNeedsNormals(family))
	{
		const QString msg = QString("Mračno '%1' nemá normály – najprv spusti „SLAM normály“.").arg(pc->getName());
		m_app->dispToConsole(kTag() + msg, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		QMessageBox::warning(m_app->getMainWindow(), "SLAM vektorizácia", msg);
		return;
	}
	ccGLWindowInterface* win = m_app->getActiveGLWindow();
	if (!win)
	{
		m_app->dispToConsole(kTag() + "Nie je otvorené 3D okno", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	if (m_edgeTool && m_edgeTool->started())
	{
		if (m_edgeTool->family() == family)
			return;
		m_edgeTool->stop(true); // another tool family: the open one is closed first
	}

	// working index: one point per 2 cm voxel with its normal (built once per cloud)
	const qint64 normalsRev = pc->getMetaData("SlamNormals.Revision").toLongLong();
	if (!m_edgeIndex || m_edgeIndexCloud != pc->getUniqueID() || m_edgeIndexSize != pc->size() || m_edgeIndexNormals != pc->hasNormals() ||
	    m_edgeIndexNormalsRev != normalsRev)
	{
		const float spacing = 0.02f;
		auto index = std::make_shared<edgecore::Index>();
		QString error;
		bool built = false;
		std::vector<uint32_t> rep;
		const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		const size_t n = pc->size();
		bool ok = runWithProgress(m_app->getMainWindow(), QString("Príprava '%1' na hrany (voxel 2 cm)").arg(pc->getName()),
		                          [&](const slamkit::Progress&) {
			                          rep = slamkit::voxelRepresentatives(xyz, n, spacing);
			                          std::vector<float> wx(3 * rep.size()), wn(3 * rep.size());
			                          const bool hasN = pc->hasNormals();
			                          for (size_t j = 0; j < rep.size(); ++j)
			                          {
				                          const CCVector3 N = hasN ? pc->getPointNormal(rep[j]) : CCVector3(0, 0, 1);
				                          for (int d = 0; d < 3; ++d)
				                          {
					                          wx[3 * j + d] = xyz[3 * size_t(rep[j]) + d];
					                          wn[3 * j + d] = N.u[d];
				                          }
			                          }
			                          built = index->build(wx.data(), wn.data(), rep.size(), spacing);
		                          },
		                          error, "SLAM vektorizácia");
		if (!ok || !built)
		{
			m_app->dispToConsole(kTag() + "Príprava na hrany zlyhala " + error, ccMainAppInterface::ERR_CONSOLE_MESSAGE);
			return;
		}
		m_edgeIndex = index;
		m_edgeRep = std::make_shared<const std::vector<uint32_t>>(std::move(rep));
		m_edgeIndexCloud = pc->getUniqueID();
		m_edgeIndexSize = pc->size();
		m_edgeIndexNormals = pc->hasNormals();
		m_edgeIndexNormalsRev = normalsRev;
		m_app->dispToConsole(kTag() + QString("Hrany: pracovné mračno %1 bodov (voxel 2 cm)").arg(index->size()));
	}

	if (!m_edgeTool)
	{
		m_edgeTool = new EdgeTool(m_app, m_app->getMainWindow());
		connect(m_edgeTool, &ccOverlayDialog::processFinished, this, [this](bool) {
			m_app->unregisterOverlayDialog(m_edgeTool);
			m_app->updateUI();
		});
	}
	m_edgeTool->setFamily(family);
	m_edgeTool->setCloud(pc, m_edgeIndex, m_edgeRep);
	m_edgeTool->linkWith(win);
	m_app->registerOverlayDialog(m_edgeTool, Qt::TopRightCorner);
	if (!m_edgeTool->start())
	{
		m_app->unregisterOverlayDialog(m_edgeTool);
		return;
	}
	m_app->updateOverlayDialogsPlacement();
}
