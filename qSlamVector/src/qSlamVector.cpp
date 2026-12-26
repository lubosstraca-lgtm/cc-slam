#include "qSlamVector.h"
#include "SlamUi.h"

#include "BuildInfo.h"
#include "CloudUtil.h"
#include "EdgeCore.h"
#include "EdgeExport.h"
#include "EdgeTool.h"
#include "RunProgress.h"
#include "ShapeClip.h"
#include "SlamClip.h"
#include "Voxel.h"

// CloudCompare
#include <ccGLWindowInterface.h>
#include <ccHObjectCaster.h>
#include <ccPointCloud.h>

// Qt
#include <QElapsedTimer>
#include <QAction>
#include <QIcon>
#include <QToolBar>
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
		m_edgeAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/edge.png")));
		connect(m_edgeAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_PLANES); });
		m_lineAction = new QAction("Sledovanie línie, rezy, kóty", this);
		m_lineAction->setToolTip("Automatické / ručné sledovanie línií (obrubníky, päty stien, značenie), rez s profilom, výškové kóty");
		m_lineAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/line.png")));
		connect(m_lineAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_LINES); });
		m_pipeAction = new QAction("Potrubia a valce", this);
		m_pipeAction->setToolTip("Klik na rúru, stĺp, zábradlie → os valca s priemerom");
		m_pipeAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/pipe.png")));
		connect(m_pipeAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_PIPES); });
		m_devAction = new QAction("Odchýlky od roviny", this);
		m_devAction->setToolTip("Klik na stenu / podlahu → farebná mapa odchýlok od roviny + protokol");
		m_devAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/dev.png")));
		connect(m_devAction, &QAction::triggered, this, [this]() { doEdgeTool(EdgeTool::F_DEV); });
		m_clipAction = new QAction(QString::fromUtf8("Lišta Orez výšky"), this);
		m_clipAction->setToolTip(QString::fromUtf8("Zobrazí / skryje lištu „Orez výšky“: skryje body pod spodkom / nad vrchom vo všetkých mračnách\n"
		                                           "(strecha, strop) a nechá ich skryté, kým orez nevypneš – aj počas nástrojov SLAM"));
		m_clipAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/clip.png")));
		m_clipAction->setCheckable(true);
		connect(m_clipAction, &QAction::triggered, this, [this](bool show) {
			if (auto* tb = m_app->getMainWindow()->findChild<QToolBar*>(QStringLiteral("slamkit_cliptoolbar")))
			{
				tb->setVisible(show);
				if (show)
					tb->raise();
			}
		});

		m_shapeClipAction = new QAction(QString::fromUtf8("Orez útvarom, zoznam orezov"), this);
		m_shapeClipAction->setToolTip(QString::fromUtf8("Dočasne oreže mračno polygónom, kruhom alebo vybranou čiarou (napr. len jeden stĺp alebo dom).\n"
		                                                "Orezy ostanú v zozname a dajú sa jednotlivo zapínať a vypínať, platia aj počas nástrojov SLAM."));
		m_shapeClipAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/shapeclip.png")));
		connect(m_shapeClipAction, &QAction::triggered, this, [this]() {
			if (auto* a = m_app->getMainWindow()->findChild<QAction*>(QString::fromLatin1(slamclip::kShapeAction)))
				a->trigger();
		});

		m_dxfAction = new QAction("Export do DXF…", this);
		m_dxfAction->setToolTip("Hrany a útvary (vybrané objekty, inak všetky skupiny „Hrany – …“) do DXF s vrstvami");
		m_dxfAction->setIcon(QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/dxf.png")));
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
	// the shared height-clip toolbar (slamkit/cc/SlamClip.h); the action follows its visibility
	slamclip::installToolBar(m_app, QIcon(QStringLiteral(":/CC/plugin/qSlamVector/images/clip.png")));
	if (auto* tb = m_app->getMainWindow()->findChild<QToolBar*>(QStringLiteral("slamkit_cliptoolbar")))
	{
		m_clipAction->setChecked(tb->isVisible());
		connect(tb, &QToolBar::visibilityChanged, m_clipAction, &QAction::setChecked);
	}
	// all SLAM plugins together: menu "SLAM", toolbar "SLAM", panel "SLAM" (slamkit/cc/SlamUi.h)
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_DRAW, 10, {m_edgeAction});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_DRAW, 30, {m_pipeAction});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_DRAW, 40, {m_lineAction});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_CHECK, 20, {m_devAction});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_EXPORT, 10, {m_dxfAction});
	slamkit::ui::addActions(m_app, nullptr, slamkit::ui::G_VIEW, 30, {m_clipAction, m_shapeClipAction});
	return {m_edgeAction, m_lineAction, m_pipeAction, m_devAction, m_clipAction, m_shapeClipAction, m_dxfAction};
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
		QElapsedTimer clock;
		clock.start();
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
		m_edgeIndexEstimated = false;
		m_app->dispToConsole(kTag() + QString::fromUtf8("Hrany: pracovné mračno %1 bodov (voxel 2 cm), %2 s").arg(index->size()).arg(double(clock.elapsed()) / 1000.0, 0, 'f', 1));
	}
	if (!pc->hasNormals() && family == EdgeTool::F_PIPES && !m_edgeIndexEstimated)
	{
		// pipes and poles need only the direction of the surface: from the points, only where the tool looks (at
		// the click and along the traced pipe / pole), not for the whole cloud
		m_edgeIndex->enableLazyNormals();
		m_edgeIndexEstimated = true;
		m_app->dispToConsole(kTag() + QString::fromUtf8("Mračno nemá normály: pre potrubia a stĺpy sa odhadnú z bodov len pri kliku a pozdĺž sledovaného objektu."));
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
