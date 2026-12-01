#pragma once
// slamkit: job profile (Interior / Exterior / Forest / Garden) shared by all SLAM plugins.
// Stored in the cloud (metadata "Slam.Profile", kept in BIN files) and as the last used one
// (QSettings "slamkit/profile"). Every plugin shows it at the top of its dialog / panel and sets its
// defaults from it; individual parameters can still be changed.

#include <ccPointCloud.h>

#include <QComboBox>
#include <QSettings>
#include <QStringList>

#include <functional>

namespace slamkit
{
enum JobProfile
{
	PROFILE_INTERIOR = 0, //!< rooms, walls, floors (mirrors in rooms)
	PROFILE_EXTERIOR = 1, //!< built-up area, facades, streets, terrain
	PROFILE_FOREST = 2,   //!< dense, overgrown stands
	PROFILE_GARDEN = 3    //!< gardens, parks, solitary trees
};

inline QStringList profileNames()
{
	return {QString::fromUtf8("Interiér"), QString::fromUtf8("Exteriér (zástavba, ulica)"), QString::fromUtf8("Les"),
	        QString::fromUtf8("Záhrada / park (solitéry)")};
}

//! profile of the cloud; else the last used one; else exterior
inline int jobProfile(const ccHObject* pc)
{
	if (pc && pc->hasMetaData("Slam.Profile"))
		return qBound(0, pc->getMetaData("Slam.Profile").toInt(), 3);
	return qBound(0, QSettings().value("slamkit/profile", PROFILE_EXTERIOR).toInt(), 3);
}

//! the cloud has a profile set explicitly (not just the last used one)
inline bool hasJobProfile(const ccHObject* pc)
{
	return pc && pc->hasMetaData("Slam.Profile");
}

inline void setJobProfile(ccHObject* pc, int profile)
{
	if (pc)
		pc->setMetaData("Slam.Profile", QVariant(profile));
	QSettings().setValue("slamkit/profile", profile);
}

//! combo bound to the profile of `pc`: a change is stored and `changed` is called with the new profile
inline QComboBox* profileCombo(ccHObject* pc, const std::function<void(int)>& changed = {}, QWidget* parent = nullptr)
{
	auto* c = new QComboBox(parent);
	c->addItems(profileNames());
	c->setCurrentIndex(jobProfile(pc));
	c->setToolTip(QString::fromUtf8("Profil zákazky – spoločný pre všetky SLAM pluginy, uloží sa do mračna (BIN).\n"
	                                "Nastaví predvoľby: terén, režim vektorizácie, TreeSeg, Ghosty, GCP. Parametre sa dajú ďalej meniť."));
	QObject::connect(c, QOverload<int>::of(&QComboBox::activated), c, [pc, changed](int k) {
		setJobProfile(pc, k);
		if (changed)
			changed(k);
	});
	return c;
}

//! applies the profile defaults once per profile change: true when `group` (QSettings group of a
//! plugin) was last set up for another profile than the one of `pc` (and remembers the new one)
inline bool profileChangedFor(const QString& group, const ccHObject* pc)
{
	QSettings s;
	const int p = jobProfile(pc), last = s.value(group + "/profileApplied", -1).toInt();
	s.setValue(group + "/profileApplied", p);
	return last != p;
}
} // namespace slamkit
