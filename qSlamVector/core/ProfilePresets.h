#pragma once
// Ready-made profiles of objects met often (rails, guardrails, concrete barriers, kerbs...): the same
// drawn profiles as in the library, only shipped with the plugin. Dimensions: see docs/tracev2.md.

#include "ProfileCore.h"

#include <string>
#include <vector>

namespace edgecore
{

struct ProfilePreset
{
	std::string id;    //!< never changes (saved in the settings)
	std::string group; //!< heading in the list
	std::string name;
	std::string note;  //!< dimensions, what adapts, where to click
	VecProfile P;
};
const std::vector<ProfilePreset>& profilePresets();
const ProfilePreset* findPreset(const std::string& id);

} // namespace edgecore
