#pragma once
// slamkit: differences between CloudCompare 2.14.alpha (Qt 5) and 2.14.beta (Qt 6) used by the plugins.
// SLAMKIT_CC_SHARED_SF is defined by slamkit.cmake when scalar fields are held in shared pointers (beta).

#include <ccPointCloud.h>
#include <ccScalarField.h>

#include <cctype>
#include <memory>
#include <string>
#include <vector>

namespace cccompat
{

// 2.14.beta holds scalar fields in shared pointers, 2.14.alpha in raw pointers
inline CCCoreLib::ScalarField* rawPtr(CCCoreLib::ScalarField* p)
{
	return p;
}
template <class T> inline T* rawPtr(const std::shared_ptr<T>& p)
{
	return p.get();
}

//! scalar field by name (nullptr if missing); the exact name first, then case-insensitive
//! (e.g. 'intensity' from PLY / text files)
inline CCCoreLib::ScalarField* sfByName(const ccPointCloud* pc, const std::string& name)
{
	if (!pc)
		return nullptr;
	int idx = pc->getScalarFieldIndexByName(name);
	if (idx < 0)
	{
		auto lower = [](std::string s) {
			for (char& ch : s)
				ch = char(std::tolower(static_cast<unsigned char>(ch)));
			return s;
		};
		const std::string want = lower(name);
		for (unsigned i = 0; i < pc->getNumberOfScalarFields() && idx < 0; ++i)
			if (lower(pc->getScalarFieldName(int(i))) == want)
				idx = int(i);
	}
	return idx >= 0 ? rawPtr(pc->getScalarField(idx)) : nullptr;
}

//! replaces / adds a scalar field of n values given by value(i); returns its index (or -1)
template <class Fn>
inline int setScalarFieldFn(ccPointCloud* pc, const std::string& name, size_t n, Fn value, ccScalarField** created = nullptr)
{
	const int old = pc->getScalarFieldIndexByName(name);
	if (old >= 0)
		pc->deleteScalarField(old);
#ifdef SLAMKIT_CC_SHARED_SF
	auto sf = std::make_shared<ccScalarField>(name);
	if (!sf->resizeSafe(n))
		return -1;
	for (size_t i = 0; i < n; ++i)
		sf->setValue(i, ScalarType(value(i)));
	sf->computeMinAndMax();
	if (created)
		*created = sf.get();
	return pc->addScalarField(sf);
#else
	auto* sf = new ccScalarField(name.c_str());
	if (!sf->resizeSafe(n))
	{
		sf->release();
		return -1;
	}
	for (size_t i = 0; i < n; ++i)
		sf->setValue(i, ScalarType(value(i)));
	sf->computeMinAndMax();
	const int idx = pc->addScalarField(sf);
	if (idx < 0)
		sf->release();
	else if (created)
		*created = sf;
	return idx;
#endif
}

//! replaces / adds a scalar field filled with `values`; returns its index (or -1) and the field
inline int setScalarField(ccPointCloud* pc, const std::string& name, const std::vector<float>& values, ccScalarField** created = nullptr)
{
	return setScalarFieldFn(pc, name, values.size(), [&values](size_t i) { return values[i]; }, created);
}

//! adds a scalar field (an existing one of the same name is replaced)
template <class Fn>
inline int addScalarFieldFn(ccPointCloud* pc, const std::string& name, size_t n, Fn value)
{
	return setScalarFieldFn(pc, name, n, value);
}

} // namespace cccompat
