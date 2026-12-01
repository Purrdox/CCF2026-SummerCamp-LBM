#pragma once
#ifndef MLUTIL2DH_
#define MLUTIL2DH_

#include <algorithm>
#include <cmath>

#include "../../../common/mlCoreWin.h"

// 唯一实现：ClampFloat / IsFinite 全工程共用，禁止再在匿名命名空间复制。
inline float ClampFloat(float value, float minValue, float maxValue)
{
	return std::max(minValue, std::min(value, maxValue));
}

inline bool IsFinite(REAL value)
{
	return std::isfinite((double)value) != 0;
}

#endif // !MLUTIL2DH_
