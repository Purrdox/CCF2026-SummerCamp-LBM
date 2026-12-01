#pragma once
#ifndef _MRDISTRIBUTION2DH_
#define _MRDISTRIBUTION2DH_

#include "../../../common/mlCoreWin.h"

// D2Q9 分布重构（P1-A 同一数学的单一来源）。
// 由宏观量 (rho, ux, uy, pixx, pixy, piyy) 重构方向 i 的 f_i，
// 乘以外传权重表 weights[i]，负值钳制为 0。
// GPU 端传 w2d_gpu（仅 device 路径），CPU 端传 w2d_cpu。
MLFUNC_TYPE inline REAL mlReconstructDistribution2D(
	const float* weights,
	REAL rho, REAL ux, REAL uy,
	REAL pixx, REAL pixy, REAL piyy,
	int i, int* clippedCount = nullptr)
{
	const REAL a0 = rho;
	const REAL ax = rho * ux;
	const REAL ay = rho * uy;
	const REAL axx = rho * pixx;
	const REAL ayy = rho * piyy;
	const REAL axy = rho * pixy;
	const REAL axxy =
		-2.0f * rho * uy * ux * ux + 2.0f * axy * ux + axx * uy;
	const REAL axyy =
		-2.0f * rho * ux * uy * uy + 2.0f * axy * uy + ayy * ux;

	REAL polynomial = 0.0f;
	switch (i)
	{
	case 0: polynomial = a0 - 1.5f * axx - 1.5f * ayy; break;
	case 1: polynomial = a0 + 3.0f * ax + 3.0f * axx - 4.5f * axyy - 1.5f * ayy; break;
	case 2: polynomial = a0 - 1.5f * axx - 4.5f * axxy + 3.0f * ay + 3.0f * ayy; break;
	case 3: polynomial = a0 - 3.0f * ax + 3.0f * axx + 4.5f * axyy - 1.5f * ayy; break;
	case 4: polynomial = a0 - 1.5f * axx + 4.5f * axxy - 3.0f * ay + 3.0f * ayy; break;
	case 5: polynomial = a0 + 3.0f * ax + 3.0f * axx + 9.0f * axy +
		9.0f * axxy + 9.0f * axyy + 3.0f * ay + 3.0f * ayy; break;
	case 6: polynomial = a0 - 3.0f * ax + 3.0f * axx - 9.0f * axy +
		9.0f * axxy - 9.0f * axyy + 3.0f * ay + 3.0f * ayy; break;
	case 7: polynomial = a0 - 3.0f * ax + 3.0f * axx + 9.0f * axy -
		9.0f * axxy - 9.0f * axyy - 3.0f * ay + 3.0f * ayy; break;
	case 8: polynomial = a0 + 3.0f * ax + 3.0f * axx - 9.0f * axy -
		9.0f * axxy + 9.0f * axyy - 3.0f * ay + 3.0f * ayy; break;
	}

	const REAL f = weights[i] * polynomial;
	if (f < 0.0f) {
		if (clippedCount) ++*clippedCount;
		return 0.0f;
	}
	return f;
}

#endif // !_MRDISTRIBUTION2DH_
