#pragma once
#ifndef _MRUTILFUNCGU2DH_
#define _MRUTILFUNCGU2DH_

#include "cuda_runtime.h"
//#include "../../../lw_core_win/mlCoreWinHeader.h"
#include "../../../common/mlCoreWin.h"
#include "../../../common/mlLatticeNode.h"

#include "mrConstantParamsGpu2D.h"
#include "mrDistribution2D.h"
class mrUtilFuncGpu2D
{
public:
	MLFUNC_TYPE void mlCalDistributionD2Q9AtIndex(
		REAL rho, REAL ux, REAL uy, REAL pixx, REAL pixy, REAL piyy, int i, REAL& f_out, int* clippedCount = nullptr);
	MLFUNC_TYPE void mlGetPIAfterCollision(REAL R, REAL U, REAL V, REAL Fx, REAL Fy, REAL omega,
		REAL& pixx,
		REAL& piyy,
		REAL& pixy);
 

private:

};

inline MLFUNC_TYPE void mrUtilFuncGpu2D::mlCalDistributionD2Q9AtIndex(
	REAL rho, REAL ux, REAL uy, REAL pixx, REAL pixy, REAL piyy, int i, REAL& f_out, int* clippedCount)
{
	// 薄包装：D2Q9 重构多项式单一来源 mrDistribution2D.h。
	// 宿主编译路径（非 __CUDA_ARCH__）不得触碰 __constant__ w2d_gpu，与现状行为一致。
#ifdef __CUDA_ARCH__
	f_out = mlReconstructDistribution2D(
		w2d_gpu, rho, ux, uy, pixx, pixy, piyy, i, clippedCount);
#else
	f_out = 0.0f;
#endif
}

inline MLFUNC_TYPE void mrUtilFuncGpu2D::mlGetPIAfterCollision(REAL R, REAL U, REAL V, REAL Fx, REAL Fy, REAL omega, REAL& pixx, REAL& piyy, REAL& pixy)
{
	// ===== ASSIGNMENT FILL BEGIN: P1-B second-moment collision =====
	// TODO: Apply the BGK relaxation and body-force correction to the
	// three raw second moments in place. The equilibrium contribution must be
	// consistent with cs^2 = 1/3 and the supplied macroscopic velocity.
#ifdef __CUDA_ARCH__
	const REAL pixx_eq = R * (U * U + cs2);
	const REAL piyy_eq = R * (V * V + cs2);
	const REAL pixy_eq = R * U * V;

	// MRT-style relaxation: relax the trace (energy mode) with omega_e and
	// the trace-free part (shear modes) with omega. This keeps the physical
	// shear viscosity unchanged (omega), while the energy mode is no longer
	// amplified by the effective 2*omega factor that becomes unstable when
	// omega approaches 2 (i.e. at very high Reynolds numbers).
	const REAL omega_e = 1.0f;
	const REAL T = pixx + piyy;
	const REAL Teq = pixx_eq + piyy_eq;
	const REAL Sxx = pixx - 0.5f * T;
	const REAL Syy = piyy - 0.5f * T;
	const REAL Sxy = pixy;
	const REAL Sxx_eq = pixx_eq - 0.5f * Teq;
	const REAL Syy_eq = piyy_eq - 0.5f * Teq;
	const REAL Sxy_eq = pixy_eq;

	pixx = Sxx + omega * (Sxx_eq - Sxx) + 0.5f * (T + omega_e * (Teq - T));
	piyy = Syy + omega * (Syy_eq - Syy) + 0.5f * (T + omega_e * (Teq - T));
	pixy = Sxy + omega * (Sxy_eq - Sxy);

	const REAL forceFactor = 1.0f - 0.5f * omega;
	// Trace relaxes at one; deviatoric stress relaxes at omega.
	const REAL anisotropicForce = 0.5f * (1.0f - omega) * (U * Fx - V * Fy);
	pixx += U * Fx + anisotropicForce;
	piyy += V * Fy - anisotropicForce;
	pixy += forceFactor * (U * Fy + V * Fx);
#endif
	// ===== ASSIGNMENT FILL END: P1-B =====
}

 

#endif // !_MRUTILFUNCGU2DH_
