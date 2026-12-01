#pragma once
#ifndef MRFLOW2DH_
#define MRFLOW2DH_

#include "../../../common/mlFluid.h"
#include "../../../common/mlFluidParam.h"
#include "../../../common/mlLbmCommon.h"
#include "../../../common/mlCuRunTime.h"
//#include "../../../3rdParty/helper_cuda.h"
#include "../../../3rdParty/helper_cuda.h"
#include "../../../common/mlCommon.h"

#include <fstream>
#include <iostream>
#include <vector>

// 2D cell macro quantities; layout matches the 6 consecutive fMom components:
// rho, ux, uy, sxx, syy, sxy.
struct Moments2D
{
	REAL rho;
	REAL ux;
	REAL uy;
	REAL sxx;
	REAL syy;
	REAL sxy;
};

class mrFlow2D
{
public:
	mrFlow2D();
	~mrFlow2D();
	mrFlow2D(const mrFlow2D&) = delete;
	mrFlow2D& operator=(const mrFlow2D&) = delete;
	MLLATTICENODE_FLAG* flag;// domain flag

/*
* rhoVar 0
* uxVar  1
* uyVar  2
* pixx   3
* piyy   4
* pixy   5
*/
	REAL* fMom;
	REAL* fMomPost;
	MLFluidParam2D* param;
	REAL* forcex;
	REAL* forcey;
	REAL vis_shear;
	long count = 0;
	unsigned long long densityResets = 0, speedClips = 0, negativePopulations = 0;

	void Create
	(
		REAL x0, REAL y0,
		long width, long height,
		REAL delta_x,
		REAL box_w, REAL box_h,
		REAL vis, REAL gy
	);

	int Nx() const { return (int)param->samples.x; }
	int Ny() const { return (int)param->samples.y; }
	int Count() const { return (int)count; }

	Moments2D Moments(int index) const
	{
		const REAL* m = fMom + index * 6;
		Moments2D v;
		v.rho = m[0]; v.ux = m[1]; v.uy = m[2];
		v.sxx = m[3]; v.syy = m[4]; v.sxy = m[5];
		return v;
	}

	void SetMoments(int index, const Moments2D& value)
	{
		REAL* m = fMom + index * 6;
		REAL* p = fMomPost + index * 6;
		m[0] = p[0] = value.rho;
		m[1] = p[1] = value.ux;
		m[2] = p[2] = value.uy;
		m[3] = p[3] = value.sxx;
		m[4] = p[4] = value.syy;
		m[5] = p[5] = value.sxy;
	}

	REAL Ux(int index) const { return fMom[index * 6 + 1]; }
	REAL Uy(int index) const { return fMom[index * 6 + 2]; }
	REAL ForceX(int index) const { return forcex[index]; }
	REAL ForceY(int index) const { return forcey[index]; }

	// Mark this object as NOT owning its heap arrays. Used by device snapshot
	// shims: after a raw cudaMemcpy from the device struct, the shim must not
	// free the (device) pointers in its destructor.
	void ReleaseOwnership() { ownsHeap = false; }
private:
	bool ownsHeap = false;   // true: this object owns the heap arrays (device shim: false)
};

inline mrFlow2D::mrFlow2D()
{
	flag = NULL; fMom = NULL; fMomPost = NULL;
	param = NULL; forcex = NULL; forcey = NULL;
	ownsHeap = false;
}

inline mrFlow2D::~mrFlow2D()
{
	if (ownsHeap)
	{
		delete[] fMom; fMom = NULL;
		delete[] fMomPost; fMomPost = NULL;
		delete[] flag; flag = NULL;
		delete[] param; param = NULL;
		delete[] forcex; forcex = NULL;
		delete[] forcey; forcey = NULL;
		ownsHeap = false;
	}
}

inline void mrFlow2D::Create(
	REAL x0, REAL y0,
	long width, long height,
	REAL delta_x,
	REAL box_w, REAL box_h,
	REAL vis, REAL gy
)
{
	this->vis_shear = vis;
	param = new MLFluidParam2D[1];
	long sample_x_count = 0; long sample_y_count = 0;
	REAL endx = 0; REAL endy = 0;
	REAL i = 0;
	for (i = x0; i < box_w + x0; i += delta_x)
	{
		sample_x_count++;
	}
	endx = i - delta_x;
	for (i = y0; i < box_h + y0; i += delta_x)
	{
		sample_y_count++;
	}
	endy = i - delta_x;
	count = sample_x_count * sample_y_count;
	param->start_pt.x = x0;		param->start_pt.y = y0;
	param->end_pt.x = endx;		param->end_pt.y = endy;
	param->delta_x = delta_x;	param->delta_t = delta_x;
	param->validCount = count;	param->box_size.x = box_w; 	param->box_size.y = box_h;
	param->domian_size.x = width;		param->domian_size.y = height;
	param->samples.x = sample_x_count;	param->samples.y = sample_y_count;
	param->gx = 0;
	param->gy = gy;
	fMom = new REAL[6 * count];
	fMomPost = new REAL[6 * count];
	flag = new MLLATTICENODE_FLAG[count];
	forcex = new REAL[count];
	forcey = new REAL[count];
	ownsHeap = true;

	for (long y = 0; y < sample_y_count; y++)
	{
		for (long x = 0; x < sample_x_count; x++)
		{
			int num = y * sample_x_count + x;
			flag[num] = ML_FLUID;
			forcex[num] = 0;
			forcey[num] = 0;
		}
	}
}


#endif // !MRFLOW2DH_
