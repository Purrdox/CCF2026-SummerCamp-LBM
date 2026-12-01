
#include "../../../common/BodyColors.h"
#include "../../../common/mlcudaCommon.h"
#include "mrConstantParamsGpu2D.h"
#include "mrUtilFuncGpu2D.h"
#include "mrLbmSolverGpu2D.h"


// CUDA 优化：1D 线性格点映射（256 线程/块）+ __restrict__ + #pragma unroll。
// 连续线程映射到连续格点，warp 内访存完全合并；数值与原 2D 实现逐位一致
// （仅内存布局与指令调度改变，物理公式未动）。
__global__ void mrSolver2DKernel(
	mrFlow2D* __restrict__ mlflow, int sample_x, int sample_y, int sample_num)
{
	// ===== ASSIGNMENT FILL BEGIN: P1-C GPU LBM update kernel =====
	// 1. 1D 线性映射：线程 → 格点序号 index，越界直接退出。
	const int index = blockIdx.x * blockDim.x + threadIdx.x;
	if (index >= sample_num)
	{
		return;
	}

	// 只处理流体格点（边界/固体矩由 case 层预写）。
	if (mlflow[0].flag[index] != ML_FLUID)
	{
		return;
	}

	const int y = index / sample_x;
	const int x = index - y * sample_x;

	// 粘度为全场一致标量：松弛参数提前算一次，避免逐格重复访存与除法。
	const REAL vis = mlflow[0].vis_shear;
	const REAL tau = 0.5f + vis / cs2;
	const REAL omega = 1.0f / tau;

	// Pull streaming: reconstruct each population from its upstream neighbor.
	mrUtilFuncGpu2D util;
	REAL f[9];
	int clippedPopulations = 0;
#pragma unroll
	for (int i = 0; i < 9; i++)
	{
		int nx = x - (int)ex2d_gpu[i];
		int ny = y - (int)ey2d_gpu[i];
		if (nx < 0) nx = 0;
		if (nx >= sample_x) nx = sample_x - 1;
		if (ny < 0) ny = 0;
		if (ny >= sample_y) ny = sample_y - 1;
		const int neighborIdx = ny * sample_x + nx;
		const REAL* neighborMom = &mlflow[0].fMom[neighborIdx * 6];
		util.mlCalDistributionD2Q9AtIndex(
			neighborMom[0], neighborMom[1], neighborMom[2],
			neighborMom[3], neighborMom[5], neighborMom[4],
			i, f[i], &clippedPopulations);
	}
	if (clippedPopulations) atomicAdd(&mlflow->negativePopulations, (unsigned long long)clippedPopulations);

	// Recover density, force-corrected velocity and raw second moments.
	REAL rho = 0.0f;
	REAL ux_times_rho = 0.0f;
	REAL uy_times_rho = 0.0f;
	REAL pixx_raw = 0.0f;
	REAL piyy_raw = 0.0f;
	REAL pixy_raw = 0.0f;
#pragma unroll
	for (int i = 0; i < 9; i++)
	{
		rho += f[i];
		ux_times_rho += f[i] * ex2d_gpu[i];
		uy_times_rho += f[i] * ey2d_gpu[i];
		pixx_raw += f[i] * ex2d_gpu[i] * ex2d_gpu[i];
		piyy_raw += f[i] * ey2d_gpu[i] * ey2d_gpu[i];
		pixy_raw += f[i] * ex2d_gpu[i] * ey2d_gpu[i];
	}

	REAL Fx = mlflow[0].forcex[index];
	REAL Fy = mlflow[0].forcey[index];
	REAL ux = (ux_times_rho + 0.5f * Fx) / rho;
	REAL uy = (uy_times_rho + 0.5f * Fy) / rho;

	// 速度上限锁：密度退化（越界 / NaN）时把该格点重置为平衡态，否则把
	// 速度幅值限制在 umax2d_gpu 以内。防止高流速 / 强外力下 rho 除零产生
	// NaN 并逐格扩散导致程序崩溃。
	if (!isfinite(rho) || rho < 0.5f || rho > 1.5f || !isfinite(ux) || !isfinite(uy))
	{
		atomicAdd(&mlflow->densityResets, 1ULL);
		Fx = Fy = 0.0f;
		rho = 1.0f;
		ux = 0.0f;
		uy = 0.0f;
		pixx_raw = rho * cs2;
		piyy_raw = rho * cs2;
		pixy_raw = 0.0f;
	}

	const REAL midSpeed = sqrtf(ux * ux + uy * uy);
	if (midSpeed > umax2d_gpu) {
		const REAL scale = umax2d_gpu / midSpeed;
		ux *= scale;
		uy *= scale;
	}
	// Collide the raw second moments with body-force correction.
	// （vis/tau/omega 已在格点入口处一次性算好，这里直接使用）
	util.mlGetPIAfterCollision(
		rho, ux, uy, Fx, Fy, omega, pixx_raw, piyy_raw, pixy_raw);

	// Normalize the second moments and write all six values to fMomPost.
	REAL* post = &mlflow[0].fMomPost[index * 6];
	post[0] = rho;
	// Collision uses the half-force velocity. The next pull reconstructs from
	// the endpoint momentum j + F (one complete lattice step).
	REAL endUx = ux + 0.5f * Fx / rho;
	REAL endUy = uy + 0.5f * Fy / rho;
	const REAL speed = sqrtf(endUx * endUx + endUy * endUy);
	if (midSpeed > umax2d_gpu || speed > umax2d_gpu) atomicAdd(&mlflow->speedClips, 1ULL);
	if (speed > umax2d_gpu) {
		const REAL scale = umax2d_gpu / speed;
		endUx *= scale;
		endUy *= scale;
	}
	post[1] = endUx;
	post[2] = endUy;
	post[3] = pixx_raw / rho - cs2;
	post[4] = piyy_raw / rho - cs2;
	post[5] = pixy_raw / rho;
	// ===== ASSIGNMENT FILL END: P1-C =====
}
__host__ __device__
void MomSwap(REAL*& pt1, REAL*& pt2) {
	REAL* temp = pt1;
	pt1 = pt2;
	pt2 = temp;
}
__global__ void mrSolver2D_step2Kernel(
	mrFlow2D* mlflow, int sample_x, int sample_y, int sample_num)
{
	MomSwap(mlflow[0].fMom, mlflow[0].fMomPost);
}


void mrSolver2DGpu(mrFlow2D* mlflow, MLFluidParam2D* param)
{
	int sample_x = param->samples.x;
	int sample_y = param->samples.y;
	int sample_num = sample_x * sample_y;

	// CUDA 优化：256 线程 1D 块（原 8×8=64 线程 2D 块），线程线性映射格点，
	// warp 访存完全合并；取消每步 cudaDeviceSynchronize()（异步队列化，消除
	// 每步同步延迟）。正确性由帧末 CopyMomentsFromDevice 的 D2H 拷贝
	// （cudaMemcpy 同步）隐式保证；错误由 GetLastError 在每步捕获。
	const int threads1 = 256;
	const int blocks1 = (sample_num + threads1 - 1) / threads1;
	mrSolver2DKernel << <blocks1, threads1 >> >
		(
			mlflow,
			sample_x, sample_y,
			sample_num
			);
	checkCudaErrors(cudaGetLastError());
	mrSolver2D_step2Kernel << <1, 1 >> >
		(
			mlflow,
			sample_x, sample_y,
			sample_num
			);
	checkCudaErrors(cudaGetLastError());
}

// ---- B1：GPU 端着色（把 host BuildFieldImage 下移）----

// MAGMA 色表（256×3 float，最近邻查表），由 mrUploadColorizeTables 从 host
// ColorRamp 上传。数值与 host set_GLcolor 的 fabs(v)*255 取整查表完全一致。
__constant__ float d_magmaRgb[3 * 256];

void mrUploadColorizeTables(const float* magmaRgb)
{
	if (magmaRgb == NULL)
	{
		return;
	}
	checkCudaErrors(cudaMemcpyToSymbol(
		d_magmaRgb, magmaRgb, sizeof(d_magmaRgb), 0, cudaMemcpyHostToDevice));
}

// 着色语义与 host BuildFieldImage（src/Simulation.cpp）逐位一致：
// - ML_SOLID：青绿色（BodyColors）；ML_WALL*（不含 FOR/BACK/CORNER）：中灰；
// - 速度视图：speed = sqrt(ux²+uy²)，normalized=speed/speedColorMax 钳到 [0,1]，
//   取 MAGMA 表第 (int)(normalized*255) 项（最近邻，与 set_GLcolor 同）；
// - 涡量视图：4 邻居中心差分（固体邻域回退为中心值），
//   normalized=涡量/vorticityColorMax 钳到 [-1,1]，MapVorticityColor 双色映射。
__global__ void mrColorizeKernel(
	mrFlow2D* __restrict__ mlflow,
	unsigned char* __restrict__ rgbOut,
	int sample_x, int sample_y, int sample_num,
	int view, float speedColorMax, float vorticityColorMax, const float* smoke)
{
	const int index = blockIdx.x * blockDim.x + threadIdx.x;
	if (index >= sample_num)
	{
		return;
	}

	const MLLATTICENODE_FLAG flag = mlflow[0].flag[index];
	float r;
	float g;
	float b;
	if (flag == ML_SOLID)
	{
		r = BodyColors::fillR;
		g = BodyColors::fillG;
		b = BodyColors::fillB;
	}
	else if (flag == ML_WALL ||
		flag == ML_WALL_LEFT ||
		flag == ML_WALL_RIGHT ||
		flag == ML_WALL_DOWN ||
		flag == ML_WALL_UP)
	{
		r = 0.16f;
		g = 0.18f;
		b = 0.20f;
	}
    else if (view == 2 && smoke != nullptr)
    {
        r = smoke[3 * index];
        g = smoke[3 * index + 1];
        b = smoke[3 * index + 2];
    }
	else if (view == 0)
	{
		const REAL ux = mlflow[0].fMom[index * 6 + 1];
		const REAL uy = mlflow[0].fMom[index * 6 + 2];
		float normalized = sqrtf(ux * ux + uy * uy) / speedColorMax;
		if (normalized < 0.0f) normalized = 0.0f;
		if (normalized > 1.0f) normalized = 1.0f;
		int i = (int)(normalized * 255.0f);
		if (i > 255) i = 255;
		r = d_magmaRgb[3 * i + 0];
		g = d_magmaRgb[3 * i + 1];
		b = d_magmaRgb[3 * i + 2];
	}
	else
	{
		const int y = index / sample_x;
		const int x = index - y * sample_x;
		const int left = y * sample_x + (x > 0 ? x - 1 : 0);
		const int right = y * sample_x + (x < sample_x - 1 ? x + 1 : sample_x - 1);
		const int down = (y > 0 ? y - 1 : 0) * sample_x + x;
		const int up = (y < sample_y - 1 ? y + 1 : sample_y - 1) * sample_x + x;
		const REAL centerUx = mlflow[0].fMom[index * 6 + 1];
		const REAL centerUy = mlflow[0].fMom[index * 6 + 2];
		const REAL leftUy = mlflow[0].flag[left] == ML_SOLID
			? centerUy
			: mlflow[0].fMom[left * 6 + 2];
		const REAL rightUy = mlflow[0].flag[right] == ML_SOLID
			? centerUy
			: mlflow[0].fMom[right * 6 + 2];
		const REAL downUx = mlflow[0].flag[down] == ML_SOLID
			? centerUx
			: mlflow[0].fMom[down * 6 + 1];
		const REAL upUx = mlflow[0].flag[up] == ML_SOLID
			? centerUx
			: mlflow[0].fMom[up * 6 + 1];
		const float vort = 0.5f * ((rightUy - leftUy) - (upUx - downUx));
		float normalized = vort / vorticityColorMax;
		if (normalized < -1.0f) normalized = -1.0f;
		if (normalized > 1.0f) normalized = 1.0f;
		// MapVorticityColor（host Renderer.cpp）：amount=|v|，负=蓝、正=红，中心白
		const float amount = fminf(1.0f, fabsf(normalized));
		if (normalized < 0.0f)
		{
			r = 0.93f + amount * (0.12f - 0.93f);
			g = 0.94f + amount * (0.35f - 0.94f);
			b = 0.91f + amount * (0.72f - 0.91f);
		}
		else
		{
			r = 0.93f + amount * (0.78f - 0.93f);
			g = 0.94f + amount * (0.16f - 0.94f);
			b = 0.91f + amount * (0.18f - 0.91f);
		}
	}

	rgbOut[index * 3 + 0] = (unsigned char)(fminf(1.0f, fmaxf(0.0f, r)) * 255.0f);
	rgbOut[index * 3 + 1] = (unsigned char)(fminf(1.0f, fmaxf(0.0f, g)) * 255.0f);
	rgbOut[index * 3 + 2] = (unsigned char)(fminf(1.0f, fmaxf(0.0f, b)) * 255.0f);
}

void mrColorizeGpu(
	mrFlow2D* mlflow,
	unsigned char* rgbOut,
	int sample_x, int sample_y, int sample_num,
	int view, float speedColorMax, float vorticityColorMax, const float* smoke)
{
	if (mlflow == NULL || rgbOut == NULL || sample_num <= 0)
	{
		return;
	}
	const int threads1 = 256;
	const int blocks1 = (sample_num + threads1 - 1) / threads1;
	mrColorizeKernel << <blocks1, threads1 >> >
		(
			mlflow,
			rgbOut,
			sample_x, sample_y, sample_num,
			view, speedColorMax, vorticityColorMax, smoke
			);
	checkCudaErrors(cudaGetLastError());
}

// ---- C1：GPU 烟雾（把 host AdvectSmoke 下移）----

__global__ void mrClearNonFluidSmokeKernel(mrFlow2D* flow, float* a, float* b, int cells)
{
	const int i = blockIdx.x * blockDim.x + threadIdx.x;
	if (i >= cells || flow[0].flag[i] == ML_FLUID) return;
	for (int c = 0; c < 3; ++c) a[3*i+c] = b[3*i+c] = 0.0f;
}

void mrClearNonFluidSmokeGpu(mrFlow2D* flow, float* a, float* b, int cells)
{
	if (!flow || !a || !b || cells <= 0) return;
	mrClearNonFluidSmokeKernel<<<(cells+255)/256,256>>>(flow,a,b,cells);
	checkCudaErrors(cudaGetLastError());
}

__device__ bool mrSmokeWall(MLLATTICENODE_FLAG flag)
{
	return flag == ML_SOLID || flag == ML_WALL || flag == ML_WALL_LEFT ||
		flag == ML_WALL_RIGHT || flag == ML_WALL_UP || flag == ML_WALL_DOWN ||
		flag == ML_WALL_FOR || flag == ML_WALL_BACK || flag == ML_WALL_CORNER;
}

// Trace against the existing cell mask (cell faces at integer +/- 0.5).
// Returning the first hit prevents tunnelling and diagonal sampling through corners.
// This is a voxel-boundary adaptation, not an SDF/cut-cell fluid solver.
__device__ float mrSmokeTraceFraction(const MLLATTICENODE_FLAG* flags, int nx,
	int x, int y, float endX, float endY)
{
	const float dx=endX-x, dy=endY-y;
	const int sx=dx>0 ? 1 : -1, sy=dy>0 ? 1 : -1;
	const float stepX=dx!=0 ? 1.0f/fabsf(dx) : 1.0e30f;
	const float stepY=dy!=0 ? 1.0f/fabsf(dy) : 1.0e30f;
	float tx=.5f*stepX, ty=.5f*stepY;
	while (fminf(tx,ty)<=1.0f) {
		const float t=fminf(tx,ty);
		const bool crossX=tx<=ty, crossY=ty<=tx;
		if ((crossX && mrSmokeWall(flags[y*nx+x+sx])) ||
			(crossY && mrSmokeWall(flags[(y+sy)*nx+x])))
			return fmaxf(0.0f,t-1.0e-4f);
		if (crossX) {x+=sx;tx+=stepX;}
		if (crossY) {y+=sy;ty+=stepY;}
		if (mrSmokeWall(flags[y*nx+x])) return fmaxf(0.0f,t-1.0e-4f);
	}
	return 1.0f;
}

// Semi-Lagrangian scalar transport: solids contain no density. Clip backtraces
// at walls, then renormalize the visible non-wall interpolation weights. This
// extends concentration from the fluid side without freezing tangential motion.
__global__ void mrAdvectSmokeKernel(
	mrFlow2D* __restrict__ mlflow,
	const float* __restrict__ smokeIn,
	float* __restrict__ smokeOut,
	int sample_x, int sample_y, int sample_num,
	float dtStep, float timeFraction,
	float bgR, float bgG, float bgB)
{
	const int idx = blockIdx.x * blockDim.x + threadIdx.x;
	if (idx >= sample_num)
	{
		return;
	}
	const int y = idx / sample_x;
	const int x = idx - y * sample_x;
	const int c0 = idx * 3;
	const MLLATTICENODE_FLAG flag = mlflow[0].flag[idx];
	const float* in = smokeIn;

	if (flag != ML_FLUID)
	{
		smokeOut[c0 + 0] = bgR;
		smokeOut[c0 + 1] = bgG;
		smokeOut[c0 + 2] = bgB;
		return;
	}
	const float* begin = &mlflow->fMomPost[idx * 6];  // previous endpoint after the LBM swap
	const float* end = &mlflow->fMom[idx * 6];
	const float ux = begin[1] + timeFraction * (end[1] - begin[1]);
	const float uy = begin[2] + timeFraction * (end[2] - begin[2]);
	if (!isfinite(ux) || !isfinite(uy) ||
		ux * ux + uy * uy > 1.0f)
	{
		smokeOut[c0 + 0] = in[c0 + 0];
		smokeOut[c0 + 1] = in[c0 + 1];
		smokeOut[c0 + 2] = in[c0 + 2];
		return;
	}

	float xb = fminf(sample_x-1.0f,fmaxf(0.0f,(float)x-ux*dtStep));
	float yb = fminf(sample_y-1.0f,fmaxf(0.0f,(float)y-uy*dtStep));
	const MLLATTICENODE_FLAG* flagArr = mlflow[0].flag;
	const float fraction=mrSmokeTraceFraction(flagArr,sample_x,x,y,xb,yb);
	xb=x+(xb-x)*fraction;yb=y+(yb-y)*fraction;
	const int i0=(int)floorf(xb), j0=(int)floorf(yb);
	const int i1 = min(i0 + 1, sample_x - 1);
	const int j1 = min(j0 + 1, sample_y - 1);

	const float fx = xb - (float)i0;
	const float fy = yb - (float)j0;
	const int xs[4]={i0,i1,i0,i1}, ys[4]={j0,j0,j1,j1};
	float weights[4]={(1-fx)*(1-fy),fx*(1-fy),(1-fx)*fy,fx*fy};
	float weightSum=0;
	for (int k=0;k<4;++k) {
		if (weights[k]<=0 || mrSmokeWall(flagArr[ys[k]*sample_x+xs[k]]) ||
			mrSmokeTraceFraction(flagArr,sample_x,x,y,(float)xs[k],(float)ys[k])<1.0f)
			weights[k]=0;
		weightSum+=weights[k];
	}
	for (int c = 0; c < 3; c++)
	{
		float sum=0, localMin=1.0e30f, localMax=-1.0e30f;
		for (int k=0;k<4;++k) {
			const int donor=ys[k]*sample_x+xs[k];
			// External inflow/outflow remains smoke-free, never a hidden source.
			if (weights[k]>0) {
				const float value=flagArr[donor]==ML_FLUID ? in[donor*3+c] : 0.0f;
				sum+=weights[k]*value;
				localMin=fminf(localMin,value);localMax=fmaxf(localMax,value);
			}
		}
		float v=weightSum>1.0e-6f ? sum/weightSum : in[c0+c];
		// Keep the convex interpolation in its donor range despite float roundoff.
		if (weightSum>1.0e-6f) v=fminf(localMax,fmaxf(localMin,v));
		if (v < 0.0f) v = 0.0f;
		smokeOut[c0 + c] = v;
	}
}

void mrAdvectSmokeGpu(
	mrFlow2D* mlflow,
	float* smokeIn,
	float* smokeOut,
	int sample_x, int sample_y, int sample_num,
	float dtStep, float timeFraction,
	float bgR, float bgG, float bgB)
{
	if (mlflow == NULL || smokeIn == NULL || smokeOut == NULL || sample_num <= 0)
	{
		return;
	}
	const int threads1 = 256;
	const int blocks1 = (sample_num + threads1 - 1) / threads1;
	mrAdvectSmokeKernel << <blocks1, threads1 >> >
		(
			mlflow,
			smokeIn, smokeOut,
			sample_x, sample_y, sample_num,
			dtStep, timeFraction,
			bgR, bgG, bgB
			);
	checkCudaErrors(cudaGetLastError());
}

// 自然扩散单子步：只作用流体格点；固体/边界保持 in 值（=平流已写入的值）。
// 4 邻域中心差分，非流体/越界邻域反射为自身（不流失质量），与 host §3 一致。
__global__ void mrDiffuseSmokeKernel(
	mrFlow2D* __restrict__ mlflow,
	const float* __restrict__ smokeIn,
	float* __restrict__ smokeOut,
	int sample_x, int sample_y, int sample_num,
	float k, float keep)
{
	const int idx = blockIdx.x * blockDim.x + threadIdx.x;
	if (idx >= sample_num)
	{
		return;
	}
	const int y = idx / sample_x;
	const int x = idx - y * sample_x;
	const int c0 = idx * 3;
	const float* in = smokeIn;
	if (mlflow[0].flag[idx] != ML_FLUID)
	{
		smokeOut[c0 + 0] = in[c0 + 0];
		smokeOut[c0 + 1] = in[c0 + 1];
		smokeOut[c0 + 2] = in[c0 + 2];
		return;
	}
	const MLLATTICENODE_FLAG* flagArr = mlflow[0].flag;
	const int up = y > 0 && flagArr[idx - sample_x] == ML_FLUID ? idx - sample_x : idx;
	const int down = y < sample_y - 1 && flagArr[idx + sample_x] == ML_FLUID ? idx + sample_x : idx;
	const int left = x > 0 && flagArr[idx - 1] == ML_FLUID ? idx - 1 : idx;
	const int right = x < sample_x - 1 && flagArr[idx + 1] == ML_FLUID ? idx + 1 : idx;
	for (int c = 0; c < 3; c++)
	{
		const float sum =
			in[up * 3 + c] + in[down * 3 + c] +
			in[left * 3 + c] + in[right * 3 + c];
		float v = keep * in[c0 + c] + k * sum;
		if (v < 0.0f) v = 0.0f;
		smokeOut[c0 + c] = v;
	}
}

void mrDiffuseSmokeGpu(
	mrFlow2D* mlflow,
	float* smokeIn,
	float* smokeOut,
	int sample_x, int sample_y, int sample_num,
	float k, float keep)
{
	if (mlflow == NULL || smokeIn == NULL || smokeOut == NULL || sample_num <= 0)
	{
		return;
	}
	const int threads1 = 256;
	const int blocks1 = (sample_num + threads1 - 1) / threads1;
	mrDiffuseSmokeKernel << <blocks1, threads1 >> >
		(
			mlflow,
			smokeIn, smokeOut,
			sample_x, sample_y, sample_num,
			k, keep
			);
	checkCudaErrors(cudaGetLastError());
}

// 向背景色松弛（in-place，逐元素独立）：smoke[i] += fade*(bg[i%3]-smoke[i])
__global__ void mrRelaxSmokeKernel(
	float* __restrict__ smoke,
	int n,
	float fade,
	float bgR, float bgG, float bgB)
{
	const int i = blockIdx.x * blockDim.x + threadIdx.x;
	if (i >= n)
	{
		return;
	}
	const float bg = (i % 3 == 0) ? bgR : ((i % 3 == 1) ? bgG : bgB);
	float v = smoke[i] + fade * (bg - smoke[i]);
	if (v < 0.0f) v = 0.0f;
	smoke[i] = v;
}

void mrRelaxSmokeGpu(
	float* smoke,
	int n,
	float fade,
	float bgR, float bgG, float bgB)
{
	if (smoke == NULL || n <= 0 || fade <= 0.0f)
	{
		return;
	}
	const int threads1 = 256;
	const int blocks1 = (n + threads1 - 1) / threads1;
	mrRelaxSmokeKernel << <blocks1, threads1 >> >
		(
			smoke,
			n,
			fade,
			bgR, bgG, bgB
			);
	checkCudaErrors(cudaGetLastError());
}

// The solver swaps moment buffers on the device. Resolve both pointers at launch time.
__global__ void mrScatterCellsKernel(mrFlow2D* flow, const mrCellUpdate2D* cells,
    int count, bool writeForces, bool updateFlags, float* smoke, float* scratch)
{
    const int item = blockIdx.x * blockDim.x + threadIdx.x;
    if (item >= count) return;
    const mrCellUpdate2D& cell = cells[item];
    for (int k = 0; k < 6; ++k) {
        flow->fMom[6 * cell.index + k] = cell.moments[k];
        flow->fMomPost[6 * cell.index + k] = cell.post[k];
    }
    if (updateFlags) {
        if (flow->flag[cell.index] != ML_FLUID || cell.flag != ML_FLUID) {
            for (int c = 0; c < 3; ++c) smoke[3 * cell.index + c] = scratch[3 * cell.index + c] = 0;
        }
        flow->flag[cell.index] = cell.flag;
    }
    if (writeForces) {
        flow->forcex[cell.index] = cell.forceX;
        flow->forcey[cell.index] = cell.forceY;
    }
}

void mrScatterCellsGpu(mrFlow2D* flow, const mrCellUpdate2D* cells, int count, bool writeForces, bool updateFlags, float* smoke, float* scratch)
{
    mrScatterCellsKernel<<<(count + 255) / 256, 256>>>(flow, cells, count, writeForces, updateFlags, smoke, scratch);
    checkCudaErrors(cudaGetLastError());
}

__global__ void mrGatherMomentsKernel(mrFlow2D* flow, int nx, mrMomentRegions2D regions,
    int cells, REAL* output)
{
    const int cell = blockIdx.x * blockDim.x + threadIdx.x;
    if (cell >= cells) return;
    for (int i = regions.count - 1; i >= 0; --i) {
        const mrMomentRect2D& r = regions.rects[i];
        const int local = cell - r.offset;
        if (local < 0) continue;
        const int source = (r.y + local / r.width) * nx + r.x + local % r.width;
        for (int k = 0; k < 6; ++k) output[6 * cell + k] = flow->fMom[6 * source + k];
        return;
    }
}

void mrGatherMomentsGpu(mrFlow2D* flow, int nx, mrMomentRegions2D regions, int cells, REAL* output)
{
    mrGatherMomentsKernel<<<(cells + 255) / 256, 256>>>(flow, nx, regions, cells, output);
    checkCudaErrors(cudaGetLastError());
}
