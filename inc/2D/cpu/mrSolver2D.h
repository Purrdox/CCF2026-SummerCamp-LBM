#pragma once
#ifndef MRSOLVER2DH_
#define MRSOLVER2DH_

#include "../gpu/mrLbmSolverGpu2D.h"
#include "../../../common/colorramp.h"   // B1：GPU 端着色 MAGMA 色表（ColorRamp/get_color）

#include <algorithm>
#include <cmath>   // C1：AdvectSmokeGpu 的 std::ceil

using namespace Mfree;
using namespace std;

class mrSolver2D
{
public:
	mrSolver2D();
	~mrSolver2D();
	void AttachLbmHost(std::vector<mrFlow2D*> lbmvec);
	void AttachLbmDevice(std::vector<mrFlow2D*> lbmvec_dev);
	void mlIterateGpu();
	void mlTransData2Gpu();
	void mlDeepCopy(mrFlow2D* mllbm_host, mrFlow2D* mllbm_dev, int i);

	// ---- 阶段 1：同步封装（原 testMrLBM2D.cpp 匿名同步函数迁入）----
	void ReleaseDevice();                                            // 释放设备端整体资源（矩/flag/param/受力 + 结构体）
	void Download(int flowIndex, bool includeForces = true);         // 设备端矩(+受力)拷回 host
    void DownloadCouplingMoments(int flowIndex, int x0, int y0, int x1, int y1);
	void UploadScalar(int flowIndex);                                // host 标量（vis_shear）热更新上传
	void UploadCells(int flowIndex, const std::vector<int>& indices, bool syncFlags, bool localFlags = false); // 批量上传格点矩和力，可同步几何标记
	void UploadBoundaryMoments(int flowIndex);                       // 外边界四边 + 四角矩上传
	// B1（GPU 端着色）：按视图（0=速度模长 1=涡量）在设备端直接算 RGB 并回拷到 pixels。
	// fMom 全量下载仍由 Download 承担（AdvectSmoke/ComputeLoads 需要），
	// 本函数取代 host BuildFieldImage 的逐像素着色循环。
	void DownloadImage(
		int flowIndex,
		std::vector<unsigned char>& pixels,
		int view,
		float speedColorMax,
		float vorticityColorMax);
	// C1（GPU 烟雾）：烟场驻显存（float RGB，count*3）。全量/区间上传与回拷 +
	// 设备端平流/扩散/松弛。host smoke 向量仅作"接口缓冲"：
	// Init 上传源 / 画笔笔刷区域回拷+上传 / Smoke 视图全量回拷。
	void UploadSmokeAll(
		int flowIndex,
		const std::vector<REAL>& smoke);               // 全量 H2D（Init/重建后）
	void UploadSmokeCells(
		int flowIndex,
		const std::vector<int>& indices,
		const std::vector<REAL>& smoke);               // 区间合并 H2D（画笔）
	void DownloadSmokeCells(
		int flowIndex,
		const std::vector<int>& indices,
		std::vector<REAL>& smoke);                     // 区间合并 D2H（画笔前回拷）
	void DownloadSmokeAll(
		int flowIndex,
		std::vector<REAL>& smoke);                     // 全量 D2H（Smoke 视图）
	void AdvectSmokeGpu(
		int flowIndex,
		int stepsPerFrame,
		int iteration,
		REAL inletUx, REAL inletUy,
		REAL smokeTemperature, REAL smokeFade,
		REAL bgR, REAL bgG, REAL bgB);                 // 设备端平流+扩散+松弛
private:
    std::vector<REAL> couplingMoments;
    REAL* deviceCouplingMoments = nullptr;
    size_t couplingCapacity = 0;
    std::vector<mrCellUpdate2D> cellUpdates;
    mrCellUpdate2D* deviceUpdates = nullptr;
    size_t updateCapacity = 0;
    void PackCell(const mrFlow2D& flow, int index);
    void FlushCells(int flowIndex, bool writeForces, bool updateFlags = false);
	void ClearSmokeBoundaries(int flowIndex);
	void ReadDeviceStruct(int flowIndex, mrFlow2D& shim) const;      // 设备结构体快照（shim 置非拥有，防双释）
public:

	std::vector<mrFlow2D*> lbmvec;
	std::vector<mrFlow2D*> lbm_dev_gpu;
	int gpuId = 0;
	// B1：设备端 RGB 着色缓冲（count*3 字节，与 lbm_dev_gpu 等长，随网格重建分配）
	std::vector<unsigned char*> rgbOut_dev;
	std::vector<size_t> rgbOut_bytes;
	// C1：设备端烟场双缓冲（float RGB，count*3）。smokeActive=true → smoke_dev 为当前
	std::vector<float*> smoke_dev;
	std::vector<float*> smokeScratch_dev;
	std::vector<size_t> smoke_bytes;
	std::vector<unsigned char> smokeActive;

};

inline mrSolver2D::mrSolver2D()
{
}

inline mrSolver2D::~mrSolver2D()
{
}

inline void mrSolver2D::AttachLbmHost(std::vector<mrFlow2D*> lbmvec)
{
	this->lbmvec = lbmvec;
}

inline void mrSolver2D::AttachLbmDevice(std::vector<mrFlow2D*> lbmvec_dev)
{
	this->lbm_dev_gpu = lbmvec_dev;
	// B1：RGB 着色缓冲与设备流场等长复位（实际分配在 mlTransData2Gpu）
	rgbOut_dev.assign(lbmvec_dev.size(), (unsigned char*)NULL);
	rgbOut_bytes.assign(lbmvec_dev.size(), 0);
	// C1：烟场双缓冲与设备流场等长复位（实际分配在 mlTransData2Gpu）
	smoke_dev.assign(lbmvec_dev.size(), (float*)NULL);
	smokeScratch_dev.assign(lbmvec_dev.size(), (float*)NULL);
	smoke_bytes.assign(lbmvec_dev.size(), 0);
	smokeActive.assign(lbmvec_dev.size(), 0);
}

inline void mrSolver2D::mlIterateGpu()
{
	checkCudaErrors(cudaSetDevice(gpuId));
	for (int i = 0; i < lbmvec.size(); i++)
	{
		mrSolver2DGpu(lbm_dev_gpu[i], lbmvec[i]->param);

	}
	//rigidbody dt 
	
}

inline void mrSolver2D::mlTransData2Gpu()
{
	ReleaseDevice(); // includes both moment buffers and all nested device arrays
	checkCudaErrors(cudaSetDevice(gpuId));
	for (int i = 0; i < lbmvec.size(); i++)
	{
		_MLCuMalloc((void**)&lbm_dev_gpu[i], sizeof(mrFlow2D));
		mlDeepCopy(lbmvec[i], lbm_dev_gpu[i], i);

		// B1：分配设备端 RGB 着色缓冲（count*3 字节），随网格重建刷新
		if (i >= (int)rgbOut_dev.size())
		{
			rgbOut_dev.resize(i + 1, (unsigned char*)NULL);
			rgbOut_bytes.resize(i + 1, 0);
		}
		if (rgbOut_dev[i] != NULL)
		{
			checkCudaErrors(cudaFree(rgbOut_dev[i]));
			rgbOut_dev[i] = NULL;
		}
		checkCudaErrors(_MLCuMalloc((void**)&rgbOut_dev[i], (size_t)lbmvec[i]->count * 3));
		rgbOut_bytes[i] = (size_t)lbmvec[i]->count * 3;

		// C1：分配设备端烟场双缓冲（float RGB，count*3）；初始烟场由
		// host 在 mlTransData2Gpu 后调 UploadSmokeAll 上传（mlTransData2Gpu
		// 不持 host smoke 引用）。smokeActive=1 → smoke_dev 为当前缓冲。
		if (i >= (int)smoke_dev.size())
		{
			smoke_dev.resize(i + 1, (float*)NULL);
			smokeScratch_dev.resize(i + 1, (float*)NULL);
			smoke_bytes.resize(i + 1, 0);
			smokeActive.resize(i + 1, 0);
		}
		if (smoke_dev[i] != NULL)
		{
			checkCudaErrors(cudaFree(smoke_dev[i]));
			checkCudaErrors(cudaFree(smokeScratch_dev[i]));
			smoke_dev[i] = NULL;
			smokeScratch_dev[i] = NULL;
		}
		checkCudaErrors(_MLCuMalloc((void**)&smoke_dev[i], (size_t)lbmvec[i]->count * 3 * sizeof(REAL)));
		checkCudaErrors(_MLCuMalloc((void**)&smokeScratch_dev[i], (size_t)lbmvec[i]->count * 3 * sizeof(REAL)));
		smoke_bytes[i] = (size_t)lbmvec[i]->count * 3 * sizeof(REAL);
		smokeActive[i] = 1;
	}

	// B1：上传 MAGMA 色表到设备常量内存（GPU 端着色；数值与 host ColorRamp 一致）。
	// 用公开接口 get_color 在运行时取值，避免直接引入 colormaps.h 造成多 TU 重复定义。
	ColorRamp ramp;
	float magmaLut[3 * 256];
	for (int j = 0; j < 256; j++)
	{
		ramp.get_color((unsigned char)j, COLOR__MAGMA, magmaLut + 3 * j);
	}
	mrUploadColorizeTables(magmaLut);
}

inline void mrSolver2D::mlDeepCopy(mrFlow2D* mllbm_host, mrFlow2D* mllbm_dev, int i)
{

	float* fMom_dev;
	float* fMomPost_dev;
	MLLATTICENODE_FLAG* flag_dev;
	MLFluidParam2D* param_dev;
	float* forcex_dev;
	float* forcey_dev;


#pragma region MallocData

	checkCudaErrors(cudaMalloc(&fMom_dev, 6 * mllbm_host->count * sizeof(REAL)));
	checkCudaErrors(cudaMalloc(&fMomPost_dev, 6 * mllbm_host->count * sizeof(REAL)));
	checkCudaErrors(cudaMalloc(&flag_dev, mllbm_host->count * sizeof(MLLATTICENODE_FLAG)));
	checkCudaErrors(cudaMalloc(&param_dev, 1 * sizeof(MLFluidParam2D)));
	checkCudaErrors(cudaMalloc(&forcex_dev, mllbm_host->count * sizeof(REAL)));
	checkCudaErrors(cudaMalloc(&forcey_dev, mllbm_host->count * sizeof(REAL)));


#pragma endregion

#pragma region MEMCPY

	checkCudaErrors(_MLCuMemcpy(fMom_dev, mllbm_host->fMom, 6 * mllbm_host->count * sizeof(REAL), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(fMomPost_dev, mllbm_host->fMomPost, 6 * mllbm_host->count * sizeof(REAL), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(flag_dev, mllbm_host->flag, mllbm_host->count * sizeof(MLLATTICENODE_FLAG), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(param_dev, mllbm_host->param, 1 * sizeof(MLFluidParam2D), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(forcex_dev, mllbm_host->forcex, mllbm_host->count * sizeof(REAL), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(forcey_dev, mllbm_host->forcey, mllbm_host->count * sizeof(REAL), cudaMemcpyHostToDevice));


#pragma endregion
	checkCudaErrors(_MLCuMemcpy(mllbm_dev, mllbm_host, 1 * sizeof(mrFlow2D), cudaMemcpyHostToDevice));

#pragma region DeepCOPY

	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->fMom), &fMom_dev, sizeof(fMom_dev), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->fMomPost), &fMomPost_dev, sizeof(fMomPost_dev), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->flag), &flag_dev, sizeof(flag_dev), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->param), &param_dev, sizeof(param_dev), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->forcex), &forcex_dev, sizeof(forcex_dev), cudaMemcpyHostToDevice));
	checkCudaErrors(_MLCuMemcpy(&(mllbm_dev->forcey), &forcey_dev, sizeof(forcey_dev), cudaMemcpyHostToDevice));

#pragma endregion
}

// ---- 阶段 1：设备端同步封装（原 testMrLBM2D.cpp 匿名同步函数迁入）----

// 设备结构体快照：把 lbm_dev_gpu[flowIndex] 拷到栈上 shim，并置 shim 为"非拥有"，
// 避免 shim 析构时释放设备指针（双释崩溃）。
inline void mrSolver2D::ReadDeviceStruct(int flowIndex, mrFlow2D& shim) const
{
	checkCudaErrors(cudaSetDevice(gpuId));
	checkCudaErrors(_MLCuMemcpy(
		&shim,
		lbm_dev_gpu[flowIndex],
		sizeof(mrFlow2D),
		cudaMemcpyDeviceToHost));
	shim.ReleaseOwnership();
}

inline void mrSolver2D::ReleaseDevice()
{
	checkCudaErrors(cudaSetDevice(gpuId));
    if (deviceCouplingMoments) {
        checkCudaErrors(cudaFree(deviceCouplingMoments));
        deviceCouplingMoments = nullptr;
        couplingCapacity = 0;
    }
    if (deviceUpdates) {
        checkCudaErrors(cudaFree(deviceUpdates));
        deviceUpdates = nullptr;
        updateCapacity = 0;
    }
	for (int i = 0; i < (int)lbm_dev_gpu.size(); i++)
	{
		if (lbm_dev_gpu[i] == NULL)
		{
			continue;
		}

		mrFlow2D deviceCopy;
		ReadDeviceStruct(i, deviceCopy);

		if (deviceCopy.fMom != NULL) cudaFree(deviceCopy.fMom);
		if (deviceCopy.fMomPost != NULL) cudaFree(deviceCopy.fMomPost);
		if (deviceCopy.flag != NULL) cudaFree(deviceCopy.flag);
		if (deviceCopy.param != NULL) cudaFree(deviceCopy.param);
		if (deviceCopy.forcex != NULL) cudaFree(deviceCopy.forcex);
		if (deviceCopy.forcey != NULL) cudaFree(deviceCopy.forcey);

		// B1：释放设备端 RGB 着色缓冲
		if (i < (int)rgbOut_dev.size() && rgbOut_dev[i] != NULL)
		{
			cudaFree(rgbOut_dev[i]);
			rgbOut_dev[i] = NULL;
			rgbOut_bytes[i] = 0;
		}

		// C1：释放设备端烟场双缓冲
		if (i < (int)smoke_dev.size())
		{
			if (smoke_dev[i] != NULL)
			{
				cudaFree(smoke_dev[i]);
				smoke_dev[i] = NULL;
			}
			if (smokeScratch_dev[i] != NULL)
			{
				cudaFree(smokeScratch_dev[i]);
				smokeScratch_dev[i] = NULL;
			}
			smoke_bytes[i] = 0;
			smokeActive[i] = 0;
		}

		checkCudaErrors(cudaFree(lbm_dev_gpu[i]));
		lbm_dev_gpu[i] = NULL;
	}
}

inline void mrSolver2D::Download(int flowIndex, bool includeForces)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D deviceCopy;
	ReadDeviceStruct(flowIndex, deviceCopy);

	mrFlow2D* host = lbmvec[flowIndex];
	host->densityResets = deviceCopy.densityResets;
	host->speedClips = deviceCopy.speedClips;
	host->negativePopulations = deviceCopy.negativePopulations;
	checkCudaErrors(_MLCuMemcpy(
		host->fMom,
		deviceCopy.fMom,
		host->count * 6 * sizeof(REAL),
		cudaMemcpyDeviceToHost));
	// 功能 5：forcex/forcey 一并拷回 host，供格点调试信息显示
	//（设备端每步核迭代都会读它，host 值不拷回会失真）。
	// B1：仅 Ctrl 调试需要 force，includeForces=false 时跳过（省 147KB/帧）。
	if (includeForces)
	{
		checkCudaErrors(_MLCuMemcpy(
			host->forcex,
			deviceCopy.forcex,
			host->count * sizeof(REAL),
			cudaMemcpyDeviceToHost));
		checkCudaErrors(_MLCuMemcpy(
			host->forcey,
			deviceCopy.forcey,
			host->count * sizeof(REAL),
			cudaMemcpyDeviceToHost));
	}
}

// Between two substeps the CPU reads only edge donors, the moving geometry and
// its one-cell donor halo. The final substep still publishes the entire flow.
inline void mrSolver2D::DownloadCouplingMoments(int flowIndex, int x0, int y0, int x1, int y1)
{
    mrFlow2D* host = lbmvec.at(flowIndex);
    const int nx = (int)host->param->samples.x, ny = (int)host->param->samples.y;
    if (nx < 5 || ny < 6) { Download(flowIndex, false); return; }

    mrMomentRegions2D regions{};
    int cells = 0;
    auto add = [&](int x, int y, int w, int h) {
        if (w <= 0 || h <= 0) return;
        regions.rects[regions.count++] = {x, y, w, h, cells};
        cells += w * h;
    };
    add(0, 0, nx, 2);
    add(0, ny - 3, nx, 3); // top outflow also samples the second interior row
    add(0, 2, 2, ny - 5);
    add(nx - 2, 2, 2, ny - 5);
    x0 = std::max(0, x0); y0 = std::max(0, y0);
    x1 = std::min(nx - 1, x1); y1 = std::min(ny - 1, y1);
    add(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
    if (cells >= host->count / 2) { Download(flowIndex, false); return; }

    checkCudaErrors(cudaSetDevice(gpuId));
    couplingMoments.resize((size_t)cells * 6);
    if (couplingMoments.size() > couplingCapacity) {
        if (deviceCouplingMoments) checkCudaErrors(cudaFree(deviceCouplingMoments));
        deviceCouplingMoments = nullptr;
        couplingCapacity = 0;
        const size_t capacity = couplingMoments.capacity();
        checkCudaErrors(cudaMalloc(&deviceCouplingMoments, capacity * sizeof(REAL)));
        couplingCapacity = capacity;
    }
    mrGatherMomentsGpu(lbm_dev_gpu[flowIndex], nx, regions, cells, deviceCouplingMoments);
    checkCudaErrors(cudaMemcpy(couplingMoments.data(), deviceCouplingMoments,
        couplingMoments.size() * sizeof(REAL), cudaMemcpyDeviceToHost));
    for (int i = 0; i < regions.count; ++i) {
        const mrMomentRect2D& r = regions.rects[i];
        for (int row = 0; row < r.height; ++row)
            std::copy_n(couplingMoments.data() + 6 * (r.offset + row * r.width), 6 * r.width,
                        host->fMom + 6 * ((r.y + row) * nx + r.x));
    }
}

inline void mrSolver2D::DownloadImage(
	int flowIndex,
	std::vector<unsigned char>& pixels,
	int view,
	float speedColorMax,
	float vorticityColorMax)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D* host = lbmvec[flowIndex];
	const size_t bytes = (size_t)host->count * 3;

	// 防御：缓冲缺失/尺寸不足时重建（正常由 mlTransData2Gpu 分配）
	if (flowIndex >= (int)rgbOut_dev.size() ||
		rgbOut_dev[flowIndex] == NULL ||
		rgbOut_bytes[flowIndex] < bytes)
	{
		checkCudaErrors(cudaSetDevice(gpuId));
		if (flowIndex >= (int)rgbOut_dev.size())
		{
			rgbOut_dev.resize(flowIndex + 1, (unsigned char*)NULL);
			rgbOut_bytes.resize(flowIndex + 1, 0);
		}
		if (rgbOut_dev[flowIndex] != NULL)
		{
			checkCudaErrors(cudaFree(rgbOut_dev[flowIndex]));
		}
		checkCudaErrors(_MLCuMalloc((void**)&rgbOut_dev[flowIndex], bytes));
		rgbOut_bytes[flowIndex] = bytes;
	}

	// 设备端着色（与 mlIterateGpu 同流队列化，D2H 拷贝隐式同步）
	mrColorizeGpu(
		lbm_dev_gpu[flowIndex],
		rgbOut_dev[flowIndex],
		(int)host->param->samples.x,
		(int)host->param->samples.y,
		host->count,
		view, speedColorMax, vorticityColorMax,
        view == 2 ? (smokeActive[flowIndex] ? smoke_dev[flowIndex] : smokeScratch_dev[flowIndex]) : nullptr);

	pixels.resize(bytes);
	checkCudaErrors(_MLCuMemcpy(
		pixels.data(),
		rgbOut_dev[flowIndex],
		bytes,
		cudaMemcpyDeviceToHost));
}

// ---- C1：设备端烟场接口 ----

inline void mrSolver2D::ClearSmokeBoundaries(int flowIndex)
{
	if (flowIndex < (int)smoke_dev.size() && smoke_dev[flowIndex] != NULL)
		mrClearNonFluidSmokeGpu(lbm_dev_gpu[flowIndex], smoke_dev[flowIndex],
			smokeScratch_dev[flowIndex], lbmvec[flowIndex]->count);
}

inline void mrSolver2D::UploadSmokeAll(
	int flowIndex,
	const std::vector<REAL>& smoke)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)smoke_dev.size() ||
		lbmvec[flowIndex] == NULL ||
		smoke_dev[flowIndex] == NULL)
	{
		return;
	}
	mrFlow2D* host = lbmvec[flowIndex];
	const size_t bytes = (size_t)host->count * 3 * sizeof(REAL);
	if (smoke.size() * sizeof(REAL) < bytes)
	{
		return;   // 防御：host 烟场尺寸不足（Init 未完成）
	}
	float* cur = smokeActive[flowIndex]
		? smoke_dev[flowIndex]
		: smokeScratch_dev[flowIndex];
	checkCudaErrors(_MLCuMemcpy(
		cur, smoke.data(), bytes, cudaMemcpyHostToDevice));
	ClearSmokeBoundaries(flowIndex);
}

// 区间合并 H2D：画笔写入的 host smoke 格点同步到设备当前缓冲
inline void mrSolver2D::UploadSmokeCells(
	int flowIndex,
	const std::vector<int>& indices,
	const std::vector<REAL>& smoke)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)smoke_dev.size() ||
		lbmvec[flowIndex] == NULL ||
		smoke_dev[flowIndex] == NULL ||
		indices.empty())
	{
		return;
	}
	mrFlow2D* host = lbmvec[flowIndex];
	const size_t bytes = (size_t)host->count * 3 * sizeof(REAL);
	if (smoke.size() * sizeof(REAL) < bytes)
	{
		return;
	}
	float* cur = smokeActive[flowIndex]
		? smoke_dev[flowIndex]
		: smokeScratch_dev[flowIndex];

	std::vector<int> sorted = indices;
	std::sort(sorted.begin(), sorted.end());
	sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());

	int rangeStart = -1;
	int previous = -2;
	for (int item = 0; item <= (int)sorted.size(); item++)
	{
		const int index = item < (int)sorted.size() ? sorted[item] : -2;
		const bool valid = index >= 0 && index < host->count;
		if (rangeStart < 0)
		{
			if (valid)
			{
				rangeStart = index;
				previous = index;
			}
			continue;
		}

		if (valid && index == previous + 1)
		{
			previous = index;
			continue;
		}

		const int count = previous - rangeStart + 1;
		checkCudaErrors(_MLCuMemcpy(
			cur + 3 * rangeStart,
			smoke.data() + 3 * rangeStart,
			(size_t)count * 3 * sizeof(REAL),
			cudaMemcpyHostToDevice));

		rangeStart = valid ? index : -1;
		previous = valid ? index : -2;
	}
	ClearSmokeBoundaries(flowIndex);
}

// 区间合并 D2H：画笔前把设备当前烟场回拷到 host smoke（防基于过时值插值）
inline void mrSolver2D::DownloadSmokeCells(
	int flowIndex,
	const std::vector<int>& indices,
	std::vector<REAL>& smoke)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)smoke_dev.size() ||
		lbmvec[flowIndex] == NULL ||
		smoke_dev[flowIndex] == NULL ||
		indices.empty())
	{
		return;
	}
	mrFlow2D* host = lbmvec[flowIndex];
	const size_t bytes = (size_t)host->count * 3 * sizeof(REAL);
	if (smoke.size() * sizeof(REAL) < bytes)
	{
		return;
	}
	float* cur = smokeActive[flowIndex]
		? smoke_dev[flowIndex]
		: smokeScratch_dev[flowIndex];

	std::vector<int> sorted = indices;
	std::sort(sorted.begin(), sorted.end());
	sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());

	int rangeStart = -1;
	int previous = -2;
	for (int item = 0; item <= (int)sorted.size(); item++)
	{
		const int index = item < (int)sorted.size() ? sorted[item] : -2;
		const bool valid = index >= 0 && index < host->count;
		if (rangeStart < 0)
		{
			if (valid)
			{
				rangeStart = index;
				previous = index;
			}
			continue;
		}

		if (valid && index == previous + 1)
		{
			previous = index;
			continue;
		}

		const int count = previous - rangeStart + 1;
		checkCudaErrors(_MLCuMemcpy(
			smoke.data() + 3 * rangeStart,
			cur + 3 * rangeStart,
			(size_t)count * 3 * sizeof(REAL),
			cudaMemcpyDeviceToHost));

		rangeStart = valid ? index : -1;
		previous = valid ? index : -2;
	}
}

// 全量 D2H：Smoke 视图显示前把设备当前烟场回拷到 host smoke
inline void mrSolver2D::DownloadSmokeAll(
	int flowIndex,
	std::vector<REAL>& smoke)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)smoke_dev.size() ||
		lbmvec[flowIndex] == NULL ||
		smoke_dev[flowIndex] == NULL)
	{
		return;
	}
	mrFlow2D* host = lbmvec[flowIndex];
	const size_t bytes = (size_t)host->count * 3 * sizeof(REAL);
	if (smoke.size() * sizeof(REAL) < bytes)
	{
		return;
	}
	float* cur = smokeActive[flowIndex]
		? smoke_dev[flowIndex]
		: smokeScratch_dev[flowIndex];
	checkCudaErrors(_MLCuMemcpy(
		smoke.data(), cur, bytes, cudaMemcpyDeviceToHost));
}

// 设备端平流 + 扩散 + 松弛：子步循环与双缓冲交换全部在此（host）驱动。
// 时间离散：substeps = max(1, ceil(stepsPerFrame/0.75))，
// dtStep = stepsPerFrame/substeps；平流子步间级联（交换缓冲），
// 扩散仅流体格点（非流体保持平流结果），松弛 in-place 向背景色收敛。
inline void mrSolver2D::AdvectSmokeGpu(
	int flowIndex,
	int stepsPerFrame,
	int iteration,
	REAL inletUx, REAL inletUy,
	REAL smokeTemperature, REAL smokeFade,
	REAL bgR, REAL bgG, REAL bgB)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		flowIndex >= (int)smoke_dev.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL ||
		smoke_dev[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D* host = lbmvec[flowIndex];
	const int nx = (int)host->param->samples.x;
	const int ny = (int)host->param->samples.y;
	const int cells = nx * ny;
	if (cells <= 0)
	{
		return;
	}

	const REAL dt = (REAL)stepsPerFrame;
	const int substeps = std::max(1, (int)std::ceil(dt / 0.75f));
	const REAL dtStep = dt / (REAL)substeps;

	float* in = smokeActive[flowIndex]
		? smoke_dev[flowIndex]
		: smokeScratch_dev[flowIndex];
	float* out = smokeActive[flowIndex]
		? smokeScratch_dev[flowIndex]
		: smoke_dev[flowIndex];

	// 平流子步（半拉格朗日回溯，读旧写新；每子步后交换 → 子步间自然级联）
	for (int s = 0; s < substeps; s++)
	{
		mrAdvectSmokeGpu(
			lbm_dev_gpu[flowIndex],
			in, out,
			nx, ny, cells,
			dtStep, (s + 0.5f) / substeps,
			bgR, bgG, bgB);
		std::swap(in, out);
	}

	// 自然扩散（可选）：系数与 host §3 相同
	if (smokeTemperature > 0.0f)
	{
		const REAL diffusion = std::min(smokeTemperature, 1.0f) * 0.05f;
		const REAL k = diffusion * dtStep;
		const REAL keep = 1.0f - 4.0f * k;
		for (int s = 0; s < substeps; s++)
		{
			mrDiffuseSmokeGpu(
				lbm_dev_gpu[flowIndex],
				in, out,
				nx, ny, cells,
				k, keep);
			std::swap(in, out);
		}
	}

	// 向背景色松弛（可选，in-place）
	if (smokeFade > 0.0f)
	{
		mrRelaxSmokeGpu(
			in, cells * 3,
			smokeFade,
			bgR, bgG, bgB);
	}

	// 记录当前缓冲（循环结束时 in 指向最新结果）
	smokeActive[flowIndex] = (in == smoke_dev[flowIndex]) ? 1 : 0;
}

inline void mrSolver2D::UploadScalar(int flowIndex)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D* host = lbmvec[flowIndex];
	checkCudaErrors(cudaSetDevice(gpuId));
	checkCudaErrors(_MLCuMemcpy(
		&lbm_dev_gpu[flowIndex]->vis_shear,
		&host->vis_shear,
		sizeof(REAL),
		cudaMemcpyHostToDevice));
}

inline void mrSolver2D::PackCell(const mrFlow2D& flow, int index)
{
    mrCellUpdate2D& cell = cellUpdates.emplace_back();
    cell.index = index;
    cell.flag = flow.flag[index];
    std::copy_n(flow.fMom + 6 * index, 6, cell.moments);
    std::copy_n(flow.fMomPost + 6 * index, 6, cell.post);
    cell.forceX = flow.forcex[index];
    cell.forceY = flow.forcey[index];
}

inline void mrSolver2D::FlushCells(int flowIndex, bool writeForces, bool updateFlags)
{
    if (cellUpdates.empty()) return;
    checkCudaErrors(cudaSetDevice(gpuId));
    if (cellUpdates.size() > updateCapacity) {
        if (deviceUpdates) checkCudaErrors(cudaFree(deviceUpdates));
        deviceUpdates = nullptr;
        updateCapacity = 0;
        const size_t capacity = cellUpdates.capacity();
        checkCudaErrors(cudaMalloc(&deviceUpdates, capacity * sizeof(mrCellUpdate2D)));
        updateCapacity = capacity;
    }
    checkCudaErrors(cudaMemcpy(deviceUpdates, cellUpdates.data(),
        cellUpdates.size() * sizeof(mrCellUpdate2D), cudaMemcpyHostToDevice));
    mrScatterCellsGpu(lbm_dev_gpu[flowIndex], deviceUpdates, (int)cellUpdates.size(), writeForces,
        updateFlags, smoke_dev[flowIndex], smokeScratch_dev[flowIndex]);
}

inline void mrSolver2D::UploadCells(
	int flowIndex,
	const std::vector<int>& indices,
	bool syncFlags, bool localFlags)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D* host = lbmvec[flowIndex];

	if (syncFlags && !localFlags)
	{
		mrFlow2D deviceCopy;
		ReadDeviceStruct(flowIndex, deviceCopy);
		// Device flags still describe the old pose. Clear before replacement so newly
		// uncovered cells cannot resurrect density, including paused edits/removal.
		ClearSmokeBoundaries(flowIndex);
		checkCudaErrors(_MLCuMemcpy(
			deviceCopy.flag,
			host->flag,
			host->count * sizeof(MLLATTICENODE_FLAG),
			cudaMemcpyHostToDevice));
		// The new pose may cover previously smoky fluid. No density lives in solids.
		ClearSmokeBoundaries(flowIndex);
	}

	if (indices.empty())
	{
		return;
	}

	std::vector<int> sorted = indices;
	std::sort(sorted.begin(), sorted.end());
	sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());

    cellUpdates.clear();
    cellUpdates.reserve(sorted.size());
    for (int index : sorted) {
        if (index >= 0 && index < host->count) PackCell(*host, index);
    }
    FlushCells(flowIndex, true, syncFlags && localFlags);
}

inline void mrSolver2D::UploadBoundaryMoments(int flowIndex)
{
	if (flowIndex < 0 ||
		flowIndex >= (int)lbmvec.size() ||
		flowIndex >= (int)lbm_dev_gpu.size() ||
		lbmvec[flowIndex] == NULL ||
		lbm_dev_gpu[flowIndex] == NULL)
	{
		return;
	}

	mrFlow2D* host = lbmvec[flowIndex];
    const int nx = (int)host->param->samples.x;
    const int ny = (int)host->param->samples.y;
    cellUpdates.clear();
    for (int x = 0; x < nx; ++x) {
        PackCell(*host, x);
        if (ny > 1) PackCell(*host, (ny - 1) * nx + x);
    }
    for (int y = 1; y < ny - 1; ++y) {
        PackCell(*host, y * nx);
        if (nx > 1) PackCell(*host, y * nx + nx - 1);
    }
    FlushCells(flowIndex, false);
}

#endif // !MRSOLVER2DH_
