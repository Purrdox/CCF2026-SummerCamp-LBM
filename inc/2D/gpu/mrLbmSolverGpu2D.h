#pragma once
#ifndef _MRLBMSOLVERGPU2DH_
#define _MRLBMSOLVERGPU2DH_

#include "../cpu/mrFlow2D.h"

struct mrMomentRect2D
{
    int x, y, width, height, offset;
};

struct mrMomentRegions2D
{
    mrMomentRect2D rects[5]; // four domain strips plus the swept body bounds
    int count;
};

struct mrCellUpdate2D
{
    int index;
    MLLATTICENODE_FLAG flag;
    REAL moments[6], post[6];
    REAL forceX, forceY;
};

extern "C"
{
    void mrGatherMomentsGpu(mrFlow2D* flow, int nx, mrMomentRegions2D regions, int cells, REAL* output);
    void mrScatterCellsGpu(mrFlow2D* flow, const mrCellUpdate2D* cells, int count, bool writeForces,
                           bool updateFlags, float* smoke, float* scratch);
	void mrSolver2DGpu(mrFlow2D* mlflow, MLFluidParam2D* param);

	// B1（GPU 端着色）：上传 MAGMA 色表（256×3 float）到设备常量内存。
	// 由 host 端在每次网格重建后调用一次；数值与 host ColorRamp 一致。
	void mrUploadColorizeTables(const float* magmaRgb);

	// B1（GPU 端着色）：按视图直接算 RGB 写入设备端 rgbOut（count*3 字节）。
	// view：0=速度模长（MAGMA 色表）、1=涡量（MapVorticityColor 双色映射）。
	void mrColorizeGpu(
		mrFlow2D* mlflow,
		unsigned char* rgbOut,
		int sample_x, int sample_y, int sample_num,
		int view, float speedColorMax, float vorticityColorMax, const float* smoke = nullptr);

	// C1（GPU 烟雾）：半拉格朗日平流单子步。smokeIn/smokeOut 为设备端烟场双缓冲
	//（float RGB，count*3），子步循环与缓冲交换由 host 端 AdvectSmokeGpu 驱动。
	// 固体不存密度；回溯在壁面截停，仅以可见的非固体邻点做归一化插值。
	void mrAdvectSmokeGpu(
		mrFlow2D* mlflow,
		float* smokeIn,
		float* smokeOut,
		int sample_x, int sample_y, int sample_num,
		float dtStep, float timeFraction,
		float bgR, float bgG, float bgB);

	// 清理两个标量缓冲的非流体格点。重分类前后各调用一次，避免旧烟再暴露。
	void mrClearNonFluidSmokeGpu(mrFlow2D* mlflow, float* smokeA, float* smokeB, int cells);

	// C1（GPU 烟雾）：自然扩散单子步（4 邻域中心差分 + 反射边界，只作用流体格点）
	void mrDiffuseSmokeGpu(
		mrFlow2D* mlflow,
		float* smokeIn,
		float* smokeOut,
		int sample_x, int sample_y, int sample_num,
		float k, float keep);

	// C1（GPU 烟雾）：向背景色松弛（逐元素，in-place）
	void mrRelaxSmokeGpu(
		float* smoke,
		int n,
		float fade,
		float bgR, float bgG, float bgB);

}
#endif // !_MRLBMSOLVERGPU2DH_
