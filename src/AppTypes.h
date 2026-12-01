#pragma once
#ifndef APPTYPES2DH_
#define APPTYPES2DH_

// 阶段 4 扩展（文件拆分，《文件拆分解除单文件部分具体实施.md》）：
// 应用内部共享声明头 = 唯一 include 聚合点 + 常量/小结构/枚举 + 类前置声明 +
// 全局单例 extern + 全部自由函数声明（实现分散于各拆分 .cpp）。
// 类定义见 Simulation.h / Renderer.h / UiPanel.h / Input.h，均包含本头。

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include "LbmCases2D.h"
#include "ParamsIO.h"
// mrSolver2D.h 不再传递引入以下头，此处显式补齐（清理去重阶段 0 §5）。
// colorramp.h 必须先于 mrSolver2D.h：后者保留 `using namespace Mfree;`，
// 而 Mfree 命名空间定义在 colorramp.h 中。
#include "../common/colorramp.h"
#include "../inc/2D/cpu/mrConstantParamsCpu2D.h"
#include "../inc/2D/cpu/util2d.h"
#include "../inc/2D/gpu/mrDistribution2D.h"
#include "../inc/2D/cpu/mrSolver2D.h"
#include "RigidBodySystem2D.h"   // 阶段 2：物体物理模块（依赖已在上述头中满足）

#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>   // 存档/读档文件对话框（OPENFILENAME / GetSaveFileNameW / GetOpenFileNameW）
#include <gl/GL.h>


// Dear ImGui（§5.1）：1.90.9，OpenGL2 + Win32 后端
#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_opengl2.h"

// imgui_impl_win32.h 将 WndProcHandler 声明置于 #if 0 块内（避免头文件依赖 windows.h），
// 需按注释自行前置声明（§5.1 第 5 条）
extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(
	HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#pragma comment(lib, "opengl32.lib")
#pragma comment(lib, "comdlg32.lib")   // 存档/读档文件对话框（GetSaveFileNameW / GetOpenFileNameW）

namespace ml2d
{
	// ---- 常量 ----
	// 性能优化（A3）：WM_TIMER 周期从 16ms 降到 4ms——结合关闭垂直同步后，
	// 渲染帧率上限从 ~60 释放到 ~250，实际帧率由每帧计算时间决定（FPS 跟随
	// 真实耗时走）。仿真时间步进仍由 stepsPerFrame 固定，无物理参数改动。
	const int kTimerMilliseconds = 4;
	const int kRLongPressMilliseconds = 500;   // 请求 2：R 键长按判定阈值（≥ 即 reset）
	const int kPanelWidth = 390;
	const int kMinimumStepsPerFrame = 1;
	const int kMaximumStepsPerFrame = 50;

	// 需求（模拟区域 UI）：网格尺寸可调范围（横/纵，放大模拟区块）。
	// 默认 96×192；放大后每个格点仍一格，帧成本随格数上升。
	const int kMinGridX = 32;
	const int kMaxGridX = 1024;
	const int kMinGridY = 32;
	const int kMaxGridY = 2048;

	// 追踪/打印（反馈）：Alt 记录帧数上限（60 帧/秒 ≈ 100 秒），超出停止追加
	const int kMaxTrackFrames = 6000;

	// 功能 5：Ctrl 放大镜参数（评估文档 §6.2-5A 局部放大镜）
	const int kMagnifierRadius = 8;         // 放大镜半径（格数，中心 ±8 格）
	const float kMagnifierMaxSize = 220.0f; // 放大镜在屏幕上的最大边长（px）
	const float kTextCharWidth = 9.0f;      // 位图字体单字符宽（Consolas 16px 估算）
	const float kTextLineHeight = 18.0f;    // 位图字体行高（估算）

	// 功能 4（colorful 视图）：力幅度上限
	const float kFmax = 0.02f;            // §5.3 力幅度上限（与 blowStrength 滑块上限一致）

	// 烟雾通道以零浓度为纯黑；颜色固定使用 [0,1] 显示范围。
	const float kSmokeBackground[3] = { 0.0f, 0.0f, 0.0f };

	// ---- 小结构 ----
	struct RectF
	{
		float left;
		float top;
		float right;
		float bottom;

		float Width() const
		{
			return right - left;
		}

		float Height() const
		{
			return bottom - top;
		}
	};

	struct UiLayout
	{
		RectF field;
		RectF panel;
	};

	// ---- 类型前置（Simulation 成员类型，须定义于类之前）----

	// §4.3 启动加载：main() 在 ParseArguments 之后读 params.ini 存入 Simulation::loadedParams，
	// WM_CREATE → Simulation.Init + InitOpenGL 之后按 §4.1 三分类分发应用。
	struct LoadedStartupParams
	{
		bool valid = false;
		DemoCaseId caseId = DemoCaseId::KarmanVortex;
		DemoCaseDefinition def;
		DemoFieldView view = DemoFieldView::Vorticity;
		int stepsPerFrame = 5;
		ObstacleShape shape = ObstacleShape::Circle;
		int bodyCount = 0;
		std::array<RigidBody, kMaxBodies> bodies = {};
		// 反馈：全局物理参数也随存档/读档（角速度开关 / 碰撞恢复系数 / 壁面摩擦 / 重力系数）
		bool angularVelocityEnabled = true;
		float wallRestitution = 0.5f;
		float wallFriction = 0.3f;
		float gravityCoefficient = 0.0f;
	};

	// 追踪/打印（反馈）：Alt 按住期间逐帧记录全部物体运动信息，松开写入 JSON。
	struct BodyTrackSample
	{
		float x, y;                // 中心位置（格点坐标）
		float vx, vy;              // 壁面速度（每步）
		float angle;               // 姿态角（弧度）
		float angularVelocity;     // 角速度（弧度/步）
		float forceX, forceY;      // 本帧流体力
		float torque;              // 本帧力矩
		float massCoefficient;     // 质量系数
		bool fluidAffectsSolid;    // 动力学开关
	};

	struct TrackFrame
	{
		int iteration = 0;         // 记录时刻的 LBM 迭代步
		int frame = 0;             // 记录时刻的 UI 帧号
		int bodyCount = 0;         // 记录时刻的物体数
		std::array<BodyTrackSample, kMaxBodies> bodies = {};
	};

	// §4.3 存档/读档严重 bug 修复：文件对话框（GetSaveFileNameW/GetOpenFileNameW）的
	// 模态消息循环会在帧内派发 WM_TIMER/WM_PAINT，若在 ImGui 帧内（BuildAppUi）直接调用，
	// 会触发嵌套的 ImGui::NewFrame/Render，导致 ImGui 内部状态损坏而闪退。
	// 因此按钮只置 pending，对话框统一延迟到 ImGui 帧结束后（Render 尾部）执行。
	enum class PendingParamsAction { None, Save, Load };

	// 延迟动作的执行结果：由下一帧的 BuildAppUi 消费并弹出成功/失败提示
	enum class ParamsActionResult { None, SaveOk, SaveFailed, LoadOk, LoadFailed };

	// 请求 1：UI / 窗口大小模式（小=当前默认窗口 1040×820，中=中等窗口，
	// 大=全屏）。通过右侧面板的 UI size 栏切换。
	enum class UiSizeMode { Small, Medium, Large };

	// ---- 类前置声明 + 全局单例 ----
	struct Simulation;
	struct Renderer;
	struct UiPanel;
	struct Input;
	extern Simulation gSim;    // 定义：src/Simulation.cpp
	extern Renderer gRenderer; // 定义：src/Renderer.cpp
	// 命令行算例（入口侧；Input.cpp WM_CREATE 亦经此初始化算例）
	extern DemoCaseId gStartupCase;   // 定义：src/testMrLBM2D.cpp

	// ---- 自由函数声明（Simulation 内联方法须在定义前看到这些声明）----

	// 输入几何助手（定义：Renderer.cpp；Simulation 内联方法调用）
	UiLayout CurrentLayout(HWND window);
	bool IsOverUiPanel(int mx, int my, const UiLayout& layout);
	bool UiWantsCaptureMouse();
	bool UiWantsCaptureKeyboard();
	UiLayout ComputeLayout(int width, int height);
	void ScreenToFieldPoint(int mx, int my, const UiLayout& layout, float& gx, float& gy);
	const char* FlagName(MLLATTICENODE_FLAG flag);
	RectF CellScreenRect(const RectF& field, int cx, int cy);

	// 文件对话框助手（定义：AppGlue.cpp）
	std::wstring GetExecutableDirectory();
	std::string WideToNarrowPath(const wchar_t* wide);
	bool PromptSaveParamsFile(HWND owner, std::string& outPath);
	bool PromptOpenParamsFile(HWND owner, std::string& outPath);
	std::string GetDefaultParamsPath();

	// 颜色助手 / 流场着色（定义：Renderer.cpp / Simulation.cpp）
	void MapVorticityColor(float normalized, float& r, float& g, float& b);
	void HsvToRgb(float h, float s, float v, float& r, float& g, float& b);
	void BuildFieldImage(
		const mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		DemoFieldView view,
		std::vector<unsigned char>& pixels,
		const REAL* smokeRgb = nullptr);   // 烟雾视图数据（§5.2）；NULL 时使用黑色背景

	// GL 图元助手（定义：Renderer.cpp）
	void BeginScreenCoordinates(int width, int height);
	void DrawSolidRect(const RectF& rect, float r, float g, float b, float a);
	void DrawLine(float x0, float y0, float x1, float y1, float r, float g, float b);

	// 窗口标题 + 应用控制胶水（定义：AppGlue.cpp；UiPanel/Input/Render 调用）
	std::wstring BuildWindowTitle();
	void UpdateWindowTitle(HWND window);
	// 需求（Reset 兼容 ini）：restoreIni=true（默认）时 reset 恢复到最近载入的
	// ini 状态（同 case）；false（Restore defaults）保持出厂默认语义。
	void ResetSimulation(HWND window, DemoCaseId caseId, bool restoreIni = true);
	void AdvanceOneUiFrame();
	void ApplyPreset(HWND window, int presetIndex);
	// 请求 2：forceRebuild=true 时无条件重建算例（Restart：以当前设置重新开始）
	void ApplyLoadedStartupParams(HWND window, bool forceRebuild = false);
	// 请求 1：UI 大小模式切换（小/中/大，大=全屏）
	void ApplyUiSizeMode(HWND window, UiSizeMode mode);
	// 请求 2/4：以当前全部设置重建算例（Jet 调参 / Restart 共用）
	void RestartWithCurrentSettings(HWND window);
	// 需求（模拟区域 UI）：滑块改网格尺寸 → 新建临时 ini 并读取（复用 ini 链路重建）
	bool ApplyGridResizeViaIni(HWND window, int newNx, int newNy);
	// FSI（v2）预设索引：case → 内置预设列表下标（Karman=0 / Jet=1 / Blank=2 /
	// FsiFall=3），用于 Restore defaults / Load ini 后的下拉同步
	int DefaultPresetIndexForCase(DemoCaseId id);
	// 反馈 2：Ctrl+右键拖选矩形区域后导出 JSON（区域内全部信息 + 全局信息）
	// 到可执行文件同目录 debug_dump.json（定义：AppGlue.cpp）
	void ExportRegionJson(int x0, int y0, int x1, int y1);
	// 追踪/打印（反馈）：Alt 按住期间逐帧记录全部物体运动信息，松开后
	// 写入可执行文件同目录 body_track.json（定义：AppGlue.cpp）
	void PollAltTracking();
	void ExportTrackJson();
	// §4.3 存档/读档严重 bug 修复：帧末延迟执行文件对话框（Render 调用）
	void HandlePendingParamsAction(HWND window);

	// 启动参数解析（定义：testMrLBM2D.cpp，main 调用）
	bool ParseArguments(int argc, char** argv);
}

#endif // !APPTYPES2DH_
