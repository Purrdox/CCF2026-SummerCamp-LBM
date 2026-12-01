// 阶段 4 扩展（文件拆分）：应用控制胶水 = 文件对话框助手 + 窗口标题 + 应用控制
// （Reset / Advance / 加载分发 / 帧末存档读档 / UI 大小 / Restart / 预设）。
// 内容从原 testMrLBM2D.cpp 逐字搬移；共享声明见 AppTypes.h。

#include "AppTypes.h"
#include "Simulation.h"   // gSim 完整类型（应用状态读写）
#include "Renderer.h"     // gRenderer（CreateFieldTexture / RebuildLegendTexture）

#include <fstream>
#include <iomanip>
#include <sstream>

namespace ml2d
{
	std::wstring GetExecutableDirectory()
	{
		wchar_t buffer[MAX_PATH] = {};
		const DWORD length = GetModuleFileNameW(NULL, buffer, MAX_PATH);
		std::wstring path(buffer, length > 0 ? length : 0);
		const size_t slash = path.find_last_of(L"\\/");
		if (slash != std::wstring::npos)
		{
			path.resize(slash + 1);
		}
		return path;
	}

	// 宽字符路径 → 窄字符路径（CP_ACP，与 std::ofstream/ifstream 的窄路径解释一致，
	// 保证中文目录/文件名在中文系统上不损坏）
	std::string WideToNarrowPath(const wchar_t* wide)
	{
		if (wide == NULL || wide[0] == L'\0')
		{
			return std::string();
		}
		const int length = WideCharToMultiByte(
			CP_ACP, 0, wide, -1, NULL, 0, NULL, NULL);
		if (length <= 1)
		{
			return std::string();
		}
		std::string result((size_t)length - 1, '\0');
		WideCharToMultiByte(
			CP_ACP, 0, wide, -1, &result[0], length, NULL, NULL);
		return result;
	}

	// 保存对话框：返回用户选择的完整路径（默认名 params.ini，取消返回 false）
	bool PromptSaveParamsFile(HWND owner, std::string& outPath)
	{
		wchar_t fileBuffer[MAX_PATH] = L"params.ini";
		const std::wstring initialDir = GetExecutableDirectory();
		OPENFILENAMEW ofn = {};
		ofn.lStructSize = sizeof(ofn);
		ofn.hwndOwner = owner;
		ofn.lpstrFilter = L"参数文件 (*.ini)\0*.ini\0所有文件 (*.*)\0*.*\0\0";
		ofn.lpstrFile = fileBuffer;
		ofn.nMaxFile = MAX_PATH;
		ofn.lpstrInitialDir = initialDir.c_str();
		ofn.lpstrDefExt = L"ini";
		ofn.lpstrTitle = L"保存模拟参数";
		ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
		if (GetSaveFileNameW(&ofn) == 0)
		{
			return false;
		}
		outPath = WideToNarrowPath(fileBuffer);
		return !outPath.empty();
	}

	// 打开对话框：返回用户选择的文件（取消返回 false）
	bool PromptOpenParamsFile(HWND owner, std::string& outPath)
	{
		wchar_t fileBuffer[MAX_PATH] = {};
		const std::wstring initialDir = GetExecutableDirectory();
		OPENFILENAMEW ofn = {};
		ofn.lStructSize = sizeof(ofn);
		ofn.hwndOwner = owner;
		ofn.lpstrFilter = L"参数文件 (*.ini)\0*.ini\0所有文件 (*.*)\0*.*\0\0";
		ofn.lpstrFile = fileBuffer;
		ofn.nMaxFile = MAX_PATH;
		ofn.lpstrInitialDir = initialDir.c_str();
		ofn.lpstrTitle = L"载入模拟参数";
		ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
		if (GetOpenFileNameW(&ofn) == 0)
		{
			return false;
		}
		outPath = WideToNarrowPath(fileBuffer);
		return !outPath.empty();
	}

	// 可执行目录下 params.ini 的完整窄路径（启动自动加载用；目录解析失败回退相对路径）
	std::string GetDefaultParamsPath()
	{
		const std::wstring directory = GetExecutableDirectory();
		if (!directory.empty())
		{
			const std::string narrow = WideToNarrowPath(
				(directory + L"params.ini").c_str());
			if (!narrow.empty())
			{
				return narrow;
			}
		}
		return "params.ini";
	}

	std::wstring BuildWindowTitle()
	{
		std::wstringstream title;
		title << L"二维流体与烟雾 | ";
		switch (gSim.caseId)
		{
		case DemoCaseId::JetFlow: title << L"平面射流"; break;
		case DemoCaseId::FsiFall: title << L"流固耦合落体"; break;
		default:                  title << L"卡门涡街"; break;
		}
		title << L" | "
			<< gSim.definition.nx << L"x" << gSim.definition.ny
			<< L" | "
			<< (gSim.paused ? L"已暂停" : L"运行中")
			<< L" | 步数：" << gSim.iteration
			<< L" | 每帧子步：" << gSim.stepsPerFrame;
		return title.str();
	}

	void UpdateWindowTitle(HWND window)
	{
		SetWindowTextW(window, BuildWindowTitle().c_str());
	}

	void ResetSimulation(HWND window, DemoCaseId caseId, bool restoreIni)
	{
		gSim.Release();
		gSim.Init(caseId);
		// 需求（Reset 兼容 ini）：reset 默认恢复到最近成功载入的 ini 状态
		//（同 case 时），而非出厂默认；restoreIni=false（Restore defaults）
		// 时保持出厂语义。forceRebuild 使网格尺寸/初始条件等"需重建"字段一并生效。
		if (restoreIni && gSim.hasIniParams && gSim.iniParams.caseId == caseId)
		{
			gSim.loadedParams = gSim.iniParams;
			ApplyLoadedStartupParams(window, true);
		}
		gRenderer.CreateFieldTexture();
		UpdateWindowTitle(window);
		InvalidateRect(window, NULL, FALSE);
	}

	void AdvanceOneUiFrame()
	{
		// 功能 5：QPC 测量仿真耗时（AdvanceObstacles + Step），EMA 平滑后供 FPS HUD
		LARGE_INTEGER start;
		QueryPerformanceCounter(&start);
		gSim.Step();
		LARGE_INTEGER end;
		QueryPerformanceCounter(&end);
		if (gSim.perfFrequency.QuadPart != 0)
		{
			const double milliseconds = (double)(end.QuadPart - start.QuadPart) *
				1000.0 / (double)gSim.perfFrequency.QuadPart;
			gSim.simMsSmoothed = gSim.simMsSmoothed * 0.90 + milliseconds * 0.10;
		}
	}

	// §4.3 启动加载分发：把 gSim.loadedParams 的参数按 §4.1 三分类应用到当前算例。
	// 必须在 InitOpenGL 之后调用（重建路径需要 GL 上下文创建纹理）。
	// 也复用于面板 [Load ini] 与预设应用（§4.2 切换预设 → def 拷贝 + 三分类分发）。
	// 请求 2：forceRebuild=true 时无条件重建（Restart：以当前设置重新开始）。
	void ApplyLoadedStartupParams(HWND window, bool forceRebuild)
	{
		if (!gSim.loadedParams.valid || !gSim.initialized)
		{
			return;
		}

		const DemoCaseDefinition& loaded = gSim.loadedParams.def;
		// §4.1 第三类（需重建）：算例切换 / 网格尺寸 / 初始条件 / 入口几何（flag 固化）
		// caseId 判断防边界策略不同而几何恰好相同的 case（如 Karman vs FsiFall 同为 96×192）
		const bool needsRebuild = forceRebuild ||
			gSim.loadedParams.caseId != gSim.caseId ||
			loaded.nx != gSim.definition.nx ||
			loaded.ny != gSim.definition.ny ||
			loaded.initialUx != gSim.definition.initialUx ||
			loaded.initialUy != gSim.definition.initialUy ||
			loaded.jetWidth != gSim.definition.jetWidth;

		if (needsRebuild)
		{
			gSim.Release();
			// 需求（模拟区域 UI）：以载入的网格尺寸重建（flow 尺寸在 Init 内按
			// overrideNx/overrideNy 创建，否则写回 nx/ny 后 flow 尺寸仍为默认 → 越界）
			gSim.Init(gSim.loadedParams.caseId, loaded.nx, loaded.ny);
		}

		// 覆盖 definition（重建后 Init 已写入该 case 的默认值，这里写回加载值）
		// 需求（模拟区域 UI）：网格尺寸属"需重建"字段，重建后必须在此写回，
		// 使 InitializeDemoCase 与 Re 显示/着色均基于载入尺寸。
		gSim.definition.nx = loaded.nx;
		gSim.definition.ny = loaded.ny;
		gSim.definition.viscosity = loaded.viscosity;
		gSim.flow->vis_shear = loaded.viscosity;
		gSim.definition.initialUx = loaded.initialUx;
		gSim.definition.initialUy = loaded.initialUy;
		gSim.definition.inletUx = loaded.inletUx;
		gSim.definition.inletUy = loaded.inletUy;
		gSim.definition.inletPerturbationAmplitude =
			loaded.inletPerturbationAmplitude;
		gSim.definition.inletPerturbationPeriod =
			loaded.inletPerturbationPeriod;
		gSim.definition.speedColorMax = loaded.speedColorMax;
		gSim.definition.vorticityColorMax = loaded.vorticityColorMax;
		gSim.definition.jetWidth = loaded.jetWidth;

		gSim.stepsPerFrame = gSim.loadedParams.stepsPerFrame;
		gSim.bodySystem.shape = gSim.loadedParams.shape;
		gSim.bodySystem.ResetForces(); // loaded poses start a new load history
		// 反馈：全局物理参数随存档/读档写回（角速度开关 / 碰撞恢复系数 / 壁面摩擦 / 重力系数）
		gSim.angularVelocityEnabled =
			gSim.loadedParams.angularVelocityEnabled;
		gSim.wallRestitution = gSim.loadedParams.wallRestitution;
		gSim.wallFriction = gSim.loadedParams.wallFriction;
		gSim.gravityCoefficient = gSim.loadedParams.gravityCoefficient;

		// 物体系统：§1.2 约定 hasMovableObstacle == false（Jet）时 bodyCount == 0
		gSim.bodySystem.bodyCount = gSim.definition.hasMovableObstacle
			? gSim.loadedParams.bodyCount
			: 0;
		for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
		{
			gSim.bodySystem.bodies[i] = gSim.loadedParams.bodies[i];
			gSim.bodySystem.bodies[i].vx = 0.0f;   // 刚载入不移动
			gSim.bodySystem.bodies[i].vy = 0.0f;
		}
		if (gSim.bodySystem.bodyCount > 0)
		{
			gSim.bodySystem.SelectBody(0);
			gSim.bodySystem.SyncBodyToDefinition(gSim.definition);   // §4.1 数据同源（Re 显示）
		}
		else
		{
			gSim.bodySystem.selectedBody = -1;
		}

		if (needsRebuild)
		{
			// §4.1 第三类字段在 Init 中取默认值：按加载值重新初始化流场，
			// 使 initialUx/Uy 与 jetWidth（入口几何）真正生效；物体姿态已在
			// bodies 中，一并写入固体格点。
			InitializeDemoCase(
				gSim.flow,
				gSim.definition,
				gSim.bodySystem.bodies.data(),
				gSim.bodySystem.bodyCount,
				gSim.bodySystem.shape);
			gSim.solver.mlTransData2Gpu();   // 全量上传（含粘度）
			// C1：Init 上传的初始烟场已被上方第二次 mlTransData2Gpu 重建缓冲覆盖，
			// 需重新把 host smoke 接口缓冲同步到设备端当前缓冲。
			gSim.ResetSmoke();
		}
		else
		{
			// §4.1 第二类：粘度热更新（重建路径由 mlTransData2Gpu 覆盖）
			if (gSim.flow != NULL)
			{
				gSim.solver.UploadScalar(0);
			}
			// §2.2 物体姿态/数量/形状变化 → 全量重分类（含固体格点与壁面矩）
			gSim.bodySystem.Classify(
				gSim.flow, gSim.definition, gSim.solver);
		}

        gSim.SelectFieldView(gSim.loadedParams.view);
        if(needsRebuild) gRenderer.CreateFieldTexture();
        UpdateWindowTitle(window);
		gRenderer.RebuildLegendTexture();   // §5.5 色条内容随 fieldView
		InvalidateRect(window, NULL, FALSE);
	}

	// §4.3 存档/读档严重 bug 修复：帧末延迟执行文件对话框与参数读写。
	// 在 Render 尾部（ImGui 帧已结束、SwapBuffers 前）调用：此时弹出对话框，
	// 其模态消息循环派发的 WM_TIMER/WM_PAINT 会创建全新 ImGui 帧（嵌套安全），
	// 不再破坏外层帧状态。结果存入 gSim.paramsActionResult，由下一帧 BuildAppUi 弹窗。
	void HandlePendingParamsAction(HWND window)
	{
		if (gSim.pendingParamsAction == PendingParamsAction::None)
		{
			return;
		}
		const PendingParamsAction action = gSim.pendingParamsAction;
		gSim.pendingParamsAction = PendingParamsAction::None;   // 先清 pending，防重入

		std::string path;
		if (action == PendingParamsAction::Save)
		{
			if (PromptSaveParamsFile(window, path))
			{
				if (SaveAppParams(
					path.c_str(),
					gSim.definition,
					gSim.fieldView,
					gSim.stepsPerFrame,
					gSim.bodySystem.shape,
					gSim.bodySystem.bodyCount,
					gSim.bodySystem.bodies.data(),
					gSim.angularVelocityEnabled,
					gSim.wallRestitution,
					gSim.wallFriction,
					gSim.gravityCoefficient))
				{
					gSim.lastParamsPath = path;
					gSim.paramsActionResult = ParamsActionResult::SaveOk;
				}
				else
				{
					gSim.paramsActionResult = ParamsActionResult::SaveFailed;
				}
			}
		}
		else if (action == PendingParamsAction::Load)
		{
			if (PromptOpenParamsFile(window, path))
			{
				LoadedStartupParams loaded;
				loaded.caseId = gSim.caseId;
				loaded.valid = LoadAppParams(
					path.c_str(),
					loaded.caseId,
					loaded.def,
					loaded.view,
					loaded.stepsPerFrame,
					loaded.shape,
					loaded.bodyCount,
					loaded.bodies.data(),
					loaded.angularVelocityEnabled,
					loaded.wallRestitution,
					loaded.wallFriction,
					loaded.gravityCoefficient,
					true);
				if (loaded.valid)
				{
					gSim.loadedParams = loaded;
					ApplyLoadedStartupParams(window);
					// 需求（Reset 兼容 ini）：记录 ini 快照，reset 可恢复到 ini 状态
					gSim.iniParams = loaded;
					gSim.hasIniParams = true;
					// 需求（导入 ini 后默认暂停）：载入参数后进入暂停，便于观察初始状态
					gSim.paused = true;
					UpdateWindowTitle(window);
					// 预设索引同步：载入的 case → 内置预设下标（Karman=0 / Jet=1 / FsiFall=3）
					gSim.activePreset = DefaultPresetIndexForCase(loaded.caseId);
					gSim.lastParamsPath = path;
					gSim.paramsActionResult = ParamsActionResult::LoadOk;
				}
				else
				{
					gSim.paramsActionResult = ParamsActionResult::LoadFailed;
				}
			}
		}
	}

	// 请求 1：UI 大小模式切换。小 = 当前默认窗口（1040×820）；
	// 中 = 按工作区 75%×85% 取中等尺寸；大 = 全屏（去边框覆盖整个显示器）。
	void ApplyUiSizeMode(HWND window, UiSizeMode mode)
	{
		gSim.uiSizeMode = mode;

		// 请求 3：文字与控件（按钮/滑块等）尺寸随模式等比缩放。
		// 先恢复基准样式再整体缩放，避免多次切换时缩放系数累积。
		static ImGuiStyle sBaseStyle;
		static bool sBaseStyleReady = false;
		if (!sBaseStyleReady)
		{
			sBaseStyle = ImGui::GetStyle();
			sBaseStyleReady = true;
		}
		ImGui::GetStyle() = sBaseStyle;
		ImGui::GetStyle().ScaleAllSizes(gSim.UiScale());
		ImGui::GetIO().FontGlobalScale = gSim.UiScale();

		HMONITOR monitor = MonitorFromWindow(window, MONITOR_DEFAULTTONEAREST);
		MONITORINFO monitorInfo = {};
		monitorInfo.cbSize = sizeof(monitorInfo);
		GetMonitorInfo(monitor, &monitorInfo);
		const RECT& full = monitorInfo.rcMonitor;
		const RECT& work = monitorInfo.rcWork;

		if (mode == UiSizeMode::Large)
		{
			// 全屏：去掉非客户区（标题栏/边框）
			SetWindowLongPtrW(
				window, GWL_STYLE, (LONG_PTR)(WS_POPUP | WS_VISIBLE));
			SetWindowPos(
				window, HWND_TOP,
				full.left, full.top,
				full.right - full.left, full.bottom - full.top,
				SWP_FRAMECHANGED | SWP_SHOWWINDOW);
			return;
		}

		// 非全屏：恢复带边框样式，窗口居中
		SetWindowLongPtrW(
			window, GWL_STYLE,
			(LONG_PTR)(WS_OVERLAPPEDWINDOW | WS_VISIBLE));
		int newWidth = 1040;   // 小 = 启动默认
		int newHeight = 820;
		if (mode == UiSizeMode::Medium)
		{
			newWidth = (int)((float)(work.right - work.left) * 0.75f);
			newHeight = (int)((float)(work.bottom - work.top) * 0.85f);
		}
		const int centerX =
			work.left + (work.right - work.left - newWidth) / 2;
		const int centerY =
			work.top + (work.bottom - work.top - newHeight) / 2;
		SetWindowPos(
			window, HWND_TOP, centerX, centerY, newWidth, newHeight,
			SWP_FRAMECHANGED | SWP_SHOWWINDOW);
	}

	// 请求 2/4：以当前全部设置重建算例（不改动已调参数）。
	// 供 Restart 按钮使用；解决重建后被 ResetSimulation 以默认值覆盖（更改丢失）的 bug。
	void RestartWithCurrentSettings(HWND window)
	{
		LoadedStartupParams saved;
		saved.caseId = gSim.caseId;
		saved.def = gSim.definition;
		saved.view = gSim.fieldView;
		saved.stepsPerFrame = gSim.stepsPerFrame;
		saved.shape = gSim.bodySystem.shape;
		saved.bodyCount = gSim.bodySystem.bodyCount;
		saved.bodies = gSim.bodySystem.bodies;
		saved.angularVelocityEnabled = gSim.angularVelocityEnabled;
		saved.wallRestitution = gSim.wallRestitution;
		saved.wallFriction = gSim.wallFriction;
		saved.gravityCoefficient = gSim.gravityCoefficient;
		saved.valid = true;

		// 需求（restart 重置物体位置）：开启流固耦合反复测试时，restart 把物体
		// 复位到算例初始位置（body[0] → obstacleStartX/Y），并清零速度/角速度/
		// 姿态，其余物体保持当前位置但同样清零运动量，避免每次手动拖回。
		for (int i = 0; i < saved.bodyCount; i++)
		{
			saved.bodies[i].vx = 0.0f;
			saved.bodies[i].vy = 0.0f;
			saved.bodies[i].angularVelocity = 0.0f;
			saved.bodies[i].angle = 0.0f;
			saved.bodies[i].tx = saved.bodies[i].x;
			saved.bodies[i].ty = saved.bodies[i].y;
		}
		if (saved.bodyCount > 0)
		{
			saved.bodies[0].x = gSim.definition.obstacleStartX;
			saved.bodies[0].y = gSim.definition.obstacleStartY;
			saved.bodies[0].tx = gSim.definition.obstacleStartX;
			saved.bodies[0].ty = gSim.definition.obstacleStartY;
		}
		// 网格尺寸刚被缩小等场景下，物体可能落在新域外：按外接半径+2 间距钳回域内
		const float nx = (float)gSim.definition.nx;
		const float ny = (float)gSim.definition.ny;
		for (int i = 0; i < saved.bodyCount; i++)
		{
			const float rc = gSim.bodySystem.Circumradius(saved.bodies[i], saved.shape);
			const float margin = rc + 2.0f;
			saved.bodies[i].x = ClampFloat(saved.bodies[i].x, margin, nx - margin - 1.0f);
			saved.bodies[i].y = ClampFloat(saved.bodies[i].y, margin, ny - margin - 1.0f);
			saved.bodies[i].tx = saved.bodies[i].x;
			saved.bodies[i].ty = saved.bodies[i].y;
		}

		gSim.loadedParams = saved;
		ApplyLoadedStartupParams(window, true);   // forceRebuild
		UpdateWindowTitle(window);
	}

	// 需求（模拟区域 UI）：滑块改网格尺寸 → 放弃 ImGui 松手事件触发，改为
	// "新建 ini 并读取"：把当前完整配置（nx/ny 已换成滑块新值）写进临时
	// ini，再按 [Load ini] 同一条链路读回应用。该链路已被反复验证有效
	//（改 LbmCases2D.cpp 配置、改 ini 存档都能生效），物理信息全部重算。
	bool ApplyGridResizeViaIni(HWND window, int newNx, int newNy)
	{
		gSim.definition.nx = newNx;
		gSim.definition.ny = newNy;
		const std::wstring dir = GetExecutableDirectory();
		const std::string path =
			WideToNarrowPath((dir + L"grid_resize.ini").c_str());
		if (!SaveAppParams(
			path.c_str(),
			gSim.definition,
			gSim.fieldView,
			gSim.stepsPerFrame,
			gSim.bodySystem.shape,
			gSim.bodySystem.bodyCount,
			gSim.bodySystem.bodies.data(),
			gSim.angularVelocityEnabled,
			gSim.wallRestitution,
			gSim.wallFriction,
			gSim.gravityCoefficient))
		{
			return false;
		}

		LoadedStartupParams loaded;
		loaded.caseId = gSim.caseId;
		loaded.valid = LoadAppParams(
			path.c_str(),
			loaded.caseId,
			loaded.def,
			loaded.view,
			loaded.stepsPerFrame,
			loaded.shape,
			loaded.bodyCount,
			loaded.bodies.data(),
			loaded.angularVelocityEnabled,
			loaded.wallRestitution,
			loaded.wallFriction,
			loaded.gravityCoefficient,
			true);
		if (!loaded.valid)
		{
			return false;
		}

		gSim.loadedParams = loaded;
		ApplyLoadedStartupParams(window, true);
		// 与 [Load ini] 行为对齐：记录 ini 快照（reset 可恢复）并进入暂停
		gSim.iniParams = loaded;
		gSim.hasIniParams = true;
		gSim.paused = true;
		UpdateWindowTitle(window);
		return true;
	}

	// §4.2 预设系统：内置 Karman / Jet / Blank（空白版：无流速、无物体）
	// / FsiFall（FSI v2 落体预设）。
	// 切换预设 → def 拷贝 → 复用 ApplyLoadedStartupParams 分发。
	void ApplyPreset(HWND window, int presetIndex)
	{
		static const struct
		{
			const char* name;
			DemoCaseId id;
			bool blank;   // 空白版：零流速、无物体
		} kPresets[] =
		{
			{ "Karman", DemoCaseId::KarmanVortex, false },
			{ "Jet", DemoCaseId::JetFlow, false },
			{ "Blank", DemoCaseId::KarmanVortex, true },   // 空白版：以 karman 几何为底
			{ "FsiFall", DemoCaseId::FsiFall, false }      // FSI v2：落体偏转
		};
		if (presetIndex < 0 || presetIndex >= (int)(sizeof(kPresets) / sizeof(kPresets[0])))
		{
			return;
		}

		gSim.activePreset = presetIndex;

		DemoCaseDefinition def = GetDefaultDefinition(kPresets[presetIndex].id);
		if (kPresets[presetIndex].blank)
		{
			// 请求 3 空白版：没有流速（初始/入口速度与扰动全零）也没有物体
			def.initialUx = 0.0f;
			def.initialUy = 0.0f;
			def.inletUx = 0.0f;
			def.inletUy = 0.0f;
			def.inletPerturbationAmplitude = 0.0f;
			def.hasMovableObstacle = false;
		}

		gSim.loadedParams.valid = true;
		gSim.loadedParams.caseId = kPresets[presetIndex].id;
		gSim.loadedParams.def = def;
		gSim.loadedParams.view = def.defaultView;
		gSim.loadedParams.stepsPerFrame = def.initialStepsPerFrame;
		gSim.loadedParams.shape = ObstacleShape::Circle;
		gSim.loadedParams.bodyCount = def.hasMovableObstacle ? 1 : 0;
		gSim.loadedParams.bodies = {};
		if (gSim.loadedParams.bodyCount > 0)
		{
			gSim.loadedParams.bodies[0] = {
				def.obstacleStartX, def.obstacleStartY,
				0.0f, 0.0f,
				def.obstacleStartX, def.obstacleStartY,
				def.obstacleRadius, true
			};
			// FSI（v2）：预设切换同样要恢复默认动力学开关（与 ResetForCase 一致）。
			// 重力系数由 Simulation::Init 联动（FsiFall → 3e-4，其余 → 0）。
			if (def.id == DemoCaseId::FsiFall)
			{
				gSim.loadedParams.bodies[0].fluidAffectsSolid = true;
			}
			// 反馈（Rectangle）：预设初始化宽高 = 2·radius（与 ResetForCase 一致）
			gSim.loadedParams.bodies[0].width = 2.0f * def.obstacleRadius;
			gSim.loadedParams.bodies[0].height = 2.0f * def.obstacleRadius;
		}

		ApplyLoadedStartupParams(window);
		UpdateWindowTitle(window);
	}

	// FSI（v2）：case → 内置预设下标（须与 ApplyPreset 的 kPresets[] 顺序一致）
	int DefaultPresetIndexForCase(DemoCaseId id)
	{
		switch (id)
		{
		case DemoCaseId::JetFlow: return 1;
		case DemoCaseId::FsiFall: return 3;
		case DemoCaseId::KarmanVortex:
		default:                  return 0;
		}
	}

	// 反馈 2：Ctrl+右键拖选矩形区域 → 导出 JSON 到可执行文件同目录 debug_dump.json。
	// 内容 = 全局信息（case/迭代/参数/物体）+ 区域内每个格点的 flag 与全部矩
	//（rho/ux/uy/sxx/syy/sxy）。高精度输出（9 位有效数字）便于数值分析。
	void ExportRegionJson(int sx, int sy, int ex, int ey)
	{
		const DemoCaseDefinition& def = gSim.definition;
		const int nx = def.nx;
		const int ny = def.ny;
		const int x0 = std::max(0, std::min(std::min(sx, ex), nx - 1));
		const int x1 = std::max(0, std::min(std::max(sx, ex), nx - 1));
		const int y0 = std::max(0, std::min(std::min(sy, ey), ny - 1));
		const int y1 = std::max(0, std::min(std::max(sy, ey), ny - 1));

		const std::wstring directory = GetExecutableDirectory();
		const std::string narrow =
			WideToNarrowPath((directory + L"debug_dump.json").c_str());
		const std::string path = narrow.empty() ? "debug_dump.json" : narrow;

		std::ofstream out(path);
		if (!out.is_open())
		{
			return;
		}
		out << std::setprecision(9);

		// ---- 全局 ----
		out << "{\n";
		out << "  \"type\": \"region-dump\",\n";
		out << "  \"global\": {\n";
		out << "    \"caseId\": \"" << (def.cliName ? def.cliName : "karman") << "\",\n";
		out << "    \"caseDisplay\": \"" << (def.displayName ? def.displayName : "") << "\",\n";
		out << "    \"nx\": " << nx << ",\n";
		out << "    \"ny\": " << ny << ",\n";
		out << "    \"iteration\": " << gSim.iteration << ",\n";
		out << "    \"frame\": " << gSim.frame << ",\n";
		out << "    \"stepsPerFrame\": " << gSim.stepsPerFrame << ",\n";
		out << "    \"paused\": " << (gSim.paused ? "true" : "false") << ",\n";
		out << "    \"fieldView\": \"" << GetDemoFieldViewName(gSim.fieldView) << "\",\n";
		out << "    \"viscosity\": " << def.viscosity << ",\n";
		out << "    \"initialUx\": " << def.initialUx << ",\n";
		out << "    \"initialUy\": " << def.initialUy << ",\n";
		out << "    \"inletUx\": " << def.inletUx << ",\n";
		out << "    \"inletUy\": " << def.inletUy << ",\n";
		out << "    \"inletPerturbationAmplitude\": " << def.inletPerturbationAmplitude << ",\n";
		out << "    \"inletPerturbationPeriod\": " << def.inletPerturbationPeriod << ",\n";
		out << "    \"speedColorMax\": " << def.speedColorMax << ",\n";
		out << "    \"vorticityColorMax\": " << def.vorticityColorMax << ",\n";
		out << "    \"obstacleGravity\": " << def.obstacleGravity << ",\n";
		out << "    \"obstacleSpringEnabled\": " << (def.obstacleSpringEnabled ? "true" : "false") << ",\n";
		out << "    \"obstacleSpringStiffness\": " << def.obstacleSpringStiffness << ",\n";
		out << "    \"wallRestitution\": " << gSim.wallRestitution << ",\n";
		out << "    \"gravityCoefficient\": " << gSim.gravityCoefficient << ",\n";
		out << "    \"bodies\": [\n";
		for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
		{
			const RigidBody& body = gSim.bodySystem.bodies[i];
			out << "      { \"index\": " << i << ","
				<< " \"x\": " << body.x << ","
				<< " \"y\": " << body.y << ","
				<< " \"vx\": " << body.vx << ","
				<< " \"vy\": " << body.vy << ","
				<< " \"tx\": " << body.tx << ","
				<< " \"ty\": " << body.ty << ","
				<< " \"radius\": " << body.radius << ","
				<< " \"width\": " << body.width << ","
				<< " \"height\": " << body.height << ","
				<< " \"angle\": " << body.angle << ","
				<< " \"angularVelocity\": " << body.angularVelocity << ","
				<< " \"massCoefficient\": " << body.massCoefficient << ","
				<< " \"fluidAffectsSolid\": " << (body.fluidAffectsSolid ? "true" : "false") << ","
				<< " \"gravityEnabled\": " << (body.gravityEnabled ? "true" : "false") << ","
				<< " \"selected\": " << (body.selected ? "true" : "false") << ","
				<< " \"forceX\": " << gSim.bodySystem.forceX[i] << ","
				<< " \"forceY\": " << gSim.bodySystem.forceY[i] << ","
				<< " \"torque\": " << gSim.bodySystem.torque[i]
				<< " }" << (i + 1 < gSim.bodySystem.bodyCount ? "," : "") << "\n";
		}
		out << "    ]\n";
		out << "  },\n";

		// ---- 区域 ----
		out << "  \"region\": {\n";
		out << "    \"x0\": " << x0 << ", \"y0\": " << y0 << ", \"x1\": " << x1 << ", \"y1\": " << y1 << ",\n";
		out << "    \"cellCount\": " << (x1 - x0 + 1) * (y1 - y0 + 1) << ",\n";
		out << "    \"cells\": [\n";
		bool first = true;
		for (int y = y0; y <= y1; y++)
		{
			for (int x = x0; x <= x1; x++)
			{
				const int index = y * nx + x;
				if (!first)
				{
					out << ",\n";
				}
				first = false;
				out << "      { \"x\": " << x
					<< ", \"y\": " << y
					<< ", \"flag\": \"" << FlagName(gSim.flow->flag[index]) << "\""
					<< ", \"rho\": " << gSim.flow->fMom[index * 6 + 0]
					<< ", \"ux\": " << gSim.flow->fMom[index * 6 + 1]
					<< ", \"uy\": " << gSim.flow->fMom[index * 6 + 2]
					<< ", \"sxx\": " << gSim.flow->fMom[index * 6 + 3]
					<< ", \"syy\": " << gSim.flow->fMom[index * 6 + 4]
					<< ", \"sxy\": " << gSim.flow->fMom[index * 6 + 5]
					<< " }";
			}
		}
		out << "\n    ]\n";
		out << "  }\n";
		out << "}\n";
		out.close();
	}

	// 追踪/打印（反馈）：Alt 按住期间逐帧记录全部物体运动信息，松开写入 JSON。
	// 每 UI 帧（WM_TIMER）轮询 GetAsyncKeyState(VK_MENU)：
	// 按下 → 开始记录（清空缓存）；按住 → 追加一帧快照；松开 → 停止并写文件。
	// 记录上限 kMaxTrackFrames，超出后停止追加（防长时间按住撑爆内存）。
	void PollAltTracking()
	{
		const bool altHeld = (GetAsyncKeyState(VK_MENU) & 0x8000) != 0;
		if (altHeld)
		{
			if (!gSim.altTrackActive)
			{
				gSim.altTrackActive = true;
				gSim.trackFrames.clear();
			}
			if (gSim.trackFrames.size() < kMaxTrackFrames)
			{
				TrackFrame sample;
				sample.iteration = gSim.iteration;
				sample.frame = gSim.frame;
				sample.bodyCount = gSim.bodySystem.bodyCount;
				for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
				{
					const RigidBody& body = gSim.bodySystem.bodies[i];
					BodyTrackSample& s = sample.bodies[i];
					s.x = body.x;
					s.y = body.y;
					s.vx = body.vx;
					s.vy = body.vy;
					s.angle = body.angle;
					s.angularVelocity = body.angularVelocity;
					s.forceX = gSim.bodySystem.forceX[i];
					s.forceY = gSim.bodySystem.forceY[i];
					s.torque = gSim.bodySystem.torque[i];
					s.massCoefficient = body.massCoefficient;
					s.fluidAffectsSolid = body.fluidAffectsSolid;
				}
				gSim.trackFrames.push_back(sample);
			}
		}
		else if (gSim.altTrackActive)
		{
			gSim.altTrackActive = false;
			ExportTrackJson();
		}
	}

	// 追踪/打印（反馈）：把记录的帧写入可执行文件同目录 body_track.json（高精度）。
	// 每帧包含该时刻全部物体的位置/速度/姿态/角速度/流体力/力矩/质量系数/动力学开关。
	// 写完后清空记录缓存。
	void ExportTrackJson()
	{
		if (gSim.trackFrames.empty())
		{
			return;
		}
		const std::wstring directory = GetExecutableDirectory();
		const std::string narrow =
			WideToNarrowPath((directory + L"body_track.json").c_str());
		const std::string path = narrow.empty() ? "body_track.json" : narrow;

		std::ofstream out(path);
		if (!out.is_open())
		{
			gSim.trackFrames.clear();
			return;
		}
		out << std::setprecision(9);
		out << "{\n";
		out << "  \"type\": \"body-track\",\n";
		out << "  \"caseId\": \""
			<< (gSim.definition.cliName != nullptr
				? gSim.definition.cliName
				: "karman") << "\",\n";
		out << "  \"shape\": \""
			<< GetObstacleShapeName(gSim.bodySystem.shape) << "\",\n";
		out << "  \"stepsPerFrame\": " << gSim.stepsPerFrame << ",\n";
		out << "  \"angularVelocityEnabled\": "
			<< (gSim.angularVelocityEnabled ? "true" : "false") << ",\n";
		out << "  \"wallRestitution\": " << gSim.wallRestitution << ",\n";
		out << "  \"gravityCoefficient\": " << gSim.gravityCoefficient << ",\n";
		out << "  \"frameCount\": " << (int)gSim.trackFrames.size() << ",\n";
		out << "  \"frames\": [\n";
		for (size_t f = 0; f < gSim.trackFrames.size(); f++)
		{
			const TrackFrame& frame = gSim.trackFrames[f];
			out << "    {\n";
			out << "      \"iteration\": " << frame.iteration << ",\n";
			out << "      \"frame\": " << frame.frame << ",\n";
			out << "      \"bodies\": [\n";
			for (int i = 0; i < frame.bodyCount; i++)
			{
				const BodyTrackSample& b = frame.bodies[i];
				out << "        { \"index\": " << i << ","
					<< " \"x\": " << b.x << ","
					<< " \"y\": " << b.y << ","
					<< " \"vx\": " << b.vx << ","
					<< " \"vy\": " << b.vy << ","
					<< " \"angleRad\": " << b.angle << ","
					<< " \"angleDeg\": "
					<< (b.angle * 180.0f / 3.14159265358979323846f) << ","
					<< " \"angularVelocity\": " << b.angularVelocity << ","
					<< " \"forceX\": " << b.forceX << ","
					<< " \"forceY\": " << b.forceY << ","
					<< " \"torque\": " << b.torque << ","
					<< " \"massCoefficient\": " << b.massCoefficient << ","
					<< " \"fluidAffectsSolid\": "
					<< (b.fluidAffectsSolid ? "true" : "false")
					<< " }" << (i + 1 < frame.bodyCount ? "," : "") << "\n";
			}
			out << "      ]\n";
			out << "    }" << (f + 1 < gSim.trackFrames.size() ? "," : "") << "\n";
		}
		out << "  ]\n";
		out << "}\n";
		out.close();
		gSim.trackFrames.clear();
	}
}
