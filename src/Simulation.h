#pragma once
#ifndef SIMULATION2DH_
#define SIMULATION2DH_

// 阶段 4（应用层拆分）：单片 LbmApp 拆为 Simulation（物理 + 状态）、
// Renderer（GL/ImGui 绘制）、Input（消息处理）、UiPanel（右侧面板）。
// 本类为原 LbmApp 重命名：物理 + 状态，另收编模块级应用状态全局变量。
// 阶段 4 扩展（文件拆分）：本头从原 testMrLBM2D.cpp 整体搬移（逐字），
// 内联方法体保持不变；实现依赖的自由函数声明见 AppTypes.h。

#include "AppTypes.h"

namespace ml2d
{
	struct Simulation
	{
        bool smokeEnabled = true;
        std::string simulationError;
        void RefreshEditedBodies(int teleportedBody = -1, float oldX = 0, float oldY = 0) {
            bodySystem.Classify(flow, definition, solver, teleportedBody, oldX, oldY);
            RebuildFieldImage();
        }
        void ResetSmoke();
        void EmitSmokePuff();
        void SelectFieldView(DemoFieldView view);

		mrSolver2D solver;
		mrFlow2D* flow = NULL;
		std::vector<mrFlow2D*> flows;
		std::vector<mrFlow2D*> deviceFlows;
		std::vector<unsigned char> pixels;
        bool fieldTextureDirty = true;
		DemoCaseDefinition definition;
		DemoCaseId caseId = DemoCaseId::KarmanVortex;
		DemoFieldView fieldView = DemoFieldView::Vorticity;
		int frame = 0;
		int iteration = 0;
		int stepsPerFrame = 5;

		// 物体系统（阶段 2）：物理模块抽取为 RigidBodySystem（src/RigidBodySystem2D.h）
		RigidBodySystem bodySystem;

		// 反馈 3：是否加入角速度计算（全局开关）。勾选=完整旋转动力学
		// （ω 积分/旋转壁面速度/碰撞角冲量）；取消=完全不考虑角速度，
		// 面板同时隐藏角速度/角加速度调试信息。每帧同步到 bodySystem。
		bool angularVelocityEnabled = true;
		// 反馈：碰撞恢复系数 e（墙体反弹 + 物体-物体碰撞），0~1，默认 0.5
		//（较大阻尼）。每帧同步到 bodySystem。
		float wallRestitution = 0.5f;
		// 需求（边缘摩擦力）：壁面摩擦系数 μ（0~1，库仑摩擦），默认 0.3。
		// 每帧同步到 bodySystem。
		float wallFriction = 0.3f;
		// 反馈：重力系数条（格/步²，作用于所有动力学物体），默认 0 = 不考虑
		// 重力。每帧同步到 bodySystem。
		float gravityCoefficient = 0.0f;

		// 鼠标输入（§1.3）
		int mouseScreenX = 0;
		int mouseScreenY = 0;
		float mouseFieldX = 0.0f;
		float mouseFieldY = 0.0f;
		bool dragging = false;
		bool lButtonDown = false;
		bool rButtonDown = false;
		bool mButtonDown = false;
		float grabOffsetX = 0.0f;
		float grabOffsetY = 0.0f;
		// 反馈：鼠标按住物体拖动期间临时强制关闭物理模拟（该物体改为纯运动学，
		// 每帧 AdvanceOneUiFrame 积分前置 fluidAffectsSolid=false，积分后恢复）。
		bool dragOverridingPhysics = false;
		// 需求（右键瞬移拖动）：右键按住物体拖动 → 直接瞬移（强制暂停模拟推进，
		// 不经过运动学限速积分；目标位置校验合法后立即写位置并重分类固体格点）。
		bool rightDragTeleport = false;   // 右键瞬移拖动进行中
		bool rightDragIllegal = false;    // 当前目标位置非法（与其它物体重叠/越界）
		int rightDragIndex = -1;          // 被拖动物体下标
		float rightDragTargetX = 0.0f;    // 目标位置（供预览框绘制，可能未被应用）
		float rightDragTargetY = 0.0f;
		// 追踪/打印（反馈）：Alt 按住期间逐帧记录全部物体运动信息（松开写入 JSON）。
		// PollAltTracking 每帧轮询：Alt 按下 → 清空并开始记录；按住 → 追加一帧快照；
		// 松开 → 写 body_track.json 并停止。
		bool altTrackActive = false;
		std::vector<TrackFrame> trackFrames;

		// 功能 4（colorful 交互）
		enum class InteractionTool { None, PaintSmoke, Eraser, Blow, Vortex };
		InteractionTool activeTool = InteractionTool::None;
		float brushRadius = 6.0f;
		float blowStrength = 0.004f;

		// 烟雾场（被动 RGB 标量）
		std::vector<REAL> smoke;          // RGB 浓度交错，长度 count*3；零背景，初始为白色烟团
		// C1：烟场权威数据驻显存（solver 双缓冲）；本向量仅作"接口缓冲"：
		// Init 上传源 / 画笔笔刷区域回拷+上传 / Smoke 视图全量回拷。
		float brushStrength = 1.0f;       // 请求 2：笔刷强度（0=不施加影响，1=立即将整个笔刷区域设为目标值）
		float smokeColor[3] = { 0.90f, 0.45f, 0.10f };  // 调色板默认色（暖橙）
		float smokeTemperature = 0.0f;    // 请求 1：自然扩散强度（0=不扩散，越大扩散越快，Smoke 工具面板可调）
		float smokeFade = 0.0f;           // 可选：每帧向零背景松弛系数（0=纯平流，§3.8）

		// 功能 4（colorful，§2 新增成员）
		HWND appWindow = NULL;               // 窗口句柄：hover 豁免需现算 layout（§5.4）
		int prevMouseScreenX = 0;            // 帧间鼠标差分 → Blow 方向（§5.5）
		int prevMouseScreenY = 0;
		std::vector<int> injectedForceCells; // 本帧注入力的格点集合（§5.2/§5.3）
		float blowDirX = 0.0f;               // 本帧吹风方向（屏幕差分 → 格点方向，§5.5）
		float blowDirY = 1.0f;

		// 功能 5（Ctrl 调试 + 放大，§6）：ctrlHeld 驱动，松开即消失
		bool ctrlHeld = false;
		int debugCellX = -1;
		int debugCellY = -1;
		// 反馈 2：Ctrl+右键拖选矩形区域 → 导出 JSON（区域内全部信息 + 全局信息）
		bool rectSelectActive = false;   // 拖选进行中（WM_RBUTTONDOWN → WM_RBUTTONUP）
		int rectSelectStartX = -1;       // 起点格点
		int rectSelectStartY = -1;
		int rectSelectEndX = -1;         // 当前终点格点（随鼠标更新）
		int rectSelectEndY = -1;
		// 请求 2：R 键短按 restart / 长按 reset——按下记录时刻，松开按按住时长分发
		ULONGLONG rPressStartTick = 0;
		bool showFps = false;   // 请求 1：FPS/每步耗时 HUD 显示开关（Debug 栏，默认关闭）
		// 需求（色彩条开关）：右下角色标浮层显示开关，默认关闭——遮挡底部碰撞
		// 区域，关闭后便于观察物体与底边界的接触情况。由 UI 复选框控制。
		bool showLegend = false;

		bool moveLeft = false;
		bool moveRight = false;
		bool moveUp = false;
		bool moveDown = false;
		bool paused = false;
		bool initialized = false;

		// ---- 阶段 4：模块级全局应用状态收编（原匿名命名空间全局量）----

		// §4.3 启动加载 / 存档读档：最近成功加载的参数集
		LoadedStartupParams loadedParams;
		// 需求（Reset 兼容 ini）：最后一次成功载入的 ini 参数快照 + 标记。
		// 启动自动加载 params.ini 与面板 [Load ini] 成功时均写入；
		// ResetSimulation 据此让 reset 恢复到 ini 状态（而非出厂默认）。
		LoadedStartupParams iniParams;
		bool hasIniParams = false;
		// §4.3 存档/读档修正：最近一次成功保存/加载的路径（成功弹窗显示用）
		std::string lastParamsPath;
		// §4.3 存档/读档 bug 修复：按钮只置 pending，帧末延迟执行对话框
		PendingParamsAction pendingParamsAction = PendingParamsAction::None;
		// 延迟动作的执行结果：由下一帧的 BuildAppUi 消费并弹出成功/失败提示
		ParamsActionResult paramsActionResult = ParamsActionResult::None;
		// §4.3 优先级约定：命令行显式 --case 时 ini 不覆盖 case（只覆盖其余参数）
		bool caseSpecifiedOnCommandLine = false;
		// §4.2 当前预设索引（Karman / Jet / Blank）
		int activePreset = 0;
		// 功能 5：FPS / 每步耗时统计（评估文档 §9 附加项 1）。
		// FPS 用 0.5s 滚动窗口计数（Render 每帧 +1）；仿真耗时用
		// QueryPerformanceCounter 在 AdvanceOneUiFrame 内测量并 EMA 平滑。
		LARGE_INTEGER perfFrequency = {};
		double simMsSmoothed = 0.0;   // 每 UI 帧仿真（AdvanceObstacles + Step）平均耗时 ms
		DWORD fpsWindowStart = 0;     // FPS 统计窗口起点（GetTickCount）
		int fpsFrameCount = 0;        // 窗口内渲染帧数
		float fps = 0.0f;             // 最近窗口 FPS
		// 请求 1：UI / 窗口大小模式（小=当前默认窗口 1040×820，中=中等窗口，大=全屏）
		UiSizeMode uiSizeMode = UiSizeMode::Small;

		// 请求 3：UI 尺寸缩放系数（文字 + 控件/按钮尺寸随模式等比放大）
		float UiScale() const
		{
			switch (uiSizeMode)
			{
			case UiSizeMode::Large:  return 1.35f;
			case UiSizeMode::Medium: return 1.15f;
			case UiSizeMode::Small:
			default:                 return 1.0f;
			}
		}

		void Release()
		{
			solver.ReleaseDevice();
			// 阶段 1：mrFlow2D 已 RAII（析构释放堆数组），此处只 delete 对象本身。
			delete flow;

			flow = NULL;
			flows.clear();
			deviceFlows.clear();
			solver.lbmvec.clear();
			solver.lbm_dev_gpu.clear();
			solver.rgbOut_dev.clear();      // B1：设备 RGB 缓冲已由 ReleaseDevice 释放，此处清句柄
			solver.rgbOut_bytes.clear();
			pixels.clear();
			smoke.clear();          // 烟雾场与网格同生命周期（§2.2）
			initialized = false;
		}

		// 需求（模拟区域 UI）：overrideNx/overrideNy > 0 时以传入值覆盖该 case 默认网格尺寸
		//（Re 显示/边界策略/入口几何均随 definition.nx/ny 自适应；不传则用出厂默认）。
		void Init(DemoCaseId newCase, int overrideNx = 0, int overrideNy = 0)
		{
			if (initialized) Release();
			caseId = newCase;
			definition = GetDefaultDefinition(caseId);
			if (overrideNx > 0) definition.nx = overrideNx;
			if (overrideNy > 0) definition.ny = overrideNy;
			simulationError.clear();
			fieldView = smokeEnabled ? DemoFieldView::Smoke : DemoFieldView::VelocityMagnitude;
			stepsPerFrame = definition.initialStepsPerFrame;
			frame = 0;
			iteration = 0;
			paused = true;
			ClearMoveKeys();

			// 物体系统复位（阶段 2：RigidBodySystem）
			bodySystem.ResetForCase(definition);

			// 反馈：重写圆柱飘落预设——FsiFall 没有自有运行规则，飘落完全由
			// 统一的全局重力代码驱动（重力系数直接作用于 y 轴加速度）。
			// 切换到 FsiFall 时联动预设默认重力系数（启动/重置/切预设都走 Init），
			// 其他算例保持 0（不考虑重力）。
			gravityCoefficient =
				(caseId == DemoCaseId::FsiFall) ? 3.0e-4f : 0.0f;

			// 预留状态复位（功能 4/5）
			dragging = false;
			lButtonDown = rButtonDown = mButtonDown = false;
			activeTool = InteractionTool::None;
			ctrlHeld = false;
			debugCellX = debugCellY = -1;
			// 追踪/打印（反馈）：重建算例时终止记录并清空缓存
			altTrackActive = false;
			trackFrames.clear();
			// 功能 4：与网格同生命周期复位（§2）
			injectedForceCells.clear();
			prevMouseScreenX = prevMouseScreenY = 0;

			// 烟雾场复位：背景为纯黑色（kSmokeBackground），
			// 初始烟雾集中为一个白色烟团（场地中心、软边渐隐），不再全场铺满白烟；
			// 须在末尾 BuildFieldImage 之前完成，否则 Smoke 视图首帧读到脏数据。

			flow = new mrFlow2D();
			flow->Create(
				0.0f,
				0.0f,
				definition.nx,
				definition.ny,
				1.0f,
				(REAL)definition.nx,
				(REAL)definition.ny,
				definition.viscosity,
				0.0f);

			InitializeDemoCase(
				flow, definition, bodySystem.bodies.data(),
				bodySystem.bodyCount, bodySystem.shape);

			flows.push_back(flow);
			deviceFlows.push_back(NULL);
			solver.gpuId = 0;
			solver.AttachLbmHost(flows);
			solver.AttachLbmDevice(deviceFlows);
			solver.mlTransData2Gpu();
			// C1：把初始烟场（中心白色烟团）上传到设备端当前缓冲
			ResetSmoke();

			initialized = true;
            RebuildFieldImage();
		}

        // All views download display RGB only. The scalar brush and cell inspector
        // request full precision values independently of the selected texture.
        void RebuildFieldImage()
        {
            if (!initialized) return;
            solver.DownloadImage(0, pixels, static_cast<int>(fieldView),
                definition.speedColorMax, definition.vorticityColorMax);
            fieldTextureDirty = true;
		}

		void SetMoveKey(WPARAM key, bool down)
		{
			if (key == VK_LEFT) moveLeft = down;
			if (key == VK_RIGHT) moveRight = down;
			if (key == VK_UP) moveUp = down;
			if (key == VK_DOWN) moveDown = down;
		}

		void ClearMoveKeys()
		{
			moveLeft = false;
			moveRight = false;
			moveUp = false;
			moveDown = false;
		}

		// §5.2 工具统一入口：cx/cy = 格点坐标（mouseFieldX/Y），pressed = 是否按下。
		// 仅 Blow/Vortex 写 forcex/forcey 并收集到 injectedForceCells 供
		// ClearInjectedForces 本帧末清零。
		// 注意：不在开头 clear injectedForceCells——同一帧内左键工具 + 中键旋涡
		// 可能同时执行，第二个工具若 clear 会丢失第一个的格点 → 漏清力（§10.11）。
		void ApplyToolAt(float cx, float cy, InteractionTool tool, bool pressed)
		{
			if ((tool == InteractionTool::PaintSmoke || tool == InteractionTool::Eraser)
                && (!smokeEnabled || fieldView != DemoFieldView::Smoke)) return;
            const int nx = definition.nx;
			const int ny = definition.ny;
			const int radius = (int)std::ceil(brushRadius);
			const float radius2 = brushRadius * brushRadius;

			// C1：画笔/擦除作用于 host smoke 接口缓冲，笔刷格点先收集，
			// 循环结束后统一"回拷最新值 → 修改 → 上传设备当前缓冲"。
			std::vector<int> touchedSmokeCells;

			for (int y = (int)cy - radius; y <= (int)cy + radius; y++)
			{
				for (int x = (int)cx - radius; x <= (int)cx + radius; x++)
				{
					if (x < 1 || y < 1 || x >= nx - 1 || y >= ny - 1) continue;
					const int idx = y * nx + x;
					const float dx = (float)x - cx;
					const float dy = (float)y - cy;
					if (dx * dx + dy * dy > radius2) continue;

					// 边界格点（INLET/OUTLET/WALL_*）禁止施力（沿用"边界禁画"原则）
					if (flow->flag[idx] != ML_FLUID) continue;

					switch (tool)
					{
					case InteractionTool::Blow:
					{
						// §5.5 定向体力：方向 = 帧间鼠标差分（blowDirX/Y），强度 blowStrength
						const float dist = sqrtf(dx * dx + dy * dy);
						const float falloff = std::max(0.0f,
							1.0f - dist / brushRadius);
						flow->forcex[idx] = ClampFloat(
							blowDirX * blowStrength * falloff, -kFmax, kFmax);
						flow->forcey[idx] = ClampFloat(
							blowDirY * blowStrength * falloff, -kFmax, kFmax);
						injectedForceCells.push_back(idx);
						break;
					}
					case InteractionTool::Vortex:
					{
						// §5.5 切向体力场（逆时针）；k 与 blowStrength 同量级
						const float dist = std::max(1.0e-4f, sqrtf(dx * dx + dy * dy));
						const float falloff = std::max(0.0f,
							1.0f - dist / brushRadius);
						flow->forcex[idx] = ClampFloat(
							-blowStrength * (dy / dist) * falloff, -kFmax, kFmax);
						flow->forcey[idx] = ClampFloat(
							blowStrength * (dx / dist) * falloff, -kFmax, kFmax);
						injectedForceCells.push_back(idx);
						break;
					}
					case InteractionTool::PaintSmoke:
					{
						// 请求 2：brushStrength 控制施加烟雾的量——0 不施加影响；
						// 1 时立即将整个笔刷区域（外层圆判据已限定）设为调色板色，整区均匀无衰减。
						// C1：烟场驻显存，仅收集格点，循环后统一同步（见下方 touchedSmokeCells）。
						if (brushStrength > 0.0f)
						{
							touchedSmokeCells.push_back(idx);
						}
						break;
					}
					case InteractionTool::Eraser:
					{
						// 请求 2：brushStrength 控制削减烟雾的量——0 不施加影响；
						// 1 时立即将整个笔刷区域的烟雾擦除为纯黑（整区均匀）。
						if (brushStrength > 0.0f)
						{
							touchedSmokeCells.push_back(idx);
						}
						break;
					}
					case InteractionTool::None:
					default:
						break;
					}
				}
			}

			if (!injectedForceCells.empty())
			{
				solver.UploadCells(0, injectedForceCells, /*syncFlags=*/false);
			}

			// C1：画笔/擦除——烟场驻显存。先回拷笔刷区域最新烟值（防基于过时值插值），
			// 再按插值式修改 host smoke 接口缓冲，最后上传设备当前缓冲。
			if (!touchedSmokeCells.empty())
			{
				solver.DownloadSmokeCells(0, touchedSmokeCells, smoke);
				const float amount = ClampFloat(brushStrength, 0.0f, 1.0f);
				const float* target =
					(tool == InteractionTool::PaintSmoke) ? smokeColor : kSmokeBackground;
				for (const int idx : touchedSmokeCells)
				{
					for (int c = 0; c < 3; c++)
					{
						smoke[idx * 3 + c] += amount * (target[c] - smoke[idx * 3 + c]);
					}
				}
				solver.UploadSmokeCells(0, touchedSmokeCells, smoke);
			}
		}

		// §5.3 清力：与 WriteMoments2D（只清边界/固体格点）互补——本函数只清
		// brush 写入的流体格点，保证注入的力"只活一帧"。
		void ClearInjectedForces()
		{
			if (injectedForceCells.empty())
			{
				return;
			}
			for (const int idx : injectedForceCells)
			{
				flow->forcex[idx] = 0.0f;
				flow->forcey[idx] = 0.0f;
			}
			solver.UploadCells(0, injectedForceCells, /*syncFlags=*/false);
			injectedForceCells.clear();
		}

		// 功能 4（§5.1/§5.4/§5.5）：交互状态机。每 UI 帧由 Step() 调用一次，
		// 位于 LBM 循环之前：本帧注入的力本帧就被流场响应（视觉跟手）。
		void ApplyMouseEffects()
		{
			if (flow == NULL || appWindow == NULL)
			{
				return;
			}

			// §5.5 差分更新：无条件执行，保证差分是"帧间增量"而非"按下以来总位移"
			const int dScreenX = mouseScreenX - prevMouseScreenX;
			const int dScreenY = mouseScreenY - prevMouseScreenY;
			prevMouseScreenX = mouseScreenX;
			prevMouseScreenY = mouseScreenY;
			// 屏幕 y 向下、格点 y 向上：对屏幕 dy 取反后才是格点方向（视觉一致）
			blowDirX = 0.0f;
			blowDirY = 1.0f;   // 未动 → 主流方向（Karman/Jet 均 +y 上行）
			if (dScreenX != 0 || dScreenY != 0)
			{
				const float len = sqrtf(
					(float)(dScreenX * dScreenX + dScreenY * dScreenY));
				blowDirX = (float)dScreenX / len;
				blowDirY = -(float)dScreenY / len;
			}

			// §5.4 面板豁免（双保险）：所有工具执行前必须现算 layout
			const UiLayout layout = CurrentLayout(appWindow);
			const bool overPanel =
				IsOverUiPanel(mouseScreenX, mouseScreenY, layout);
			const bool uiCaptures = UiWantsCaptureMouse();

			// 左键：Shift+左键 = Blow（覆盖 activeTool）；未命中物体时按 activeTool
			// 功能 5：Ctrl 调试模式下不执行任何力源/画笔工具
			if (lButtonDown && !dragging && !overPanel && !uiCaptures && !ctrlHeld)
			{
				const bool shiftHeld = (GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0;
				InteractionTool tool =
					shiftHeld ? InteractionTool::Blow : activeTool;
				if (tool != InteractionTool::None)
				{
					ApplyToolAt(mouseFieldX, mouseFieldY, tool, true);
				}
			}

			// 中键：旋涡（不依赖工具选择，恒可用；Ctrl 模式下让位给调试）
			if (mButtonDown && !overPanel && !uiCaptures && !ctrlHeld)
			{
				ApplyToolAt(
					mouseFieldX, mouseFieldY, InteractionTool::Vortex, true);
			}
		}

		// C1（GPU 烟雾）：host 版 AdvectSmoke 已移除——烟场驻显存，平流/扩散/松弛
		// 全部在设备端执行（mrSolver2D::AdvectSmokeGpu，见 Step()）。固体不存烟，
		// 半拉格朗日回溯在壁面截停，插值仅取流体侧可见邻点；另有可选扩散/松弛。
        void AdvanceBodiesOneStep(bool readCoupling = false)
        {
            const int i = bodySystem.selectedBody;
            if (!dragOverridingPhysics || i < 0 || i >= bodySystem.bodyCount) {
                bodySystem.IntegrateAll(flow, definition, solver, 1, readCoupling);
                return;
            }
            auto& body = bodySystem.bodies[i];
            const bool dynamic = body.fluidAffectsSolid;
            body.fluidAffectsSolid = false;
            body.angularVelocity = 0;
            try {
                bodySystem.IntegrateAll(flow, definition, solver, 1, readCoupling);
            } catch (...) {
                body.fluidAffectsSolid = dynamic;
                throw;
            }
            body.fluidAffectsSolid = dynamic;
        }
        void Step()
        {
            if (!initialized || !simulationError.empty()) return;
            try {
                ApplyMouseEffects();
                bodySystem.angularVelocityEnabled = angularVelocityEnabled;
                bodySystem.wallRestitution = wallRestitution;
                bodySystem.wallFriction = wallFriction;
                bodySystem.gravityCoefficient = gravityCoefficient;
                for (int step = 0; step < stepsPerFrame; ++step) {
                    AdvanceBodiesOneStep(step > 0);
                    RefreshDemoCaseBoundaries(flow, definition, iteration);
                    solver.UploadBoundaryMoments(0);
                    // Sample the same populations and pose as the upcoming pull.
                    bodySystem.ComputeLoads(flow, definition);
                    solver.mlIterateGpu();
                    ++iteration;
                    if (step + 1 == stepsPerFrame) solver.Download(0, ctrlHeld);
                    if (smokeEnabled)
                        solver.AdvectSmokeGpu(0,1,iteration,definition.inletUx,definition.inletUy,
                            smokeTemperature,smokeFade,kSmokeBackground[0],kSmokeBackground[1],kSmokeBackground[2]);
                }
                ClearInjectedForces();
                RebuildFieldImage();
                ++frame;
            } catch(const std::exception& error) {
                simulationError=error.what();paused=true;
            }
        }

		void ToggleFieldView()
		{
            int views = smokeEnabled ? 3 : 2;
            SelectFieldView(static_cast<DemoFieldView>((static_cast<int>(fieldView)+1)%views));
		}

	};
}

#endif // !SIMULATION2DH_
