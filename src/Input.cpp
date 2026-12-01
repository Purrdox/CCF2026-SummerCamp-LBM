// 阶段 4 扩展（文件拆分）：Win32 消息处理实现（Input::WindowProcedure）。
// 内容从原 testMrLBM2D.cpp 逐字搬移；共享声明见 AppTypes.h。

#include "Input.h"
#include "Simulation.h"   // gSim 完整类型（鼠标/键盘状态读写）
#include "Renderer.h"     // gRenderer（InitOpenGL / RebuildLegendTexture / Render / ShutdownOpenGL）

#include <mmsystem.h>     // timeBeginPeriod/timeEndPeriod（A3 高分辨率定时器）
#pragma comment(lib, "winmm.lib")

namespace ml2d
{
	LRESULT CALLBACK Input::WindowProcedure(
		HWND window,
		UINT message,
		WPARAM wParam,
		LPARAM lParam)
	{
		switch (message)
		{
		case WM_CREATE:
			// 性能优化（A3）：提高系统定时器分辨率到 1ms，使 4ms 的 WM_TIMER
			// 真正按 4ms 触发（默认 ~15.6ms 会吞掉高帧率），退出时 WM_DESTROY 还原。
			timeBeginPeriod(1);
			gSim.Init(gStartupCase);
			if (!gRenderer.InitOpenGL(window))
			{
				MessageBoxW(
					window,
					L"图形界面初始化失败。",
					L"二维流体与烟雾",
					MB_ICONERROR);
				return -1;
			}
			// §4.3 启动加载分发（须在 InitOpenGL 之后：重建路径需要 GL 上下文）
			ApplyLoadedStartupParams(window);
			UpdateWindowTitle(window);
			SetTimer(window, 1, kTimerMilliseconds, NULL);
			return 0;

		case WM_TIMER:
			gSim.bodySystem.UpdateTargetFromKeys(
				gSim.definition,
				gSim.moveLeft, gSim.moveRight, gSim.moveUp, gSim.moveDown);
			// 追踪/打印（反馈）：Alt 按住记录物体运动 / 松开写 JSON
			PollAltTracking();
			// 需求（右键瞬移拖动）：拖动期间强制暂停所有模拟推进（"不进行物理
			// 交互"），物体位置由 WM_MOUSEMOVE 直接瞬移 + 重分类维护
			if (!gSim.paused && !gSim.rightDragTeleport)
			{
				AdvanceOneUiFrame();
				UpdateWindowTitle(window);
			}
			InvalidateRect(window, NULL, FALSE);
			return 0;

		// §1.3 / §3.1 鼠标输入系统：命中拾取 + 拖动（SetCapture 防拖出客户区卡死）
		case WM_LBUTTONDOWN:
		{
			// §5.1-5 消息转发：先喂给 ImGui，再按 WantCaptureMouse 分支
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			const UiLayout layout = CurrentLayout(window);
			const int mouseX = GET_X_LPARAM(lParam);
			const int mouseY = GET_Y_LPARAM(lParam);
			gSim.mouseScreenX = mouseX;
			gSim.mouseScreenY = mouseY;
			gSim.lButtonDown = true;
			ScreenToFieldPoint(mouseX, mouseY, layout, gSim.mouseFieldX, gSim.mouseFieldY);

			// §5.4 面板豁免：ImGui 捕获 + panel 矩形双保险
			if (IsOverUiPanel(mouseX, mouseY, layout) || UiWantsCaptureMouse())
			{
				gSim.dragging = false;
				return 0;
			}

			// 功能 5：Ctrl + 左键 = 选中格点（调试信息覆盖显示），
			// 不进入物体拖动 / 力源工具（ApplyMouseEffects 亦有 ctrlHeld 门控）
			if (gSim.ctrlHeld)
			{
				gSim.debugCellX = std::max(0, std::min(
					gSim.definition.nx - 1,
					(int)floorf(gSim.mouseFieldX + 0.5f)));
				gSim.debugCellY = std::max(0, std::min(
					gSim.definition.ny - 1,
					(int)floorf(gSim.mouseFieldY + 0.5f)));
				gSim.dragging = false;
				return 0;
			}

			// §3.2 命中拾取：从后往前遍历，后添加者优先
			const int hit = gSim.bodySystem.PickBody(
				gSim.mouseFieldX, gSim.mouseFieldY);
			if (hit >= 0)
			{
				gSim.bodySystem.SelectBody(hit);
				gSim.dragging = true;
				// 反馈：按住拖动期间临时强制关闭物理模拟，使物体能被正常拖动
				gSim.dragOverridingPhysics = true;
				gSim.grabOffsetX =
					gSim.bodySystem.bodies[hit].x - gSim.mouseFieldX;
				gSim.grabOffsetY =
					gSim.bodySystem.bodies[hit].y - gSim.mouseFieldY;
				SetCapture(window);   // §3.1-补足 1：拖出客户区仍能收到 WM_MOUSEMOVE
			}
			else
			{
				gSim.dragging = false;
				gSim.dragOverridingPhysics = false;
			}
			return 0;
		}

		case WM_MOUSEMOVE:
		{
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			const UiLayout layout = CurrentLayout(window);
			const int mouseX = GET_X_LPARAM(lParam);
			const int mouseY = GET_Y_LPARAM(lParam);
			gSim.mouseScreenX = mouseX;
			gSim.mouseScreenY = mouseY;
			ScreenToFieldPoint(mouseX, mouseY, layout, gSim.mouseFieldX, gSim.mouseFieldY);

			// §3.1 进行中的拖动：每帧更新目标。需求（拖动边界修复）：
			// 边界钳制不再用外接半径 margin（对细长矩形外接圆过大 → 无形墙，
			// 拖不到边界），改为形状感知——方形/长方形按 4 角点穿透钳制，
			// 与 ClampToDomain 边界判定一致；圆形保持原外接半径 + 2。
			if (gSim.dragging &&
				gSim.bodySystem.selectedBody >= 0 &&
				gSim.bodySystem.selectedBody < gSim.bodySystem.bodyCount &&
				!UiWantsCaptureMouse())
			{
				const RigidBody& body =
					gSim.bodySystem.bodies[gSim.bodySystem.selectedBody];
				float tx = gSim.mouseFieldX + gSim.grabOffsetX;
				float ty = gSim.mouseFieldY + gSim.grabOffsetY;
				RigidBodySystem::ClampDragCenter(
					body, gSim.bodySystem.shape, tx, ty,
					gSim.definition.nx, gSim.definition.ny);
				gSim.bodySystem.bodies[gSim.bodySystem.selectedBody].tx = tx;
				gSim.bodySystem.bodies[gSim.bodySystem.selectedBody].ty = ty;
			}
			// 反馈 2：Ctrl+右键拖选矩形——随鼠标更新终点格点
			if (gSim.rectSelectActive)
			{
				gSim.rectSelectEndX = std::max(0, std::min(
					gSim.definition.nx - 1,
					(int)floorf(gSim.mouseFieldX + 0.5f)));
				gSim.rectSelectEndY = std::max(0, std::min(
					gSim.definition.ny - 1,
					(int)floorf(gSim.mouseFieldY + 0.5f)));
			}
			// 需求（右键瞬移拖动）：目标位置实时计算 + 合法性校验。
			// 合法 → 立即瞬移（写位置 + 重分类固体格点，无物理积分）；
			// 非法 → 物体停在上一合法位置，仅更新目标供提示框显示（红色）。
			// 需求（拖动边界修复）：边界钳制改用形状感知（方形/长方形角点
			// 穿透，与 ClampToDomain 一致）；物体-物体重叠校验改为格点级
			// 精确判定（PlacementOverlapsOthers），不再用外接圆近似。
			if (gSim.rightDragTeleport &&
				gSim.rightDragIndex >= 0 &&
				gSim.rightDragIndex < gSim.bodySystem.bodyCount &&
				!UiWantsCaptureMouse())
			{
				RigidBody& body = gSim.bodySystem.bodies[gSim.rightDragIndex];
				float tx = gSim.mouseFieldX + gSim.grabOffsetX;
				float ty = gSim.mouseFieldY + gSim.grabOffsetY;
				RigidBodySystem::ClampDragCenter(
					body, gSim.bodySystem.shape, tx, ty,
					gSim.definition.nx, gSim.definition.ny);
				// 与其它物体重叠校验（形状精确，排除自身）
				const bool valid =
					!RigidBodySystem::PlacementOverlapsOthers(
						gSim.bodySystem.bodies.data(),
						gSim.bodySystem.bodyCount,
						gSim.bodySystem.shape,
						gSim.rightDragIndex,
						tx, ty,
						gSim.definition.nx, gSim.definition.ny);
				gSim.rightDragTargetX = tx;
				gSim.rightDragTargetY = ty;
				gSim.rightDragIllegal = !valid;
				if (valid)
				{
					// 直接瞬移 + 同步目标点/清零运动量，并立即重分类固体格点
					const float oldX = body.x, oldY = body.y;
                    const bool changed = oldX != tx || oldY != ty || body.vx != 0 ||
                        body.vy != 0 || body.angularVelocity != 0;
                    body.x = tx;
					body.y = ty;
					body.tx = tx;
					body.ty = ty;
					body.vx = 0.0f;
					body.vy = 0.0f;
					body.angularVelocity = 0.0f;
					if (changed) gSim.RefreshEditedBodies(gSim.rightDragIndex, oldX, oldY);
				}
			}
			return 0;
		}

		case WM_LBUTTONUP:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			gSim.lButtonDown = false;
			gSim.dragging = false;
			gSim.dragOverridingPhysics = false;   // 松手恢复物理模拟
			ReleaseCapture();   // §3.1-补足 1：物体保持当前位置，高亮保留
			return 0;

		// §1.3 功能 4/5 预留消息：本期仅转发 ImGui
		case WM_RBUTTONDOWN:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			gSim.rButtonDown = true;
			{
				const UiLayout layout = CurrentLayout(window);
				const int mouseX = GET_X_LPARAM(lParam);
				const int mouseY = GET_Y_LPARAM(lParam);
				gSim.mouseScreenX = mouseX;
				gSim.mouseScreenY = mouseY;
				ScreenToFieldPoint(mouseX, mouseY, layout, gSim.mouseFieldX, gSim.mouseFieldY);
				const bool overPanel = IsOverUiPanel(mouseX, mouseY, layout);
				// 反馈 2：Ctrl + 右键 = 开始拖选矩形区域（松键导出 JSON 调试转储）
				if (gSim.ctrlHeld && !overPanel && !UiWantsCaptureMouse())
				{
					gSim.rectSelectActive = true;
					gSim.rectSelectStartX = std::max(0, std::min(
						gSim.definition.nx - 1, (int)floorf(gSim.mouseFieldX + 0.5f)));
					gSim.rectSelectStartY = std::max(0, std::min(
						gSim.definition.ny - 1, (int)floorf(gSim.mouseFieldY + 0.5f)));
					gSim.rectSelectEndX = gSim.rectSelectStartX;
					gSim.rectSelectEndY = gSim.rectSelectStartY;
					SetCapture(window);
				}
				else if (!overPanel && !UiWantsCaptureMouse())
				{
					// 需求（右键瞬移拖动）：命中物体 → 进入瞬移模式。
					// 与左键拖动（运动学限速跟随）不同：右键按住期间强制暂停
					// 模拟推进，物体直接瞬移到合法目标位置（不经过积分），
					// 目标处绘制合法/非法提示框（Renderer::DrawBodies 末尾）。
					const int hit = gSim.bodySystem.PickBody(
						gSim.mouseFieldX, gSim.mouseFieldY);
					if (hit >= 0)
					{
						gSim.bodySystem.SelectBody(hit);
						gSim.dragging = true;
						gSim.rightDragTeleport = true;
						gSim.rightDragIndex = hit;
						gSim.rightDragIllegal = false;
						gSim.grabOffsetX =
							gSim.bodySystem.bodies[hit].x - gSim.mouseFieldX;
						gSim.grabOffsetY =
							gSim.bodySystem.bodies[hit].y - gSim.mouseFieldY;
						gSim.rightDragTargetX = gSim.bodySystem.bodies[hit].x;
						gSim.rightDragTargetY = gSim.bodySystem.bodies[hit].y;
						SetCapture(window);
					}
				}
			}
			return 0;

		case WM_RBUTTONUP:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			gSim.rButtonDown = false;
			if (gSim.rectSelectActive)
			{
				// 反馈 2：松键 → 导出区域内全部信息 + 全局信息到同目录 JSON
				ExportRegionJson(gSim.rectSelectStartX, gSim.rectSelectStartY,
					gSim.rectSelectEndX, gSim.rectSelectEndY);
				gSim.rectSelectActive = false;
				gSim.rectSelectStartX = gSim.rectSelectStartY = -1;
				gSim.rectSelectEndX = gSim.rectSelectEndY = -1;
				ReleaseCapture();
			}
			else if (gSim.rightDragTeleport)
			{
				// 需求（右键瞬移拖动）：松键结束瞬移，恢复模拟推进
				gSim.rightDragTeleport = false;
				gSim.rightDragIllegal = false;
				gSim.rightDragIndex = -1;
				gSim.dragging = false;
				ReleaseCapture();
			}
			return 0;

		case WM_MBUTTONDOWN:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			gSim.mButtonDown = true;
			return 0;

		case WM_MBUTTONUP:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			gSim.mButtonDown = false;
			return 0;

		case WM_MOUSEWHEEL:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			return 0;

		case WM_KEYDOWN:
		{
			// §5.1-5 消息转发：先喂给 ImGui
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			// §5.4 快捷键让位：ImGui 捕获键盘（数值输入框等）时跳过全部应用快捷键
			if (UiWantsCaptureKeyboard())
			{
				return 0;
			}
			const bool wasDown = (lParam & (1LL << 30)) != 0;
			const bool repeatableCommand =
				wParam == 'S' ||
				wParam == VK_OEM_PLUS ||
				wParam == VK_ADD ||
				wParam == VK_OEM_MINUS ||
				wParam == VK_SUBTRACT;
			if (wParam == VK_LEFT ||
				wParam == VK_RIGHT ||
				wParam == VK_UP ||
				wParam == VK_DOWN)
			{
				gSim.SetMoveKey(wParam, true);
				return 0;
			}
			if (wasDown && !repeatableCommand)
			{
				return 0;
			}
			if (wParam == VK_ESCAPE)
			{
				DestroyWindow(window);
			}
			else if (wParam == '1')
			{
				ResetSimulation(window, DemoCaseId::KarmanVortex);
				gSim.activePreset = DefaultPresetIndexForCase(DemoCaseId::KarmanVortex);
			}
			else if (wParam == '2')
			{
				ResetSimulation(window, DemoCaseId::JetFlow);
				gSim.activePreset = DefaultPresetIndexForCase(DemoCaseId::JetFlow);
			}
			else if (wParam == '3')
			{
				ResetSimulation(window, DemoCaseId::FsiFall);
				gSim.activePreset = DefaultPresetIndexForCase(DemoCaseId::FsiFall);
			}
			else if (wParam == 'V')
			{
				gSim.ToggleFieldView();
				gRenderer.RebuildLegendTexture();   // §5.5 色条内容随视图切换
				UpdateWindowTitle(window);
				InvalidateRect(window, NULL, FALSE);
			}
			else if (wParam == VK_SPACE && gSim.simulationError.empty())
			{
				gSim.paused = !gSim.paused;
				UpdateWindowTitle(window);
			}
			else if (wParam == 'S' && gSim.paused && gSim.simulationError.empty())
			{
				AdvanceOneUiFrame();
				UpdateWindowTitle(window);
				InvalidateRect(window, NULL, FALSE);
			}
			else if (wParam == 'R')
			{
				// 请求 2：短按 R = Restart（按当前设置重建），长按 R = Reset（恢复默认）。
				// 按下仅记录起始时刻，不做任何动作；松开（WM_KEYUP）按按住时长分发。
				gSim.rPressStartTick = GetTickCount64();
			}
			else if (wParam == VK_TAB)
			{
				// §2.5 Tab 循环切换选中物体（按住不重复循环：被 wasDown 检查拦截）
				gSim.bodySystem.CycleSelection();
			}
			else if (wParam == VK_CONTROL)
			{
				// 功能 5：按住 Ctrl = 调试/放大模式（WM_KEYUP 松开即退出）
				gSim.ctrlHeld = true;
			}
			else if (wParam == VK_OEM_PLUS ||
				wParam == VK_ADD)
			{
				gSim.stepsPerFrame =
					std::min(
						kMaximumStepsPerFrame,
						gSim.stepsPerFrame + 1);
				UpdateWindowTitle(window);
			}
			else if (wParam == VK_OEM_MINUS || wParam == VK_SUBTRACT)
			{
				gSim.stepsPerFrame =
					std::max(
						kMinimumStepsPerFrame,
						gSim.stepsPerFrame - 1);
				UpdateWindowTitle(window);
			}
			return 0;
		}

		case WM_KEYUP:
			ImGui_ImplWin32_WndProcHandler(window, message, wParam, lParam);
			if (!UiWantsCaptureKeyboard())
			{
				if (wParam == VK_LEFT ||
					wParam == VK_RIGHT ||
					wParam == VK_UP ||
					wParam == VK_DOWN)
				{
					gSim.SetMoveKey(wParam, false);
				}
				else if (wParam == VK_CONTROL)
				{
					// 功能 5：松开 Ctrl → 放大镜与调试信息消失
					gSim.ctrlHeld = false;
					gSim.debugCellX = gSim.debugCellY = -1;
				}
				else if (wParam == 'R')
				{
					// 请求 2：R 键短按 restart / 长按 reset（按住时长 ≥ kRLongPressMilliseconds）。
					// 长按 → ResetSimulation（恢复默认）；短按 → RestartWithCurrentSettings（按当前设置重建）。
					const ULONGLONG now = GetTickCount64();
					const bool longPress =
						gSim.rPressStartTick != 0 &&
						now - gSim.rPressStartTick >=
							(ULONGLONG)kRLongPressMilliseconds;
					gSim.rPressStartTick = 0;
					if (longPress)
					{
						ResetSimulation(window, gSim.caseId);
					}
					else
					{
						RestartWithCurrentSettings(window);
					}
					UpdateWindowTitle(window);
					InvalidateRect(window, NULL, FALSE);
				}
			}
			return 0;

		case WM_KILLFOCUS:
			gSim.ClearMoveKeys();
			gSim.dragging = false;
			gSim.dragOverridingPhysics = false;   // 失焦时退出拖动覆盖，恢复物理
			gSim.rightDragTeleport = false;   // 需求（右键瞬移）：失焦退出瞬移
			gSim.rightDragIllegal = false;
			gSim.rightDragIndex = -1;
			gSim.ctrlHeld = false;   // 功能 5：失焦时退出调试模式
			gSim.rPressStartTick = 0;   // 请求 2：失焦时丢弃 R 键计时，避免残留长按误触发
			ReleaseCapture();   // §3.1：防止鼠标松在客户区外的残留拖动状态
			return 0;

		case WM_GETMINMAXINFO:
		{
			MINMAXINFO* information = (MINMAXINFO*)lParam;
			information->ptMinTrackSize.x = 820;
			information->ptMinTrackSize.y = 650;
			return 0;
		}

		case WM_ERASEBKGND:
			return 1;

		case WM_PAINT:
		{
			PAINTSTRUCT paint;
			BeginPaint(window, &paint);
			gRenderer.Render(window);
			EndPaint(window, &paint);
			return 0;
		}

		case WM_SIZE:
			InvalidateRect(window, NULL, FALSE);
			return 0;

		case WM_DESTROY:
			KillTimer(window, 1);
			timeEndPeriod(1);
			gSim.Release();
			gRenderer.ShutdownOpenGL(window);
			PostQuitMessage(0);
			return 0;
		}

		return DefWindowProc(window, message, wParam, lParam);
	}
}
