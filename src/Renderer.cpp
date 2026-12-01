// 阶段 4 扩展（文件拆分）：渲染实现 = 颜色助手 + GL 几何助手 + Renderer::* 全部方法
// + gRenderer 定义。内容从原 testMrLBM2D.cpp 逐字搬移；共享声明见 AppTypes.h。

#include "../common/BodyColors.h"
#include "Renderer.h"
#include "Simulation.h"   // gSim 完整类型（绘制数据源 / 状态）
#include "UiPanel.h"      // Renderer::Render 调用 UiPanel::BuildAppUi

namespace ml2d
{
	void MapVorticityColor(float normalized, float& r, float& g, float& b)
	{
		const float centerR = 0.93f;
		const float centerG = 0.94f;
		const float centerB = 0.91f;
		const float amount = std::min(1.0f, fabsf(normalized));
		if (normalized < 0.0f)
		{
			r = centerR + amount * (0.12f - centerR);
			g = centerG + amount * (0.35f - centerG);
			b = centerB + amount * (0.72f - centerB);
		}
		else
		{
			r = centerR + amount * (0.78f - centerR);
			g = centerG + amount * (0.16f - centerG);
			b = centerB + amount * (0.18f - centerB);
		}
	}

	// 功能 4：HSV → RGB（h∈[0,1)，s/v∈[0,1]）
	void HsvToRgb(float h, float s, float v, float& r, float& g, float& b)
	{
		const int sector = (int)floorf(h * 6.0f) % 6;
		const float f = h * 6.0f - floorf(h * 6.0f);
		const float p = v * (1.0f - s);
		const float q = v * (1.0f - s * f);
		const float t = v * (1.0f - s * (1.0f - f));
		switch (sector)
		{
		case 0: r = v; g = t; b = p; break;
		case 1: r = q; g = v; b = p; break;
		case 2: r = p; g = v; b = t; break;
		case 3: r = p; g = q; b = v; break;
		case 4: r = t; g = p; b = v; break;
		default: r = v; g = p; b = q; break;
		}
	}

	Renderer gRenderer;

	void Renderer::CreateFieldTexture()
	{
		if (fieldTexture == 0)
		{
			glGenTextures(1, &fieldTexture);
		}

		glBindTexture(GL_TEXTURE_2D, fieldTexture);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
		glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
		glTexImage2D(
			GL_TEXTURE_2D,
			0,
			GL_RGB,
			gSim.definition.nx,
			gSim.definition.ny,
			0,
			GL_RGB,
			GL_UNSIGNED_BYTE,
			gSim.pixels.data());
		gSim.fieldTextureDirty = false;
	}

	// §5.5 色条纹理重建：内容随 fieldView 变化（Velocity→MAGMA / Vorticity→MapVorticityColor）
	void Renderer::RebuildLegendTexture()
	{
		if (legendTexture == 0)
		{
			glGenTextures(1, &legendTexture);
		}

		std::vector<unsigned char> pixels(256 * 3);
		ColorRamp colorRamp;
		for (int i = 0; i < 256; i++)
		{
			float r = 0.0f;
			float g = 0.0f;
			float b = 0.0f;
			if (gSim.fieldView == DemoFieldView::VelocityMagnitude)
			{
				const float normalized = (float)i / 255.0f;
				vec3 color(0.0f, 0.0f, 0.0f);
				colorRamp.set_GLcolor(normalized, COLOR__MAGMA, color, false);
				r = color.x;
				g = color.y;
				b = color.z;
			}
			else
			{
				const float normalized = -1.0f + 2.0f * (float)i / 255.0f;
				MapVorticityColor(normalized, r, g, b);
			}
			pixels[i * 3 + 0] = (unsigned char)(ClampFloat(r, 0.0f, 1.0f) * 255.0f);
			pixels[i * 3 + 1] = (unsigned char)(ClampFloat(g, 0.0f, 1.0f) * 255.0f);
			pixels[i * 3 + 2] = (unsigned char)(ClampFloat(b, 0.0f, 1.0f) * 255.0f);
		}

		glBindTexture(GL_TEXTURE_2D, legendTexture);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
		glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
		glTexImage2D(
			GL_TEXTURE_2D,
			0,
			GL_RGB,
			256,
			1,
			0,
			GL_RGB,
			GL_UNSIGNED_BYTE,
			pixels.data());
	}

	bool Renderer::InitOpenGL(HWND window)
	{
		deviceContext = GetDC(window);
		PIXELFORMATDESCRIPTOR format = {};
		format.nSize = sizeof(format);
		format.nVersion = 1;
		format.dwFlags =
			PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
		format.iPixelType = PFD_TYPE_RGBA;
		format.cColorBits = 24;
		format.iLayerType = PFD_MAIN_PLANE;

		const int pixelFormat =
			ChoosePixelFormat(deviceContext, &format);
		if (pixelFormat == 0 ||
			!SetPixelFormat(deviceContext, pixelFormat, &format))
		{
			return false;
		}

		openGlContext = wglCreateContext(deviceContext);
		if (openGlContext == NULL ||
			!wglMakeCurrent(deviceContext, openGlContext))
		{
			return false;
		}

		glDisable(GL_DEPTH_TEST);
		glDisable(GL_CULL_FACE);
		CreateFieldTexture();
		RebuildLegendTexture();

		// §5.1 集成：ImGui 上下文 + Win32/OpenGL2 后端
		//（禁用 imgui.ini，布局由代码固定，避免写工作目录）
		IMGUI_CHECKVERSION();
		ImGui::CreateContext();
		ImGuiIO& io = ImGui::GetIO();
		io.IniFilename = NULL;
		if (!UiPanel::InitializeAppearance()) {
			MessageBoxW(window, L"无法加载中文字体。请检查系统中的微软雅黑、黑体或宋体。", L"字体加载失败", MB_ICONERROR);
			return false;
		}
		ImGui_ImplWin32_Init(window);
		ImGui_ImplOpenGL2_Init();

		// 性能优化（A3）：关闭垂直同步——SwapBuffers 不再被钉在显示器刷新率，
		// 帧率上限由 WM_TIMER（4ms）决定，FPS 随真实计算时间走。
		// wglSwapIntervalEXT 为 WGL 扩展，经 wglGetProcAddress 动态获取，失败则忽略。
		typedef BOOL(WINAPI* PFN_WGL_SWAP_INTERVAL_EXT)(int);
		const PFN_WGL_SWAP_INTERVAL_EXT wglSwapIntervalEXT =
			(PFN_WGL_SWAP_INTERVAL_EXT)wglGetProcAddress("wglSwapIntervalEXT");
		if (wglSwapIntervalEXT != NULL)
		{
			wglSwapIntervalEXT(0);
		}

		return true;
	}

	void Renderer::ShutdownOpenGL(HWND window)
	{
		// §5.1 反初始化：顺序与 Init 相反
		ImGui_ImplOpenGL2_Shutdown();
		ImGui_ImplWin32_Shutdown();
		ImGui::DestroyContext();

		if (fieldTexture != 0)
		{
			glDeleteTextures(1, &fieldTexture);
			fieldTexture = 0;
		}
		if (legendTexture != 0)
		{
			glDeleteTextures(1, &legendTexture);
			legendTexture = 0;
		}
		if (openGlContext != NULL)
		{
			wglMakeCurrent(NULL, NULL);
			wglDeleteContext(openGlContext);
			openGlContext = NULL;
		}
		if (deviceContext != NULL)
		{
			ReleaseDC(window, deviceContext);
			deviceContext = NULL;
		}
	}

	void BeginScreenCoordinates(int width, int height)
	{
		glMatrixMode(GL_PROJECTION);
		glLoadIdentity();
		glOrtho(0.0, width, height, 0.0, -1.0, 1.0);
		glMatrixMode(GL_MODELVIEW);
		glLoadIdentity();
	}

	void DrawSolidRect(const RectF& rect, float r, float g, float b, float a)
	{
		glColor4f(r, g, b, a);
		glBegin(GL_QUADS);
		glVertex2f(rect.left, rect.top);
		glVertex2f(rect.right, rect.top);
		glVertex2f(rect.right, rect.bottom);
		glVertex2f(rect.left, rect.bottom);
		glEnd();
	}

	void DrawLine(
		float x0,
		float y0,
		float x1,
		float y1,
		float r,
		float g,
		float b)
	{
		glColor3f(r, g, b);
		glBegin(GL_LINES);
		glVertex2f(x0, y0);
		glVertex2f(x1, y1);
		glEnd();
	}

	void Renderer::DrawText(float x, float y, const std::string& text)
    {
        if (text.empty()) return;
        GLfloat color[4]; glGetFloatv(GL_CURRENT_COLOR, color);
        ImGui::GetBackgroundDrawList()->AddText(ImVec2(x,y),
            ImGui::ColorConvertFloat4ToU32(ImVec4(color[0],color[1],color[2],color[3])),text.c_str());
    }

	UiLayout ComputeLayout(int width, int height)
	{
		const float margin = 22.0f;
		const float gap = 22.0f;
		// 请求 3：面板宽度随 UI 尺寸模式缩放（给放大的文字/按钮留空间）
		const float panelWidth = (float)std::min(
			(int)(kPanelWidth * gSim.UiScale()), std::max(320, width / 2));
		UiLayout layout;
		layout.panel.left = (float)width - panelWidth;
		layout.panel.top = 0.0f;
		layout.panel.right = (float)width;
		layout.panel.bottom = (float)height;

		const float areaLeft = margin;
		const float areaTop = margin;
		const float areaRight = layout.panel.left - gap;
		const float areaBottom = (float)height - margin;
		const float availableWidth = std::max(1.0f, areaRight - areaLeft);
		const float availableHeight = std::max(1.0f, areaBottom - areaTop);
		const float fieldAspect =
			(float)gSim.definition.nx / (float)gSim.definition.ny;

		float fieldWidth = availableHeight * fieldAspect;
		float fieldHeight = availableHeight;
		if (fieldWidth > availableWidth)
		{
			fieldWidth = availableWidth;
			fieldHeight = fieldWidth / fieldAspect;
		}

		const float centerX = 0.5f * (areaLeft + areaRight);
		const float centerY = 0.5f * (areaTop + areaBottom);
		layout.field.left = centerX - 0.5f * fieldWidth;
		layout.field.right = centerX + 0.5f * fieldWidth;
		layout.field.top = centerY - 0.5f * fieldHeight;
		layout.field.bottom = centerY + 0.5f * fieldHeight;
		return layout;
	}

	void Renderer::DrawField(const RectF& field)
	{
		glEnable(GL_TEXTURE_2D);
		glBindTexture(GL_TEXTURE_2D, fieldTexture);
		if (gSim.fieldTextureDirty) {
			glTexSubImage2D(
				GL_TEXTURE_2D,
				0,
				0,
				0,
				gSim.definition.nx,
				gSim.definition.ny,
				GL_RGB,
				GL_UNSIGNED_BYTE,
				gSim.pixels.data());
			gSim.fieldTextureDirty = false;
		}

		glColor3f(1.0f, 1.0f, 1.0f);
		glBegin(GL_QUADS);
		glTexCoord2f(0.0f, 1.0f);
		glVertex2f(field.left, field.top);
		glTexCoord2f(1.0f, 1.0f);
		glVertex2f(field.right, field.top);
		glTexCoord2f(1.0f, 0.0f);
		glVertex2f(field.right, field.bottom);
		glTexCoord2f(0.0f, 0.0f);
		glVertex2f(field.left, field.bottom);
		glEnd();
		glDisable(GL_TEXTURE_2D);

		glColor3f(0.35f, 0.39f, 0.43f);
		glBegin(GL_LINE_LOOP);
		glVertex2f(field.left, field.top);
		glVertex2f(field.right, field.top);
		glVertex2f(field.right, field.bottom);
		glVertex2f(field.left, field.bottom);
		glEnd();
	}

	// 需求（右键瞬移拖动）：目标位置轮廓预览框。尺寸用解析半宽（非格点枚举
	// 包络，预览精度足够），坐标换算与 DrawBodies 一致（格点 → 屏幕）。
	void DrawBodyOutlineAt(
		float x,
		float y,
		const RigidBody& body,
		ObstacleShape shape,
		float scaleX,
		float scaleY)
	{
		glBegin(GL_LINE_LOOP);
		if (shape == ObstacleShape::Circle)
		{
			const float radius = body.radius * scaleX;
			for (int j = 0; j < 48; j++)
			{
				const float angle =
					6.28318530717958647692f * (float)j / 48.0f;
				glVertex2f(
					x + cosf(angle) * radius,
					y + sinf(angle) * radius);
			}
		}
		else
		{
			const bool isRect = (shape == ObstacleShape::Rectangle);
			const float halfW =
				(isRect ? body.width : 2.0f * body.radius) * 0.5f;
			const float halfH =
				(isRect ? body.height : 2.0f * body.radius) * 0.5f;
			const float cosA = cosf(body.angle);
			const float sinA = sinf(body.angle);
			const float dx1 = halfW * cosA - halfH * sinA;
			const float dy1 = halfW * sinA + halfH * cosA;
			const float dx2 = -halfW * cosA - halfH * sinA;
			const float dy2 = -halfW * sinA + halfH * cosA;
			const float dx3 = -halfW * cosA + halfH * sinA;
			const float dy3 = -halfW * sinA - halfH * cosA;
			const float dx4 = halfW * cosA + halfH * sinA;
			const float dy4 = halfW * sinA - halfH * cosA;
			glVertex2f(x + dx1 * scaleX, y - dy1 * scaleY);
			glVertex2f(x + dx2 * scaleX, y - dy2 * scaleY);
			glVertex2f(x + dx3 * scaleX, y - dy3 * scaleY);
			glVertex2f(x + dx4 * scaleX, y - dy4 * scaleY);
		}
		glEnd();
	}

	void Renderer::DrawBodies(const RectF& field)
	{
		if (gSim.bodySystem.bodyCount == 0)
		{
			return;
		}

		const float scaleX =
			field.Width() / (float)(gSim.definition.nx - 1);
		const float scaleY =
			field.Height() / (float)(gSim.definition.ny - 1);

		for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
		{
			const RigidBody& body = gSim.bodySystem.bodies[i];
			const float x = field.left + body.x * scaleX;
			const float y = field.bottom - body.y * scaleY;
			const float radius = body.radius * scaleX;

			if (body.selected)
			{
				glColor3f(BodyColors::selectedR, BodyColors::selectedG, BodyColors::selectedB);
			}
			else
			{
				glColor3ub(21, 46, 57);
			}

			glBegin(GL_LINE_LOOP);
			switch (gSim.bodySystem.shape)
			{
			case ObstacleShape::Circle:
				for (int j = 0; j < 48; j++)
				{
					const float angle =
						6.28318530717958647692f * (float)j / 48.0f;
					glVertex2f(
						x + cosf(angle) * radius,
						y + sinf(angle) * radius);
				}
				// FSI（v2）：旋转标记线（质心→边缘，按姿态角 angle 旋转）。
				// 注意屏幕 y 向下：GL 角点 (cos, sin) 在网格坐标偏移为 (cos, -sin)，
				// 取 -angle 才与格点占用（逆时针 +angle）方向一致（反馈 3）
				{
					const float a = -body.angle;
					glVertex2f(x, y);
					glVertex2f(x + cosf(a) * radius, y + sinf(a) * radius);
					glVertex2f(x, y);
				}
				break;
			case ObstacleShape::Box:
			case ObstacleShape::Rectangle:
			{
				// 需求 5 排查（根因）：提示框与固体区域偏差不是"格点对齐 +0.5"
				// 能修好的——两处系统性错误：
				// ① 顶点偏移用的是格点单位（halfW/halfH），却直接加到屏幕像素
				//    坐标上，未乘 scaleX/scaleY。scaleX ≈ 6~10 px/格 时提示框
				//    比实际固体缩小到几像素（Circle 分支有 radius·scaleX，唯独
				//    方形/矩形分支漏乘）。这是"差距较大"的真正来源。
				// ② 固体占用是离散格点（IsObstacleCell 按格点坐标值判定，格点
				//    实际占 [x,x+1)），"判定半宽 + 0.5"只在质心为半整数时近似。
				//    改为逐格点枚举 IsObstacleCell，求实际固体格点 4 角在质心
				//    局部坐标下的精确包络（halfW/halfH），再用 scale 投影屏幕。
				const bool isRect =
					gSim.bodySystem.shape == ObstacleShape::Rectangle;
				const float ang = body.angle;
				const float cosA = cosf(ang);
				const float sinA = sinf(ang);
				const float rc = RigidBodySystem::Circumradius(
					body, gSim.bodySystem.shape);
				// 质心周围 rc+1 格范围内枚举（覆盖旋转矩形在格点采样下的全部占用）
				const int x0 = (int)floorf(body.x - rc) - 1;
				const int x1 = (int)ceilf(body.x + rc) + 1;
				const int y0 = (int)floorf(body.y - rc) - 1;
				const int y1 = (int)ceilf(body.y + rc) + 1;
				float minRx = 1.0e30f, maxRx = -1.0e30f;
				float minRy = 1.0e30f, maxRy = -1.0e30f;
				bool anySolid = false;
				for (int gy = y0; gy <= y1; gy++)
				{
					for (int gx = x0; gx <= x1; gx++)
					{
						if (!IsObstacleCell(
							gSim.bodySystem.shape, gx, gy,
							body.x, body.y, body.radius,
							body.angle, body.width, body.height))
						{
							continue;
						}
						anySolid = true;
						// 该固体格点占屏幕 [gx, gx+1)×[gy, gy+1)，4 角都须被
						// 提示框覆盖 → 统计 4 角在质心局部坐标下的包络
						for (int oy = 0; oy <= 1; oy++)
						{
							for (int ox = 0; ox <= 1; ox++)
							{
								const float dxg = (float)(gx + ox) - body.x;
								const float dyg = (float)(gy + oy) - body.y;
								// 与 IsObstacleCell 同旋转约定（+angle 逆时针）
								const float rx = dxg * cosA + dyg * sinA;
								const float ry = -dxg * sinA + dyg * cosA;
								minRx = std::min(minRx, rx);
								maxRx = std::max(maxRx, rx);
								minRy = std::min(minRy, ry);
								maxRy = std::max(maxRy, ry);
							}
						}
					}
				}
				float halfW = 0.0f;
				float halfH = 0.0f;
				if (anySolid)
				{
					halfW = std::max(fabsf(minRx), fabsf(maxRx));
					halfH = std::max(fabsf(minRy), fabsf(maxRy));
				}
				else
				{
					// 兜底（无固体格点的极端小物体）：退回解析半宽
					halfW = (isRect ? body.width : 2.0f * body.radius) * 0.5f;
					halfH = (isRect ? body.height : 2.0f * body.radius) * 0.5f;
				}
				// 局部角点 (±halfW, ±halfH) → 格点偏移 (dx, dy) → 屏幕坐标：
				// 格点 x 向右（×scaleX）、格点 y 向上（屏幕 y 向下 → -×scaleY）
				const float dx1 = halfW * cosA - halfH * sinA;
				const float dy1 = halfW * sinA + halfH * cosA;
				const float dx2 = -halfW * cosA - halfH * sinA;
				const float dy2 = -halfW * sinA + halfH * cosA;
				const float dx3 = -halfW * cosA + halfH * sinA;
				const float dy3 = -halfW * sinA - halfH * cosA;
				const float dx4 = halfW * cosA + halfH * sinA;
				const float dy4 = halfW * sinA - halfH * cosA;
				glVertex2f(x + dx1 * scaleX, y - dy1 * scaleY);
				glVertex2f(x + dx2 * scaleX, y - dy2 * scaleY);
				glVertex2f(x + dx3 * scaleX, y - dy3 * scaleY);
				glVertex2f(x + dx4 * scaleX, y - dy4 * scaleY);
				break;
			}
			}
			glEnd();

			if (body.selected)
			{
				DrawLine(x - 5.0f, y, x + 5.0f, y, BodyColors::selectedR, BodyColors::selectedG, BodyColors::selectedB);
				DrawLine(x, y - 5.0f, x, y + 5.0f, BodyColors::selectedR, BodyColors::selectedG, BodyColors::selectedB);
			}
		}

		// 需求（右键瞬移拖动）：目标位置提示框——合法 = 半透明青绿线框，
		// 非法（与其它物体重叠）= 半透明红线框。物体已瞬移到位时与物体
		// 自身线框重合；受阻时物体停在上一合法位置、提示框在目标处变红。
		if (gSim.rightDragTeleport &&
			gSim.rightDragIndex >= 0 &&
			gSim.rightDragIndex < gSim.bodySystem.bodyCount)
		{
			const RigidBody& body =
				gSim.bodySystem.bodies[gSim.rightDragIndex];
			const float px =
				field.left + gSim.rightDragTargetX * scaleX;
			const float py =
				field.bottom - gSim.rightDragTargetY * scaleY;
			glEnable(GL_BLEND);
			glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
			glLineWidth(2.0f);
			if (gSim.rightDragIllegal)
			{
				glColor4f(0.95f, 0.30f, 0.30f, 0.90f);
			}
			else
			{
				glColor4f(0.25f, 0.92f, 0.45f, 0.90f);
			}
			DrawBodyOutlineAt(
				px, py, body, gSim.bodySystem.shape, scaleX, scaleY);
			glLineWidth(1.0f);
			glDisable(GL_BLEND);
		}
	}

	// §1.3 屏幕像素 → 格点坐标（float），与 DrawBodies 的换算互逆
	void ScreenToFieldPoint(
		int mx,
		int my,
		const UiLayout& layout,
		float& gx,
		float& gy)
	{
		gx = (mx - layout.field.left) / layout.field.Width() *
			((float)gSim.definition.nx - 1.0f);
		gy = (layout.field.bottom - my) / layout.field.Height() *
			((float)gSim.definition.ny - 1.0f);
	}

	// §5.4 面板豁免（双保险之一）：坐标落在右侧 UI 面板矩形内
	bool IsOverUiPanel(int mx, int my, const UiLayout& layout)
	{
		return mx >= layout.panel.left && mx <= layout.panel.right &&
			my >= layout.panel.top && my <= layout.panel.bottom;
	}

	// §3.1-补足 2 / §5.4：ImGui 捕获鼠标判定（面板豁免第一重保险，
	// 与 IsOverUiPanel 的 panel 矩形双保险配合）
	bool UiWantsCaptureMouse()
	{
		return ImGui::GetIO().WantCaptureMouse;
	}

	// §5.4：ImGui 捕获键盘判定（数值输入框等场景快捷键让位）
	bool UiWantsCaptureKeyboard()
	{
		return ImGui::GetIO().WantCaptureKeyboard;
	}

	// 鼠标消息内现算 layout（窗口可能已缩放，不能缓存旧 layout，§3.1-补足 3）
	UiLayout CurrentLayout(HWND window)
	{
		RECT client;
		GetClientRect(window, &client);
		return ComputeLayout(
			client.right - client.left,
			client.bottom - client.top);
	}

	// 功能 5：格点类型枚举 → 可读字符串（调试覆盖显示用）
	const char* FlagName(MLLATTICENODE_FLAG flag)
	{
		switch (flag)
		{
		case ML_INVALID: return "无效";
		case ML_EMPTY: return "空白";
		case ML_FLUID: return "流体";
		case ML_FLUID_REST: return "静止流体";
		case ML_WALL: return "壁面";
		case ML_WALL_LEFT: return "左壁";
		case ML_WALL_RIGHT: return "右壁";
		case ML_WALL_FOR: return "前壁";
		case ML_WALL_BACK: return "后壁";
		case ML_WALL_DOWN: return "下壁";
		case ML_WALL_UP: return "上壁";
		case ML_SOLID: return "固体";
		case ML_INLET: return "入口";
		case ML_INLET0: return "入口 0";
		case ML_INLET1: return "入口 1";
		case ML_INLET2: return "入口 2";
		case ML_OUTLET: return "出口";
		case ML_SMOKE: return "烟雾";
		case ML_WALL_CORNER: return "壁角";
		default: return "未知";
		}
	}

	// 功能 5：格点 (cx, cy) 的屏幕矩形（与 DrawBodies 的换算一致：
	// 格点 x 向右、格点 y 向上，屏幕 y 向下 → cell.top < cell.bottom）。
	// 注意：cx/cy 是格点下标（int），矩形覆盖 [cx, cx+1) × [cy, cy+1)。
	RectF CellScreenRect(const RectF& field, int cx, int cy)
	{
		const int nx = gSim.definition.nx;
		const int ny = gSim.definition.ny;
		const float scaleX = field.Width() / (float)(nx - 1);
		const float scaleY = field.Height() / (float)(ny - 1);
		RectF rect;
		rect.left = field.left + (float)cx * scaleX;
		rect.right = field.left + (float)(cx + 1) * scaleX;
		rect.bottom = field.bottom - (float)cy * scaleY;
		rect.top = field.bottom - (float)(cy + 1) * scaleY;
		return rect;
	}

	// 功能 5：Ctrl 模式下，以光标为中心把 field 纹理的 ±kMagnifierRadius
	// 格区域放大绘制到流场左下角（评估文档 §6.2-5A 局部放大镜）。
	// 只改 glTexCoord 子区域 + 固定大小 quad，不产生新数据。
	void Renderer::DrawMagnifier(const UiLayout& layout)
	{
		if (gSim.flow == NULL)
		{
			return;
		}
		// 鼠标在 UI 面板上时不画（面板下方格点坐标无意义，且避免遮挡控件）
		if (IsOverUiPanel(gSim.mouseScreenX, gSim.mouseScreenY, layout) ||
			UiWantsCaptureMouse())
		{
			return;
		}

		const RectF& field = layout.field;
		const int nx = gSim.definition.nx;
		const int ny = gSim.definition.ny;
		const float invNx = 1.0f / (float)(nx - 1);
		const float invNy = 1.0f / (float)(ny - 1);
		const float centerX = ClampFloat(gSim.mouseFieldX, 0.0f, (float)(nx - 1));
		const float centerY = ClampFloat(gSim.mouseFieldY, 0.0f, (float)(ny - 1));
		const float half = (float)kMagnifierRadius;

		// 纹理子区域（纹理 v=0 对应流场底部 / 格点 y=0，与 DrawField 同约定）
		const float u0 = ClampFloat((centerX - half) * invNx, 0.0f, 1.0f);
		const float u1 = ClampFloat((centerX + half) * invNx, 0.0f, 1.0f);
		const float v0 = ClampFloat((centerY - half) * invNy, 0.0f, 1.0f);
		const float v1 = ClampFloat((centerY + half) * invNy, 0.0f, 1.0f);
		if (u1 - u0 < 1.0e-6f || v1 - v0 < 1.0e-6f)
		{
			return;
		}

		// 区域在原流场中的屏幕尺寸 → 等比放大到不超过 kMagnifierMaxSize
		const float regionW = (u1 - u0) * field.Width();
		const float regionH = (v1 - v0) * field.Height();
		const float zoom = std::max(1.0f, std::min(
			kMagnifierMaxSize / std::max(regionW, 1.0f),
			kMagnifierMaxSize / std::max(regionH, 1.0f)));
		const float mw = regionW * zoom;
		const float mh = regionH * zoom;

		// 位置：流场左下角（右下角已被色条占用，右上角是 FPS HUD）
		const float x0 = field.left + 10.0f;
		const float y0 = field.bottom - 10.0f - mh;

		glEnable(GL_TEXTURE_2D);
		glBindTexture(GL_TEXTURE_2D, fieldTexture);
		glColor3f(1.0f, 1.0f, 1.0f);
		glBegin(GL_QUADS);
		glTexCoord2f(u0, v0); glVertex2f(x0, y0 + mh);   // 左下
		glTexCoord2f(u1, v0); glVertex2f(x0 + mw, y0 + mh); // 右下
		glTexCoord2f(u1, v1); glVertex2f(x0 + mw, y0);   // 右上
		glTexCoord2f(u0, v1); glVertex2f(x0, y0);        // 左上
		glEnd();
		glDisable(GL_TEXTURE_2D);

		// 半透明混合：网格线与光标格点高亮
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

		// 网格线：区域内的整数格线（画在放大镜上便于观察格点结构）
		glColor4f(0.55f, 0.60f, 0.65f, 0.45f);
		glBegin(GL_LINES);
		for (int gx = (int)std::ceil(centerX - half);
			gx <= (int)std::floor(centerX + half); gx++)
		{
			if (gx <= 0 || gx >= nx) continue;
			const float u = (float)gx * invNx;
			if (u < u0 || u > u1) continue;
			const float sx = x0 + (u - u0) / (u1 - u0) * mw;
			glVertex2f(sx, y0);
			glVertex2f(sx, y0 + mh);
		}
		for (int gy = (int)std::ceil(centerY - half);
			gy <= (int)std::floor(centerY + half); gy++)
		{
			if (gy <= 0 || gy >= ny) continue;
			const float v = (float)gy * invNy;
			if (v < v0 || v > v1) continue;
			const float sy = y0 + (v - v0) / (v1 - v0) * mh;
			glVertex2f(x0, sy);
			glVertex2f(x0 + mw, sy);
		}
		glEnd();

		// 光标所在格点高亮框（黄绿）
		const int gxc = std::max(0, std::min(nx - 2, (int)floorf(centerX)));
		const int gyc = std::max(0, std::min(ny - 2, (int)floorf(centerY)));
		const float uL = (float)gxc * invNx;
		const float uR = (float)(gxc + 1) * invNx;
		const float vB = (float)gyc * invNy;
		const float vT = (float)(gyc + 1) * invNy;
		const float hxL = x0 + (uL - u0) / (u1 - u0) * mw;
		const float hxR = x0 + (uR - u0) / (u1 - u0) * mw;
		const float hyB = y0 + (vB - v0) / (v1 - v0) * mh;
		const float hyT = y0 + (vT - v0) / (v1 - v0) * mh;
		glColor4f(0.98f, 0.85f, 0.25f, 0.9f);
		glBegin(GL_LINE_LOOP);
		glVertex2f(hxL, hyT);
		glVertex2f(hxR, hyT);
		glVertex2f(hxR, hyB);
		glVertex2f(hxL, hyB);
		glEnd();
		glDisable(GL_BLEND);

		// 外边框
		glColor3f(0.85f, 0.88f, 0.92f);
		glBegin(GL_LINE_LOOP);
		glVertex2f(x0, y0);
		glVertex2f(x0 + mw, y0);
		glVertex2f(x0 + mw, y0 + mh);
		glVertex2f(x0, y0 + mh);
		glEnd();

		// 放大倍数标签
		char label[32];
		sprintf_s(label, "放大 %.1f 倍", zoom);
		glColor3f(1.0f, 1.0f, 1.0f);
		DrawText(x0, y0 - ImGui::GetTextLineHeightWithSpacing() - 2.0f, label);
	}

	// 功能 5：Ctrl + 左键选中的格点 → 全部数据 + 宏观参数覆盖显示。
	// 数据每帧在 Step() 的 solver.Download(0) 后即最新（含 force，见上）。
	void Renderer::DrawCellDebugOverlay(const UiLayout& layout)
	{
		const RectF& field = layout.field;
		const int nx = gSim.definition.nx;
		const int ny = gSim.definition.ny;
		const int cx = gSim.debugCellX;
		const int cy = gSim.debugCellY;
		if (cx < 0 || cx >= nx || cy < 0 || cy >= ny || gSim.flow == NULL)
		{
			return;
		}

		const int idx = cy * nx + cx;
		const mrFlow2D* flow = gSim.flow;

		// 选中格点高亮框（黄绿）
		const RectF cell = CellScreenRect(field, cx, cy);
		glColor3f(0.98f, 0.85f, 0.25f);
		glBegin(GL_LINE_LOOP);
		glVertex2f(cell.left, cell.top);
		glVertex2f(cell.right, cell.top);
		glVertex2f(cell.right, cell.bottom);
		glVertex2f(cell.left, cell.bottom);
		glEnd();

		// 组装调试文本：格点坐标 + 格点内全部数据 + 宏观参数（Re 等）
		const Moments2D m = flow->Moments(idx);
		std::vector<std::string> lines;
		char buffer[128];
		sprintf_s(buffer, "格点：(%d, %d)", cx, cy);
		lines.push_back(buffer);
		sprintf_s(buffer, "类型：%s", FlagName(flow->flag[idx]));
		lines.push_back(buffer);
		sprintf_s(buffer, "密度：%.5f", (double)m.rho);
		lines.push_back(buffer);
		sprintf_s(buffer, "横向速度：%.5f", (double)m.ux);
		lines.push_back(buffer);
		sprintf_s(buffer, "纵向速度：%.5f", (double)m.uy);
		lines.push_back(buffer);
		sprintf_s(buffer, "应力 xx：%.5f", (double)m.sxx);
		lines.push_back(buffer);
		sprintf_s(buffer, "应力 yy：%.5f", (double)m.syy);
		lines.push_back(buffer);
		sprintf_s(buffer, "应力 xy：%.5f", (double)m.sxy);
		lines.push_back(buffer);
		sprintf_s(buffer, "外力 X：%.5f", (double)flow->forcex[idx]);
		lines.push_back(buffer);
		sprintf_s(buffer, "外力 Y：%.5f", (double)flow->forcey[idx]);
		lines.push_back(buffer);
		// Debug values come from the active float buffer, not the quantized texture.
        if (gSim.fieldView==DemoFieldView::Smoke && int(gSim.smoke.size()) >= idx*3+3)
		{
			gSim.solver.DownloadSmokeCells(0, {idx}, gSim.smoke);
			const REAL sr = ClampFloat(gSim.smoke[idx * 3 + 0],0.f,1.f);
			const REAL sg = ClampFloat(gSim.smoke[idx * 3 + 1],0.f,1.f);
			const REAL sb = ClampFloat(gSim.smoke[idx * 3 + 2],0.f,1.f);
			sprintf_s(buffer, "烟雾颜色：(%.3f, %.3f, %.3f)", (double)sr, (double)sg, (double)sb);
			lines.push_back(buffer);
			sprintf_s(buffer, "烟雾亮度：%.3f", (double)(0.299 * (double)sr + 0.587 * (double)sg + 0.114 * (double)sb));
			lines.push_back(buffer);
		}
		sprintf_s(buffer, "雷诺数：%.1f", (double)GetDemoCaseReynoldsNumber(gSim.definition));
		lines.push_back(buffer);
		sprintf_s(buffer, "累计步数：%d", gSim.iteration);
		lines.push_back(buffer);
		sprintf_s(buffer, "每帧子步：%d", gSim.stepsPerFrame);
		lines.push_back(buffer);
		sprintf_s(buffer, "运动黏度：%.4f", (double)gSim.definition.viscosity);
		lines.push_back(buffer);

		// 面板尺寸与位置：优先放在格点右上方，放不下再换到左下方，最后 clamp 到场内
		const float padX = 10.0f;
		const float padY = 8.0f;
		float maxLen = 0.0f;
		for (const std::string& line : lines)
		{
			maxLen = std::max(maxLen, ImGui::CalcTextSize(line.c_str()).x);
		}
		const float boxW = maxLen + padX * 2.0f;
		const float boxH = (float)lines.size() * ImGui::GetTextLineHeightWithSpacing() + padY * 2.0f;
		float px = cell.right + 10.0f;
		if (px + boxW > field.right - 4.0f)
		{
			px = cell.left - 10.0f - boxW;
		}
		px = ClampFloat(px, field.left + 4.0f, field.right - 4.0f - boxW);
		float py = cell.top - 10.0f;
		if (py < field.top + 4.0f)
		{
			py = cell.top + 10.0f;
		}
		py = ClampFloat(py, field.top + 4.0f, field.bottom - 4.0f - boxH);

		// 灰底（半透明黑）+ 白字
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		const RectF background = { px, py, px + boxW, py + boxH };
		DrawSolidRect(background, 0.08f, 0.09f, 0.12f, 0.82f);
		glDisable(GL_BLEND);

		glColor3f(1.0f, 1.0f, 1.0f);
		for (size_t i = 0; i < lines.size(); i++)
		{
			// 文字整体下移 6px（位图字体渲染位置偏高，请求 1）
			DrawText(
				px + padX,
				py + padY + (float)i * ImGui::GetTextLineHeightWithSpacing(),
				lines[i]);
		}
	}

	// 功能 5：FPS / 每步耗时 HUD——灰底白字，固定在画面（流场区域）右上角。
	void Renderer::DrawFpsOverlay(const RectF& field)
	{
		char line[4][128];
		sprintf_s(line[0], "帧率：%.1f", (double)gSim.fps);
		const float frameMs = gSim.fps > 0.5f ? 1000.0f / gSim.fps : 0.0f;
		sprintf_s(line[1], "画面帧间隔：%.2f 毫秒", (double)frameMs);
		sprintf_s(line[2], "推进与成像：%.2f 毫秒", (double)gSim.simMsSmoothed);
		const int steps = std::max(1, gSim.stepsPerFrame);
		sprintf_s(line[3], "折合每子步：%.3f 毫秒", (double)(gSim.simMsSmoothed / (float)steps));

		const int lineCount = 4;
		float maxLen = 0.0f;
		for (int i = 0; i < lineCount; i++)
		{
			maxLen = std::max(maxLen, ImGui::CalcTextSize(line[i]).x);
		}
		const float padX = 10.0f;
		const float padY = 6.0f;
		const float boxW = maxLen + padX * 2.0f;
		const float boxH = (float)lineCount * ImGui::GetTextLineHeightWithSpacing() + padY * 2.0f;
		const float x0 = field.right - 10.0f - boxW;
		const float y0 = field.top + 10.0f;

		// 灰底（半透明）
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		const RectF background = { x0, y0, x0 + boxW, y0 + boxH };
		DrawSolidRect(background, 0.20f, 0.22f, 0.25f, 0.85f);
		glDisable(GL_BLEND);

		// 白字（文字整体下移 6px，位图字体渲染位置偏高，请求 1）
		glColor3f(1.0f, 1.0f, 1.0f);
		for (int i = 0; i < lineCount; i++)
		{
			DrawText(x0 + padX, y0 + padY + (float)i * ImGui::GetTextLineHeightWithSpacing(), line[i]);
		}
	}

	// 追踪/打印（反馈）：Alt 按住录制物体运动时，在左上角显示红底白字提示。
	void Renderer::DrawTrackOverlay(const UiLayout& layout)
	{
		const char* line = "正在记录轨迹，松开 Alt 保存";
		const float maxLen = ImGui::CalcTextSize(line).x;
		const float padX = 10.0f;
		const float padY = 6.0f;
		const float boxW = maxLen + padX * 2.0f;
		const float boxH = ImGui::GetTextLineHeightWithSpacing() + padY * 2.0f;
		const float x0 = layout.field.left + 10.0f;
		const float y0 = layout.field.top + 10.0f;

		// 红底（半透明）
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		const RectF background = { x0, y0, x0 + boxW, y0 + boxH };
		DrawSolidRect(background, 0.75f, 0.15f, 0.15f, 0.90f);
		glDisable(GL_BLEND);

		// 白字（文字整体下移 6px，与 FPS 面板一致）
		glColor3f(1.0f, 1.0f, 1.0f);
		DrawText(x0 + padX, y0 + padY, line);
	}

	// 请求 3：工具作用范围标识——鼠标位于流场且选中工具时，在鼠标位置画一个椭圆，
	// 半轴 = 当前工具笔刷半径（brushRadius 格 → 屏幕像素，格点圆等比映射到屏幕），
	// 直观显示该工具的实际作用范围。Ctrl 调试模式与鼠标落在 UI 面板上时不显示。
	void Renderer::DrawToolRangeMarker(const UiLayout& layout)
	{
		if (gSim.activeTool == Simulation::InteractionTool::None ||
			gSim.ctrlHeld)
		{
			return;
		}
		const RectF& field = layout.field;
		if (gSim.mouseScreenX < field.left || gSim.mouseScreenX > field.right ||
			gSim.mouseScreenY < field.top || gSim.mouseScreenY > field.bottom)
		{
			return;
		}
		const int nx = gSim.definition.nx;
		const int ny = gSim.definition.ny;
		const float scaleX = field.Width() / (float)(nx - 1);
		const float scaleY = field.Height() / (float)(ny - 1);
		// 笔刷中心 = 鼠标所在格点（mouseFieldX/Y），与 ApplyToolAt 的圆心一致
		const float cx = field.left + gSim.mouseFieldX * scaleX;
		const float cy = field.bottom - gSim.mouseFieldY * scaleY;
		const float radiusX = gSim.brushRadius * scaleX;
		const float radiusY = gSim.brushRadius * scaleY;

		// 外圈：浅青色实线（对深色/浅色背景均有对比度）
		glColor3f(0.35f, 0.90f, 1.0f);
		glLineWidth(2.0f);
		glBegin(GL_LINE_LOOP);
		for (int i = 0; i < 64; i++)
		{
			const float angle = (float)i / 64.0f * 6.28318530718f;
			glVertex2f(cx + radiusX * cosf(angle), cy + radiusY * sinf(angle));
		}
		glEnd();
		glLineWidth(1.0f);

		// 中心点：提示笔刷落点
		glPointSize(3.0f);
		glBegin(GL_POINTS);
		glVertex2f(cx, cy);
		glEnd();
		glPointSize(1.0f);
	}

	// 反馈 2（拖选提示框）：Ctrl+右键拖选矩形区域的可视化提示——半透明青色
	// 填充 + 亮边框 + 左上角尺寸/起点文字（WxH cells (x0,y0)）。
	// 仅拖选进行中（WM_RBUTTONDOWN → WM_RBUTTONUP，rectSelectActive）显示。
	void Renderer::DrawRectSelectMarker(const UiLayout& layout)
	{
		if (!gSim.rectSelectActive)
		{
			return;
		}
		const RectF& field = layout.field;
		const int nx = gSim.definition.nx;
		const int ny = gSim.definition.ny;
		const int x0 = std::min(gSim.rectSelectStartX, gSim.rectSelectEndX);
		const int x1 = std::max(gSim.rectSelectStartX, gSim.rectSelectEndX);
		const int y0 = std::min(gSim.rectSelectStartY, gSim.rectSelectEndY);
		const int y1 = std::max(gSim.rectSelectStartY, gSim.rectSelectEndY);
		if (x0 < 0 || y0 < 0)
		{
			return;
		}
		const float scaleX = field.Width() / (float)(nx - 1);
		const float scaleY = field.Height() / (float)(ny - 1);
		// 矩形覆盖 [x0, x1+1] × [y0, y1+1] 格（格点连续整数区间）
		const float left = field.left + (float)x0 * scaleX;
		const float right = field.left + (float)(x1 + 1) * scaleX;
		const float top = field.bottom - (float)(y1 + 1) * scaleY;
		const float bottom = field.bottom - (float)y0 * scaleY;

		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

		// 半透明填充
		glColor4f(0.35f, 0.80f, 1.0f, 0.16f);
		glBegin(GL_QUADS);
		glVertex2f(left, top);
		glVertex2f(right, top);
		glVertex2f(right, bottom);
		glVertex2f(left, bottom);
		glEnd();

		// 亮边框
		glColor3f(0.35f, 0.90f, 1.0f);
		glLineWidth(2.0f);
		glBegin(GL_LINE_LOOP);
		glVertex2f(left, top);
		glVertex2f(right, top);
		glVertex2f(right, bottom);
		glVertex2f(left, bottom);
		glEnd();
		glLineWidth(1.0f);

		glDisable(GL_BLEND);

		// 尺寸文字：WxH cells（格数）+ 起点格点
		char label[64];
		sprintf_s(
			label,
			"%d × %d 格  起点 (%d,%d)",
			x1 - x0 + 1, y1 - y0 + 1, x0, y0);
		DrawText(left + 4.0f, top + 2.0f, label);
	}

	// 功能 5 挂点：Ctrl 模式下的放大镜 + 格点调试信息覆盖显示。
	// 松开 Ctrl（ctrlHeld == false）后两者全部消失（评估文档 §6.2-4）。
	void Renderer::DrawDebugOverlay(const UiLayout& layout)
	{
		if (!gSim.ctrlHeld)
		{
			return;
		}

		DrawMagnifier(layout);

		if (gSim.debugCellX >= 0 && gSim.debugCellY >= 0)
		{
			DrawCellDebugOverlay(layout);
		}
	}

	// 请求 4：色条浮层——固定在画面（流场）右下角，随 fieldView 显示对应色标。
	// 不再作为 ImGui 面板组件放在中间区域。
	// 请求 2：去掉文字提示与底衬，只保留色条本身。
	void Renderer::DrawLegendOverlay(const RectF& field)
	{
		if (legendTexture == 0)
		{
			return;
		}
		// 烟雾视图（§5.2）：无色标语义，跳过色条
		if (gSim.fieldView == DemoFieldView::Smoke)
		{
			return;
		}

		const float barWidth = 240.0f;
		const float barHeight = 14.0f;
		const float margin = 12.0f;
		const float x0 = field.right - margin - barWidth;
		const float y0 = field.bottom - margin - barHeight;

		// 色条本体（256×1 纹理横向拉伸）
		glEnable(GL_TEXTURE_2D);
		glBindTexture(GL_TEXTURE_2D, legendTexture);
		glColor3f(1.0f, 1.0f, 1.0f);
		glBegin(GL_QUADS);
		glTexCoord2f(0.0f, 0.0f);
		glVertex2f(x0, y0);
		glTexCoord2f(1.0f, 0.0f);
		glVertex2f(x0 + barWidth, y0);
		glTexCoord2f(1.0f, 1.0f);
		glVertex2f(x0 + barWidth, y0 + barHeight);
		glTexCoord2f(0.0f, 1.0f);
		glVertex2f(x0, y0 + barHeight);
		glEnd();
		glDisable(GL_TEXTURE_2D);
	}

	void Renderer::Render(HWND window)
	{
		if (!gSim.initialized || deviceContext == NULL)
		{
			return;
		}

		RECT client;
		GetClientRect(window, &client);
		const int width = client.right - client.left;
		const int height = client.bottom - client.top;
		if (width <= 0 || height <= 0)
		{
			return;
		}

		// §5.1-4：DisplaySize 取物理像素，不设 DisplayFramebufferScale（默认 1）
		static DWORD lastFrameTick = 0;
		const DWORD nowTick = GetTickCount();
		ImGuiIO& io = ImGui::GetIO();
		io.DisplaySize = ImVec2((float)width, (float)height);
		if (lastFrameTick == 0)
		{
			lastFrameTick = nowTick;
		}
		io.DeltaTime = std::max(0.001f, (float)(nowTick - lastFrameTick) / 1000.0f);
		lastFrameTick = nowTick;

		// 功能 5：FPS 统计（0.5s 滚动窗口）
		gSim.fpsFrameCount++;
		if (gSim.fpsWindowStart == 0)
		{
			gSim.fpsWindowStart = nowTick;
		}
		if (nowTick - gSim.fpsWindowStart >= 500)
		{
			gSim.fps = (float)gSim.fpsFrameCount * 1000.0f /
				(float)(nowTick - gSim.fpsWindowStart);
			gSim.fpsFrameCount = 0;
			gSim.fpsWindowStart = nowTick;
		}

		// 中文叠加文字与面板共用 ImGui 字体，绘制场景前先开启帧。
		ImGui_ImplOpenGL2_NewFrame();
		ImGui_ImplWin32_NewFrame();
		ImGui::NewFrame();

		glViewport(0, 0, width, height);
		glClearColor(0.035f, 0.043f, 0.051f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);
		BeginScreenCoordinates(width, height);

		const UiLayout layout = ComputeLayout(width, height);
		DrawField(layout.field);
		DrawBodies(layout.field);
		DrawToolRangeMarker(layout);   // 请求 3：工具作用范围标识（鼠标位置椭圆）
		DrawRectSelectMarker(layout);  // 反馈：Ctrl+右键拖选矩形提示框
		DrawDebugOverlay(layout);
		// 需求（色彩条开关）：右下角色标浮层默认关闭（遮挡底部碰撞区域），
		// 由 SIMULATION 面板 "Show color legend" 复选框控制
		if (gSim.showLegend)
		{
			DrawLegendOverlay(layout.field);   // 请求 4：色条固定在画面右下角
		}
		// 追踪/打印（反馈）：Alt 按住录制时左上角提示（红底白字）
		if (gSim.altTrackActive)
		{
			DrawTrackOverlay(layout);
		}
		// 请求 1：FPS / 每步耗时 HUD（画面右上角），默认关闭，由 Debug 栏开关控制
		if (gSim.showFps)
		{
			DrawFpsOverlay(layout.field);
		}

		// 场景几何绘制完成后统一提交中文叠加文字与控制面板。
		UiPanel::BuildAppUi(window, layout);
		ImGui::Render();
		ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

		// §4.3 存档/读档严重 bug 修复：ImGui 帧结束后再弹文件对话框。
		// 对话框模态消息循环派发的 WM_PAINT 会触发本 Render 的嵌套调用，
		// 嵌套时生成的 ImGui 帧是全新的（外层帧已 Render 完毕），不会闪退。
		HandlePendingParamsAction(window);

		SwapBuffers(deviceContext);
	}
}
