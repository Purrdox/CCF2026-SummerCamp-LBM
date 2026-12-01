#pragma once
#ifndef RENDERER2DH_
#define RENDERER2DH_

// 阶段 4 扩展（文件拆分，《文件拆分解除单文件部分具体实施.md》）：
// Renderer 声明头 = struct Renderer 定义（从原 testMrLBM2D.cpp 整体搬移，逐字）。
// 方法实现与 GL 几何/颜色助手见 src/Renderer.cpp；extern gRenderer 见 AppTypes.h。

#include "AppTypes.h"

namespace ml2d
{
	// 阶段 4：Renderer（GL/ImGui 绘制）。持有 GL 资源状态（原模块级全局
	// gDeviceContext / gOpenGlContext / gFieldTexture / gLegendTexture / gFontBase）
	// 与全部绘制通道；绘制数据来自全局 gSim（与原自由函数同一单例语境）。
	// 方法定义在类外（Renderer::*），见下方原绘制函数位置。
	struct Renderer
	{
		HDC deviceContext = NULL;
		HGLRC openGlContext = NULL;
		GLuint fieldTexture = 0;
		GLuint legendTexture = 0;   // §5.5 色条纹理（256×1，随 fieldView 重建）
		void CreateFieldTexture();
		void RebuildLegendTexture();
		bool InitOpenGL(HWND window);
		void ShutdownOpenGL(HWND window);
		void DrawText(float x, float y, const std::string& text);
		void DrawField(const RectF& field);
		void DrawBodies(const RectF& field);
		void DrawMagnifier(const UiLayout& layout);
		void DrawCellDebugOverlay(const UiLayout& layout);
		void DrawFpsOverlay(const RectF& field);
		void DrawTrackOverlay(const UiLayout& layout);   // 追踪/打印（反馈）：Alt 录制左上角提示
		void DrawToolRangeMarker(const UiLayout& layout);
		void DrawRectSelectMarker(const UiLayout& layout);   // 反馈：Ctrl+右键拖选提示框
		void DrawDebugOverlay(const UiLayout& layout);
		void DrawLegendOverlay(const RectF& field);
		void Render(HWND window);
	};
}

#endif // !RENDERER2DH_
