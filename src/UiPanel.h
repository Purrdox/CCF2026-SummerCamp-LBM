#pragma once
#ifndef UIPANEL2DH_
#define UIPANEL2DH_

// 中文控制面板：固定运行栏、统一显示选择与四个独立滚动的设置页。

#include "AppTypes.h"

namespace ml2d
{
	// 页面选择只影响界面；推演状态仍由 Simulation 持有。
	struct UiPanel
	{
		inline static int selectedPage = 1; // 流场
		static bool InitializeAppearance();
		static void BuildAppUi(HWND window, const UiLayout& layout);
	};
}

#endif // !UIPANEL2DH_
