#pragma once
#ifndef INPUT2DH_
#define INPUT2DH_

// 阶段 4 扩展（文件拆分）：Input 声明（结构体定义从原 testMrLBM2D.cpp 搬移，逐字）。
// WindowProcedure 实现见 src/Input.cpp。

#include "AppTypes.h"

namespace ml2d
{
	// 阶段 4：Input（Win32 消息处理）。持有窗口过程（原自由函数 WindowProcedure），
	// 经 main 注册；消息处理读取全局 gSim / gRenderer（与原自由函数同一单例语境）。
	struct Input
	{
		static LRESULT CALLBACK WindowProcedure(
			HWND window, UINT message, WPARAM wParam, LPARAM lParam);
	};
}

#endif // !INPUT2DH_
