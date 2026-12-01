// 阶段 4 扩展（文件拆分）：本文件为入口（ParseArguments + main）。
// include 集合、常量、小结构、枚举、类声明与自由函数声明统一见 AppTypes.h；
// 其余实现分散于 Simulation/Renderer/UiPanel/Input/AppGlue 各 .cpp。
#include "AppTypes.h"
#include "Simulation.h"   // Simulation 完整定义（main 需访问成员）
#include "Input.h"

namespace ml2d
{
	// 命令行算例（WM_CREATE 经 Input.cpp 读取，extern 声明见 AppTypes.h）
	DemoCaseId gStartupCase = DemoCaseId::KarmanVortex;
	bool gHelpRequested = false;

	bool ParseArguments(int argc, char** argv)
	{
		for (int i = 1; i < argc; i++)
		{
			const std::string argument = argv[i];
			if (argument == "--help" || argument == "-h")
			{
				std::cout
					<< "Usage: LBM_MRLBM.exe [--case karman|jetflow|fsi-fall]\n";
				gHelpRequested = true;
				return false;
			}

			std::string caseName;
			if (argument == "--case" && i + 1 < argc)
			{
				caseName = argv[++i];
			}
			else if (argument.find("--case=") == 0)
			{
				caseName = argument.substr(7);
			}
			else
			{
				std::cerr << "Unknown argument: " << argument << "\n";
				return false;
			}

			if (!ParseDemoCaseName(caseName, gStartupCase))
			{
				std::cerr << "Unknown case: " << caseName << "\n";
				return false;
			}
			// §4.3 优先级：命令行显式 --case 时，ini 不覆盖 case（只覆盖其余参数）
			gSim.caseSpecifiedOnCommandLine = true;
		}
		return true;
	}
}

int main(int argc, char** argv)
{
	using namespace ml2d;   // 文件拆分后应用代码位于命名空间 ml2d，main 保持全局命名空间
	if (!ParseArguments(argc, argv))
	{
		return gHelpRequested ? 0 : 1;
	}

	// §4.3 启动加载：读 params.ini 存入模块级 gSim.loadedParams，WM_CREATE 后分发。
	// 优先级约定（写死）：命令行显式 --case 时 ini 不覆盖 case（applyFileCase=false）。
	// 修正：优先读可执行目录下的 params.ini（与 Save/Load 对话框的初始目录一致），
	// 找不到再回退工作目录相对路径（兼容旧版）。
	gSim.loadedParams.caseId = gStartupCase;
	const std::string startupParamsPath = GetDefaultParamsPath();
	gSim.loadedParams.valid = LoadAppParams(
		startupParamsPath.c_str(),
		gSim.loadedParams.caseId,
		gSim.loadedParams.def,
		gSim.loadedParams.view,
		gSim.loadedParams.stepsPerFrame,
		gSim.loadedParams.shape,
		gSim.loadedParams.bodyCount,
		gSim.loadedParams.bodies.data(),
		gSim.loadedParams.angularVelocityEnabled,
		gSim.loadedParams.wallRestitution,
		gSim.loadedParams.wallFriction,
		gSim.loadedParams.gravityCoefficient,
		!gSim.caseSpecifiedOnCommandLine);
	if (!gSim.loadedParams.valid && startupParamsPath != "params.ini")
	{
		gSim.loadedParams.caseId = gStartupCase;
		gSim.loadedParams.valid = LoadAppParams(
			"params.ini",
			gSim.loadedParams.caseId,
			gSim.loadedParams.def,
			gSim.loadedParams.view,
			gSim.loadedParams.stepsPerFrame,
			gSim.loadedParams.shape,
			gSim.loadedParams.bodyCount,
			gSim.loadedParams.bodies.data(),
			gSim.loadedParams.angularVelocityEnabled,
			gSim.loadedParams.wallRestitution,
			gSim.loadedParams.wallFriction,
			gSim.loadedParams.gravityCoefficient,
			!gSim.caseSpecifiedOnCommandLine);
	}
	if (gSim.loadedParams.valid)
	{
		std::cout << "Loaded params.ini (case="
			<< (gSim.loadedParams.def.cliName != nullptr
				? gSim.loadedParams.def.cliName
				: "unknown")
			<< ").\n";
		// 需求（Reset 兼容 ini）：启动自动加载也算一次 ini 载入，reset 可恢复
		gSim.iniParams = gSim.loadedParams;
		gSim.hasIniParams = true;
	}

	SetProcessDPIAware();
	// 功能 5：FPS / 每步耗时统计初始化（QPC 频率）
	QueryPerformanceFrequency(&gSim.perfFrequency);
	HINSTANCE instance = GetModuleHandleW(NULL);
	const wchar_t* className = L"Home2DLbmOpenGLWindow";
	WNDCLASSW windowClass = {};
	windowClass.style = CS_OWNDC;
	windowClass.lpfnWndProc = Input::WindowProcedure;
	windowClass.hInstance = instance;
	windowClass.hCursor = LoadCursor(NULL, IDC_ARROW);
	windowClass.hbrBackground = NULL;
	windowClass.lpszClassName = className;

	if (!RegisterClassW(&windowClass))
	{
		MessageBoxW(
			NULL,
			L"窗口类型注册失败。",
			L"二维流体与烟雾",
			MB_ICONERROR);
		return 1;
	}

	HWND window = CreateWindowExW(
		0,
		className,
		L"二维流体与烟雾",
		WS_OVERLAPPEDWINDOW | WS_VISIBLE,
		CW_USEDEFAULT,
		CW_USEDEFAULT,
		1040,
		820,
		NULL,
		NULL,
		instance,
		NULL);
	if (window == NULL)
	{
		MessageBoxW(
			NULL,
			L"窗口创建失败。",
			L"二维流体与烟雾",
			MB_ICONERROR);
		return 1;
	}
	// 功能 4：窗口句柄交给 gSim（hover 豁免现算 layout 需要，§5.4/§10.12）
	gSim.appWindow = window;

	MSG message;
	while (GetMessageW(&message, NULL, 0, 0) > 0)
	{
		TranslateMessage(&message);
		DispatchMessageW(&message);
	}
	return (int)message.wParam;
}
