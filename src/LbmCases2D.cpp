#include "LbmCases2D.h"
#include "../inc/2D/cpu/mrConstantParamsCpu2D.h"
#include "../inc/2D/cpu/util2d.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace
{
	const REAL kPi = 3.14159265358979323846f;

	const DemoCaseDefinition kCases[] =
	{
		{
			DemoCaseId::KarmanVortex,
			"karman",
			"Karman vortex",
			"Uniform inlet past a circular cylinder",
			512,
			768,
			0.008f,
			0.0f,
			0.10f,
			0.0f,
			0.10f,
			0.004f,
			320,
			15,
			0.14f,
			0.050f,
			DemoFieldView::Vorticity,
			true,
			256.0f,
			384.0f,
			24.576f,
			0.80f,//mark 请求 5：提高物体拖动/移动速度（原 0.28）
			0.85f,
			0,
			0.0f,   // FSI v2：obstacleGravity（Karman 无重力）
			false,  // FSI v2：obstacleSpringEnabled
			0.0f    // FSI v2：obstacleSpringStiffness
		},
		{
			DemoCaseId::JetFlow,
			"jetflow",
			"Planar jet",
			"Bottom slot jet into a quiescent channel",
			96,//mark 96
			192,//mark 192
			0.020f,//mark 粘度 0.020
			0.0f,
			0.0f,
			0.0f,
			0.08f,//mark 速度 0.08
			0.0f,
			0,
			15,
			0.10f,
			0.030f,
			DemoFieldView::VelocityMagnitude,
			false,
			0.0f,
			0.0f,
			0.0f,
			0.0f,
			0.0f,
			16,
			0.0f,   // FSI v2：obstacleGravity（Jet 无重力）
			false,  // FSI v2：obstacleSpringEnabled
			0.0f    // FSI v2：obstacleSpringStiffness
		},
		{
			// FSI v2 预设 ①：落体偏转（FSI 设计 §6.1）
			DemoCaseId::FsiFall,
			"fsi-fall",
			"FSI falling body",
			"Gravity fall with cross-flow deflection",
			96,
			192,               // 垂直向长，容纳下落
			0.010f,            // 粘度 ν（Re = 0.06·16/0.010 ≈ 96）
			0.06f,             // initialUx：初始水平来流
			0.0f,
			0.06f,             // inletUx：水平来流（左入右出）
			0.0f,
			0.0f,              // 无入口扰动（现象由重力 + 来流诱发）
			320,
			15,
			0.14f,
			0.050f,
			DemoFieldView::VelocityMagnitude,
			true,
			30.0f,             // 起始：流场较上方
			170.0f,
			8.0f,
			0.80f,
			0.85f,
			0,
			0.0f,             // FSI v2：obstacleGravity（不再驱动；飘落由全局
				// 重力系数 gravityCoefficient 联动，见 Simulation::Init）
			false,             // FSI v2：obstacleSpringEnabled（自由落体）
			0.0f               // FSI v2：obstacleSpringStiffness
		}
	};

	std::string Lowercase(std::string value)
	{
		std::transform(
			value.begin(),
			value.end(),
			value.begin(),
			[](unsigned char c) { return (char)std::tolower(c); });
		return value;
	}

	bool IsJetInlet(const DemoCaseDefinition& definition, int x)
	{
		// ===== ASSIGNMENT FILL BEGIN: P3-A jet-slot geometry =====
		// TODO: Return true exactly on the centered bottom inlet slot.
		// The slot width is "definition.jetWidth" on a grid of "definition.nx".
		const int start = (definition.nx - definition.jetWidth) / 2;
		const int end = start + definition.jetWidth;
		return (x >= start && x < end);
		// ===== ASSIGNMENT FILL END: P3-A =====
	}

	// ===== 边界策略实现（阶段 3，行为与阶段 2 逐位一致）=====

	// Karman：底全宽入口，顶/左/右开放出口（原 GetDemoCaseBaseFlag L222~L230）
	MLLATTICENODE_FLAG KarmanBaseFlag(
		const DemoCaseDefinition& definition, int x, int y)
	{
		if (y == 0) return ML_INLET;
		if (x == 0 || x == definition.nx - 1 || y == definition.ny - 1)
		{
			return ML_OUTLET;
		}
		return ML_FLUID;
	}

	// Karman 入口横向正弦扰动（原 RefreshDemoCaseBoundaries L426~L429 公式）
	REAL KarmanPerturbation(
		const DemoCaseDefinition& definition, int iteration)
	{
		return definition.inletPerturbationAmplitude *
			sinf(2.0f * kPi * (REAL)iteration / (REAL)definition.inletPerturbationPeriod);
	}

	// Jet：底中缝入口 + 两侧底壁，左右固壁，顶开放出口（原 GetDemoCaseBaseFlag L232~L242）
	MLLATTICENODE_FLAG JetBaseFlag(
		const DemoCaseDefinition& definition, int x, int y)
	{
		if (y == 0)
		{
			return IsJetInlet(definition, x) ? ML_INLET : ML_WALL_DOWN;
		}
		if (x == 0) return ML_WALL_LEFT;
		if (x == definition.nx - 1) return ML_WALL_RIGHT;
		if (y == definition.ny - 1) return ML_OUTLET;
		return ML_FLUID;
	}

	REAL JetPerturbation(const DemoCaseDefinition&, int)
	{
		return 0.0f;   // Jet 无入口扰动（原三目运算的 else 分支）
	}

	// FSI：左壁入口、右壁出口、顶/底固壁的水平来流渠道（FSI 设计 §6.3）。
	// FsiFall 使用该策略，参数差异全在 DemoCaseDefinition。
	MLLATTICENODE_FLAG FsiBaseFlag(
		const DemoCaseDefinition& definition, int x, int y)
	{
		if (x == 0) return ML_INLET;
		if (x == definition.nx - 1) return ML_OUTLET;
		if (y == 0) return ML_WALL_DOWN;
		if (y == definition.ny - 1) return ML_WALL_UP;
		return ML_FLUID;
	}

	REAL FsiPerturbation(const DemoCaseDefinition&, int)
	{
		return 0.0f;   // 涡街由物体自身诱发，无入口扰动
	}

	// At corners the case flag selects the condition; sample the diagonal interior.
	void RefreshEdges(mrFlow2D* flow, const DemoCaseDefinition& definition, REAL perturbation)
	{
		const int nx = definition.nx, ny = definition.ny;
		auto refresh = [&](int x, int y) {
			const int index = y * nx + x;
			const int ix = std::clamp(x, 1, nx - 2);
			const int iy = std::clamp(y, 1, ny - 2);
			const int neighbor = iy * nx + ix;
			REAL ux = 0, uy = 0;
			switch (flow->flag[index])
			{
			case ML_SOLID:
				return;  // moving-body geometry owns this cell
			case ML_INLET:
				ux = definition.inletUx + perturbation;
				uy = definition.inletUy;
				break;
			case ML_OUTLET:
				ux = flow->fMom[6 * neighbor + 1];
				uy = flow->fMom[6 * neighbor + 2];
				if (y == ny - 1 && x > 0 && x < nx - 1) {
					const REAL* second = &flow->fMom[6 * (neighbor - nx)];
					ux -= 0.9f * (ux - second[1]);
					uy -= 0.9f * (uy - second[2]);
				}
				break;
			default:
				break;  // stationary wall
			}
			WriteBoundaryMoments(flow, index, neighbor, ux, uy);
		};
		for (int x = 0; x < nx; ++x) {
			refresh(x, 0);
			refresh(x, ny - 1);
		}
		for (int y = 1; y < ny - 1; ++y) {
			refresh(0, y);
			refresh(nx - 1, y);
		}
	}
}

// 非平衡外推写边界/固体矩：保留相邻流体格点的非平衡应力，替换目标速度
void WriteBoundaryMoments(
	mrFlow2D* flow,
	int boundaryIndex,
	int neighborIndex,
	REAL targetUx,
	REAL targetUy)
{
	REAL rho = flow->fMom[neighborIndex * 6 + 0];
	const REAL neighborUx = flow->fMom[neighborIndex * 6 + 1];
	const REAL neighborUy = flow->fMom[neighborIndex * 6 + 2];
	const REAL neighborSxx = flow->fMom[neighborIndex * 6 + 3];
	const REAL neighborSyy = flow->fMom[neighborIndex * 6 + 4];
	const REAL neighborSxy = flow->fMom[neighborIndex * 6 + 5];

	if (!IsFinite(rho) || rho < 0.5f || rho > 1.5f)
	{
		rho = 1.0f;
	}

	if (!IsFinite(neighborUx) ||
		!IsFinite(neighborUy) ||
		!IsFinite(neighborSxx) ||
		!IsFinite(neighborSyy) ||
		!IsFinite(neighborSxy))
	{
		WriteEquilibriumMoments2D(
			flow, boundaryIndex, rho, targetUx, targetUy);
		return;
	}

	// Non-equilibrium extrapolation: change the prescribed velocity while
	// retaining the stress carried by the adjacent fluid cell.
	const REAL sxx = targetUx * targetUx +
		(neighborSxx - neighborUx * neighborUx);
	const REAL syy = targetUy * targetUy +
		(neighborSyy - neighborUy * neighborUy);
	const REAL sxy = targetUx * targetUy +
		(neighborSxy - neighborUx * neighborUy);
	WriteMoments2D(
		flow, boundaryIndex, rho, targetUx, targetUy, sxx, syy, sxy);
}

// 形状感知的物体重叠判定（请求 1）：圆=欧氏距离、方形=两轴均重叠
bool BodiesOverlapShape(
	float ax, float ay, float ar,
	float bx, float by, float br,
	ObstacleShape shape)
{
	const float dx = std::fabs(ax - bx);
	const float dy = std::fabs(ay - by);
	switch (shape)
	{
	case ObstacleShape::Box:
		return dx < ar + br && dy < ar + br;
	case ObstacleShape::Circle:
	default:
		return dx * dx + dy * dy < (ar + br) * (ar + br);
	}
}

DemoCaseDefinition GetDefaultDefinition(DemoCaseId id)
{
	for (const DemoCaseDefinition& definition : kCases)
	{
		if (definition.id == id)
		{
			return definition;
		}
	}
	return kCases[0];
}

bool ParseDemoCaseName(const std::string& name, DemoCaseId& id)
{
	const std::string normalized = Lowercase(name);
	if (normalized == "karman" || normalized == "karman-vortex" || normalized == "vortex")
	{
		id = DemoCaseId::KarmanVortex;
		return true;
	}
	if (normalized == "jet" || normalized == "jetflow" || normalized == "jet-flow")
	{
		id = DemoCaseId::JetFlow;
		return true;
	}
	if (normalized == "fsi-fall" || normalized == "fsifall" || normalized == "fsi_fall")
	{
		id = DemoCaseId::FsiFall;
		return true;
	}
	return false;
}

float GetDemoCaseReynoldsNumber(const DemoCaseDefinition& definition)
{
	const float characteristicLength = definition.hasMovableObstacle
		? 2.0f * definition.obstacleRadius
		: (float)definition.jetWidth;
	const float inletSpeed = sqrtf(
		definition.inletUx * definition.inletUx +
		definition.inletUy * definition.inletUy);
	return inletSpeed * characteristicLength / definition.viscosity;
}

const char* GetDemoFieldViewName(DemoFieldView view)
{
	if (view == DemoFieldView::Vorticity)
	{
		return "signed vorticity";
	}
	if (view == DemoFieldView::Smoke)
	{
		return "smoke";
	}
	return "velocity magnitude";
}

MLLATTICENODE_FLAG GetDemoCaseBaseFlag(
	const DemoCaseDefinition& definition,
	int x,
	int y)
{
	// ===== ASSIGNMENT FILL BEGIN: P2-P3-A case boundary flags =====
	// TODO: Classify the fixed domain boundary for both cases.
	// Karman: full bottom inlet, top/left/right open outlets.
	// Jet: centered bottom inlet, remaining bottom and both sides no-slip
	// walls, and an open top outlet. Interior cells are fluid.
	// 阶段 3 起按边界策略分发（Karman / Jet 各自实现见匿名命名空间）。
	return GetBoundaryStrategy(definition).GetBaseFlag(definition, x, y);
	// ===== ASSIGNMENT FILL END: P2-P3-A =====
}

// 按算例返回边界策略（Karman / Jet / FSI；未知 id 回退 Karman）
const BoundaryStrategy& GetBoundaryStrategy(
	const DemoCaseDefinition& definition)
{
	static const BoundaryStrategy kKarmanStrategy = { KarmanBaseFlag, KarmanPerturbation };
	static const BoundaryStrategy kJetStrategy = { JetBaseFlag, JetPerturbation };
	static const BoundaryStrategy kFsiStrategy = { FsiBaseFlag, FsiPerturbation };
	switch (definition.id)
	{
	case DemoCaseId::JetFlow:
		return kJetStrategy;
	case DemoCaseId::FsiFall:
		return kFsiStrategy;
	default:
		return kKarmanStrategy;
	}
}

bool IsObstacleCell(
	ObstacleShape shape,
	int x,
	int y,
	float cx,
	float cy,
	float radius,
	float angle,
	float width,
	float height)
{
	const float dx = (float)x - cx;
	const float dy = (float)y - cy;

	if (shape == ObstacleShape::Circle)
	{
		const float dist2 = dx * dx + dy * dy;
		const float r2 = radius * radius;
		return dist2 <= r2;
	}

	// Box / Rectangle：格点先绕质心旋转 -angle 再判轴对齐矩形，
	// 使旋转姿态在格点层面真实反映（旋转的方形/矩形占用不同的格点集合）。
	// Box = 半宽半高均为 radius；Rectangle 全宽/全高由 width/height 给定。
	const float cosA = cosf(angle);
	const float sinA = sinf(angle);
	const float rx = dx * cosA + dy * sinA;
	const float ry = -dx * sinA + dy * cosA;
	if (shape == ObstacleShape::Rectangle)
	{
		return fabsf(rx) <= width * 0.5f && fabsf(ry) <= height * 0.5f;
	}
	return fabsf(rx) <= radius && fabsf(ry) <= radius;
}

bool IsAnyObstacleCell(
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape,
	int x,
	int y)
{
	for (int i = 0; i < bodyCount; i++)
	{
		if (IsObstacleCell(
			shape, x, y, bodies[i].x, bodies[i].y, bodies[i].radius,
			bodies[i].angle, bodies[i].width, bodies[i].height))
		{
			return true;
		}
	}
	return false;
}

int OwnerBodyOfCell(
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape,
	int x,
	int y)
{
	// 从后往前遍历（后添加者优先），与 PickBody 一致
	for (int i = bodyCount - 1; i >= 0; i--)
	{
		if (IsObstacleCell(
			shape, x, y, bodies[i].x, bodies[i].y, bodies[i].radius,
			bodies[i].angle, bodies[i].width, bodies[i].height))
		{
			return i;
		}
	}
	return -1;
}

const char* GetObstacleShapeName(ObstacleShape shape)
{
	switch (shape)
	{
	case ObstacleShape::Circle: return "Circle";
	case ObstacleShape::Box: return "Box";
	case ObstacleShape::Rectangle: return "Rectangle";
	}
	return "Circle";
}

void WriteMoments2D(
	mrFlow2D* flow,
	int index,
	REAL rho,
	REAL ux,
	REAL uy,
	REAL sxx,
	REAL syy,
	REAL sxy)
{
	flow->fMomPost[index * 6 + 0] = flow->fMom[index * 6 + 0] = rho;
	flow->fMomPost[index * 6 + 1] = flow->fMom[index * 6 + 1] = ux;
	flow->fMomPost[index * 6 + 2] = flow->fMom[index * 6 + 2] = uy;
	flow->fMomPost[index * 6 + 3] = flow->fMom[index * 6 + 3] = sxx;
	flow->fMomPost[index * 6 + 4] = flow->fMom[index * 6 + 4] = syy;
	flow->fMomPost[index * 6 + 5] = flow->fMom[index * 6 + 5] = sxy;
	flow->forcex[index] = 0.0f;
	flow->forcey[index] = 0.0f;
}

void WriteEquilibriumMoments2D(
	mrFlow2D* flow,
	int index,
	REAL rho,
	REAL ux,
	REAL uy)
{
	REAL population[9];
	const REAL u2 = ux * ux + uy * uy;

	for (int i = 0; i < 9; i++)
	{
		const REAL cu = ex2d_cpu[i] * ux + ey2d_cpu[i] * uy;
		population[i] = w2d_cpu[i] * rho *
			(1.0f + 3.0f * cu + 4.5f * cu * cu - 1.5f * u2);
	}

	const REAL invRho = 1.0f / rho;
	REAL pixx = population[1] + population[3] + population[5] +
		population[6] + population[7] + population[8];
	REAL piyy = population[2] + population[4] + population[5] +
		population[6] + population[7] + population[8];
	REAL pixy = population[5] - population[6] + population[7] - population[8];
	pixx = pixx * invRho - cs2_cpu;
	piyy = piyy * invRho - cs2_cpu;
	pixy *= invRho;

	WriteMoments2D(flow, index, rho, ux, uy, pixx, piyy, pixy);
}

void InitializeDemoCase(
	mrFlow2D* flow,
	const DemoCaseDefinition& definition,
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape)
{
	// ===== ASSIGNMENT FILL BEGIN: P2-P3-B case initialization =====
	// TODO: Initialize every lattice cell for the selected case.
	// Combine the fixed boundary flag with the optional obstacle bodies,
	// choose initial/inlet/no-slip velocity, and initialize both moment
	// buffers with equilibrium moments at rho = 1.
	for (int y = 0; y < definition.ny; y++)
	{
		for (int x = 0; x < definition.nx; x++)
		{
			const int idx = y * definition.nx + x;
			MLLATTICENODE_FLAG flag = GetDemoCaseBaseFlag(definition, x, y);
			const bool solid = IsAnyObstacleCell(bodies, bodyCount, shape, x, y);
			if (solid)
			{
				flag = ML_SOLID;
			}
			flow->flag[idx] = flag;

			REAL ux = 0.0f, uy = 0.0f;
			if (flag == ML_INLET)
			{
				ux = definition.inletUx;
				uy = definition.inletUy;
			}
			else if (flag == ML_FLUID)
			{
				ux = definition.initialUx;
				uy = definition.initialUy;
			}

			WriteEquilibriumMoments2D(flow, idx, 1.0f, ux, uy);
		}
	}
	// ===== ASSIGNMENT FILL END: P2-P3-B =====
}

void RefreshDemoCaseBoundaries(
	mrFlow2D* flow,
	const DemoCaseDefinition& definition,
	int iteration)
{
	// ===== ASSIGNMENT FILL BEGIN: P2-P3-C time-dependent boundaries =====
	// TODO: Refresh all outer-boundary moments before each LBM substep.
	// Add the configured transverse perturbation to the Karman inlet, find
	// each boundary cell's adjacent interior cell, prescribe inlet velocity,
	// copy interior velocity at open outlets, and use zero velocity at walls.
	// Call WriteBoundaryMoments so non-equilibrium stress is extrapolated.
	// 阶段 3 起：扰动由边界策略提供，四边统一刷新循环见匿名命名空间 RefreshEdges。
	const BoundaryStrategy& strategy = GetBoundaryStrategy(definition);
	const REAL perturbation = strategy.InletPerturbation(definition, iteration);
	RefreshEdges(flow, definition, perturbation);
	// ===== ASSIGNMENT FILL END: P2-P3-C =====
}


/*

4/9 中

1/9 上下左右

1/36 四角

*/