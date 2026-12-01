#pragma once

#include "../inc/2D/cpu/mrFlow2D.h"

#include <cstdint>
#include <string>

// 全局单一形状，所有物体共用（组合 A 约束：不旋转、不重叠、上限 kMaxBodies 个）
// FSI（v2）：菱形已移除，仅保留 Circle / Box（Box 格点几何随姿态角旋转）
// 反馈：新增 Rectangle（长方形），Width/Height 可分别自由设置
enum class ObstacleShape
{
	Circle,
	Box,
	Rectangle
};

const int kMaxBodies = 4;

struct RigidBody
{
	float x, y;      // 当前中心位置（格点坐标）
	float vx, vy;    // 壁面速度（每步 = 位移 / stepsPerFrame）
	float tx, ty;    // 目标点（键盘 / 鼠标 / UI 写入）
	float radius;    // 半径；Box 为半宽 = 半高
	bool selected;   // 选中态（拖动高亮 + 面板显示）

	// ---- FSI（v2）新增字段：置于末尾，现有位置初始化不受影响 ----
	float angle = 0.0f;              // 姿态角（弧度，逆时针为正）
	float angularVelocity = 0.0f;    // 角速度（弧度/步）
	float massCoefficient = 1.0f;    // 质量系数（m = mc·ρ0·A，A 为截面积）
	bool fluidAffectsSolid = false;  // 动力学开关：true=流体力驱动，false=运动学目标跟随
	bool gravityEnabled = false;     // 重力开关（仅动力学模式有意义）

	// 反馈：Rectangle（长方形）全宽/全高（格点单位），仅 Rectangle 形状使用；
	// 其余形状保持 0。初始由半径换算（宽 = 高 = 2·radius）。
	float width = 0.0f;
	float height = 0.0f;
};

enum class DemoCaseId
{
	KarmanVortex,
	JetFlow,
	FsiFall     // FSI v2：落体偏转（开启"影响固体"后自然进入涡街模拟）
};

enum class DemoFieldView
{
	VelocityMagnitude,
	Vorticity,
	Smoke       // 烟雾视图：仅显示烟雾状态（被动标量颜色场），不含任何常规流体信息
};

struct DemoCaseDefinition
{
	DemoCaseId id;
	const char* cliName;
	const char* displayName;
	const char* description;
	int nx;
	int ny;
	REAL viscosity;
	REAL initialUx;
	REAL initialUy;
	REAL inletUx;
	REAL inletUy;
	REAL inletPerturbationAmplitude;
	int inletPerturbationPeriod;
	int initialStepsPerFrame;
	float speedColorMax;
	float vorticityColorMax;
	DemoFieldView defaultView;
	bool hasMovableObstacle;
	float obstacleStartX;
	float obstacleStartY;
	float obstacleRadius;
	float obstacleMoveSpeed;
	float obstacleTargetSpeed;
	int jetWidth;

	// ---- FSI（v2）新增字段：置于末尾，现有位置初始化不受影响 ----
	float obstacleGravity = 0.0f;        // 重力加速度（格/步²），0=无重力
	bool obstacleSpringEnabled = false;  // 系泊弹簧开关
	float obstacleSpringStiffness = 0.0f; // 系泊弹簧刚度 k
};

// 运行时预设（功能 3，§4.2）
struct CasePreset
{
	const char* name;   // "Karman", "Jet", "Custom"
	DemoCaseId id;
	DemoCaseDefinition def;  // 默认参数快照
};

// 返回 kCases[] 中对应 id 定义的拷贝（kCases 保持 const，作为"出厂默认值"来源）
DemoCaseDefinition GetDefaultDefinition(DemoCaseId id);
bool ParseDemoCaseName(const std::string& name, DemoCaseId& id);
float GetDemoCaseReynoldsNumber(const DemoCaseDefinition& definition);
const char* GetDemoFieldViewName(DemoFieldView view);

MLLATTICENODE_FLAG GetDemoCaseBaseFlag(
	const DemoCaseDefinition& definition,
	int x,
	int y);

// 边界策略（阶段 3）：把每个算例的"固定域边界分类 + 入口扰动"封装为同一接口，
// 供 GetDemoCaseBaseFlag / RefreshDemoCaseBoundaries 分发；动固体边界
// （RigidBodySystem::ApplyPoses）与静态边界策略在架构上并列，都向流场写边界矩。
struct BoundaryStrategy
{
	// 固定域边界分类：返回 (x, y) 的 base flag（不含动固体覆盖）
	MLLATTICENODE_FLAG (*GetBaseFlag)(
		const DemoCaseDefinition& definition, int x, int y);
	// 入口横向扰动：当前 LBM 步号的入口 ux 增量（Jet 恒 0）
	REAL (*InletPerturbation)(
		const DemoCaseDefinition& definition, int iteration);
};

// 按算例返回边界策略（Karman / Jet；未知 id 回退 Karman）
const BoundaryStrategy& GetBoundaryStrategy(
	const DemoCaseDefinition& definition);

// 格点判据（§1.2）：互不重叠 ⇒ OwnerBodyOfCell 命中唯一，未命中返回 -1。
// FSI（v2）：angle 为物体姿态角——Box/Rectangle 格点绕质心旋转 angle 后判
// 轴对齐矩形，使旋转在格点层面有实际作用（流体看到的形状随姿态角变化）。
// 反馈：width/height 为 Rectangle 全宽/全高（Circle/Box 忽略，传 0 即可）。
bool IsObstacleCell(
	ObstacleShape shape,
	int x,
	int y,
	float cx,
	float cy,
	float radius,
	float angle,
	float width,
	float height);

bool IsAnyObstacleCell(
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape,
	int x,
	int y);

int OwnerBodyOfCell(
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape,
	int x,
	int y);

const char* GetObstacleShapeName(ObstacleShape shape);

// 形状感知的物体重叠判定（请求 1）：圆=欧氏距离、方形=两轴均重叠、菱形=L1 距离
bool BodiesOverlapShape(
	float ax, float ay, float ar,
	float bx, float by, float br,
	ObstacleShape shape);

void WriteMoments2D(
	mrFlow2D* flow,
	int index,
	REAL rho,
	REAL ux,
	REAL uy,
	REAL sxx,
	REAL syy,
	REAL sxy);

void WriteEquilibriumMoments2D(
	mrFlow2D* flow,
	int index,
	REAL rho,
	REAL ux,
	REAL uy);

// 非平衡外推写边界/固体矩：保留相邻流体格点的非平衡应力，替换目标速度
void WriteBoundaryMoments(
	mrFlow2D* flow,
	int boundaryIndex,
	int neighborIndex,
	REAL targetUx,
	REAL targetUy);

void InitializeDemoCase(
	mrFlow2D* flow,
	const DemoCaseDefinition& definition,
	const RigidBody* bodies,
	int bodyCount,
	ObstacleShape shape);

void RefreshDemoCaseBoundaries(
	mrFlow2D* flow,
	const DemoCaseDefinition& definition,
	int iteration);
