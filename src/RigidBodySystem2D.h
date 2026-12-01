#pragma once
#ifndef RIGIDBODYSYSTEM2DH_
#define RIGIDBODYSYSTEM2DH_

// 阶段 2：物体物理模块抽取（《物理模块抽取部分具体实施.md》§2.1）。
// 原 LbmApp 内与物体相关的物理逻辑整体迁入本模块；方法依赖全部参数化
// （flow / definition / solver），不再引用任何 gApp 状态 → 可脱离 GUI 宿主单测。
// 仅 testMrLBM2D.cpp（MSVC /utf-8）包含，不进 nvcc 链，可写中文注释。

#include "../common/colorramp.h"      // Mfree 命名空间，须先于 mrSolver2D.h
#include "LbmCases2D.h"               // RigidBody / kMaxBodies / ObstacleShape / DemoCaseDefinition / 格点判据
#include "../inc/2D/cpu/mrSolver2D.h" // mrSolver2D::UploadCells
#include "../inc/2D/cpu/mrConstantParamsCpu2D.h"  // ex2d_cpu / ey2d_cpu / index2dInv_cpu / w2d_cpu
#include "../inc/2D/gpu/mrDistribution2D.h"       // mlReconstructDistribution2D
#include "../inc/2D/cpu/util2d.h"     // IsFinite / ClampFloat

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

// 运动学上限（原 testMrLBM2D.cpp 匿名常量迁入，源文件已删除同名定义）
// 需求（流固耦合·文档 B1）：速度上限改为可配置成员 wallSpeedLimit（默认与原
// 常量一致 0.25）。文档《矩形阻力各向同性分析与硬币落叶飘落方案评估》R3：
// 固定上限会把动力学落体钉在同一速度 → 横/竖落受力看起来相同。调高上限 +
// 降低粘度（高 Re）后压差阻力占主导，长方体不同面的受力差异才可观察。
// static const float kMaximumWallSpeed 已移除，见 RigidBodySystem::wallSpeedLimit。
static const float kMaximumTargetLead = 1.75f;   // 键盘移动目标点相对当前位置的最大超前量
// FSI（v2）：角速度阻尼系数（每 LBM 步），抑制旋转拖拽自激（见 IntegrateAll）
static const float kAngularDamping = 0.97f;

// 姿态角规范化：夹紧到 [-π, π]（即 -180° ~ 180°）。角度由积分累计可能超出
// 单周期，统一归一化后显示与写入始终落在用户要求的角度范围内（反馈 2）。
inline float NormalizeAngle(float angleRad)
{
	const float kPi = 3.14159265358979323846f;
	const float kTwoPi = 6.28318530717958647692f;
	while (angleRad > kPi)
	{
		angleRad -= kTwoPi;
	}
	while (angleRad < -kPi)
	{
		angleRad += kTwoPi;
	}
	return angleRad;
}

class RigidBodySystem
{
public:
	// ---- 状态（原 LbmApp 成员整体迁入；UI/输入可读，控制输入可写目标点）----
	std::array<RigidBody, kMaxBodies> bodies = {};
	int bodyCount = 0;
	int selectedBody = 0;
	ObstacleShape shape = ObstacleShape::Circle;
	REAL forceX[kMaxBodies] = { 0 };
	REAL forceY[kMaxBodies] = { 0 };
	REAL torque[kMaxBodies] = { 0 };
	bool hasForceSample[kMaxBodies] = { false };
	// 反馈 3：角速度计算开关（true=完整旋转动力学：ω 积分 + 旋转壁面速度 +
	// 碰撞角冲量；false=完全不考虑角速度：ω 恒为 0、姿态角不变、旋转项不计入）。
	// 由 AppGlue 每帧从 gSim.angularVelocityEnabled 同步（UI 复选框）。
	bool angularVelocityEnabled = true;
	// 反馈：碰撞恢复系数 e（墙体反弹 + 物体-物体碰撞共用，0~1）。
	// 默认 0.5（较大阻尼）；1=完全弹性，0=完全吸收。由 AppGlue 每帧从
	// gSim.wallRestitution 同步（UI 滑块）。
	float wallRestitution = 0.5f;
	// 需求（边缘摩擦力）：壁面摩擦系数 μ（0~1，库仑摩擦）。接触时切向
	// 速度向 0 衰减，摩擦冲量上限 μ·法向冲量幅值；默认 0.3。
	// 由 AppGlue 每帧从 gSim.wallFriction 同步（UI 滑块）。
	float wallFriction = 0.3f;
	// 反馈：全局重力系数（格/步²，所有动力学物体共用）。默认 0 = 不考虑重力。
	// 由 AppGlue 每帧从 gSim.gravityCoefficient 同步（UI 滑块）。
	float gravityCoefficient = 0.0f;
	// 需求（流固耦合·文档 B1）：物体速度上限（格/步，动力学钳制 + 运动学限速
	// 共用，默认 0.25）。由面板滑块实时设置，调高可解除 R3 速度饱和，
	// 使高 Re 下落时不同面的压差阻力差异显现（横落 vs 竖落）。
	float wallSpeedLimit = 0.25f;

	// ---- 生命周期 ----
	void ResetForCase(const DemoCaseDefinition& definition)
	{
		bodies.fill({});
		shape = ObstacleShape::Circle;
		bodyCount = definition.hasMovableObstacle ? 1 : 0;
		selectedBody = 0;
		ResetForces();
		if (bodyCount > 0)
		{
			bodies[0] = {
				definition.obstacleStartX,
				definition.obstacleStartY,
				0.0f,
				0.0f,
				definition.obstacleStartX,
				definition.obstacleStartY,
				definition.obstacleRadius,
				true
			};
			// FSI（v2）：预设默认动力学开关——FsiFall 默认开启"影响固体"（落体）。
			// 重力不再自动开启：由全局"重力系数"滑块控制，默认 0（不考虑重力），
			// 用户需要时自行调高（Karman/Jet 保持运动学默认）。
			if (definition.id == DemoCaseId::FsiFall)
			{
				bodies[0].fluidAffectsSolid = true;
			}
			// 反馈：Rectangle 初始宽高由半径换算（宽 = 高 = 2·radius，等价正方形）
			bodies[0].width = 2.0f * definition.obstacleRadius;
			bodies[0].height = 2.0f * definition.obstacleRadius;
		}
	}

	void ResetForces()
	{
		for (int i = 0; i < kMaxBodies; i++)
		{
			forceX[i] = 0.0f;
			forceY[i] = 0.0f;
			torque[i] = 0.0f;
			hasForceSample[i] = false;
		}
	}

	// ---- 物理管线 ----

    struct Bounds { int x0, y0, x1, y1; };

    Bounds SweptBounds(const DemoCaseDefinition& def, const float newX[], const float newY[]) const
    {
        Bounds box{def.nx, def.ny, -1, -1};
        for (int i = 0; i < bodyCount; ++i) {
            const auto& b = bodies[i];
            const float r = Circumradius(b, shape) + 1; // D2Q9 donor halo
            box.x0 = std::min(box.x0, (int)std::floor(std::min(b.x, newX[i]) - r));
            box.y0 = std::min(box.y0, (int)std::floor(std::min(b.y, newY[i]) - r));
            box.x1 = std::max(box.x1, (int)std::ceil(std::max(b.x, newX[i]) + r));
            box.y1 = std::max(box.y1, (int)std::ceil(std::max(b.y, newY[i]) + r));
        }
        box.x0 = std::max(0, box.x0); box.y0 = std::max(0, box.y0);
        box.x1 = std::min(def.nx - 1, box.x1); box.y1 = std::min(def.ny - 1, box.y1);
        return box;
    }

	// 当前姿态全量重分类 + 上传（原 LbmApp::SyncBodiesToFlow）
	void Classify(mrFlow2D* flow, const DemoCaseDefinition& definition, mrSolver2D& solver,
        int teleportedBody = -1, float oldX = 0, float oldY = 0)
	{
		if (flow == NULL)
		{
			return;
		}
		float newX[kMaxBodies] = {};
		float newY[kMaxBodies] = {};
		float wallUx[kMaxBodies] = {};
		float wallUy[kMaxBodies] = {};
		float newAngle[kMaxBodies] = {};
		for (int i = 0; i < bodyCount; i++)
		{
			newX[i] = bodies[i].x;
			newY[i] = bodies[i].y;
			newAngle[i] = bodies[i].angle;
			wallUx[i] = bodies[i].vx;
			wallUy[i] = bodies[i].vy;
		}
        if (teleportedBody >= 0 && teleportedBody < bodyCount) {
            newX[teleportedBody] = oldX;
            newY[teleportedBody] = oldY;
            const Bounds swept = SweptBounds(definition, newX, newY);
            newX[teleportedBody] = bodies[teleportedBody].x;
            newY[teleportedBody] = bodies[teleportedBody].y;
            ApplyPoses(flow, definition, solver, newX, newY, wallUx, wallUy, newAngle, &swept);
            return;
        }
		ApplyPoses(flow, definition, solver, newX, newY, wallUx, wallUy, newAngle);
	}

	// 姿态写入流场：重分类 + 释放格点重构 + 固体壁面速度写边界矩 + 上传
	// （原 LbmApp::ApplyObstaclePoses 主体逐行搬移，含 P2-B 教学注释块）
	// FSI（v2）：newAngle 为候选姿态角；固体格点壁面速度按旋转表面逐格计算
	// u = v_cm + ω×r（ω 取 bodies[i].angularVelocity 当前值）
	void ApplyPoses(
		mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		mrSolver2D& solver,
		const float newX[],
		const float newY[],
		const float wallUx[],
		const float wallUy[],
		const float newAngle[], const Bounds* swept = nullptr)
	{
		const int nx = definition.nx;
		const int ny = definition.ny;
        // Editing can delete, resize or teleport a body before this call. In that
        // path the old geometry is the actual flow mask, so examine the full domain.
        const Bounds box = swept ? *swept : Bounds{0, 0, nx - 1, ny - 1};
        const int w = box.x1 - box.x0 + 1, h = box.y1 - box.y0 + 1;
        std::vector<MLLATTICENODE_FLAG> newFlags(w * h, ML_FLUID);
        auto local = [&](int x, int y) { return (y - box.y0) * w + x - box.x0; };
		std::vector<int> releasedCells;
		bool flagsChanged = false;

		// 先把新姿态写入 bodies：重分类与 owner 反查均基于新位置
		// 反馈 2：姿态角统一夹紧到 [-180°, 180°]（覆盖积分/手动设置全部写入路径）
		for (int i = 0; i < bodyCount; i++)
		{
			bodies[i].x = newX[i];
			bodies[i].y = newY[i];
			bodies[i].vx = wallUx[i];
			bodies[i].vy = wallUy[i];
			bodies[i].angle = NormalizeAngle(newAngle[i]);
		}

        // All three cases have a fluid interior. Rebuild the fixed perimeter first,
        // then rasterize each body only inside its conservative bounding square.
        for (int x = box.x0; x <= box.x1; ++x) {
            if (box.y0 == 0) newFlags[local(x, 0)] = GetDemoCaseBaseFlag(definition, x, 0);
            if (box.y1 == ny - 1) newFlags[local(x, ny-1)] = GetDemoCaseBaseFlag(definition, x, ny-1);
        }
        for (int y = box.y0; y <= box.y1; ++y) {
            if (box.x0 == 0) newFlags[local(0, y)] = GetDemoCaseBaseFlag(definition, 0, y);
            if (box.x1 == nx - 1) newFlags[local(nx-1, y)] = GetDemoCaseBaseFlag(definition, nx-1, y);
        }
        for (int i = 0; i < bodyCount; ++i) {
            const RigidBody& body = bodies[i];
            const float r = Circumradius(body, shape);
            const int x0 = std::max(0, (int)std::floor(body.x - r));
            const int x1 = std::min(nx - 1, (int)std::ceil(body.x + r));
            const int y0 = std::max(0, (int)std::floor(body.y - r));
            const int y1 = std::min(ny - 1, (int)std::ceil(body.y + r));
            for (int y = y0; y <= y1; ++y) for (int x = x0; x <= x1; ++x) {
                if (IsObstacleCell(shape, x, y, body.x, body.y, body.radius,
                    body.angle, body.width, body.height)) newFlags[local(x, y)] = ML_SOLID;
            }
        }
        std::vector<int> deferredFluid;
        for (int y = box.y0; y <= box.y1; ++y) for (int x = box.x0; x <= box.x1; ++x) {
            const int idx = y * nx + x;
            const auto next = newFlags[local(x, y)];
            if (flow->flag[idx] == next) continue;
            flagsChanged = true;
            // Leave released nodes marked solid until their entire donor layer is ready.
            if (flow->flag[idx] == ML_SOLID) releasedCells.push_back(idx);
            else if (next == ML_FLUID) deferredFluid.push_back(idx);
            else flow->flag[idx] = next;
        }

		// Promote donors only after the entire layer is filled.
		std::vector<int> pending = releasedCells;
		while (!pending.empty()) {
			std::vector<int> filled, remaining;
			for (int idx : pending) {
				Moments2D m;
				if (AverageNeighborMoments(flow, idx % nx, idx / nx, m)) {
					WriteMoments2D(flow, idx, m.rho, m.ux, m.uy, m.sxx, m.syy, m.sxy);
					filled.push_back(idx);
				} else {
					remaining.push_back(idx);
				}
			}
			if (filled.empty()) {
				for (int idx : remaining) WriteEquilibriumMoments2D(flow, idx, 1, 0, 0);
				break;
			}
			for (int idx : filled) flow->flag[idx] = newFlags[local(idx % nx, idx / nx)];
			pending.swap(remaining);
		}
		for (int idx : releasedCells) flow->flag[idx] = newFlags[local(idx % nx, idx / nx)];
        for (int idx : deferredFluid) flow->flag[idx] = ML_FLUID;
        RefreshSolidMoments(flow, definition, solver, releasedCells, flagsChanged, swept != nullptr);
	}

	void RefreshSolidMoments(mrFlow2D* flow, const DemoCaseDefinition& def, mrSolver2D& solver,
		std::vector<int>& touched, bool flagsChanged, bool localFlags = false)
	{
		for (int i = 0; i < bodyCount; ++i) {
			const RigidBody& body = bodies[i];
			const float radius = Circumradius(body, shape);
			const int x0 = std::max(0, (int)std::floor(body.x - radius));
			const int x1 = std::min(def.nx - 1, (int)std::ceil(body.x + radius));
			const int y0 = std::max(0, (int)std::floor(body.y - radius));
			const int y1 = std::min(def.ny - 1, (int)std::ceil(body.y + radius));
			for (int y = y0; y <= y1; ++y) for (int x = x0; x <= x1; ++x) {
				const int idx = y * def.nx + x;
				if (flow->flag[idx] != ML_SOLID ||
					OwnerBodyOfCell(bodies.data(), bodyCount, shape, x, y) != i) continue;
				REAL density = 0, nxx = 0, nyy = 0, nxy = 0;
				int donors = 0;
				for (int d = 1; d < 9; ++d) {
					const int px = x + (int)ex2d_cpu[d], py = y + (int)ey2d_cpu[d];
					if (px < 0 || px >= def.nx || py < 0 || py >= def.ny) continue;
					const int j = py * def.nx + px;
					if (flow->flag[j] != ML_FLUID) continue;
					const Moments2D m = flow->Moments(j);
					if (!AreMomentsUsable(m)) continue;
					density += m.rho;
					nxx += m.sxx - m.ux*m.ux;
					nyy += m.syy - m.uy*m.uy;
					nxy += m.sxy - m.ux*m.uy;
					++donors;
				}
				if (donors) {
					const REAL u = body.vx - body.angularVelocity * (y - body.y);
					const REAL v = body.vy + body.angularVelocity * (x - body.x);
					WriteMoments2D(flow, idx, density/donors, u, v,
						u*u+nxx/donors, v*v+nyy/donors, u*v+nxy/donors);
				} else {
					WriteMoments2D(flow, idx, 1, 0, 0, 0, 0, 0);
				}
				touched.push_back(idx);
			}
		}
		solver.UploadCells(0, touched, flagsChanged, localFlags);
	}

	// 动量交换法计算物体受力/力矩 + 每物体独立平滑滤波
	// （原 LbmApp::ComputeSolidLoads 主体逐行搬移）
	void ComputeLoads(mrFlow2D* flow, const DemoCaseDefinition& definition)
	{
		if (bodyCount == 0)
		{
			ResetForces();
			return;
		}

		REAL rawForceX[kMaxBodies] = { 0 };
		REAL rawForceY[kMaxBodies] = { 0 };
		REAL rawTorque[kMaxBodies] = { 0 };
		const int nx = definition.nx;
		const int ny = definition.ny;

		int minX = nx, minY = ny, maxX = 0, maxY = 0;
		for (int i = 0; i < bodyCount; ++i) {
			const auto& b = bodies[i];
			const float r = Circumradius(b, shape) + 1;
			minX = std::min(minX, (int)std::floor(b.x-r)); maxX = std::max(maxX, (int)std::ceil(b.x+r));
			minY = std::min(minY, (int)std::floor(b.y-r)); maxY = std::max(maxY, (int)std::ceil(b.y+r));
		}
		for (int y = std::max(1, minY); y <= std::min(ny-2, maxY); ++y)
		{
			for (int x = std::max(1, minX); x <= std::min(nx-2, maxX); ++x)
			{
				const int index = y * nx + x;
				if (flow->flag[index] != ML_FLUID)
				{
					continue;
				}

				const Moments2D fluidMoments = flow->Moments(index);
				if (!AreMomentsUsable(fluidMoments))
				{
					continue;
				}

				for (int direction = 1; direction < 9; direction++)
				{
					const int sourceX = x - (int)ex2d_cpu[direction];
					const int sourceY = y - (int)ey2d_cpu[direction];
					const int source = sourceY * nx + sourceX;
					if (flow->flag[source] != ML_SOLID)
					{
						continue;
					}

					// 反查所属物体；非物体固体格点（owner == -1）不算入任何物体受力
					const int owner = OwnerBodyOfCell(
						bodies.data(), bodyCount, shape,
						sourceX, sourceY);
					if (owner < 0 || owner >= kMaxBodies)
					{
						continue;
					}

					const Moments2D solidMoments = flow->Moments(source);
					const int inverse = index2dInv_cpu[direction];
					const REAL outgoing =
						ReconstructDistribution(fluidMoments, inverse);
					const REAL incoming =
						ReconstructDistribution(solidMoments, direction);
					const REAL forceX =
						outgoing * (ex2d_cpu[inverse] - solidMoments.ux) -
						incoming * (ex2d_cpu[direction] - solidMoments.ux);
					const REAL forceY =
						outgoing * (ey2d_cpu[inverse] - solidMoments.uy) -
						incoming * (ey2d_cpu[direction] - solidMoments.uy);
					const REAL boundaryX =
						(REAL)x - 0.5f * ex2d_cpu[direction];
					const REAL boundaryY =
						(REAL)y - 0.5f * ey2d_cpu[direction];

					rawForceX[owner] += forceX;
					rawForceY[owner] += forceY;
					// 力矩参考点为物体自身中心
					rawTorque[owner] +=
						(boundaryX - bodies[owner].x) * forceY -
						(boundaryY - bodies[owner].y) * forceX;
				}
			}
		}

		// 每物体独立平滑滤波；新添加/重置的物体首帧 blend = 1
		for (int i = 0; i < bodyCount; i++)
		{
			const float blend = hasForceSample[i] ? 0.15f : 1.0f;
			forceX[i] += blend * ((float)rawForceX[i] - forceX[i]);
			forceY[i] += blend * ((float)rawForceY[i] - forceY[i]);
			torque[i] += blend * ((float)rawTorque[i] - torque[i]);
			hasForceSample[i] = true;
		}
	}

	// FSI（v2）总积分器：逐物体按模式分派（动力学 / 运动学）+ 两两碰撞校验 + 姿态写入。
	// 替代原 IntegrateKinematic：全运动学（fluidAffectsSolid == false）时行为与其逐位一致。
	void IntegrateAll(
		mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		mrSolver2D& solver,
		int stepsPerFrame, bool readCoupling = false)
	{
		if (bodyCount == 0)
		{
			if (readCoupling) solver.DownloadCouplingMoments(0, 0, 0, -1, -1);
			return;
		}

		float newX[kMaxBodies];
		float newY[kMaxBodies];
		float wallUx[kMaxBodies];
		float wallUy[kMaxBodies];
		float newAngle[kMaxBodies];
		bool anyMove = false;

		for (int i = 0; i < bodyCount; i++)
		{
			if (!angularVelocityEnabled) bodies[i].angularVelocity = 0;
			const RigidBody& body = bodies[i];
			if (body.fluidAffectsSolid)
			{
				// ---- 动力学分支：受力积分（前向欧拉，dt = stepsPerFrame）----
				// F = F_fluid + F_gravity + F_spring（FSI 设计 §3.2）
				const float mass = MassOfBody(body, shape);
				const float invMass = (mass > 1.0e-6f) ? 1.0f / mass : 0.0f;
				float fx = forceX[i];
				float fy = forceY[i];
				if (definition.obstacleSpringEnabled)
				{
					const float k = definition.obstacleSpringStiffness;
					fx -= k * (body.x - definition.obstacleStartX);
					fy -= k * (body.y - definition.obstacleStartY);
				}
				// 反馈：重力系数直接作用于 y 轴加速度（格/步²，UI 滑块，默认 0 =
				// 不考虑重力），方向向下（y 减小），与质量/流体力/弹簧完全解耦。
				float vx = body.vx + fx * invMass * (float)stepsPerFrame;
				float vy = body.vy + fy * invMass * (float)stepsPerFrame -
					gravityCoefficient * (float)stepsPerFrame;
				ClampSpeed(vx, vy);   // 速度夹紧（复用运动学上限，防发散）
				newX[i] = body.x + vx * (float)stepsPerFrame;
				newY[i] = body.y + vy * (float)stepsPerFrame;
				wallUx[i] = vx;
				wallUy[i] = vy;

				// FSI（v2）旋转：α = τ/I，ω += α·dt，θ += ω·dt（FSI 设计 §3.3）
				float omega = angularVelocityEnabled ? body.angularVelocity : 0.0f;
				const float inertia = InertiaOfBody(body, shape);
				if (angularVelocityEnabled && inertia > 1.0e-6f)
				{
					omega += (torque[i] / inertia) * (float)stepsPerFrame;
					// 角速度阻尼：抑制旋转拖拽正反馈（旋转壁面速度拖带流体 →
					// 力矩同向放大 → ω 自激，表现为物体突然快速绕圈）。物理上
					// 等效流体对旋转的粘性阻力，每 LBM 步保留 kAngularDamping。
					omega *= kAngularDamping;
					// 角速度夹紧：表面线速度不超过 wallSpeedLimit
					const float omegaMax =
						wallSpeedLimit / Circumradius(body, shape);
					omega = ClampFloat(omega, -omegaMax, omegaMax);
				}
				bodies[i].angularVelocity = omega;
				// 反馈 3：关闭角速度计算时角度不自动旋转（姿态由手动 Angle 设定）
				// 反馈 2：角度规范化到 [-180°, 180°]
				newAngle[i] = angularVelocityEnabled
					? NormalizeAngle(body.angle + omega * (float)stepsPerFrame)
					: body.angle;
				anyMove = true;
			}
			else
			{
				// ---- 运动学分支：目标点限速（原 IntegrateKinematic 单物体逻辑）----
				const float dx = body.tx - body.x;
				const float dy = body.ty - body.y;
				const float distance = sqrtf(dx * dx + dy * dy);
				if (distance <= 1.0e-5f)
				{
					newX[i] = body.x;
					newY[i] = body.y;
					newAngle[i] = body.angle;
					wallUx[i] = 0.0f;
					wallUy[i] = 0.0f;
					// 位移≈0 但速度非 0 → 仍需调用一次把壁面速度归零
					if (fabsf(body.vx) > 1.0e-6f ||
						fabsf(body.vy) > 1.0e-6f)
					{
						anyMove = true;
					}
					continue;
				}

				const float maxDisplacement = std::min(
					definition.obstacleMoveSpeed,
					wallSpeedLimit * (float)stepsPerFrame);
				const float displacement = std::min(distance, maxDisplacement);
				const float moveX = dx / distance * displacement;
				const float moveY = dy / distance * displacement;
				newX[i] = body.x + moveX;
				newY[i] = body.y + moveY;
				newAngle[i] = body.angle;
				wallUx[i] = moveX / (float)stepsPerFrame;
				wallUy[i] = moveY / (float)stepsPerFrame;
				anyMove = true;
			}
		}

		// FSI（v2）刚体碰撞（动量/角动量守恒，FSI 设计 §4；恢复系数 wallRestitution）。
		// Circles use center distance; rectangles use both pairs of face normals.
		// 双运动学对保持原"放弃移动"（由键盘驱动、无质量概念）。
		for (int pass = 0; pass < 2; pass++)
		{
			for (int i = 0; i < bodyCount; i++)
			{
				for (int j = i + 1; j < bodyCount; j++)
				{
					const bool dynamicI = bodies[i].fluidAffectsSolid;
					const bool dynamicJ = bodies[j].fluidAffectsSolid;
					float nx, ny, cx, cy, penetration;
					if (!PairContact(bodies[i], bodies[j], shape,
						newX[i], newY[i], newAngle[i], newX[j], newY[j], newAngle[j],
						nx, ny, cx, cy, penetration)) continue;
					if (!dynamicI && !dynamicJ) {
						if (penetration > 0) {
							newX[i] = bodies[i].x; newY[i] = bodies[i].y;
							newX[j] = bodies[j].x; newY[j] = bodies[j].y;
							wallUx[i] = wallUy[i] = wallUx[j] = wallUy[j] = 0;
						}
						continue;
					}
					const float rxi = cx - newX[i];
					const float ryi = cy - newY[i];
					const float rxj = cx - newX[j];
					const float ryj = cy - newY[j];
					// 接触点线速度 u = v + ω×r，法向相对速度
					const float wI = bodies[i].angularVelocity;
					const float wJ = bodies[j].angularVelocity;
					const float uix = wallUx[i] - wI * ryi;
					const float uiy = wallUy[i] + wI * rxi;
					const float ujx = wallUx[j] - wJ * ryj;
					const float ujy = wallUy[j] + wJ * rxj;
					const float vn = (ujx - uix) * nx + (ujy - uiy) * ny;
					// 质量/惯量逆（运动学物体 → 0）
					const float invMA = dynamicI ? 1.0f / MassOfBody(bodies[i], shape) : 0.0f;
					const float invMB = dynamicJ ? 1.0f / MassOfBody(bodies[j], shape) : 0.0f;
					const float invIA = dynamicI && angularVelocityEnabled ? 1.0f / InertiaOfBody(bodies[i], shape) : 0.0f;
					const float invIB = dynamicJ && angularVelocityEnabled ? 1.0f / InertiaOfBody(bodies[j], shape) : 0.0f;
					// 2D 叉积 r×n
					const float rnA = rxi * ny - ryi * nx;
					const float rnB = rxj * ny - ryj * nx;
					const float denom = invMA + invMB +
						rnA * rnA * invIA + rnB * rnB * invIB;
					if (denom < 1.0e-9f)
					{
						continue;
					}
					const float impulse = (1.0f + wallRestitution) * std::min(vn, 0.0f) / denom;
					if (dynamicI)
					{
						wallUx[i] += impulse * nx * invMA;
						wallUy[i] += impulse * ny * invMA;
						bodies[i].angularVelocity += rnA * impulse * invIA;
					}
					if (dynamicJ)
					{
						wallUx[j] -= impulse * nx * invMB;
						wallUy[j] -= impulse * ny * invMB;
						bodies[j].angularVelocity -= rnB * impulse * invIB;
					}
					// 位置分离（按质量反比；运动学物体不移动）
					const float invMassSum = invMA + invMB;
					if (dynamicI)
					{
						newX[i] -= nx * penetration * (invMA / invMassSum);
						newY[i] -= ny * penetration * (invMA / invMassSum);
					}
					if (dynamicJ)
					{
						newX[j] += nx * penetration * (invMB / invMassSum);
						newY[j] += ny * penetration * (invMB / invMassSum);
					}
				}
			}
		}

		// 反馈（高速/碰撞错误修复）：碰撞冲量可能把速度推到 wallSpeedLimit 之上，
		// 若不重新夹紧，超限壁面速度会写入固体边界矩 → 动量交换误差 → 数值发散
		// （物体异常跳动/穿模）。所有碰撞修改过的速度统一在此夹紧到上限。
		for (int i = 0; i < bodyCount; i++)
		{
			ClampSpeed(wallUx[i], wallUy[i]);
		}

		// FSI（v2）域边界约束（FSI 设计 §5）：动力学物体按恢复系数反弹
		// （wallRestitution，默认 0.5 较大阻尼），运动学物体位置钳制
		// （目标点已被 UI clamp，正常不越界）。
		ClampToDomain(newX, newY, wallUx, wallUy, definition);

		// 碰撞可能已修改角速度：用最终 ω 重算姿态角（FSI v2）。
		// 反馈 3：关闭角速度计算时，碰撞产生的角冲量一并丢弃——ω 恒为 0、
		// 姿态角保持（旋转不参与任何动力学/壁面速度/调试读数）。
		// 反馈 2：角度规范化到 [-180°, 180°]。
		for (int i = 0; i < bodyCount; i++)
		{
			if (bodies[i].fluidAffectsSolid)
			{
				if (angularVelocityEnabled)
				{
					newAngle[i] = NormalizeAngle(bodies[i].angle +
						bodies[i].angularVelocity * (float)stepsPerFrame);
				}
				else
				{
					bodies[i].angularVelocity = 0.0f;
					newAngle[i] = bodies[i].angle;
				}
			}
		}

		ResolveOverlapTargets();

        const Bounds swept = SweptBounds(definition, newX, newY);
        if (readCoupling)
            solver.DownloadCouplingMoments(0, swept.x0, swept.y0, swept.x1, swept.y1);

		if (anyMove)
		{
			ApplyPoses(flow, definition, solver, newX, newY, wallUx, wallUy, newAngle, &swept);
		} else {
			std::vector<int> touched;
			RefreshSolidMoments(flow, definition, solver, touched, false);
		}
	}

	// §2.3 补足：目标点两两互不重叠校验（失败则拒绝本次目标更新）
	// 请求 1：目标点重叠校验。原实现会把两个目标点沿连线互相"推回"，
	// 拖动 A 到 B 上时会连带推动 B 的目标 → B 进入移动状态（bug）。
	// 现改为：目标重叠 → 拒绝本次目标更新（目标复位到当前位置），
	// 不产生任何推动移动；实际运动还受 IntegrateKinematic 候选位置校验拦截。
	void ResolveOverlapTargets()
	{
		for (int i = 0; i < bodyCount; i++)
		{
			for (int j = i + 1; j < bodyCount; j++)
			{
				RigidBody& bi = bodies[i];
				RigidBody& bj = bodies[j];
				float nx, ny, cx, cy, depth;
				if (PairContact(bi, bj, shape, bi.tx, bi.ty, bi.angle, bj.tx, bj.ty, bj.angle,
					nx, ny, cx, cy, depth) && depth > 0)
				{
					bi.tx = bi.x;
					bi.ty = bi.y;
					bj.tx = bj.x;
					bj.ty = bj.y;
				}
			}
		}
	}

	// ---- 控制输入 → 目标（键盘；原 LbmApp::UpdateObstacleTarget）----
	void UpdateTargetFromKeys(
		const DemoCaseDefinition& definition,
		bool moveLeft, bool moveRight, bool moveUp, bool moveDown)
	{
		if (bodyCount == 0 || selectedBody < 0 ||
			selectedBody >= bodyCount)
		{
			return;
		}

		float dx = 0.0f;
		float dy = 0.0f;
		if (moveLeft) dx -= 1.0f;
		if (moveRight) dx += 1.0f;
		if (moveDown) dy -= 1.0f;
		if (moveUp) dy += 1.0f;
		if (dx == 0.0f && dy == 0.0f)
		{
			return;
		}

		RigidBody& body = bodies[selectedBody];
		const float length = sqrtf(dx * dx + dy * dy);
		dx = dx / length * definition.obstacleTargetSpeed;
		dy = dy / length * definition.obstacleTargetSpeed;

		const float margin = body.radius + 2.0f;
		body.tx = ClampFloat(
			body.tx + dx,
			margin,
			(float)definition.nx - margin - 1.0f);
		body.ty = ClampFloat(
			body.ty + dy,
			margin,
			(float)definition.ny - margin - 1.0f);

		const float leadX = body.tx - body.x;
		const float leadY = body.ty - body.y;
		const float lead = sqrtf(leadX * leadX + leadY * leadY);
		if (lead > kMaximumTargetLead)
		{
			body.tx = body.x + leadX / lead * kMaximumTargetLead;
			body.ty = body.y + leadY / lead * kMaximumTargetLead;
		}
	}

	// ---- 放置 / 选择（原 LbmApp 方法直接搬移）----

	// §2.5 候选位置校验：与现有物体当前位置（而非目标 tx/ty）距离校验
	bool CanPlaceBody(
		const DemoCaseDefinition& definition,
		float x, float y, float radius) const
	{
		if (bodyCount >= kMaxBodies)
		{
			return false;
		}
		if (!(radius > 0.0f) || 2.0f * radius + 2.0f >
			(float)std::min(definition.nx, definition.ny))
		{
			return false;
		}
		const float margin = radius + 2.0f;
		if (x < margin || x > (float)definition.nx - margin - 1.0f ||
			y < margin || y > (float)definition.ny - margin - 1.0f)
		{
			return false;
		}
		for (int j = 0; j < bodyCount; j++)
		{
			const RigidBody& b = bodies[j];
			// 请求 1：形状感知碰撞（+1 安全间距，避免贴着放置后格点接壤）
			if (BodiesOverlapShape(
				x, y, radius + 1.0f,
				b.x, b.y, b.radius + 1.0f,
				shape))
			{
				return false;
			}
		}
		return true;
	}

	// 请求 4 修正：放大/缩小交互的合法性校验——半径调整后不得越界或与
	// 其他物体重合（缩小永远合法，放大受此约束）。校验基于当前位置 x/y。
	bool CanResizeBody(
		const DemoCaseDefinition& definition,
		int index, float newRadius) const
	{
		if (index < 0 || index >= bodyCount)
		{
			return false;
		}
		const float minRadius = 2.0f;    // 与面板 Radius 滑块下限一致
		const float maxRadius = 20.0f;   // 与面板 Radius 滑块上限一致
		if (!(newRadius >= minRadius) || !(newRadius <= maxRadius))
		{
			return false;
		}
		// 越界校验：放大后物体（含 2 格安全间距）必须仍留在流场内
		const float margin = newRadius + 2.0f;
		if (bodies[index].x < margin ||
			bodies[index].x > (float)definition.nx - margin - 1.0f ||
			bodies[index].y < margin ||
			bodies[index].y > (float)definition.ny - margin - 1.0f)
		{
			return false;
		}
		// 重叠校验：与其余物体按全局形状判定（+1 安全间距，同 CanPlaceBody）
		for (int j = 0; j < bodyCount; j++)
		{
			if (j == index)
			{
				continue;
			}
			if (BodiesOverlapShape(
				bodies[index].x, bodies[index].y, newRadius + 1.0f,
				bodies[j].x, bodies[j].y, bodies[j].radius + 1.0f,
				shape))
			{
				return false;
			}
		}
		return true;
	}

	// 反馈（Rectangle）：宽高调整的合法性校验——新外接半径（√(w²+h²)/2）不得
	// 越界或与其他物体重合（同 CanResizeBody 逻辑，但不适用半径上限约束）。
	bool CanResizeBodyRect(
		const DemoCaseDefinition& definition,
		int index, float newWidth, float newHeight) const
	{
		if (index < 0 || index >= bodyCount)
		{
			return false;
		}
		const float w = std::max(newWidth, 2.0f);
		const float h = std::max(newHeight, 2.0f);
		const float rc = 0.5f * sqrtf(w * w + h * h);
		const float margin = rc + 2.0f;
		if (bodies[index].x < margin ||
			bodies[index].x > (float)definition.nx - margin - 1.0f ||
			bodies[index].y < margin ||
			bodies[index].y > (float)definition.ny - margin - 1.0f)
		{
			return false;
		}
		for (int j = 0; j < bodyCount; j++)
		{
			if (j == index)
			{
				continue;
			}
			if (BodiesOverlapShape(
				bodies[index].x, bodies[index].y, rc + 1.0f,
				bodies[j].x, bodies[j].y, bodies[j].radius + 1.0f,
				shape))
			{
				return false;
			}
		}
		return true;
	}

	// §2.5 添加物体：重叠校验失败返回 false（UI 提示且不添加）
	bool AddBodyAt(
		mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		mrSolver2D& solver,
		float x, float y, float radius)
	{
		if (!CanPlaceBody(definition, x, y, radius))
		{
			return false;
		}
		const int index = bodyCount;
		bodies[index] = {
			x, y, 0.0f, 0.0f, x, y, radius, false
		};
		// 反馈：新增物体也初始化 Rectangle 宽高（= 2·radius，等价正方形），
		// 否则 Rectangle 形状下添加的物体宽高为 0 → 无固体格点（看不见/不参与）。
		bodies[index].width = 2.0f * radius;
		bodies[index].height = 2.0f * radius;
		bodyCount++;
		forceX[index] = forceY[index] = torque[index] = 0.0f;
		hasForceSample[index] = false;
		SelectBody(index);
		Classify(flow, definition, solver);
		return true;
	}

	// §2.5 删除物体：换位删除 + 维护选中态（bodyCount == 0 时 selectedBody = -1）
	void RemoveBody(
		mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		mrSolver2D& solver,
		int index)
	{
		if (bodyCount == 0 || index < 0 || index >= bodyCount)
		{
			return;
		}
		const int last = bodyCount - 1;
		bodies[index] = bodies[last];
		forceX[index] = forceX[last];
		forceY[index] = forceY[last];
		torque[index] = torque[last];
		hasForceSample[index] = hasForceSample[last];
		forceX[last] = forceY[last] = torque[last] = 0;
		hasForceSample[last] = false;
		if (selectedBody == last) selectedBody = index;
		bodyCount--;
		if (bodyCount == 0)
		{
			selectedBody = -1;
			Classify(flow, definition, solver);   // 释放被删物体的全部固体格点
			return;
		}
		if (selectedBody >= bodyCount)
		{
			selectedBody = bodyCount - 1;
		}
		SelectBody(selectedBody);
		Classify(flow, definition, solver);
	}

	// 重建 selected 标志（仅 selectedBody 为 true）
	void SelectBody(int index)
	{
		selectedBody = index;
		for (int i = 0; i < bodyCount; i++)
		{
			bodies[i].selected = (i == index);
		}
	}

	// §2.5 Tab 循环切换选中物体
	void CycleSelection()
	{
		if (bodyCount == 0)
		{
			return;
		}
		SelectBody((selectedBody + 1) % bodyCount);
	}

	// §3.2 命中检测：从后往前遍历（后添加者优先），容差 radius + 3 格
	int PickBody(float gx, float gy) const
	{
		for (int i = bodyCount - 1; i >= 0; i--)
		{
			const RigidBody& b = bodies[i];
			const float dx = gx - b.x;
			const float dy = gy - b.y;
			const float reach = b.radius + 3.0f;
			if (dx * dx + dy * dy <= reach * reach)
			{
				return i;
			}
		}
		return -1;
	}

	// §4.1 数据同源：UI 改 bodies[0] 半径/中心时同步 definition（Re 显示不失真）
	void SyncBodyToDefinition(DemoCaseDefinition& definition) const
	{
		if (bodyCount > 0)
		{
			definition.obstacleRadius = bodies[0].radius;
			definition.obstacleStartX = bodies[0].x;
			definition.obstacleStartY = bodies[0].y;
		}
	}

	// FSI（v2）调试读数：当前合成加速度（格/步²，含流体+重力+弹簧）与
	// 角加速度（弧度/步²）。运动学物体（fluidAffectsSolid == false）返回 0。
	// 供选中物体面板显示，帮助调参（质量系数、重力、弹簧的即时效果）。
	void DebugReadouts(
		int index,
		const DemoCaseDefinition& definition,
		float& ax,
		float& ay,
		float& alpha) const
	{
		ax = 0.0f;
		ay = 0.0f;
		alpha = 0.0f;
		if (index < 0 || index >= bodyCount)
		{
			return;
		}
		const RigidBody& body = bodies[index];
		if (!body.fluidAffectsSolid)
		{
			return;
		}
		const float mass = MassOfBody(body, shape);
		if (mass > 1.0e-6f)
		{
			float fx = forceX[index];
			float fy = forceY[index];
			if (definition.obstacleSpringEnabled)
			{
				const float k = definition.obstacleSpringStiffness;
				fx -= k * (body.x - definition.obstacleStartX);
				fy -= k * (body.y - definition.obstacleStartY);
			}
			ax = fx / mass;
			// 反馈：重力直接作用于 y 轴加速度（方向向下），与积分一致
			ay = fy / mass - gravityCoefficient;
		}
		const float inertia = InertiaOfBody(body, shape);
		// 反馈 3：关闭角速度计算时角加速度读数恒为 0（面板据此隐藏相关调试信息）
		alpha = (!angularVelocityEnabled || inertia <= 1.0e-6f)
			? 0.0f
			: torque[index] / inertia;
	}

private:
	// ---- 私有纯函数（原 LbmApp 匿名命名空间迁入，仅物理方法使用）----

	// 需求（流固耦合·文档 B1）：按模长夹紧速度向量，上限取实例成员
	// wallSpeedLimit（原静态 kMaximumWallSpeed 常量，现可调）
	void ClampSpeed(float& vx, float& vy)
	{
		const float speed = sqrtf(vx * vx + vy * vy);
		if (speed > wallSpeedLimit)
		{
			const float scale = wallSpeedLimit / speed;
			vx *= scale;
			vy *= scale;
		}
	}

	// 需求（边缘摩擦力）：圆形碰撞的库仑摩擦——法向速度已按恢复系数反弹，
	// 对切向速度施加摩擦冲量（向 0 衰减），冲量上限 μ·(1+e)·|vn|（单位质量）。
	void ApplyCircleWallFriction(float vn, float& tangential)
	{
		if (wallFriction <= 0.0f)
		{
			return;
		}
		const float frictionLimit =
			wallFriction * (1.0f + wallRestitution) * fabsf(vn);
		const float jt =
			std::max(-frictionLimit, std::min(frictionLimit, -tangential));
		tangential += jt;
	}

	// 需求（长方体边界贴合）：物体 4 个几何角（格点连续坐标，含旋转）——
	// 与 IsObstacleCell 同旋转约定（+angle 逆时针），供边界穿透检测使用。
	static void ComputeRectCorners(
		const RigidBody& body,
		ObstacleShape bodyShape,
		float centerX,
		float centerY,
		float corners[4][2])
	{
		const bool isRect = (bodyShape == ObstacleShape::Rectangle);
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
		corners[0][0] = centerX + dx1; corners[0][1] = centerY + dy1;
		corners[1][0] = centerX + dx2; corners[1][1] = centerY + dy2;
		corners[2][0] = centerX + dx3; corners[2][1] = centerY + dy3;
		corners[3][0] = centerX + dx4; corners[3][1] = centerY + dy4;
	}

	// One normal contact per pair. Oriented rectangles use the separating-axis
	// test. Clip the incident support feature to the reference face for torque.
	static bool PairContact(const RigidBody& a, const RigidBody& b, ObstacleShape shape,
		float ax, float ay, float angleA, float bx, float by, float angleB,
		float& nx, float& ny, float& cx, float& cy, float& depth)
	{
		const float dx = bx - ax, dy = by - ay;
		if (shape == ObstacleShape::Circle) {
			const float distance = std::hypot(dx, dy);
			depth = a.radius + b.radius - distance;
			if (depth < 0) return false;
			nx = distance > 1e-6f ? dx / distance : 1;
			ny = distance > 1e-6f ? dy / distance : 0;
			cx = ax + (a.radius - depth/2) * nx;
			cy = ay + (a.radius - depth/2) * ny;
			return true;
		}
		const float angles[] = {angleA, angleB};
		float axes[4][2];
		float corners[2][4][2];
		RigidBody poseA = a, poseB = b;
		poseA.angle = angleA; poseB.angle = angleB;
		ComputeRectCorners(poseA, shape, ax, ay, corners[0]);
		ComputeRectCorners(poseB, shape, bx, by, corners[1]);
		for (int k = 0; k < 2; ++k) {
			const float c = std::cos(angles[k]), s = std::sin(angles[k]);
			axes[2*k][0] = c; axes[2*k][1] = s;
			axes[2*k+1][0] = -s; axes[2*k+1][1] = c;
		}
		depth = std::numeric_limits<float>::max();
		float supportA = 0, supportB = 0;
		int reference = 0;
		for (int k = 0; k < 4; ++k) {
			float x = axes[k][0], y = axes[k][1];
			if (dx*x + dy*y < 0) { x = -x; y = -y; }
			float hi = -std::numeric_limits<float>::max(), lo = -hi;
			for (int c = 0; c < 4; ++c) {
				hi = std::max(hi, x*corners[0][c][0] + y*corners[0][c][1]);
				lo = std::min(lo, x*corners[1][c][0] + y*corners[1][c][1]);
			}
			if (hi < lo) return false;
			if (hi - lo < depth) {
				depth = hi - lo; nx = x; ny = y;
				supportA = hi; supportB = lo; reference = k/2;
			}
		}
		float low[2], high[2];
		for (int k = 0; k < 2; ++k) {
			low[k] = std::numeric_limits<float>::max(); high[k] = -low[k];
			for (const auto& p : corners[k]) {
				if (std::abs(p[0]*nx + p[1]*ny - (k == 0 ? supportA : supportB)) > 1e-4f) continue;
				const float tangent = -p[0]*ny + p[1]*nx;
				low[k] = std::min(low[k], tangent); high[k] = std::max(high[k], tangent);
			}
		}
		const int incident = 1-reference;
		const float t = 0.5f * (std::clamp(low[incident], low[reference], high[reference]) +
			std::clamp(high[incident], low[reference], high[reference]));
		const float n = 0.5f * (supportA + supportB);
		cx = nx*n - ny*t; cy = ny*n + nx*t;
		return true;
	}

	// FSI（v2）：物体有效质量 m = massCoefficient · ρ0 · A（ρ0 ≈ 1 晶格密度）
	static float AreaOfBody(const RigidBody& body, ObstacleShape bodyShape)
	{
		switch (bodyShape)
		{
		case ObstacleShape::Box:
		{
			const float side = 2.0f * body.radius;
			return side * side;
		}
		case ObstacleShape::Rectangle:
		{
			const float w = std::max(body.width, 2.0f);
			const float h = std::max(body.height, 2.0f);
			return w * h;
		}
		case ObstacleShape::Circle:
		default:
			return 3.14159265358979323846f * body.radius * body.radius;
		}
	}

	static float MassOfBody(const RigidBody& body, ObstacleShape bodyShape)
	{
		// 质量系数下限保护（旧存档缺字段时可能为 0）
		return AreaOfBody(body, bodyShape) * std::max(body.massCoefficient, 0.1f);
	}

	// FSI（v2）：物体相对质心的转动惯量
	static float InertiaOfBody(const RigidBody& body, ObstacleShape bodyShape)
	{
		const float m = MassOfBody(body, bodyShape);
		const float r = body.radius;
		switch (bodyShape)
		{
		case ObstacleShape::Box:
			// 正方形（边长 2r）：I = m·(2r)²/6 = ⅔·m·r²
			return (2.0f / 3.0f) * m * r * r;
		case ObstacleShape::Rectangle:
		{
			// 矩形（全宽 w、全高 h，绕质心）：I = m·(w² + h²)/12
			const float w = std::max(body.width, 2.0f);
			const float h = std::max(body.height, 2.0f);
			return m * (w * w + h * h) / 12.0f;
		}
		case ObstacleShape::Circle:
		default:
			return 0.5f * m * r * r;
		}
	}

	// FSI（v2）：碰撞/边界用外接半径（Circle=r，Box 外接 = r√2，Rectangle 外接 = √(w²+h²)/2）
	// 反馈：UI/输入拖动需按形状求外接半径 → 公开（UiPanel/Input 调用）
public:
	static float Circumradius(const RigidBody& body, ObstacleShape bodyShape)
	{
		switch (bodyShape)
		{
		case ObstacleShape::Box:
			return body.radius * 1.41421356237309504880f;
		case ObstacleShape::Rectangle:
			return 0.5f * sqrtf(
				std::max(body.width, 2.0f) * std::max(body.width, 2.0f) +
				std::max(body.height, 2.0f) * std::max(body.height, 2.0f));
		default:
			return body.radius;
		}
	}

	// FSI（v2）域边界约束：物体不得穿出流场域（FSI 设计 §5）。
	// 需求（拖动边界修复）：方形/长方形的拖动目标钳制不再用外接圆 margin——
	// 外接半径对细长矩形过大（如 W=30,H=6 时 rc≈15.3），拖动时质心距底 17 格
	// 就被"无形墙"顶住，永远无法拖到边界/贴合（与 ClampToDomain 旧逻辑同病）。
	// 改为按实际 4 角点穿透把质心钳回域内，边界极限与 ClampToDomain 一致
	//（角点连续坐标 [1, nx-2]×[1, ny-2]）；圆形保持原外接半径 + 2 逻辑。
	static void ClampDragCenter(
		const RigidBody& body,
		ObstacleShape bodyShape,
		float& tx,
		float& ty,
		int nx,
		int ny)
	{
		if (bodyShape == ObstacleShape::Circle)
		{
			const float margin = body.radius + 2.0f;
			tx = ClampFloat(tx, margin, (float)nx - margin - 1.0f);
			ty = ClampFloat(ty, margin, (float)ny - margin - 1.0f);
			return;
		}
		const float maxX = (float)nx;
		const float maxY = (float)ny;
		const int axis[4] = { 1, 1, 0, 0 };
		const float normalX[4] = { 0.0f, 0.0f, 1.0f, -1.0f };
		const float normalY[4] = { 1.0f, -1.0f, 0.0f, 0.0f };
		const float limit[4] = { 1.0f, maxY - 2.0f, 1.0f, maxX - 2.0f };
		// 两轮迭代：一个角可能同时穿透两个边界（如底 + 侧）
		for (int pass = 0; pass < 2; pass++)
		{
			float corners[4][2];
			ComputeRectCorners(body, bodyShape, tx, ty, corners);
			bool anyPenetration = false;
			for (int b = 0; b < 4; b++)
			{
				float maxPen = 0.0f;
				for (int c = 0; c < 4; c++)
				{
					const float value =
						(axis[b] == 0) ? corners[c][0] : corners[c][1];
					const float pen = (axis[b] == 0)
						? ((normalX[b] > 0.0f) ? limit[b] - value : value - limit[b])
						: ((normalY[b] > 0.0f) ? limit[b] - value : value - limit[b]);
					if (pen > maxPen)
					{
						maxPen = pen;
					}
				}
				if (maxPen <= 0.0f)
				{
					continue;
				}
				anyPenetration = true;
				tx += normalX[b] * maxPen;
				ty += normalY[b] * maxPen;
			}
			if (!anyPenetration)
			{
				break;
			}
		}
	}

	// 需求（右键瞬移合法校验）：候选位置是否与其它物体重叠——不再用外接圆
	// 近似（细长矩形外接圆过大，会把"挨着但没接触"误判为重叠），改为枚举该
	// 物体在候选位置（保持当前姿态角）占据的全部固体格点，用 OwnerBodyOfCell
	// 判定格点归属，与物理碰撞的格点占用判定完全一致。
	static bool PlacementOverlapsOthers(
		const RigidBody* bodies,
		int bodyCount,
		ObstacleShape bodyShape,
		int selfIndex,
		float tx,
		float ty,
		int nx,
		int ny)
	{
		const RigidBody& self = bodies[selfIndex];
		// 候选位置物体固体格点的包围盒（角点外扩 1 格）
		float corners[4][2];
		ComputeRectCorners(self, bodyShape, tx, ty, corners);
		float minX = corners[0][0], maxX = corners[0][0];
		float minY = corners[0][1], maxY = corners[0][1];
		for (int c = 1; c < 4; c++)
		{
			minX = std::min(minX, corners[c][0]);
			maxX = std::max(maxX, corners[c][0]);
			minY = std::min(minY, corners[c][1]);
			maxY = std::max(maxY, corners[c][1]);
		}
		const int x0 = std::max(0, (int)floorf(minX) - 1);
		const int x1 = std::min(nx - 1, (int)ceilf(maxX) + 1);
		const int y0 = std::max(0, (int)floorf(minY) - 1);
		const int y1 = std::min(ny - 1, (int)ceilf(maxY) + 1);
		for (int y = y0; y <= y1; y++)
		{
			for (int x = x0; x <= x1; x++)
			{
				// 该格点若由候选位置的自身占据，则判其归属
				if (!IsObstacleCell(
					bodyShape, x, y, tx, ty, self.radius,
					self.angle, self.width, self.height))
				{
					continue;
				}
				const int owner = OwnerBodyOfCell(
					bodies, bodyCount, bodyShape, x, y);
				if (owner >= 0 && owner != selfIndex)
				{
					return true;
				}
			}
		}
		return false;
	}

	// 需求（长方体边界贴合修复）：方形/长方形不再用外接圆 margin 判定边界
	// ——外接半径对细长矩形过大（如 W=30,H=6 时 rc≈15.3，质心距底 17 格就被
	// "无形墙"顶住，矩形永远无法接近/贴合底部，表现即"整体僵硬上弹"）。
	// 改为按物体实际 4 角点穿透检测：角点触底/触墙时在接触点施加法向冲量 +
	// 角冲量（r×n 项绕质心），物体能绕接触点旋转、逐渐躺平贴合；
	// 运动学物体只做位置平移修正（并同步目标点，避免下一帧推回抖动）。
	// 圆形保持原外接半径逻辑。
	void ClampToDomain(
		float newX[],
		float newY[],
		float wallUx[],
		float wallUy[],
		const DemoCaseDefinition& definition)
	{
		const float maxX = (float)definition.nx;
		const float maxY = (float)definition.ny;
		// 边界参数：bottom/top/left/right——(判定轴 0=x/1=y, 法向指向域内, 极限)
		// 物体固体格点不得覆盖墙格点（y=0/ny-1、x=0/nx-1），故角点连续坐标
		// 极限为 [1, nx-2]/[1, ny-2]（贴合时最低固体格点恰在墙上）。
		const int axis[4] = { 1, 1, 0, 0 };
		const float normalX[4] = { 0.0f, 0.0f, 1.0f, -1.0f };
		const float normalY[4] = { 1.0f, -1.0f, 0.0f, 0.0f };
		const float limit[4] = { 1.0f, maxY - 2.0f, 1.0f, maxX - 2.0f };

		for (int i = 0; i < bodyCount; i++)
		{
			const bool dynamic = bodies[i].fluidAffectsSolid;

			if (shape == ObstacleShape::Circle)
			{
				// 圆形：原外接半径 margin 逻辑（半径 + 2 格安全间距）
				const float margin = bodies[i].radius + 2.0f;
				const float minLimit = margin;
				const float maxLimitX = maxX - margin - 1.0f;
				const float maxLimitY = maxY - margin - 1.0f;
				if (newX[i] < minLimit)
				{
					newX[i] = minLimit;
					if (dynamic && wallUx[i] < 0.0f)
					{
						// 需求（边缘摩擦力）：碰撞时对切向（y）速度施加库仑摩擦
						const float vn = wallUx[i];
						wallUx[i] = -vn * wallRestitution;
						ApplyCircleWallFriction(vn, wallUy[i]);
					}
				}
				else if (newX[i] > maxLimitX)
				{
					newX[i] = maxLimitX;
					if (dynamic && wallUx[i] > 0.0f)
					{
						const float vn = wallUx[i];
						wallUx[i] = -vn * wallRestitution;
						ApplyCircleWallFriction(vn, wallUy[i]);
					}
				}
				if (newY[i] < minLimit)
				{
					newY[i] = minLimit;
					if (dynamic && wallUy[i] < 0.0f)
					{
						const float vn = wallUy[i];
						wallUy[i] = -vn * wallRestitution;
						ApplyCircleWallFriction(vn, wallUx[i]);
					}
				}
				else if (newY[i] > maxLimitY)
				{
					newY[i] = maxLimitY;
					if (dynamic && wallUy[i] > 0.0f)
					{
						const float vn = wallUy[i];
						wallUy[i] = -vn * wallRestitution;
						ApplyCircleWallFriction(vn, wallUx[i]);
					}
				}
				continue;
			}

			// ---- 方形/长方形：4 角点穿透检测 + 接触点冲量 ----
			const float proposedX = newX[i], proposedY = newY[i];
			float corners[4][2];
			ComputeRectCorners(bodies[i], shape, newX[i], newY[i], corners);
			// 两轮迭代：一个角可能同时穿透两个边界（如底 + 侧）
			for (int pass = 0; pass < 2; pass++)
			{
				bool anyPenetration = false;
				for (int b = 0; b < 4; b++)
				{
					// 该边界上穿透最深的角
					float maxPen = 0.0f;
					int best = -1;
					for (int c = 0; c < 4; c++)
					{
						const float value =
							(axis[b] == 0) ? corners[c][0] : corners[c][1];
						const float pen = (axis[b] == 0)
							? ((normalX[b] > 0.0f) ? limit[b] - value : value - limit[b])
							: ((normalY[b] > 0.0f) ? limit[b] - value : value - limit[b]);
						if (pen > maxPen)
						{
							maxPen = pen;
							best = c;
						}
					}
					if (best < 0)
					{
						continue;
					}
					anyPenetration = true;

					if (dynamic)
					{
						// 接触点 = 最深穿透角；法向 n 指向域内
						const float px = corners[best][0];
						const float py = corners[best][1];
						const float nx = normalX[b];
						const float ny = normalY[b];
						// 接触点相对质心（用候选新质心位置）
						const float rx = px - newX[i];
						const float ry = py - newY[i];
						// 接触点线速度 u = v + ω×r；法向分量 vn
						const float omega = bodies[i].angularVelocity;
						const float ux = wallUx[i] - omega * ry;
						const float uy = wallUy[i] + omega * rx;
						const float vn = ux * nx + uy * ny;
						if (vn < 0.0f)
						{
							// 冲量 j = -(1+e)·vn / (1/m + (r×n)²/I)。
							// r×n 非零 → 产生绕质心角冲量：角点触底时物体绕
							// 接触点旋转（倾斜 → 躺平），而非整体僵硬上弹。
							const float invM =
								1.0f / MassOfBody(bodies[i], shape);
							const float invI = angularVelocityEnabled
								? 1.0f / InertiaOfBody(bodies[i], shape) : 0.0f;
							const float rn = rx * ny - ry * nx;
							const float denom = invM + rn * rn * invI;
							if (denom > 1.0e-9f)
							{
								const float j =
									-(1.0f + wallRestitution) * vn / denom;
								wallUx[i] += j * nx * invM;
								wallUy[i] += j * ny * invM;
								bodies[i].angularVelocity += rn * j * invI;
								// 需求（边缘摩擦力）：接触点库仑摩擦冲量——
								// 切向 t = (-ny, nx)，冲量上限 μ·|法向冲量 j|，
								// r×t 项同样产生角冲量（摩擦让物体沿墙减速/自转）。
								if (wallFriction > 0.0f)
								{
									const float tX = -ny;
									const float tY = nx;
									const float vt = ux * tX + uy * tY;
									const float rt = rx * tY - ry * tX;
									const float denomT =
										invM + rt * rt * invI;
									if (denomT > 1.0e-9f)
									{
										const float frictionLimit =
											wallFriction * fabsf(j);
										const float jt = std::max(
											-frictionLimit,
											std::min(
												frictionLimit,
												-vt / denomT));
										wallUx[i] += jt * tX * invM;
										wallUy[i] += jt * tY * invM;
										bodies[i].angularVelocity +=
											rt * jt * invI;
									}
								}
							}
						}
					}

					// 位置修正：沿法向把最深角推回域内（质心同步平移）
					const float corrX = normalX[b] * maxPen;
					const float corrY = normalY[b] * maxPen;
					newX[i] += corrX;
					newY[i] += corrY;
					for (int c = 0; c < 4; c++)
					{
						corners[c][0] += corrX;
						corners[c][1] += corrY;
					}
				}
				if (!anyPenetration)
				{
					break;
				}
			}
			// 边界冲量可能把速度推到 wallSpeedLimit 之上，重新夹紧防发散
			//（超限壁面速度会写入固体边界矩 → 动量交换误差 → 数值发散）
			if (dynamic)
			{
				ClampSpeed(wallUx[i], wallUy[i]);
			}
			// 运动学物体：边界阻挡后同步目标点，避免下一帧积分又把物体推回越界
			if (!dynamic && (newX[i] != proposedX || newY[i] != proposedY))
			{
				bodies[i].tx = newX[i];
				bodies[i].ty = newY[i];
			}
		}
	}

	static bool AreMomentsUsable(const Moments2D& value)
	{
		return IsFinite(value.rho) &&
			IsFinite(value.ux) &&
			IsFinite(value.uy) &&
			IsFinite(value.sxx) &&
			IsFinite(value.syy) &&
			IsFinite(value.sxy) &&
			value.rho > 0.5f &&
			value.rho < 1.5f;
	}

	static bool AverageNeighborMoments(
		const mrFlow2D* flow,
		int x,
		int y,
		Moments2D& result)
	{
		const int nx = (int)flow->param->samples.x;
		const int ny = (int)flow->param->samples.y;
		Moments2D sum = {};
		int count = 0;

		for (int dy = -1; dy <= 1; dy++)
		{
			for (int dx = -1; dx <= 1; dx++)
			{
				if (dx == 0 && dy == 0)
				{
					continue;
				}

				const int neighborX = x + dx;
				const int neighborY = y + dy;
				if (neighborX < 0 || neighborX >= nx ||
					neighborY < 0 || neighborY >= ny)
				{
					continue;
				}

				const int neighbor = neighborY * nx + neighborX;
				if (flow->flag[neighbor] != ML_FLUID)
				{
					continue;
				}

				const Moments2D value = flow->Moments(neighbor);
				if (!AreMomentsUsable(value))
				{
					continue;
				}

				sum.rho += value.rho;
				sum.ux += value.ux;
				sum.uy += value.uy;
				sum.sxx += value.sxx;
				sum.syy += value.syy;
				sum.sxy += value.sxy;
				count++;
			}
		}

		if (count == 0)
		{
			return false;
		}

		const REAL inverseCount = 1.0f / (REAL)count;
		result.rho = sum.rho * inverseCount;
		result.ux = sum.ux * inverseCount;
		result.uy = sum.uy * inverseCount;
		result.sxx = sum.sxx * inverseCount;
		result.syy = sum.syy * inverseCount;
		result.sxy = sum.sxy * inverseCount;
		return true;
	}

	static REAL ReconstructDistribution(const Moments2D& value, int direction)
	{
		// 薄包装：D2Q9 重构多项式单一来源 mrDistribution2D.h
		// （Moments2D 字段顺序 (rho,ux,uy,sxx,syy,sxy) → pixx=sxx, pixy=sxy, piyy=syy）
		return mlReconstructDistribution2D(
			w2d_cpu, value.rho, value.ux, value.uy,
			value.sxx, value.sxy, value.syy, direction);
	}
};

#endif // !RIGIDBODYSYSTEM2DH_
