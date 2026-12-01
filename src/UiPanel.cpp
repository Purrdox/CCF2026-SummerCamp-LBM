#include "UiPanel.h"
#include "Simulation.h"
#include "Renderer.h"
#include <algorithm>
#include <cfloat>

namespace ml2d {
namespace {
const ImVec4 kTitle(0.48f, 0.76f, 1.0f, 1.0f);
float HalfWidth() { return (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f; }
bool BeginPanelSection(const char* title, ImGuiTreeNodeFlags flags) {
    ImGui::PushStyleColor(ImGuiCol_Text, kTitle);
    bool open = ImGui::CollapsingHeader(title, flags);
    ImGui::PopStyleColor(); return open;
}
void PanelSeparator(const char* title) {
    ImGui::Spacing(); ImGui::PushStyleColor(ImGuiCol_Text, kTitle);
    ImGui::SeparatorText(title); ImGui::PopStyleColor();
}
bool FullSliderFloat(const char* label, float* value, float lo, float hi, const char* format="%.3f") {
    ImGui::TextUnformatted(label); ImGui::PushID(label); ImGui::SetNextItemWidth(-FLT_MIN);
    bool changed=ImGui::SliderFloat("##value",value,lo,hi,format); ImGui::PopID(); return changed;
}
bool FullSliderInt(const char* label, int* value, int lo, int hi) {
    ImGui::TextUnformatted(label); ImGui::PushID(label); ImGui::SetNextItemWidth(-FLT_MIN);
    bool changed=ImGui::SliderInt("##value",value,lo,hi); ImGui::PopID(); return changed;
}
bool FullCombo(const char* label, int* value, const char* const items[], int count) {
    ImGui::TextUnformatted(label); ImGui::PushID(label); ImGui::SetNextItemWidth(-FLT_MIN);
    bool changed=ImGui::Combo("##value",value,items,count); ImGui::PopID(); return changed;
}
std::string UiPath(const std::string& path) {
    int size=MultiByteToWideChar(CP_ACP,0,path.c_str(),-1,nullptr,0);
    if(size<=0) return path;
    std::vector<wchar_t> wide(size); MultiByteToWideChar(CP_ACP,0,path.c_str(),-1,wide.data(),size);
    size=WideCharToMultiByte(CP_UTF8,0,wide.data(),-1,nullptr,0,nullptr,nullptr);
    std::string utf8(size,'\0'); WideCharToMultiByte(CP_UTF8,0,wide.data(),-1,utf8.data(),size,nullptr,nullptr);
    if(!utf8.empty())utf8.pop_back(); return utf8;
}
void ToolButton(const char* label, Simulation::InteractionTool tool, float width) {
    bool selected=gSim.activeTool==tool;
    if(selected)ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.13f,0.40f,0.64f,1));
    if(ImGui::Button(label,ImVec2(width,0))) {
        if(tool==Simulation::InteractionTool::PaintSmoke || tool==Simulation::InteractionTool::Eraser) {
            if(!selected) {gSim.SelectFieldView(DemoFieldView::Smoke);gRenderer.RebuildLegendTexture();}
        }
        gSim.activeTool=selected?Simulation::InteractionTool::None:tool;
    }
    if(selected)ImGui::PopStyleColor();
}
void DrawSmokePage() {
    bool enabled=gSim.smokeEnabled;
    const bool editable=gSim.paused && gSim.iteration==0 && gSim.simulationError.empty();
    ImGui::BeginDisabled(!editable);
    if(ImGui::Checkbox("启用烟雾",&enabled) && editable) {
        gSim.smokeEnabled=enabled;
        gSim.ResetSmoke();
        gSim.SelectFieldView(enabled ? DemoFieldView::Smoke : DemoFieldView::VelocityMagnitude);
        gRenderer.RebuildLegendTexture();
    }
    ImGui::EndDisabled();
    if(gSim.iteration>0) ImGui::TextDisabled("重新开始后可更改烟雾开关。");
    if(!gSim.smokeEnabled) { ImGui::TextDisabled("当前仅推进流体。"); return; }
    PanelSeparator("烟源");
    ImGui::BeginDisabled(!gSim.simulationError.empty());
    if(ImGui::Button("添加圆形烟团",ImVec2(-FLT_MIN,0))) {
        gSim.EmitSmokePuff();
        gSim.SelectFieldView(DemoFieldView::Smoke);
        gRenderer.RebuildLegendTexture();
    }
    ImGui::EndDisabled();
    if(BeginPanelSection("烟雾画笔",ImGuiTreeNodeFlags_DefaultOpen)) {
        float width=HalfWidth();
        ToolButton("绘制烟雾",Simulation::InteractionTool::PaintSmoke,width);ImGui::SameLine();
        ToolButton("擦除烟雾",Simulation::InteractionTool::Eraser,width);
        ImGui::TextUnformatted("烟雾颜色");ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::ColorEdit3("##smoke_color",gSim.smokeColor,ImGuiColorEditFlags_NoInputs|ImGuiColorEditFlags_NoOptions);
        FullSliderFloat("画笔强度",&gSim.brushStrength,0,1,"%.2f");
        FullSliderFloat("画笔半径（格）",&gSim.brushRadius,1,20,"%.1f");
        FullSliderFloat("自然扩散强度",&gSim.smokeTemperature,0,1,"%.2f");
    }
}
void DrawFlowPage() {
		if (BeginPanelSection("流体参数", ImGuiTreeNodeFlags_DefaultOpen))
		{
			float viscosity = (float)gSim.definition.viscosity;
			if (FullSliderFloat(
				"运动黏度", &viscosity, 0.0005f, 0.05f, "%.4f"))
			{
				gSim.definition.viscosity = viscosity;
				if (gSim.flow != NULL)
				{
					gSim.flow->vis_shear = viscosity;
					gSim.solver.UploadScalar(0);
				}
			}
			float inletUx = (float)gSim.definition.inletUx;
			if (FullSliderFloat(
				"入口横向速度（负值向左）", &inletUx, -0.2f, 0.2f, "%.4f"))
			{
				gSim.definition.inletUx = inletUx;
			}
			float inletUy = (float)gSim.definition.inletUy;
			if (FullSliderFloat(
				"入口纵向速度", &inletUy, 0.0f, 0.2f, "%.4f"))
			{
				gSim.definition.inletUy = inletUy;
			}
			float perturbation =
				(float)gSim.definition.inletPerturbationAmplitude;
			if (FullSliderFloat(
				"入口扰动幅值", &perturbation, 0.0f, 0.01f, "%.5f"))
			{
				gSim.definition.inletPerturbationAmplitude = perturbation;
			}
			int perturbationPeriod = gSim.definition.inletPerturbationPeriod;
			if (FullSliderInt(
				"入口扰动周期（步）", &perturbationPeriod, 10, 1000))
			{
				gSim.definition.inletPerturbationPeriod = perturbationPeriod;
			}
			PanelSeparator("流场颜色");
			ImGui::BeginDisabled(gSim.fieldView == DemoFieldView::Smoke);
			ImGui::Checkbox("显示色条", &gSim.showLegend);
			ImGui::EndDisabled();
			if (gSim.fieldView == DemoFieldView::VelocityMagnitude)
			{
				float speedMax = gSim.definition.speedColorMax;
				if (FullSliderFloat(
					"速度色阶上限", &speedMax, 0.01f, 0.5f, "%.3f"))
				{
					gSim.definition.speedColorMax = speedMax;
				}
			}
			else if (gSim.fieldView == DemoFieldView::Vorticity)
			{
				float vorticityMax = gSim.definition.vorticityColorMax;
				if (FullSliderFloat(
					"涡量色阶上限", &vorticityMax, 0.01f, 0.5f, "%.3f"))
				{
					gSim.definition.vorticityColorMax = vorticityMax;
				}
			}
		}

    PanelSeparator("流场交互工具");
    float width=HalfWidth();
    ToolButton("吹风",Simulation::InteractionTool::Blow,width);ImGui::SameLine();
    ToolButton("旋涡",Simulation::InteractionTool::Vortex,width);
    ImGui::TextWrapped("点击工具后在流场内按住左键；再次点击可取消。快捷操作：Shift + 左键吹风，中键制造旋涡。");
    FullSliderFloat("吹风强度",&gSim.blowStrength,0,0.02f,"%.4f");
    FullSliderFloat("工具半径（格）",&gSim.brushRadius,1,20,"%.1f");
}
void DrawObjectsPage() {
		if (BeginPanelSection("物体编辑", ImGuiTreeNodeFlags_DefaultOpen))
		{
			const bool objectsEnabled =
				gSim.definition.hasMovableObstacle;
			ImGui::BeginDisabled(!objectsEnabled);
			if (!objectsEnabled)
			{
				ImGui::TextWrapped("当前算例不支持可动物体。");
			}
			else
			{

				const char* shapeItems[] = { "圆形", "正方形", "矩形" };
				int shapeIndex = (int)gSim.bodySystem.shape;
				if (FullCombo("物体形状（全部物体共用）", &shapeIndex, shapeItems, 3))
				{
					const ObstacleShape newShape = (ObstacleShape)shapeIndex;
					if (newShape != gSim.bodySystem.shape)
					{
						if (newShape == ObstacleShape::Rectangle)
						{
							for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
							{
								RigidBody& b = gSim.bodySystem.bodies[i];
								if (b.width <= 0.0f)
								{
									b.width = 2.0f * b.radius;
								}
								if (b.height <= 0.0f)
								{
									b.height = 2.0f * b.radius;
								}
							}
						}
						gSim.bodySystem.shape = newShape;
						gSim.RefreshEditedBodies();   // §2.2 形状切换 → 全量重分类
					}
				}

				PanelSeparator("物体列表");

				ImGui::Text("物体数量：%d / %d", gSim.bodySystem.bodyCount, kMaxBodies);
				if (ImGui::Button("添加物体", ImVec2(-FLT_MIN, 0)))
				{
					const float radius = gSim.definition.obstacleRadius;
					const float cx = 0.5f * (float)(gSim.definition.nx - 1);
					const float cy = 0.5f * (float)(gSim.definition.ny - 1);
					const float offsets[][2] = {
						{ 0.0f, 0.0f }, { 0.0f, 25.0f }, { 0.0f, -25.0f },
						{ 25.0f, 0.0f }, { -25.0f, 0.0f },
						{ 0.0f, 50.0f }, { 0.0f, -50.0f }
					};
					bool added = false;
					for (const float* offset : offsets)
					{
						if (gSim.bodySystem.AddBodyAt(
							gSim.flow, gSim.definition, gSim.solver,
							cx + offset[0], cy + offset[1], radius))
						{
							gSim.RebuildFieldImage();
							added = true;
							break;
						}
					}
					if (!added)
					{
						ImGui::OpenPopup("body_limit");
					}
				}
				if (ImGui::BeginPopup("body_limit"))
				{
					ImGui::Text("无法添加：已达数量上限，或没有不重叠的空位。");
					ImGui::EndPopup();
				}

				for (int i = 0; i < gSim.bodySystem.bodyCount; i++)
				{
					char label[64];
					sprintf_s(
						label,
						"物体 %d###body%d",
						i + 1, i);
					if (ImGui::Selectable(
						label, gSim.bodySystem.bodies[i].selected))
					{
						gSim.bodySystem.SelectBody(i);
					}
				}

				if (gSim.bodySystem.bodyCount > 0 &&
					gSim.bodySystem.selectedBody >= 0 &&
					gSim.bodySystem.selectedBody < gSim.bodySystem.bodyCount)
				{
					const int index = gSim.bodySystem.selectedBody;
					RigidBody& body = gSim.bodySystem.bodies[index];
					const float margin =
						gSim.bodySystem.Circumradius(
							body, gSim.bodySystem.shape) + 2.0f;
					const float minX = margin;
					const float maxX = (float)gSim.definition.nx - margin - 1.0f;
					const float minY = margin;
					const float maxY = (float)gSim.definition.ny - margin - 1.0f;

					PanelSeparator("选中物体的位置与尺寸");
					ImGui::BeginDisabled(body.fluidAffectsSolid);
					float centerX = body.tx;
					if (FullSliderFloat("目标横坐标", &centerX, minX, maxX, "%.1f"))
					{
						body.tx = ClampFloat(centerX, minX, maxX);
					}
					float centerY = body.ty;
					if (FullSliderFloat("目标纵坐标", &centerY, minY, maxY, "%.1f"))
					{
						body.ty = ClampFloat(centerY, minY, maxY);
					}
					if (body.fluidAffectsSolid)
					{
						ImGui::TextWrapped("已启用流体驱动物体，位置由受力决定。");
					}
					ImGui::EndDisabled();
					if (gSim.bodySystem.shape == ObstacleShape::Rectangle)
					{
						const float maxDimension = std::max(std::max(body.width, body.height), 0.2f * std::min(gSim.definition.nx, gSim.definition.ny));
						float rectW = body.width;
						if (FullSliderFloat("矩形宽度", &rectW, 4.0f, maxDimension, "%.1f"))
						{
							float candidate = ClampFloat(rectW, 4.0f, maxDimension);
							while (fabsf(candidate - body.width) > 0.01f &&
								!gSim.bodySystem.CanResizeBodyRect(
									gSim.definition, index, candidate, body.height))
							{
								candidate = 0.5f * (candidate + body.width);   // 向旧值收敛
							}
							if (fabsf(candidate - body.width) > 0.01f)
							{
								body.width = candidate;
								gSim.RefreshEditedBodies();
								gSim.bodySystem.SyncBodyToDefinition(gSim.definition);
							}
						}
						float rectH = body.height;
						if (FullSliderFloat("矩形高度", &rectH, 4.0f, maxDimension, "%.1f"))
						{
							float candidate = ClampFloat(rectH, 4.0f, maxDimension);
							while (fabsf(candidate - body.height) > 0.01f &&
								!gSim.bodySystem.CanResizeBodyRect(
									gSim.definition, index, body.width, candidate))
							{
								candidate = 0.5f * (candidate + body.height);
							}
							if (fabsf(candidate - body.height) > 0.01f)
							{
								body.height = candidate;
								gSim.RefreshEditedBodies();
								gSim.bodySystem.SyncBodyToDefinition(gSim.definition);
							}
						}
					}
					else
					{
						const float maxRadius = std::max(body.radius, 0.1f * std::min(gSim.definition.nx, gSim.definition.ny));
						float radius = body.radius;
						if (FullSliderFloat("半径 / 半边长", &radius, 2.0f, maxRadius, "%.1f"))
						{
							float candidate = ClampFloat(radius, 2.0f, maxRadius);
							while (candidate > body.radius + 0.01f &&
								!gSim.bodySystem.CanResizeBody(
									gSim.definition, index, candidate))
							{
								candidate -= 0.5f;
							}
							if (candidate != body.radius)
							{
								body.radius = candidate;
								gSim.RefreshEditedBodies();   // §2.2 半径变化 → 重分类
								gSim.bodySystem.SyncBodyToDefinition(gSim.definition);   // §4.1 数据同源（Re 显示）
							}
						}
					}
					PanelSeparator("流固耦合");
					ImGui::Checkbox("由流体力驱动物体", &body.fluidAffectsSolid);
					ImGui::BeginDisabled(!body.fluidAffectsSolid);
					FullSliderFloat(
						"质量系数",
						&body.massCoefficient,
						0.1f, 20.0f,
						"%.2f");
					ImGui::EndDisabled();

					float angleDeg = NormalizeAngle(body.angle) * 57.29577951308232087680f;
					FullSliderFloat(
						"姿态角（度）", &angleDeg, -180.0f, 180.0f, "%.1f");
					if (ImGui::IsItemEdited())
					{
						body.angle =
							angleDeg * 0.0174532925199432957692f;
					}
					if (ImGui::IsItemDeactivatedAfterEdit())
					{
						gSim.RefreshEditedBodies();
					}
					if (BeginPanelSection("运动与受力读数", 0)) {
					ImGui::Text(
						"速度 X：%.4f\n速度 Y：%.4f",
						body.vx, body.vy);
					float ax = 0.0f, ay = 0.0f, alpha = 0.0f;
					gSim.bodySystem.DebugReadouts(
						index, gSim.definition, ax, ay, alpha);
					ImGui::Text("加速度 X：%.5f\n加速度 Y：%.5f", ax, ay);
					if (gSim.angularVelocityEnabled)
					{
						ImGui::Text(
							"角速度：%.4f 弧度/步",
							body.angularVelocity);
						ImGui::Text(
							"角加速度：%.6f 弧度/步²",
							alpha);
					}
					ImGui::Text("合力 X：%.4f", gSim.bodySystem.forceX[index]);
					ImGui::Text("合力 Y：%.4f", gSim.bodySystem.forceY[index]);
					ImGui::Text("力矩：%.4f", gSim.bodySystem.torque[index]);
					if (gSim.bodySystem.shape == ObstacleShape::Rectangle)
					{
						const float cosA = cosf(body.angle);
						const float sinA = sinf(body.angle);
						const float projX =
							fabsf(body.width * cosA) + fabsf(body.height * sinA);
						const float projY =
							fabsf(body.width * sinA) + fabsf(body.height * cosA);
						ImGui::Text(
							"投影宽度 X：%.1f\n投影宽度 Y：%.1f",
							projX, projY);
					}
					else
					{
						ImGui::Text(
							"投影宽度 X：%.1f\n投影宽度 Y：%.1f",
							2.0f * body.radius, 2.0f * body.radius);
					}
					}
					if (ImGui::Button("删除选中物体"))
					{
						gSim.bodySystem.RemoveBody(
							gSim.flow, gSim.definition, gSim.solver, index);
						gSim.RebuildFieldImage();
					}
				}
			}
			ImGui::EndDisabled();
		}
		if (BeginPanelSection("运动与碰撞参数", 0))
		{
			FullSliderFloat(
				"物体速度上限",
				&gSim.bodySystem.wallSpeedLimit,
				0.05f,
				0.80f,
				"%.3f");
			FullSliderFloat(
				"碰撞恢复系数",
				&gSim.wallRestitution,
				0.0f, 1.0f,
				"%.2f");
			FullSliderFloat(
				"壁面摩擦系数",
				&gSim.wallFriction,
				0.0f, 1.0f,
				"%.2f");
			FullSliderFloat(
				"向下重力加速度",
				&gSim.gravityCoefficient,
				0.0f, 0.003333f,
				"%.6f");
			ImGui::Checkbox("启用物体旋转", &gSim.angularVelocityEnabled);
		}

}
void DrawSettingsPage(HWND window) {
		if (BeginPanelSection("算例与参数文件", ImGuiTreeNodeFlags_DefaultOpen))
		{
			const char* caseItems[] =
			{
				"卡门涡街", "平面射流", "流固耦合落体"
			};
			int caseIndex = (int)gSim.caseId;
			if (FullCombo("算例", &caseIndex, caseItems, 3))
			{
				ResetSimulation(window, (DemoCaseId)caseIndex);
				gSim.activePreset = DefaultPresetIndexForCase((DemoCaseId)caseIndex);
			}

			const char* presetItems[] =
			{
				"卡门涡街", "平面射流", "空白场景", "流固耦合落体"
			};
			int presetIndex = gSim.activePreset;
			if (FullCombo("预设", &presetIndex, presetItems, 4))
			{
				if (presetIndex != gSim.activePreset)
				{
					ApplyPreset(window, presetIndex);
				}
			}

			ImGui::Text("雷诺数 Re：%.1f",
				GetDemoCaseReynoldsNumber(gSim.definition));
			if (gSim.flow && (gSim.flow->densityResets || gSim.flow->speedClips || gSim.flow->negativePopulations)) {
				ImGui::TextWrapped("累计密度重置 %llu / 限速 %llu / 负分布截断 %llu",
					gSim.flow->densityResets, gSim.flow->speedClips, gSim.flow->negativePopulations);
			}
			if (ImGui::Button("恢复算例默认", ImVec2(-FLT_MIN, 0)))
			{
				ResetSimulation(window, gSim.caseId, /*restoreIni=*/false);
				gSim.activePreset = DefaultPresetIndexForCase(gSim.caseId);
			}
			const float fileButtonWidth=HalfWidth();
			if (ImGui::Button("保存参数", ImVec2(fileButtonWidth, 0)))
			{
				gSim.pendingParamsAction = PendingParamsAction::Save;
			}
			ImGui::SameLine();
			if (ImGui::Button("载入参数", ImVec2(fileButtonWidth, 0)))
			{
				gSim.pendingParamsAction = PendingParamsAction::Load;
			}
			ImGui::BeginDisabled(!gSim.hasIniParams);
			if (ImGui::Button("恢复上次载入的参数", ImVec2(-FLT_MIN, 0))) ResetSimulation(window, gSim.caseId);
			ImGui::EndDisabled();
			ImGui::TextWrapped("切换算例或预设会重新初始化。参数文件保存流体与物体设置，烟雾开关在本次程序中保留。");
			if (gSim.paramsActionResult != ParamsActionResult::None)
			{
				switch (gSim.paramsActionResult)
				{
				case ParamsActionResult::SaveOk:
					ImGui::OpenPopup("params_save_ok");
					break;
				case ParamsActionResult::SaveFailed:
					ImGui::OpenPopup("params_save_failed");
					break;
				case ParamsActionResult::LoadOk:
					ImGui::OpenPopup("params_load_ok");
					break;
				case ParamsActionResult::LoadFailed:
					ImGui::OpenPopup("params_load_failed");
					break;
				default:
					break;
				}
				gSim.paramsActionResult = ParamsActionResult::None;
			}
			if (ImGui::BeginPopup("params_save_failed"))
			{
				ImGui::Text("参数文件写入失败，请检查路径和权限。");
				ImGui::EndPopup();
			}
			if (ImGui::BeginPopup("params_load_failed"))
			{
				ImGui::Text("参数文件不存在、无法读取或格式不正确。");
				ImGui::EndPopup();
			}
			if (ImGui::BeginPopup("params_save_ok"))
			{
				ImGui::TextWrapped("已保存：%s", UiPath(gSim.lastParamsPath).c_str());
				ImGui::EndPopup();
			}
			if (ImGui::BeginPopup("params_load_ok"))
			{
				ImGui::TextWrapped("已载入：%s", UiPath(gSim.lastParamsPath).c_str());
				ImGui::EndPopup();
			}
		}

    PanelSeparator("窗口与显示");
    const char* sizes[]={"标准窗口","较大窗口","全屏"};
    int mode=(int)gSim.uiSizeMode;
    if(FullCombo("窗口大小",&mode,sizes,3))ApplyUiSizeMode(window,(UiSizeMode)mode);
    ImGui::Checkbox("显示性能读数",&gSim.showFps);
    ImGui::TextWrapped("推进耗时包含流体、烟雾、受力和图像生成，不能当作 LBM 内核耗时。");
    if(BeginPanelSection("快捷键与鼠标操作",0)) {
        ImGui::TextWrapped("空格：开始 / 暂停\nS：暂停时推进一帧\nV：切换速度 / 涡量 / 烟雾\n+ / -：调整每帧子步数\nR 短按：保留参数重新开始\nR 长按：恢复上次载入参数；未载入时恢复算例默认\n1 / 2 / 3：切换算例\nTab：选中下一个物体\n方向键：移动选中物体\nEsc：退出");
        ImGui::Separator();
        ImGui::TextWrapped("左键拖动物体：连续移动\n右键拖动物体：暂停并瞬移\nCtrl：显示放大镜\nCtrl + 左键：查看格点数据\nCtrl + 右键拖框：导出区域数据\n按住 Alt：记录物体轨迹，松开保存");
    }

}
void DrawHeader(HWND window) {
    ImGui::TextColored(kTitle,"二维流体与烟雾");
    ImGui::Text("%s  ·  %d × %d  ·  第 %d 步",gSim.simulationError.empty()?(gSim.paused?"已暂停":"运行中"):"推演已停止",gSim.definition.nx,gSim.definition.ny,gSim.iteration);
    float width=(ImGui::GetContentRegionAvail().x-2*ImGui::GetStyle().ItemSpacing.x)/3;
    ImGui::BeginDisabled(!gSim.simulationError.empty());
    if(ImGui::Button(gSim.paused?(gSim.iteration==0?"开始###run":"继续###run"):"暂停###run",ImVec2(width,0))) {gSim.paused=!gSim.paused;UpdateWindowTitle(window);}
    ImGui::SameLine();ImGui::BeginDisabled(!gSim.paused);
    if(ImGui::Button("推进一帧",ImVec2(width,0))) {AdvanceOneUiFrame();UpdateWindowTitle(window);}
    ImGui::EndDisabled();ImGui::EndDisabled();ImGui::SameLine();
    if(ImGui::Button("重新开始",ImVec2(width,0)))RestartWithCurrentSettings(window);
    if(ImGui::IsItemHovered())ImGui::SetTooltip("保留当前参数，清空流场和烟雾，回到暂停初态。");
    FullSliderInt("每帧子步数",&gSim.stepsPerFrame,kMinimumStepsPerFrame,kMaximumStepsPerFrame);
    if(ImGui::IsItemHovered())ImGui::SetTooltip("每次画面更新推进多少个 LBM 子步。调低可改善操作响应，但每帧推进更少。");
    const char* views[]={"流场 · 速度","流场 · 涡量","烟雾"};
    int current=static_cast<int>(gSim.fieldView);
    if(FullCombo("当前显示",&current,views,gSim.smokeEnabled?3:2)) {
        gSim.SelectFieldView(static_cast<DemoFieldView>(current));
        gRenderer.RebuildLegendTexture();
    }
    if(gSim.activeTool!=Simulation::InteractionTool::None) {
        const char* tool=gSim.activeTool==Simulation::InteractionTool::Blow?"吹风":
            gSim.activeTool==Simulation::InteractionTool::Vortex?"旋涡":
            gSim.activeTool==Simulation::InteractionTool::PaintSmoke?"绘制烟雾":"擦除烟雾";
        ImGui::Text("当前工具：%s",tool);ImGui::SameLine();
        if(ImGui::SmallButton("取消工具"))gSim.activeTool=Simulation::InteractionTool::None;
    }
    if(!gSim.simulationError.empty()) {
        ImGui::TextWrapped("模拟已停止（第 %d 步）",gSim.iteration);
        ImGui::TextWrapped("原因：%s",gSim.simulationError.c_str());
        if(ImGui::SmallButton("复制错误信息")) {
            const auto detail=std::string("第 ")+std::to_string(gSim.iteration)+" 步："+gSim.simulationError;
            ImGui::SetClipboardText(detail.c_str());
        }
        ImGui::TextWrapped("请保留错误信息；重新开始会清空当前状态。");
    }
}
} // namespace

bool UiPanel::InitializeAppearance() {
    auto& io=ImGui::GetIO();io.IniFilename=nullptr;
    char windowsPath[MAX_PATH]={};GetWindowsDirectoryA(windowsPath,MAX_PATH);
    for(const char* file:{"msyh.ttc","simhei.ttf","simsun.ttc"}) {
        std::string path=std::string(windowsPath)+"/Fonts/"+file;
        if(GetFileAttributesA(path.c_str())==INVALID_FILE_ATTRIBUTES)continue;
        ImFontConfig config;config.OversampleH=1;config.OversampleV=1;
        io.FontDefault=io.Fonts->AddFontFromFileTTF(path.c_str(),18.f,&config,io.Fonts->GetGlyphRangesChineseFull());
        if(io.FontDefault)break;
    }
    if(!io.FontDefault)return false;
    ImGui::StyleColorsDark();auto& style=ImGui::GetStyle();
    style.WindowPadding=ImVec2(14,14);style.FramePadding=ImVec2(8,6);
    style.ItemSpacing=ImVec2(10,8);style.ItemInnerSpacing=ImVec2(6,5);
    style.FrameRounding=4;style.GrabRounding=4;style.ScrollbarSize=14;
    style.Colors[ImGuiCol_WindowBg]=ImVec4(0.055f,0.071f,0.095f,1);
    style.Colors[ImGuiCol_ChildBg]=ImVec4(0,0,0,0);
    style.Colors[ImGuiCol_PopupBg]=ImVec4(0.07f,0.11f,0.17f,1);
    style.Colors[ImGuiCol_Text]=ImVec4(0.91f,0.94f,0.97f,1);
    style.Colors[ImGuiCol_TextDisabled]=ImVec4(0.61f,0.67f,0.74f,1);
    return true;
}
void UiPanel::BuildAppUi(HWND window,const UiLayout& layout) {
    ImGui::SetNextWindowPos(ImVec2(layout.panel.left,0));
    ImGui::SetNextWindowSize(ImVec2(layout.panel.Width(),layout.panel.Height()));
    ImGui::Begin("二维控制面板###controls",nullptr,ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse);
    DrawHeader(window);ImGui::Spacing();
    const char* pages[]={"烟雾","流场","物体","设置"};
    const float width=(ImGui::GetContentRegionAvail().x-3*ImGui::GetStyle().ItemSpacing.x)/4;
    for(int i=0;i<4;++i) {
        if(i)ImGui::SameLine();
        if(selectedPage==i)ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(0.13f,0.40f,0.64f,1));
        bool wasSelected=selectedPage==i;
        if(ImGui::Button(pages[i],ImVec2(width,0)))selectedPage=i;
        if(wasSelected)ImGui::PopStyleColor();
    }
    ImGui::Separator();ImGui::PushID(selectedPage);
    ImGui::BeginChild("page",ImVec2(0,0),false,ImGuiWindowFlags_AlwaysVerticalScrollbar);
    switch(selectedPage) {
    case 0:DrawSmokePage();break;
    case 1:DrawFlowPage();break;
    case 2:DrawObjectsPage();break;
    default:DrawSettingsPage(window);break;
    }
    ImGui::EndChild();ImGui::PopID();ImGui::End();
}
} // namespace ml2d
