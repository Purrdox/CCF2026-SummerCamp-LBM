// 阶段 4 扩展（文件拆分，《文件拆分解除单文件部分具体实施.md》Step D）：
// 原 testMrLBM2D.cpp 中「流场着色（BuildFieldImage）+ 全局单例 gSim」整体搬移至此。
// 颜色助手（MapVorticityColor / HsvToRgb）仍留在 Renderer.cpp。

#include "../common/BodyColors.h"
#include "Simulation.h"

namespace ml2d
{
	Simulation gSim;   // 全局单例（AppTypes.h 中 extern 声明的定义处）

    void Simulation::SelectFieldView(DemoFieldView view) {
        fieldView=(!smokeEnabled && view==DemoFieldView::Smoke) ? DemoFieldView::VelocityMagnitude : view;
        if(fieldView!=DemoFieldView::Smoke && (activeTool==InteractionTool::PaintSmoke || activeTool==InteractionTool::Eraser))
            activeTool=InteractionTool::None;
        RebuildFieldImage();
    }

    void Simulation::ResetSmoke() {
        smoke.assign(size_t(flow->count)*3,0.f);
        solver.UploadSmokeAll(0,smoke);
        if(smokeEnabled) EmitSmokePuff();
    }

    void Simulation::EmitSmokePuff() {
        if(!smokeEnabled) return;
        solver.DownloadSmokeAll(0,smoke);
        const float cx=.5f*definition.nx, cy=.25f*definition.ny;
        const float inner=std::max(3.f,.05f*std::min(definition.nx,definition.ny));
        for(int y=0;y<definition.ny;++y) for(int x=0;x<definition.nx;++x) {
            const int i=y*definition.nx+x;
            if(flow->flag[i]!=ML_FLUID) continue;
            // A flat disc with a linear edge, sampled directly on the scalar grid.
            const float distance=std::hypot(float(x)-cx,float(y)-cy);
            const float amount=ClampFloat(2.f-distance/inner,0.f,1.f);
            for(int channel=0;channel<3;++channel) smoke[3*i+channel]+=amount;
        }
        solver.UploadSmokeAll(0,smoke);
    }

	void BuildFieldImage(
		const mrFlow2D* flow,
		const DemoCaseDefinition& definition,
		DemoFieldView view,
		std::vector<unsigned char>& pixels,
		const REAL* smokeRgb)   // 烟雾视图数据（§5.2）；NULL 时使用黑色背景（默认参数见 AppTypes.h）
	{
		const int nx = definition.nx;
		const int ny = definition.ny;
		std::vector<float> values(nx * ny, 0.0f);
		pixels.resize(nx * ny * 3);

		for (int y = 0; y < ny; y++)
		{
			for (int x = 0; x < nx; x++)
			{
				const int index = y * nx + x;
				if (view == DemoFieldView::VelocityMagnitude)
				{
					const REAL ux = flow->fMom[index * 6 + 1];
					const REAL uy = flow->fMom[index * 6 + 2];
					values[index] = sqrtf(ux * ux + uy * uy);
					continue;
				}
				if (view == DemoFieldView::Smoke)
				{
					continue;   // smoke 视图：直接按烟色上色，不需要标量场
				}

				const int left = y * nx + std::max(0, x - 1);
				const int right = y * nx + std::min(nx - 1, x + 1);
				const int down = std::max(0, y - 1) * nx + x;
				const int up = std::min(ny - 1, y + 1) * nx + x;
				const REAL centerUx = flow->fMom[index * 6 + 1];
				const REAL centerUy = flow->fMom[index * 6 + 2];
				const REAL leftUy = flow->flag[left] == ML_SOLID
					? centerUy
					: flow->fMom[left * 6 + 2];
				const REAL rightUy = flow->flag[right] == ML_SOLID
					? centerUy
					: flow->fMom[right * 6 + 2];
				const REAL downUx = flow->flag[down] == ML_SOLID
					? centerUx
					: flow->fMom[down * 6 + 1];
				const REAL upUx = flow->flag[up] == ML_SOLID
					? centerUx
					: flow->fMom[up * 6 + 1];
				values[index] = 0.5f * ((rightUy - leftUy) - (upUx - downUx));
			}
		}

		ColorRamp colorRamp;

		for (int y = 0; y < ny; y++)
		{
			for (int x = 0; x < nx; x++)
			{
				const int index = y * nx + x;
				float r = 0.0f;
				float g = 0.0f;
				float b = 0.0f;

				if (flow->flag[index] == ML_SOLID)
				{
					r = BodyColors::fillR;
					g = BodyColors::fillG;
					b = BodyColors::fillB;
				}
				else if (flow->flag[index] == ML_WALL ||
					flow->flag[index] == ML_WALL_LEFT ||
					flow->flag[index] == ML_WALL_RIGHT ||
					flow->flag[index] == ML_WALL_DOWN ||
					flow->flag[index] == ML_WALL_UP)
				{
					r = 0.16f;
					g = 0.18f;
					b = 0.20f;
				}
				else if (view == DemoFieldView::Smoke)
				{
					// 烟雾视图（§5.2 + 请求 3）：只显示烟雾状态，不显示任何常规流体信息。
					// RGB 浓度在显示时量化到固定的 [0,1] 范围。
					// 零浓度为纯黑，密度 1 为全亮，不按当前帧归一化。
					if (smokeRgb != NULL)
					{
						r = smokeRgb[index * 3 + 0];
						g = smokeRgb[index * 3 + 1];
						b = smokeRgb[index * 3 + 2];
					}
					else
					{
						// 烟场未就绪时使用纯黑背景。
						r = kSmokeBackground[0];
						g = kSmokeBackground[1];
						b = kSmokeBackground[2];
					}
				}
				else if (view == DemoFieldView::VelocityMagnitude)
				{
					const float normalized = ClampFloat(
						values[index] / definition.speedColorMax, 0.0f, 1.0f);
					vec3 color(0.0f, 0.0f, 0.0f);
					colorRamp.set_GLcolor(normalized, COLOR__MAGMA, color, false);
					r = color.x;
					g = color.y;
					b = color.z;
				}
				else
				{
					const float normalized = ClampFloat(
						values[index] / definition.vorticityColorMax, -1.0f, 1.0f);
					MapVorticityColor(normalized, r, g, b);
				}

				pixels[index * 3 + 0] = (unsigned char)(ClampFloat(r, 0.0f, 1.0f) * 255.0f);
				pixels[index * 3 + 1] = (unsigned char)(ClampFloat(g, 0.0f, 1.0f) * 255.0f);
				pixels[index * 3 + 2] = (unsigned char)(ClampFloat(b, 0.0f, 1.0f) * 255.0f);
			}
		}
	}
}
