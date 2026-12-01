// Exercise the real ImGui controls and the CUDA application without a desktop window.
#include "Simulation.h"
#include "UiPanel.h"
#include "imgui_internal.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace ml2d { DemoCaseId gStartupCase=DemoCaseId::KarmanVortex; bool gHelpRequested=false; }
using namespace ml2d;
namespace {
void require(bool ok,const char* description) {
    if(!ok) throw std::runtime_error(description);
}
void frame() {
    const auto size=ImGui::GetIO().DisplaySize;
    ImGui::NewFrame();
    UiPanel::BuildAppUi(nullptr,ComputeLayout(int(size.x),int(size.y)));
    ImGui::Render();
    require(ImGui::GetDrawData()->TotalVtxCount>0,"Empty panel");
}
void press(const char* label,bool insidePage=false) {
    // GetID outside Begin() needs the owning window and the original ID stack.
    ImGuiWindow* root=ImGui::FindWindowByName("二维控制面板###controls");
    require(root!=nullptr,"Missing panel");
    ImGuiWindow* owner=root;
    if(insidePage) {
        owner=nullptr;
        for(auto* child:root->DC.ChildWindows) if(child->Active) {owner=child;break;}
        require(owner!=nullptr,"Missing page");
    }
    ImGui::ActivateItemByID(owner->GetID(label));
    frame();
    frame();
}
float sourceDensity() {
    gSim.solver.DownloadSmokeAll(0,gSim.smoke);
    return gSim.smoke[(gSim.definition.ny/4*gSim.definition.nx+gSim.definition.nx/2)*3];
}
void layouts() {
    const auto style=ImGui::GetStyle();
    for(auto size : {std::array<int,3>{820,650,0},{1040,820,0},{1440,900,1},{1920,1080,2}}) {
        gSim.uiSizeMode=UiSizeMode(size[2]);
        ImGui::GetStyle()=style;
        ImGui::GetStyle().ScaleAllSizes(gSim.UiScale());
        ImGui::GetIO().FontGlobalScale=gSim.UiScale();
        ImGui::GetIO().DisplaySize=ImVec2(float(size[0]),float(size[1]));
        int page=0;
        for(const char* name:{"烟雾","流场","物体","设置"}) {
            frame();press(name);
            require(UiPanel::selectedPage==page++,"Navigation selected the wrong page");
            for(auto* w:ImGui::GetCurrentContext()->Windows)
                if(w->Active) require(w->ScrollMax.x<=1.f,"Horizontal panel overflow");
        }
    }
    ImGui::GetStyle()=style;
    gSim.uiSizeMode=UiSizeMode(0);
    ImGui::GetIO().FontGlobalScale=gSim.UiScale();
    ImGui::GetIO().DisplaySize=ImVec2(1040,820);
}
}
int main() {
    try {
        require(UiPanel::selectedPage == 1, "Expected the flow panel at startup");
        for (auto id : {DemoCaseId::JetFlow, DemoCaseId::FsiFall, DemoCaseId::KarmanVortex}) {
            gSim.Init(id);
            const auto expected = id == DemoCaseId::KarmanVortex ?
                DemoFieldView::Vorticity : DemoFieldView::VelocityMagnitude;
            require(gSim.fieldView == expected, "Expected the case's default flow view");
        }
        const auto* solid = std::find(gSim.flow->flag, gSim.flow->flag + gSim.flow->count, ML_SOLID);
        require(solid != gSim.flow->flag + gSim.flow->count, "Missing test body");
        const size_t pixel = 3 * (solid - gSim.flow->flag);
        for (auto view : {DemoFieldView::VelocityMagnitude, DemoFieldView::Vorticity, DemoFieldView::Smoke}) {
            gSim.SelectFieldView(view);
            require(gSim.pixels[pixel] == 32 && gSim.pixels[pixel+1] == 141 && gSim.pixels[pixel+2] == 121,
                    "Incorrect solid fill");
        }
        std::cout << "PASS public startup views and solid RGB across all views\n";
        gSim.Init(DemoCaseId::KarmanVortex,128,192);
        ImGui::CreateContext();
        require(UiPanel::InitializeAppearance(),"Chinese UI font unavailable");
        auto& io=ImGui::GetIO();
        io.DisplaySize=ImVec2(1040,820);
        io.DeltaTime=1.f/60.f;
        io.Fonts->Build();
        for(wchar_t c:std::wstring(L"烟雾流场物体设置黏涡暂停恢复参数"))
            require(io.FontDefault->FindGlyphNoFallback(ImWchar(c))!=nullptr,"Missing Chinese glyph");
        frame();layouts();press("烟雾");
        require(sourceDensity()==1,"Initial scalar puff missing");
        press("添加圆形烟团",true);
        require(sourceDensity()==2 && gSim.iteration==0,"Add puff while paused");
        press("启用烟雾",true);
        require(!gSim.smokeEnabled && sourceDensity()==0 && gSim.fieldView==DemoFieldView::VelocityMagnitude,"Disable smoke");
        gSim.ToggleFieldView();gSim.ToggleFieldView();
        require(gSim.fieldView==DemoFieldView::VelocityMagnitude,"Fluid-only view cycle");
        gSim.stepsPerFrame=2;
        press("推进一帧");
        require(gSim.iteration==2 && gSim.paused && sourceDensity()==0,"Paused fluid-only step");
        press("启用烟雾",true);
        require(!gSim.smokeEnabled,"Changed locked smoke switch");
        gSim.wallFriction=.67f;
        press("重新开始");
        require(gSim.iteration==0 && gSim.paused && std::abs(gSim.wallFriction-.67f)<1e-6,"Restart settings");
        press("启用烟雾",true);
        require(gSim.smokeEnabled && sourceDensity()==1,"Restart and enable smoke");
        press("绘制烟雾",true);
        require(gSim.activeTool==Simulation::InteractionTool::PaintSmoke && gSim.fieldView==DemoFieldView::Smoke,"Select brush");
        gSim.ApplyToolAt(22,34,gSim.activeTool,true);
        press("擦除烟雾",true);
        require(gSim.activeTool==Simulation::InteractionTool::Eraser,"Select eraser");
        gSim.solver.DownloadSmokeAll(0,gSim.smoke);
        const int brushPixel=3*(34*gSim.definition.nx+22);
        require(gSim.smoke[brushPixel]>0,"Brush did not paint");
        gSim.ApplyToolAt(22,34,gSim.activeTool,true);
        gSim.solver.DownloadSmokeAll(0,gSim.smoke);
        require(gSim.smoke[brushPixel]==0,"Eraser did not clear");
        gSim.ToggleFieldView();
        require(gSim.activeTool==Simulation::InteractionTool::None,"Hidden brush stayed active");
        press("开始###run"); require(!gSim.paused,"Start button");
        press("暂停###run"); require(gSim.paused,"Pause button");
        require(gSim.simulationError.empty(),"Simulation error");
        ImGui::DestroyContext();gSim.Release();
        std::cout<<"PASS UI: four pages at four sizes, Chinese glyphs, no horizontal overflow\n"
            <<"PASS UI controls: add puff, pure fluid, view cycle, single step, restart, lock, paint/erase, start/pause\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL "<<e.what()<<'\n';
        if(ImGui::GetCurrentContext()) ImGui::DestroyContext();
        gSim.Release();return 1;
    }
}
