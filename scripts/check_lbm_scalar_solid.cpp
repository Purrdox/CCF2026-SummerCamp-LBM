// Native CUDA scalar/solid regression.
#include "Simulation.h"
#include <fstream>
#include <iomanip>
#include <numeric>
namespace ml2d { DemoCaseId gStartupCase=DemoCaseId::KarmanVortex; bool gHelpRequested=false; }
int failures=0;
void Check(const char* name,double value,double expected,double tolerance=1e-6) {
    const bool ok=std::isfinite(value) && std::abs(value-expected)<=tolerance;
    std::cout<<(ok?"PASS ":"FAIL ")<<name<<" value="<<value<<" expected="<<expected<<std::endl;
    failures+=!ok;
}
int main() {
    auto& s=ml2d::gSim;
    s.smokeEnabled=true;
    s.Init(DemoCaseId::KarmanVortex,128,192);
    const int nx=s.definition.nx,ny=s.definition.ny,n=nx*ny;
    std::vector<int> cells(n);std::iota(cells.begin(),cells.end(),0);
    auto id=[&](int x,int y){return y*nx+x;};
    auto reset=[&](float ux,float uy) {
        for(int y=0;y<ny;++y)for(int x=0;x<nx;++x) {
            int i=id(x,y);s.flow->flag[i]=(x==0||y==0||x==nx-1||y==ny-1)?ML_WALL:ML_FLUID;
            WriteEquilibriumMoments2D(s.flow,i,1,ux,uy);
        }
        s.solver.UploadCells(0,cells,true);
        std::fill(s.smoke.begin(),s.smoke.end(),0.0f);
    };
    auto read=[&](){s.solver.DownloadSmokeAll(0,s.smoke);};
    auto advance=[&](float diffusion=0){s.solver.AdvectSmokeGpu(0,1,0,0,0,diffusion,0,0,0,0);read();};
    reset(0,0);
    const int p=id(40,60),distant=id(80,120);
    s.smoke[p*3]=.8f;s.smoke[p*3+1]=.5f;s.smoke[p*3+2]=.3f;s.smoke[distant*3]=.25f;
    s.solver.UploadSmokeAll(0,s.smoke);
    s.flow->flag[p]=ML_SOLID;s.solver.UploadCells(0,{},true);read();
    Check("covered_immediately_rgb",s.smoke[p*3]+s.smoke[p*3+1]+s.smoke[p*3+2],0);
    s.flow->flag[p]=ML_FLUID;s.solver.UploadCells(0,{},true);read();
    Check("uncovered_without_advance",s.smoke[p*3]+s.smoke[p*3+1]+s.smoke[p*3+2],0);
    Check("unaffected_fluid",s.smoke[distant*3],.25);
    // A source upload overlapping an obstacle must not seed a hidden reservoir.
    s.flow->flag[p]=ML_SOLID;s.solver.UploadCells(0,{},true);
    s.smoke[p*3]=.9f;s.solver.UploadSmokeAll(0,s.smoke);read();
    Check("source_inside_obstacle",s.smoke[p*3],0);
    s.smoke[p*3]=.8f;s.solver.UploadSmokeCells(0,{p},s.smoke);read();
    Check("brush_inside_obstacle",s.smoke[p*3],0);
    advance(1);Check("solid_after_diffusion",s.smoke[p*3],0);
    // A wall adjacent to a vertical flow must not freeze the vertical transport.
    reset(0,.5f);
    for(int y=1;y<ny-1;++y)s.flow->flag[id(64,y)]=ML_SOLID;
    s.solver.UploadCells(0,{},true);
    s.smoke[id(63,60)*3]=1;s.solver.UploadSmokeAll(0,s.smoke);advance();
    Check("tangent_origin",s.smoke[id(63,60)*3],.5625);
    Check("tangent_next",s.smoke[id(63,61)*3],.375);
    Check("tangent_next2",s.smoke[id(63,62)*3],.0625);
    double opposite=0;for(int y=1;y<ny-1;++y)opposite+=s.smoke[id(65,y)*3];
    Check("thin_wall_no_leak",opposite,0);
    // A diagonal interpolation donor across a sealed corner is not connected.
    reset(-.4f,-.4f);
    s.flow->flag[id(62,61)]=s.flow->flag[id(63,60)]=ML_SOLID;
    s.solver.UploadCells(0,{},true);
    s.smoke[id(63,61)*3]=1;s.solver.UploadSmokeAll(0,s.smoke);advance();
    Check("closed_corner_no_leak",s.smoke[id(62,60)*3],0);
    reset(.2f,.4f);
    for(int y=1;y<ny-1;++y)s.flow->flag[id(64,y)]=ML_SOLID;
    s.solver.UploadCells(0,{},true);
    std::fill(s.smoke.begin(),s.smoke.end(),.4f);s.solver.UploadSmokeAll(0,s.smoke);advance();
    Check("constant_near_wall",s.smoke[id(65,60)*3],.4);
    // Exercise the actual moving-body path and LBM in the production domain.
    s.Release();s.Init(DemoCaseId::KarmanVortex,512,768);s.stepsPerFrame=15;s.SelectFieldView(DemoFieldView::Smoke);
    std::fill(s.smoke.begin(),s.smoke.end(),0.0f);s.solver.UploadSmokeAll(0,s.smoke);
    auto move=[&](int frame) {
        auto& body=s.bodySystem.bodies[0];body.tx=256+60*std::sin(frame*.08f);body.ty=384+30*std::cos(frame*.08f);
    };
    double vacuumMax=0,solidMax=0,densityMin=0,densityMax=0;int released=0;
    for(int f=0;f<40;++f) {
        move(f);s.Step();read();
        if(!s.simulationError.empty())throw std::runtime_error(s.simulationError);
        for(auto v:s.smoke)vacuumMax=std::max(vacuumMax,double(std::abs(v)));
    }
    Check("moving_cylinder_vacuum_600_steps",vacuumMax,0);
    for(int i=0;i<s.flow->count;++i)for(int c=0;c<3;++c)s.smoke[i*3+c]=s.flow->flag[i]==ML_FLUID?.4f:0;
    s.solver.UploadSmokeAll(0,s.smoke);
    for(int f=40;f<80;++f) {
        std::vector<MLLATTICENODE_FLAG> old(s.flow->flag,s.flow->flag+s.flow->count);
        move(f);s.Step();read();
        if(!s.simulationError.empty()) throw std::runtime_error(s.simulationError);
        for(int i=0;i<s.flow->count;++i) {
            densityMin=std::min(densityMin,double(s.smoke[i*3]));
            densityMax=std::max(densityMax,double(s.smoke[i*3]));
            if(old[i]==ML_SOLID && s.flow->flag[i]==ML_FLUID) {
                ++released; // released fluid may already receive smoke during the 15 physical steps
            }
            if(s.flow->flag[i]==ML_SOLID)solidMax=std::max(solidMax,double(s.smoke[i*3]));
        }
        for(int i=0;i<s.flow->count;++i) {
            if(!std::isfinite(s.smoke[i*3]) || s.smoke[i*3]<0 || s.smoke[i*3]>.400001f)++failures;
            if(s.flow->flag[i]==ML_SOLID)solidMax=std::max(solidMax,double(s.smoke[i*3]));
        }
    }
    Check("moving_cylinder_covered_released_600_steps",solidMax,0);
    std::cout<<std::setprecision(12)<<"released_cells="<<released<<" density_range=["<<densityMin<<','<<densityMax<<"] failures="<<failures<<std::endl;
    if(!released)++failures;
    s.Release();return failures?1:0;
}
