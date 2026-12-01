// Regression checks for the physics used by the interactive application.
#include "Simulation.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <stdexcept>

namespace ml2d { DemoCaseId gStartupCase=DemoCaseId::KarmanVortex; bool gHelpRequested=false; }
using ml2d::gSim;
using ml2d::AdvanceOneUiFrame;
using ml2d::ApplyLoadedStartupParams;

namespace {
void checkNear(const char* name, double got, double expected, double tol=1e-6) {
    if (!std::isfinite(got) || std::abs(got-expected)>tol)
        throw std::runtime_error(std::string(name)+" actual="+std::to_string(got)+" expected="+std::to_string(expected));
}
void init(DemoCaseId id) {
    gSim.smokeEnabled = false;
    gSim.Init(id);
}
std::vector<int> cells() {
    std::vector<int> all(gSim.flow->count);
    std::iota(all.begin(),all.end(),0);
    return all;
}
void checkEdges(DemoCaseId id) {
    gSim.smokeEnabled = false;
    gSim.Init(id,96,192);
    gSim.stepsPerFrame=5;
    AdvanceOneUiFrame();
    const auto& def=gSim.definition;
    const float perturb=GetBoundaryStrategy(def).InletPerturbation(def,4);
    int sampled=0;
    for(int y=0;y<def.ny;++y) for(int x=0;x<def.nx;++x) {
        if(x && y && x<def.nx-1 && y<def.ny-1) continue;
        const auto flag=GetDemoCaseBaseFlag(def,x,y);
        const auto m=gSim.flow->Moments(y*def.nx+x);
        if(flag==ML_OUTLET) {
            if (!std::isfinite(m.rho+m.ux+m.uy)) throw std::runtime_error("nonfinite outlet");
        } else {
            checkNear("boundary ux",m.ux,flag==ML_INLET?def.inletUx+perturb:0);
            checkNear("boundary uy",m.uy,flag==ML_INLET?def.inletUy:0);
        }
        ++sampled;
    }
    // A non-uniform manufactured interior distinguishes copied side outlets
    // and the two-row top condition from a wall or a stale boundary value.
    for(int y=1;y<def.ny-1;++y) for(int x=1;x<def.nx-1;++x)
        WriteEquilibriumMoments2D(gSim.flow,y*def.nx+x,1,.0001f*x,.0002f*y);
    RefreshDemoCaseBoundaries(gSim.flow,def,4);
    for(int y=0;y<def.ny;++y) for(int x=0;x<def.nx;++x) {
        if(GetDemoCaseBaseFlag(def,x,y)!=ML_OUTLET) continue;
        const int ix=std::clamp(x,1,def.nx-2), iy=std::clamp(y,1,def.ny-2);
        const bool top=y==def.ny-1 && x>0 && x<def.nx-1;
        const auto m=gSim.flow->Moments(y*def.nx+x);
        checkNear("outlet ux",m.ux,.0001*ix);
        checkNear("outlet uy",m.uy,.0002*(iy-(top?.9:0)));
    }
    std::cout<<"PASS edges "<<def.cliName<<" sampled="<<sampled<<"\n";
}
void testForcing() {
    init(DemoCaseId::JetFlow);
    const float fx=.001f,fy=-.0007f,ux=.02f,uy=.01f;
    for(int i:cells()) {
        WriteEquilibriumMoments2D(gSim.flow,i,1,ux,uy);
        gSim.flow->forcex[i]=fx;gSim.flow->forcey[i]=fy;
    }
    gSim.solver.UploadCells(0,cells(),false);
    const double omega=1/(.5+3*gSim.definition.viscosity);
    const double u=ux+fx/2,v=uy+fy/2;
    const double dev=(1-omega)*(ux*ux-uy*uy)/2;
    const double shape=(1-omega)*(fx*u-fy*v)/2;
    for (int step=1;step<=12;++step) {
        gSim.solver.mlIterateGpu();gSim.solver.Download(0,false);
        const auto m=gSim.flow->Moments(96*96+48);
        checkNear("endpoint ux",m.ux,ux+step*fx);
        checkNear("endpoint uy",m.uy,uy+step*fy);
        if(step==1) {
            checkNear("forced Sxx",m.sxx,dev+((1+omega)*u*u+(1-omega)*v*v)/2+fx*u+shape,2e-7);
            checkNear("forced Syy",m.syy,-dev+((1+omega)*v*v+(1-omega)*u*u)/2+fy*v-shape,2e-7);
            checkNear("forced Sxy",m.sxy,(1-omega)*ux*uy+omega*u*v+(1-omega/2)*(fy*u+fx*v),2e-7);
        }
    }
    std::cout<<"PASS oblique forcing, 12 endpoints and all three stresses\n";
}
void testGrouping() {
    std::vector<float> reference;
    std::array<float,8> bodyRef{};
    for(int group:{1,5,15}) {
        init(DemoCaseId::FsiFall);
        gSim.stepsPerFrame=group;
        for(int t=0;t<60;t+=group) AdvanceOneUiFrame();
        if(!gSim.simulationError.empty()) throw std::runtime_error(gSim.simulationError);
        checkNear("steps",gSim.iteration,60,0);
        auto& bs=gSim.bodySystem;
        const auto& b=bs.bodies[0];
        std::array<float,8> body={b.x,b.y,b.vx,b.vy,b.angle,bs.forceX[0],bs.forceY[0],bs.torque[0]};
        for(float v:body) if(!std::isfinite(v)) throw std::runtime_error("nonfinite FSI");
        const auto n=6*gSim.flow->count;
        if(group==1) {bodyRef=body; reference.assign(gSim.flow->fMom,gSim.flow->fMom+n);}
        else if(body!=bodyRef || !std::equal(reference.begin(),reference.end(),gSim.flow->fMom))
            throw std::runtime_error("frame grouping changes trajectory or fluid");
        std::cout<<"PASS group="<<group<<" x="<<b.x<<" y="<<b.y<<" vx="<<b.vx<<" fx="<<bs.forceX[0]<<"\n";
    }
}
void pair(float distance,float speed,ObstacleShape shape,float yOffset=0.f,float angle=0.f, bool rotation=true) {
    init(DemoCaseId::FsiFall);
    auto& bs=gSim.bodySystem;
    bs.shape=shape; bs.bodyCount=2; bs.gravityCoefficient=0; bs.angularVelocityEnabled=rotation;
    bs.bodies[1]=bs.bodies[0];
    for(int i=0;i<2;++i) {
        auto& b=bs.bodies[i];
        b.x=b.tx=40+i*distance;b.y=b.ty=70+i*yOffset;
        b.radius=4;b.width=12;b.height=2;b.angle=angle;b.vx=i?-speed:speed;
    }
    if (!rotation) bs.bodies[0].angularVelocity=.13f;
    bs.Classify(gSim.flow,gSim.definition,gSim.solver);
    bs.IntegrateAll(gSim.flow,gSim.definition,gSim.solver,1);
}
void testBodies() {
    auto& bs=gSim.bodySystem;
    for(auto scenario:std::array<std::array<float,3>,4>{{
        {8.1f,.1f,-.05f},{7.5f,-.1f,-.1f},{7.5f,0,0},{0,0,0}}}) {
        pair(scenario[0],scenario[1],ObstacleShape::Circle);
        checkNear("distance",bs.bodies[1].x-bs.bodies[0].x,8,1e-5);
        checkNear("left vx",bs.bodies[0].vx,scenario[2]);checkNear("right vx",bs.bodies[1].vx,-scenario[2]);
    }
    pair(2,.05f,ObstacleShape::Rectangle,5,.3f);
    checkNear("separate rectangles",bs.bodies[0].vx,.05);
    checkNear("separate rectangle x",bs.bodies[0].x,40.05,3e-6);
    pair(12.1f,.1f,ObstacleShape::Rectangle,.7f);
    checkNear("box momentum",bs.bodies[0].vx+bs.bodies[1].vx,0);
    if(bs.bodies[0].vx>=0 || std::abs(bs.bodies[0].angularVelocity)<1e-5) throw std::runtime_error("off-center rectangle impulse");
    pair(12.1f,.1f,ObstacleShape::Rectangle,.7f,0.f,false);
    checkNear("rotation disabled vx",bs.bodies[0].vx,-.05);
    checkNear("rotation disabled omega",bs.bodies[0].angularVelocity,0);
    bs.bodies[1].vx=.07f; bs.forceX[1]=-2;bs.forceX[0]=1;bs.torque[1]=3;bs.hasForceSample[1]=true;
    bs.RemoveBody(gSim.flow,gSim.definition,gSim.solver,0);
    checkNear("survivor velocity",bs.bodies[0].vx,.07);checkNear("survivor load",bs.forceX[0],-2);
    checkNear("survivor torque",bs.torque[0],3);checkNear("survivor filter",bs.hasForceSample[0],1);
    std::cout<<"PASS circles, oriented rectangles, angular impulse and body removal\n";
}
void testReleasedCell() {
    init(DemoCaseId::FsiFall);
    auto& bs=gSim.bodySystem;
    const int p=170*96+30;
    for (int i:cells()) {
        if(gSim.flow->flag[i]==ML_SOLID) WriteEquilibriumMoments2D(gSim.flow,i,1,0,0);
        else WriteEquilibriumMoments2D(gSim.flow,i,1.04f,.075f,.01f);
    }
    gSim.solver.UploadCells(0,cells(),false);
    bs.RemoveBody(gSim.flow,gSim.definition,gSim.solver,0);
    gSim.solver.Download(0,false);
    const auto m=gSim.flow->Moments(p);
    checkNear("deep released density",m.rho,1.04,2e-6);checkNear("deep released velocity",m.ux,.075);
    std::cout<<"PASS deep released rho="<<m.rho<<" ux="<<m.ux<<"\n";
}
void testTimeSampling() {
    init(DemoCaseId::JetFlow);
    const auto all=cells();
    const int p=96*96+40;
    for(int i:all) {
        WriteEquilibriumMoments2D(gSim.flow,i,1,.2f,0);
        gSim.flow->fMomPost[6*i+1]=0; // analytical endpoint ramp 0 -> .2
    }
    gSim.solver.UploadCells(0,all,false);
    std::fill(gSim.smoke.begin(),gSim.smoke.end(),0.f);
    gSim.smoke[3*p]=2;
    gSim.solver.UploadSmokeAll(0,gSim.smoke);
    gSim.solver.AdvectSmokeGpu(0,1,1,0,0,0,0,0,0,0);
    gSim.solver.DownloadSmokeAll(0,gSim.smoke);
    double m=0,mx=0;
    for(int x=0;x<96;++x) {
        const double d=gSim.smoke[3*(96*96+x)]; m+=d; mx+=x*d;
    }
    checkNear("concentration above one",m,2,1e-5);
    checkNear("ramp displacement",mx/m-40,.1,1e-5);
    std::cout<<"PASS scalar time ramp displacement="<<mx/m-40<<" mass="<<m<<"\n";
}
// Compare every cell against a full host readback after every single step.
void testCouplingReadback() {
    for (int bodies : {0, 2}) {
        std::vector<REAL> referenceMoments, referenceSmoke;
        std::vector<MLLATTICENODE_FLAG> referenceFlags;
        std::vector<unsigned char> referencePixels;
        for (int group : {1, 15}) {
            gSim.smokeEnabled = true;
            gSim.Init(DemoCaseId::JetFlow, 128, 192);
            auto& system = gSim.bodySystem;
            system.bodyCount = bodies;
            system.shape = ObstacleShape::Rectangle;
            for (int i = 0; i < bodies; ++i) {
                auto& b = system.bodies[i];
                b.x = b.tx = 45.f + 18.f*i;
                b.y = b.ty = 48.f;
                b.radius = 9.f; b.width = 18.f; b.height = 6.f;
                b.angle = i ? -.4f : .4f;
                b.vx = i ? -.12f : .12f; b.angularVelocity = .004f;
                b.fluidAffectsSolid = true;
            }
            gSim.RefreshEditedBodies();
            gSim.stepsPerFrame = group;
            for (int step = 0; step < 45; step += group) gSim.Step();
            if (!gSim.simulationError.empty()) throw std::runtime_error(gSim.simulationError);
            gSim.solver.DownloadSmokeAll(0, gSim.smoke);
            const int count = gSim.flow->count;
            if (group == 1) {
                referenceMoments.assign(gSim.flow->fMom, gSim.flow->fMom + 6 * count);
                referenceFlags.assign(gSim.flow->flag, gSim.flow->flag + count);
                referenceSmoke = gSim.smoke;
                referencePixels = gSim.pixels;
            } else if (!std::equal(referenceMoments.begin(), referenceMoments.end(), gSim.flow->fMom) ||
                       !std::equal(referenceFlags.begin(), referenceFlags.end(), gSim.flow->flag) ||
                       referenceSmoke != gSim.smoke || referencePixels != gSim.pixels) {
                throw std::runtime_error("regional coupling readback disagrees with full readback");
            }
        }
    }
    std::cout << "PASS regional/full readback: no bodies and two rotating rectangles, 45 steps\n";
}
void testLoadedViscosity() {
    init(DemoCaseId::JetFlow);
    auto& settings=gSim.loadedParams;
    settings.valid=true;settings.caseId=DemoCaseId::JetFlow;settings.def=gSim.definition;
    settings.stepsPerFrame=1;
    for(bool restart:{false,true}) {
        settings.def.viscosity=restart?.035f:.025f;
        ApplyLoadedStartupParams(nullptr,restart);
        float device=0;
        if(cudaMemcpy(&device,&gSim.solver.lbm_dev_gpu[0]->vis_shear,sizeof(device),cudaMemcpyDeviceToHost)!=cudaSuccess)
            throw std::runtime_error("viscosity readback failed");
        checkNear("host viscosity",gSim.flow->vis_shear,settings.def.viscosity,0);
        checkNear("device viscosity",device,settings.def.viscosity,0);
    }
    std::cout<<"PASS viscosity readback hot load and forced restart\n";
}
void testGuards() {
    init(DemoCaseId::JetFlow);
    for(int i:cells()) {WriteEquilibriumMoments2D(gSim.flow,i,1,0,0);gSim.flow->forcex[i]=.8f;}
    gSim.solver.UploadCells(0,cells(),false);
    gSim.solver.mlIterateGpu();gSim.solver.Download(0,false);
    if(!gSim.flow->speedClips) throw std::runtime_error("speed clip counter");
    for(int i:cells()) WriteMoments2D(gSim.flow,i,3,0,0,2,2,0);
    gSim.solver.UploadCells(0,cells(),false);
    gSim.solver.mlIterateGpu();gSim.solver.Download(0,false);
    if(!gSim.flow->densityResets || !gSim.flow->negativePopulations) throw std::runtime_error("reset or clipping counter");
    std::cout<<"PASS forced guard counts density="<<gSim.flow->densityResets<<" speed="<<gSim.flow->speedClips
             <<" populations="<<gSim.flow->negativePopulations<<"\n";
}
}
int main() {
    try {
        std::cout<<std::setprecision(10)<<std::unitbuf;
        for(auto id:{DemoCaseId::FsiFall,DemoCaseId::KarmanVortex,DemoCaseId::JetFlow}) checkEdges(id);
        testForcing();testGrouping();testBodies();testReleasedCell();testTimeSampling();testCouplingReadback();testLoadedViscosity();testGuards();
        gSim.Release();
        return 0;
    } catch(const std::exception& error) {
        std::cerr<<"FAIL "<<error.what()<<"\n";return 1;
    }
}
