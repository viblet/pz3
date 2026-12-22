#include "physics.hpp"
#include <chrono>
#include <cstdio>

struct Res { int through; double ms, jitter; std::vector<Circle> state; };
Res run(Mode m,double speed){
    World w; w.mode=m; w.reset(speed);
    std::vector<bool> thr(w.c.size());
    double total=0, jit=0;
    for(int f=0;f<600;f++){
        auto t0=std::chrono::steady_clock::now();
        w.step(1.0/PHYS_HZ);
        total+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        for(size_t i=0;i<w.c.size();i++){
            auto& o=w.c[i];
            if(f<700*60/speed && o.fast && o.p.x>615) thr[i]=true;   // прошёл сквозь стенку
            if(f>=540 && !o.fast && o.invM>0) jit+=std::sqrt(dot(o.v,o.v));
        }
    }
    int n=0; for(bool b:thr) n+=b;
    return {n,total/600,jit/(60*30),w.c};
}
int main(){
    const char* name[]={"Discrete60","CCD60","Multi60/240"};
    for(int m=0;m<3;m++){
        Res a=run(Mode(m),BULLET_SPEED), b=run(Mode(m),BULLET_SPEED);
        bool same=true;
        for(size_t i=0;i<a.state.size();i++)
            same&= a.state[i].p.x==b.state[i].p.x && a.state[i].p.y==b.state[i].p.y;
        printf("%-12s through=%d/3 ms/frame=%.4f jitter=%.2f px/s deterministic=%s\n",
               name[m],a.through,a.ms,a.jitter,same?"yes":"no");
    }
    for(double s: {1000,1500,2000,3000,5000,6000,8000}){
        printf("v=%5.0f through:",s);
        for(int m=0;m<3;m++) printf("  %s %d/3",name[m],run(Mode(m),s).through);
        printf("\n");
    }
}
