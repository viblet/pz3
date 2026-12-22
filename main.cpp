#define SDL_MAIN_HANDLED   // обычный main, без SDL2main
#include <SDL2/SDL.h>
#include <chrono>
#include <cstdio>
#include "physics.hpp"

void disc(SDL_Renderer* r, Vec p, double rad){
    for(int y=-int(rad);y<=int(rad);y++){
        int x=int(std::sqrt(rad*rad-y*y));
        SDL_RenderDrawLine(r,int(p.x)-x,int(p.y)+y,int(p.x)+x,int(p.y)+y);
    }
}
int main(int, char**){
    SDL_SetMainReady();
    if(SDL_Init(SDL_INIT_VIDEO)!=0){ std::puts(SDL_GetError()); return 1; }
    SDL_Window* win=SDL_CreateWindow("PZ3",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,1000,720,0);
    SDL_Renderer* ren=SDL_CreateRenderer(win,-1,SDL_RENDERER_PRESENTVSYNC);
    World w; double speed=BULLET_SPEED, acc=0, ms=0; int hz=PHYS_HZ;
    bool paused=false, quit=false; std::vector<Vec> prev;
    auto restart=[&]{ w.reset(speed); prev.clear(); acc=0; };
    restart();
    auto last=std::chrono::steady_clock::now();
    while(!quit){
        SDL_Event ev; bool single=false;
        while(SDL_PollEvent(&ev)){
            if(ev.type==SDL_QUIT) quit=true;
            if(ev.type!=SDL_KEYDOWN) continue;
            SDL_Keycode k=ev.key.keysym.sym;
            if(k>=SDLK_1&&k<=SDLK_3){ w.mode=Mode(k-SDLK_1); restart(); }
            if(k==SDLK_r) restart();
            if(k==SDLK_SPACE) paused=!paused;
            if(k==SDLK_n) single=true;
            if(k==SDLK_UP){ speed+=500; restart(); }
            if(k==SDLK_DOWN && speed>500){ speed-=500; restart(); }
            if(k==SDLK_e) w.e = w.e>0.95? 0.0 : w.e+0.2;
            if(k==SDLK_h){ hz = hz==60?120:60; restart(); }
        }
        auto t=std::chrono::steady_clock::now();
        double frame=std::min(std::chrono::duration<double>(t-last).count(),0.1); last=t;
        double dt=1.0/hz;
        if(!paused) acc+=frame;
        if(single) acc=dt;                        // один шаг физики на паузе
        while(acc>=dt){                           // фиксированный шаг + аккумулятор
            prev.clear(); for(auto& o:w.c) prev.push_back(o.p);
            auto t0=std::chrono::steady_clock::now();
            w.step(dt);
            ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
            acc-=dt;
        }
        double alpha = paused?1.0:acc/dt;         // интерполяция для отрисовки
        SDL_SetRenderDrawColor(ren,20,22,30,255); SDL_RenderClear(ren);
        SDL_SetRenderDrawColor(ren,200,200,200,255);
        for(auto& b:w.boxes){
            SDL_Rect q{int(b.lo.x),int(b.lo.y),int(b.hi.x-b.lo.x),int(b.hi.y-b.lo.y)};
            SDL_RenderFillRect(ren,&q);
        }
        for(size_t i=0;i<w.c.size();i++){
            auto& o=w.c[i];
            Vec p = prev.size()==w.c.size()? prev[i]+(o.p-prev[i])*alpha : o.p;
            if(o.fast) SDL_SetRenderDrawColor(ren,255,80,60,255);
            else if(o.invM==0) SDL_SetRenderDrawColor(ren,130,130,150,255);
            else SDL_SetRenderDrawColor(ren,70,170,255,255);
            disc(ren,p,o.r);
        }
        SDL_RenderPresent(ren);
        const char* names[]={"Discrete","CCD","Multi-rate"};
        char title[200];
        std::snprintf(title,sizeof title,"%s | %d Hz | v=%.0f | e=%.1f | %.3f ms/step | fast steps=%d",
            names[int(w.mode)],hz,speed,w.e,ms,w.fastSteps);
        SDL_SetWindowTitle(win,title);
        SDL_Delay(1);
    }
    SDL_DestroyRenderer(ren); SDL_DestroyWindow(win); SDL_Quit();
    return 0;
}
