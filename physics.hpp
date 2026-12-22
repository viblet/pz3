#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

struct Vec { double x=0, y=0; };
inline Vec operator+(Vec a,Vec b){return {a.x+b.x,a.y+b.y};}
inline Vec operator-(Vec a,Vec b){return {a.x-b.x,a.y-b.y};}
inline Vec operator*(Vec a,double s){return {a.x*s,a.y*s};}
inline double dot(Vec a,Vec b){return a.x*b.x+a.y*b.y;}

struct Circle { Vec p, v; double r, invM; bool fast=false; };
struct Box { Vec lo, hi; };               // неподвижный AABB
enum class Mode { Discrete, CCD, MultiRate };

// ---- параметры, которые удобно менять на защите ----
const double G=600, RESTITUTION=0.6, BULLET_SPEED=2000;
const int PHYS_HZ=60, FAST_SUB=4;         // быстрые: PHYS_HZ*FAST_SUB = 240 Гц

struct World {
    std::vector<Circle> c;                // динамические и неподвижные круги
    std::vector<Box> boxes;
    Mode mode=Mode::CCD;
    double e=RESTITUTION;
    int fastSteps=0;                      // шагов 240 Гц за последний кадр

    void reset(double speed=BULLET_SPEED, int bullets=3){
        c.clear();
        boxes={{{600,100},{610,700}},     // тонкая стенка 10 px
               {{-100,700},{1100,800}},   // пол
               {{-100,-100},{0,800}},     // левая граница
               {{1000,-100},{1100,800}}}; // правая граница
        for(int i=0;i<4;i++)              // неподвижные круги, радиус x2
            c.push_back({{100+i*130.0, i%2?520.0:460.0},{},18,0});
        for(int i=0;i<30;i++)             // обычные тела
            c.push_back({{40+(i%10)*52.0+(i/10)*7.0, 580+(i/10)*30.0},{},9,1});
        for(int i=0;i<bullets;i++)        // снаряды
            c.push_back({{93,150+i*60.0},{speed,0},5,4,true});
    }

    // импульс вдоль нормали n (от b к a); b==nullptr означает неподвижную стенку
    void impulse(Circle& a, Circle* b, Vec n){
        Vec vb = b? b->v : Vec{};
        double vn=dot(a.v-vb,n), im=a.invM+(b?b->invM:0);
        if(vn>=0 || im==0) return;
        double rest = vn<-40? e : 0;      // медленные контакты не отскакивают: нет дрожания
        double j=-(1+rest)*vn/im;
        a.v=a.v+n*(j*a.invM);
        if(b) b->v=b->v-n*(j*b->invM);
    }
    void separate(Circle& a, Circle* b, Vec n, double depth){
        double im=a.invM+(b?b->invM:0);
        if(im==0) return;
        double k=std::max(depth-0.05,0.0)*0.8/im;
        a.p=a.p+n*(k*a.invM);
        if(b) b->p=b->p-n*(k*b->invM);
    }
    // дискретная проверка: пересекаются ли тела ПРЯМО СЕЙЧАС
    void hitCircle(Circle& a, Circle& b){
        Vec d=a.p-b.p; double R=a.r+b.r, q=dot(d,d);
        if(q>=R*R || a.invM+b.invM==0) return;
        double len=std::sqrt(q); Vec n= len>1e-9? d*(1/len) : Vec{0,-1};
        impulse(a,&b,n); separate(a,&b,n,R-len);
    }
    void hitBox(Circle& a, const Box& w){
        if(a.invM==0) return;
        Vec q{std::clamp(a.p.x,w.lo.x,w.hi.x), std::clamp(a.p.y,w.lo.y,w.hi.y)};
        Vec d=a.p-q; double s=dot(d,d), depth; Vec n;
        if(s>=a.r*a.r) return;
        if(s>1e-12){ double len=std::sqrt(s); n=d*(1/len); depth=a.r-len; }
        else {                            // центр внутри: выталкиваем к ближайшей грани
            double l=a.p.x-w.lo.x, r=w.hi.x-a.p.x, t=a.p.y-w.lo.y, b=w.hi.y-a.p.y;
            double m=std::min({l,r,t,b});
            n = m==l?Vec{-1,0}: m==r?Vec{1,0}: m==t?Vec{0,-1}:Vec{0,1};
            depth=m+a.r;
        }
        impulse(a,nullptr,n); separate(a,nullptr,n,depth);
    }
    void solve(int iters){
        for(int k=0;k<iters;k++)
            for(size_t i=0;i<c.size();i++){
                for(size_t j=i+1;j<c.size();j++) hitCircle(c[i],c[j]);
                for(auto& w:boxes) hitBox(c[i],w);
            }
    }

    // ---- CCD: время первого касания внутри [0, tmax], иначе -1 ----
    static double toiCircle(Vec p, Vec v, double R, double tmax){
        double a=dot(v,v), b=dot(p,v), k=dot(p,p)-R*R;
        if(k<=0 || b>=0 || a<1e-12) return -1;   // уже касаются или расходятся
        double D=b*b-a*k;
        if(D<0) return -1;
        double t=(-b-std::sqrt(D))/a;
        return t<=tmax? std::max(t,0.0) : -1;
    }
    static double toiBox(const Circle& a, const Box& w, double tmax){
        double p[2]={a.p.x,a.p.y}, v[2]={a.v.x,a.v.y};
        double lo[2]={w.lo.x,w.lo.y}, hi[2]={w.hi.x,w.hi.y};
        double in=-1e18, out=1e18;
        for(int k=0;k<2;k++){             // покомпонентно по осям (метод слоёв)
            double mn=lo[k]-a.r, mx=hi[k]+a.r;
            if(std::abs(v[k])<1e-12){ if(p[k]<=mn||p[k]>=mx) return -1; continue; }
            double t1=(mn-p[k])/v[k], t2=(mx-p[k])/v[k];
            in=std::max(in,std::min(t1,t2)); out=std::min(out,std::max(t1,t2));
        }
        if(in>out || out<0 || in>tmax) return -1;
        double t=std::max(in,0.0);
        double x=p[0]+v[0]*t, y=p[1]+v[1]*t;
        if((x<lo[0]||x>hi[0]) && (y<lo[1]||y>hi[1])){   // угол скруглён
            Vec corner{x<lo[0]?lo[0]:hi[0], y<lo[1]?lo[1]:hi[1]};
            return toiCircle(a.p-corner,a.v,a.r,tmax);
        }
        return in>=0? in : -1;
    }
    void sweep(double dt){
        double rem=dt;
        for(int ev=0; ev<300 && rem>1e-9; ev++){
            double best=rem; int A=-1,B=-1; bool wall=false, found=false;
            for(int i=0;i<(int)c.size();i++){
                for(int j=i+1;j<(int)c.size();j++){
                    double t=toiCircle(c[i].p-c[j].p, c[i].v-c[j].v, c[i].r+c[j].r, best);
                    if(t>=0){best=t;A=i;B=j;wall=false;found=true;}
                }
                if(c[i].invM==0) continue;
                for(int w=0;w<(int)boxes.size();w++){
                    double t=toiBox(c[i],boxes[w],best);
                    if(t>=0){best=t;A=i;B=w;wall=true;found=true;}
                }
            }
            for(auto& o:c) o.p=o.p+o.v*best;      // двигаем всех к моменту tc
            rem-=best;
            if(!found) return;
            Circle& a=c[A];
            if(wall){
                Vec q{std::clamp(a.p.x,boxes[B].lo.x,boxes[B].hi.x),
                      std::clamp(a.p.y,boxes[B].lo.y,boxes[B].hi.y)};
                Vec d=a.p-q; impulse(a,nullptr,d*(1/std::sqrt(dot(d,d))));
            } else {
                Vec d=a.p-c[B].p; impulse(a,&c[B],d*(1/std::sqrt(dot(d,d))));
            }
        }
        for(auto& o:c) o.p=o.p+o.v*rem;           // лимит событий исчерпан
    }

    void step(double dt){
        fastSteps=0;
        bool multi = mode==Mode::MultiRate;
        for(auto& o:c) if(o.invM>0 && !(multi&&o.fast)) o.v.y+=G*dt;
        if(mode==Mode::CCD){ solve(8); sweep(dt); return; }
        std::vector<Vec> prev; for(auto& o:c) prev.push_back(o.p);
        for(auto& o:c) if(!(multi&&o.fast)) o.p=o.p+o.v*dt;
        // медленные тела и статика (в режиме Discrete сюда входят и снаряды)
        for(int k=0;k<8;k++)
            for(size_t i=0;i<c.size();i++){
                if(multi&&c[i].fast) continue;
                for(size_t j=i+1;j<c.size();j++) if(!(multi&&c[j].fast)) hitCircle(c[i],c[j]);
                for(auto& w:boxes) hitBox(c[i],w);
            }
        if(!multi) return;
        std::vector<Vec> now; for(auto& o:c) now.push_back(o.p);
        double h=dt/FAST_SUB;
        for(int s=1;s<=FAST_SUB;s++){
            fastSteps++;
            // интерполируем положения медленных тел на время подшага
            for(size_t i=0;i<c.size();i++) if(!c[i].fast)
                c[i].p=prev[i]+(now[i]-prev[i])*(double(s)/FAST_SUB);
            for(auto& b:c) if(b.fast){
                b.v.y+=G*h; b.p=b.p+b.v*h;
                for(auto& o:c) if(&o!=&b) hitCircle(b,o);
                for(auto& w:boxes) hitBox(b,w);
            }
            // поправки положения медленных тел переносим в конечное состояние
            for(size_t i=0;i<c.size();i++) if(!c[i].fast)
                now[i]=now[i]+(c[i].p-(prev[i]+(now[i]-prev[i])*(double(s)/FAST_SUB)));
        }
        for(size_t i=0;i<c.size();i++) if(!c[i].fast) c[i].p=now[i];
    }
};
