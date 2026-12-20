// Orthographic studio renderer. One depth test for the body, equipment and muscle IDs.
// Keep the flat illustration palette and contact shading stable across every frame.
#include <algorithm>
#include <cmath>
#include <vector>
#include <cstdint>
using namespace std;
struct Vec {
    float x,y,z;
    Vec operator+(Vec b)const{return {x+b.x,y+b.y,z+b.z};}
    Vec operator-(Vec b)const{return {x-b.x,y-b.y,z-b.z};}
    Vec operator*(float w)const{return {x*w,y*w,z*w};}
    float dot(Vec b)const{return x*b.x+y*b.y+z*b.z;}
    Vec unit()const{return *this*(1.f/sqrtf(dot(*this)+1.e-9f));}
};
struct Vertex {Vec p,n;};
struct Pixel {float depth=-10.f; int obj=0; Vec n={};};
struct Material {Vec color; float gloss; int region; int side;};
static float sat(float x){return max(0.f,min(1.f,x));}
static uint8_t asByte(float x){return uint8_t(clamp(x+.5f,0.f,255.f));}
static float square(float x){return x*x;}

extern "C" void draw(int size,int aa,int nf,const Vertex* pts,const int* indices,
                    const Material* materials,const uint8_t* states,uint8_t* rgb,
                    uint8_t* mask, const float* floor){
    int w=size*aa;
    vector<Pixel> buffer(w*w);
    for(int i=0;i<nf;i++){
        const int *f=indices+4*i;
        Vertex a=pts[f[0]], b=pts[f[1]], c=pts[f[2]];
        Vec d=b.p-a.p,e=c.p-a.p;
        float det=d.x*e.y-d.y*e.x;
        if(abs(det)<1e-6f)continue;
        int l=max(0,(int)ceilf(min({a.p.x,b.p.x,c.p.x})));
        int r=min(w-1,(int)floorf(max({a.p.x,b.p.x,c.p.x})));
        int t=max(0,(int)ceilf(min({a.p.y,b.p.y,c.p.y})));
        int u=min(w-1,(int)floorf(max({a.p.y,b.p.y,c.p.y})));
        for(int y=t;y<=u;y++)for(int x=l;x<=r;x++){
            float v=((x-a.p.x)*e.y-(y-a.p.y)*e.x)/det;
            float s=((y-a.p.y)*d.x-(x-a.p.x)*d.y)/det;
            if(v<-.0001f||s<-.0001f||v+s>1.0001f)continue;
            float z=a.p.z+v*d.z+s*e.z;
            auto &p=buffer[y*w+x];
            if(z>p.depth){
                p={z,f[3],(a.n*(1-v-s)+b.n*v+c.n*s).unit()};
            }
        }
    }
    const int dirs[8][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{-1,-1},{-1,1},{-1,-1}};
    float ratio=w/1080.f;
    auto get=[&](int x,int y)->const Pixel&{
        return buffer[clamp(y,0,w-1)*w+clamp(x,0,w-1)];
    };
    for(int y=0;y<w;y+=aa)for(int x=0;x<w;x+=aa){
        Vec total{};
        int out=(y/aa)*size+x/aa;
        float shade=1.f;
        for(int k=0;k<8;k+=4){
            float dy=(y/aa-floor[k+1])/floor[k+3];
            if(abs(dy)>2.f)continue;
            float dx=(x/aa-floor[k])/floor[k+2];
            shade*=1.f-.53f*expf(-2.f*(dx*dx+dy*dy));
        }
        for(int j=y;j<y+aa;j++)for(int i=x;i<x+aa;i++){
            const auto &p=buffer[j*w+i];
            const Material &mat=materials[p.obj];
            int reg=mat.region;
            if(j==y+aa/2&&i==x+aa/2)mask[out]=reg==0?0:reg+((mat.side<0)?32:0);
            if(!p.obj){total=total+Vec{26,23,21}*shade;continue;}
            float crease=0,occlusion=0;
            for(int k=0;k<8;k++){
                int dx=dirs[k][0],dy=dirs[k][1];
                auto &q=get(i+dx*max(1,int(ratio*.98f)),j+dy*max(1,int(ratio*.98f)));
                if(q.obj!=p.obj && q.obj && abs(q.depth-p.depth)<.024f &&
                   (reg!=0||materials[q.obj].region!=0))crease+=.18f;
                for(int range: {5,16,36}){
                    int step=max(1,int(range*ratio));
                    auto &other=get(i+dx*step,j+dy*step);
                    float dz=other.depth-p.depth;
                    if(dz<=0.f||dz>.29f)continue;
                    Vec v={dx*step*1.95f/w,-dy*step*1.95f/w,dz};
                    occlusion+=sat(v.unit().dot(p.n)-.09f)*sat(1.f-dz/.29f);
                }
            }
            Vec n=p.n;
            float key=sat(-.54f*n.x+.72f*n.y+.43f*n.z);
            float light=.65f+.38f*key+.12f*n.y+.095f*sat(.88f*n.x+.3f*n.z);
            float spec=sat(-.28f*n.x+.46f*n.y+.84f*n.z);
            float edge=square(1.f-sat(n.z));
            float rim=edge*(.15f+.85f*sat(.55f+.56f*n.y-.4f*n.x));
            float shine=mat.gloss*(powf(spec,13.f)*.14f+powf(spec,46.f)*.08f);
            auto state=states[reg+((mat.side<0)?32:0)];
            Vec base=state==2?Vec{255,88,46}:state==1?Vec{174,79,42}:mat.color;
            if(state) light=.37f+.68f*light;
            Vec color=base*light+Vec{245,225,207}*(shine+rim*(state?.34f:.57f));
            float contact=1.f-min(.44f,occlusion*.034f);
            color=color*(contact*(1-min(.56f,crease)));
            total=total+color;
        }
        total=total*(1.f/(aa*aa));
        rgb[out*3]=asByte(total.x);
        rgb[out*3+1]=asByte(total.y);
        rgb[out*3+2]=asByte(total.z);
    }
}
