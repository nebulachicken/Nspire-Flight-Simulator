/*
 * FlightSim v4 - native Ndless port of flightsim_v4.lua
 * Target: TI-Nspire CX II / CX II-T with Ndless installed.
 *
 * The original flight model, aircraft performance, deterministic terrain,
 * obstacle placement, chase camera and control scheme are retained.  Rendering
 * uses the Ndless Nspire Graphic Context (ngc) rather than TI-Nspire Lua's gc.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>

#include <libndls.h>
#include <keys.h>
#include <ngc.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SW 320
#define SH 240
#define CX 160.0f
#define CY 120.0f
#define FOCAL 230.0f
#define NEAR_Z 2.0f
#define WATER_LEVEL (-20.0f)
#define MAX_FACE 112
#define MAX_VERT 8
#define MAX_ITEMS 420
#define TRAIL_LEN 14
#define NRING 7
#define MAX_POLY 24

#define CLAMP(v,lo,hi) ((v)<(lo)?(lo):((v)>(hi)?(hi):(v)))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))

/* ------------------------------- vectors -------------------------------- */
typedef struct { float x, y, z; } Vec3;
static Vec3 v3(float x,float y,float z) { Vec3 v={x,y,z}; return v; }
static Vec3 vadd(Vec3 a,Vec3 b) { return v3(a.x+b.x,a.y+b.y,a.z+b.z); }
static Vec3 vsub(Vec3 a,Vec3 b) { return v3(a.x-b.x,a.y-b.y,a.z-b.z); }
static Vec3 vmul(Vec3 a,float s) { return v3(a.x*s,a.y*s,a.z*s); }
static float vdot(Vec3 a,Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
static Vec3 vcross(Vec3 a,Vec3 b) { return v3(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x); }
static float vlen(Vec3 a) { return sqrtf(vdot(a,a)); }
static Vec3 vnorm(Vec3 a) { float l=vlen(a); return l<1e-8f?v3(0,1,0):vmul(a,1.0f/l); }
static float clampf(float x,float a,float b) { return x<a?a:(x>b?b:x); }

/* ------------------------------- graphics ------------------------------- */
static Gc g_gc;
static void color(int r,int g,int b) {
    gui_gc_setColorRGB(g_gc,CLAMP(r,0,255),CLAMP(g,0,255),CLAMP(b,0,255));
}
static void set_color_f(float r,float g,float b) {
    color((int)(r+0.5f),(int)(g+0.5f),(int)(b+0.5f));
}
static void fog_color(float r,float g,float b,float t) {
    t=clampf(t,0,1);
    set_color_f(r+(172-r)*t,g+(200-g)*t,b+(225-b)*t);
}
static void fill_rect(int x,int y,int w,int h) {
    if(w<=0 || h<=0 || x>=SW || y>=SH || x+w<=0 || y+h<=0) return;
    int x0=MAX(0,x), y0=MAX(0,y), x1=MIN(SW,x+w), y1=MIN(SH,y+h);
    if(x1>x0 && y1>y0) gui_gc_fillRect(g_gc,x0,y0,x1-x0,y1-y0);
}
static void draw_rect(int x,int y,int w,int h) {
    if(x<0) { w+=x; x=0; } if(y<0) { h+=y; y=0; }
    if(x+w>SW) w=SW-x;
    if(y+h>SH) h=SH-y;
    if(w>0 && h>0) gui_gc_drawRect(g_gc,x,y,w,h);
}
static void fill_arc(float x,float y,float rx,float ry) {
    int ix=(int)(x-rx), iy=(int)(y-ry), iw=(int)(2*rx+1), ih=(int)(2*ry+1);
    if(iw<=0 || ih<=0 || ix>=SW || iy>=SH || ix+iw<=0 || iy+ih<=0) return;
    gui_gc_fillArc(g_gc,ix,iy,iw,ih,0,3600);
}
static void line2(float x1,float y1,float x2,float y2) {
    /* Cohen-Sutherland clipping prevents unsigned-coordinate wrap in ngc. */
    int a=(int)x1,b=(int)y1,c=(int)x2,d=(int)y2;
    int code1,code2;
    for(int it=0;it<8;it++) {
        code1=(a<0?1:(a>=SW?2:0)) | (b<0?4:(b>=SH?8:0));
        code2=(c<0?1:(c>=SW?2:0)) | (d<0?4:(d>=SH?8:0));
        if(!(code1|code2)) { gui_gc_drawLine(g_gc,a,b,c,d); return; }
        if(code1&code2) return;
        int out=code1?code1:code2, nx=0,ny=0;
        if(out&8) { if(d==b) return; nx=a+(c-a)*(SH-1-b)/(d-b); ny=SH-1; }
        else if(out&4) { if(d==b) return; nx=a+(c-a)*(0-b)/(d-b); ny=0; }
        else if(out&2) { if(c==a) return; ny=b+(d-b)*(SW-1-a)/(c-a); nx=SW-1; }
        else { if(c==a) return; ny=b+(d-b)*(0-a)/(c-a); nx=0; }
        if(out==code1) { a=nx; b=ny; } else { c=nx; d=ny; }
    }
}
static int ascii_utf16(const char *s,uint16_t *out,int cap) {
    int n=0; while(*s && n<cap-1) out[n++]=(uint8_t)*s++;
    out[n]=0; return n;
}
static int text_width(const char *s,gui_gc_Font font) {
    uint16_t u[160]; int n=ascii_utf16(s,u,160);
    return gui_gc_getStringWidth(g_gc,font,(char*)u,0,n);
}
static void text_at(const char *s,int x,int y,gui_gc_Font font) {
    uint16_t u[160]; ascii_utf16(s,u,160); gui_gc_setFont(g_gc,font);
    gui_gc_drawString(g_gc,(char*)u,x,y,GC_SM_TOP);
}
static void text_center(const char *s,int y,gui_gc_Font font) {
    text_at(s,(int)(CX-text_width(s,font)*0.5f),y,font);
}
typedef struct { float x,y; } Point2;
#define POLY_CLIP_CAP (MAX_POLY*2)
static int point_inside(Point2 p,int edge) {
    if(edge==0) return p.x>=0;
    if(edge==1) return p.x<=SW-1;
    if(edge==2) return p.y>=0;
    return p.y<=SH-1;
}
static Point2 edge_intersection(Point2 a,Point2 b,int edge) {
    Point2 p=a;float t=0;
    if(edge==0 || edge==1) {
        float x=edge==0?0.0f:(float)(SW-1);
        t=(x-a.x)/(b.x-a.x);p.x=x;p.y=a.y+t*(b.y-a.y);
    } else {
        float y=edge==2?0.0f:(float)(SH-1);
        t=(y-a.y)/(b.y-a.y);p.y=y;p.x=a.x+t*(b.x-a.x);
    }
    return p;
}
static int clip_polygon_edge(const Point2 *input,int count,Point2 *output,int edge) {
    if(count<=0) return 0;
    int out_count=0;Point2 previous=input[count-1];
    int previous_inside=point_inside(previous,edge);
    for(int i=0;i<count;i++) {
        Point2 current=input[i];int current_inside=point_inside(current,edge);
        if(current_inside!=previous_inside && out_count<POLY_CLIP_CAP)
            output[out_count++]=edge_intersection(previous,current,edge);
        if(current_inside && out_count<POLY_CLIP_CAP) output[out_count++]=current;
        previous=current;previous_inside=current_inside;
    }
    return out_count;
}
static void fill_poly2(const float *xy,int n) {
    if(n<3 || n>MAX_POLY) return;
    Point2 a[POLY_CLIP_CAP],b[POLY_CLIP_CAP];
    for(int i=0;i<n;i++) a[i]=(Point2){xy[2*i],xy[2*i+1]};
    int count=n;
    for(int edge=0;edge<4 && count>=3;edge++) {
        count=clip_polygon_edge(a,count,b,edge);
        memcpy(a,b,(size_t)count*sizeof(Point2));
    }
    if(count<3) return;
    unsigned int pts[(POLY_CLIP_CAP+1)*2];
    for(int i=0;i<count;i++) {
        pts[2*i]=(unsigned int)CLAMP((int)(a[i].x+0.5f),0,SW-1);
        pts[2*i+1]=(unsigned int)CLAMP((int)(a[i].y+0.5f),0,SH-1);
    }
    /* nGC's count is the number of scalar x/y entries, and the polyline
     * must close by repeating its first point (as in the SDK examples). */
    pts[2*count]=pts[0];
    pts[2*count+1]=pts[1];
    gui_gc_fillPoly(g_gc,pts,(unsigned int)(2*(count+1)));
}

/* Camera coordinates: +X right, +Y up, +Z forward. */
typedef struct { float yaw,pitch; } Camera;
static Vec3 cam_pos={0.0f,5.0f,-80.0f};
static float cam_yaw=0,cam_pitch=-0.2f,cam_sp=0,cam_dist=26,cam_ground=0;
static float cyw=1,syw=0,cpt=1,spt=0;
static Vec3 cam_linear(Vec3 p) {
    float x=p.x*cyw-p.z*syw;
    float z=p.x*syw+p.z*cyw;
    return v3(x,p.y*cpt-z*spt,p.y*spt+z*cpt);
}
static Vec3 to_camera(Vec3 world) { return cam_linear(vsub(world,cam_pos)); }
static void fill_camera(const Vec3 *vertices,int n) {
    Vec3 clip[MAX_POLY]; int count=0;
    if(n<3 || n>MAX_POLY) return;
    for(int i=0;i<n;i++) {
        Vec3 a=vertices[i], b=vertices[(i+1)%n];
        int ina=(a.z>=NEAR_Z), inb=(b.z>=NEAR_Z);
        if(ina) clip[count++]=a;
        if(ina!=inb && count<MAX_POLY) {
            float t=(NEAR_Z-a.z)/(b.z-a.z);
            clip[count++]=v3(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),NEAR_Z);
        }
    }
    if(count<3) return;
    float xy[MAX_POLY*2];
    for(int i=0;i<count;i++) {
        float z=MAX(clip[i].z,NEAR_Z);
        xy[2*i]=clampf(CX+FOCAL*clip[i].x/z,-1500,1500);
        xy[2*i+1]=clampf(CY-FOCAL*clip[i].y/z,-1500,1500);
    }
    fill_poly2(xy,count);
}
static void line3(Vec3 a,Vec3 b) {
    Vec3 p=to_camera(a),q=to_camera(b);
    if(p.z<NEAR_Z && q.z<NEAR_Z) return;
    if(p.z<NEAR_Z) { float t=(NEAR_Z-p.z)/(q.z-p.z); p=vadd(p,vmul(vsub(q,p),t)); }
    if(q.z<NEAR_Z) { float t=(NEAR_Z-q.z)/(p.z-q.z); q=vadd(q,vmul(vsub(p,q),t)); }
    line2(CX+FOCAL*p.x/p.z,CY-FOCAL*p.y/p.z,CX+FOCAL*q.x/q.z,CY-FOCAL*q.y/q.z);
}
static float fog_end=9500;
static float fog_amount(float d) {
    float q=d/MAX(fog_end,1.0f), x=q*sqrtf(q);
    return 1.0f-1.0f/(1.0f+x+x*x*0.5f);
}
static void draw_world_quad(Vec3 a,Vec3 b,Vec3 c,Vec3 d) {
    Vec3 v[4]={to_camera(a),to_camera(b),to_camera(c),to_camera(d)};
    fill_camera(v,4);
}

/* ------------------------- aircraft and flight data --------------------- */
typedef struct {
    const char *name,*short_name,*note;
    float thrust,vsl,valt,alt_full,exp,linear,gravity;
    float stall,rotate,w0,turn_k,camera,rad,scale,wheel,tail,max_sink;
    float pitch_step,roll_step;
    int gear,prop,has_fuel;
    float fuel_capacity,start_alt,start_speed,start_pitch;
} PlaneDef;
static const PlaneDef planes[3]={
    {"SPORT PROP","PROP","Take off at 160 km/h, then pull up",20,125,125,1,1,.1f,25,35,45,.8f,1e9f,26,5,1,1.5f,5.2f,15,.04f,.07f,1,1,0,0,0,0,0},
    {"F/A-18 BLUE ANGELS","F/A-18","Rotate at 270 km/h. Top speed Mach 1.8",12,380,531,11000,.6f,.012f,9.81f,62,75,.65f,150,40,6.5f,1.7f,1.65f,8.9f,10,.035f,.07f,1,0,0,0,0,0,0},
    {"X-43A","X-43A","Air-launched at 12 km. + = boost. Mach 9.6",35,250,2900,30000,1.4f,0,9.81f,140,1e9f,.35f,350,11,1.6f,.4f,.3f,1.9f,0,.02f,.05f,0,0,1,110,12000,240,.05f}
};
typedef struct {
    float x,y,z,yaw,pitch,roll,speed,throttle,vy,ground,flame,fuel;
} Player;
static Player player;
static int current_plane=0, quality=0, camera_distance=0, inverted=0;
static int crashed=0,paused=0,show_help=1,frame_no=0;
static const float camera_multipliers[3]={1.0f,1.7f,.6f};
static float prop_angle=0,trail_clock=0;
static Vec3 trail[TRAIL_LEN]; static int trail_count=0;
static char crash_message[48]="";
static float plane_c_r=1,plane_s_r=0,plane_c_p=1,plane_s_p=0,plane_c_y=1,plane_s_y=0;
static int gear_down=1;

static void set_plane_trig(void) {
    plane_c_r=cosf(player.roll); plane_s_r=sinf(player.roll);
    plane_c_p=cosf(player.pitch); plane_s_p=sinf(player.pitch);
    plane_c_y=cosf(player.yaw); plane_s_y=sinf(player.yaw);
}
static Vec3 plane_rotate(Vec3 v) {
    float x1=v.x*plane_c_r+v.y*plane_s_r;
    float y1=-v.x*plane_s_r+v.y*plane_c_r;
    float y2=y1*plane_c_p+v.z*plane_s_p;
    float z2=-y1*plane_s_p+v.z*plane_c_p;
    return v3(x1*plane_c_y+z2*plane_s_y,y2,-x1*plane_s_y+z2*plane_c_y);
}
static float speed_of_sound(float alt) {
    if(alt<11000) return 340.3f-.0041f*alt;
    if(alt<20000) return 295.2f;
    return MIN(310,295.2f+.00067f*(alt-20000));
}
static float runway_distance(float x,float z) {
    float dz=0; if(z<-100) dz=z+100; else if(z>1000) dz=z-1000;
    return sqrtf(x*x+dz*dz);
}
static float terrain_height(float x,float z) {
    float f=(runway_distance(x,z)-700)/1900;
    if(f<=0) return 0;
    if(f>1) f=1;
    f=f*f*(3-2*f);
    float a=sinf(x*.00041f+sinf(z*.00023f)*1.7f)*cosf(z*.00037f+sinf(x*.00019f+1)*1.5f);
    float b=sinf(x*.0011f+z*.0007f+2)*sinf(z*.0013f-x*.0005f+.5f);
    float c=sinf(x*.0029f+1)*sinf(z*.0031f+2);
    float d=sinf(x*.011f+z*.007f)*sinf(z*.013f-x*.009f);
    float h=520*a+160*b+45*c+12*d+150;
    if(h>0) h*=1+h*.0006f;
    h*=f; if(h<WATER_LEVEL) h=WATER_LEVEL;
    return h;
}
static float random01(int i,int j,int k) {
    float v=sinf(i*127.1f+j*311.7f+k*74.7f)*43758.5453f;
    return v-floorf(v);
}

/* ---------------------------- procedural objects ----------------------- */
typedef struct { float x,z,ground,width,height; int r,g,b; } Building;
typedef struct { float x,z,ground,height; } Tree;
typedef struct { Building buildings[4]; Tree trees[4]; int nb,nt; } ObjectCell;
static const float cell_size[3]={600,2400,9600};
static const float obstacle_height[3]={200,330,520};
static const int building_colors[4][3]={{176,176,186},{170,98,78},{104,140,178},{204,184,146}};
static float valid_spot(float x,float z,int *ok) {
    *ok=0; if(runway_distance(x,z)<900) return 0;
    float gy=terrain_height(x,z); if(gy<=WATER_LEVEL+3) return 0;
    float e=14,dh=MAX(fabsf(terrain_height(x+e,z)-gy),fabsf(terrain_height(x,z+e)-gy));
    if(dh>7) return 0;
    *ok=1;
    return gy;
}
static void make_building(ObjectCell *c,float x,float z,float gy,float w,float h,int ci) {
    if(c->nb>=4) return;
    Building *b=&c->buildings[c->nb++]; b->x=x;b->z=z;b->ground=gy;b->width=w;b->height=h;
    b->r=building_colors[ci][0];b->g=building_colors[ci][1];b->b=building_colors[ci][2];
}
static void generate_cell(int cls,int i,int j,ObjectCell *c) {
    memset(c,0,sizeof(*c));
    float cs=cell_size[cls],x0=i*cs,z0=j*cs; int salt=(cls+1)*100,ok;
    if(cls==0) {
        float r=random01(i,j,salt+1);
        if(r<.30f) {
            float x=x0+cs*(.15f+.7f*random01(i,j,salt+2));
            float z=z0+cs*(.15f+.7f*random01(i,j,salt+3));
            float gy=valid_spot(x,z,&ok);
            if(ok) make_building(c,x,z,gy,12+random01(i,j,salt+4)*20,25+powf(random01(i,j,salt+5),2)*65,(int)(random01(i,j,salt+6)*4));
        } else if(r<.75f) {
            float cx0=x0+cs*(.2f+.6f*random01(i,j,salt+7));
            float cz0=z0+cs*(.2f+.6f*random01(i,j,salt+8));
            if(runway_distance(cx0,cz0)>900) for(int k=1;k<=4;k++) {
                float x=cx0+(random01(i,j,salt+10+k)-.5f)*140;
                float z=cz0+(random01(i,j,salt+20+k)-.5f)*140;
                float gy=terrain_height(x,z);
                if(gy>WATER_LEVEL+6 && gy<450 && c->nt<4) c->trees[c->nt++]=(Tree){x,z,gy,9+random01(i,j,salt+30+k)*11};
            }
        }
    } else if(cls==1) {
        if(random01(i,j,salt+1)<.85f) for(int k=1;k<=2;k++) for(int at=1;at<=3;at++) {
            float x=x0+cs*(.05f+.9f*random01(i,j,salt+k*10+at));
            float z=z0+cs*(.05f+.9f*random01(i,j,salt+k*10+at+5));
            float gy=valid_spot(x,z,&ok);
            if(ok) { make_building(c,x,z,gy,24+random01(i,j,salt+k*3)*20,90+powf(random01(i,j,salt+k*4+1),2)*130,(int)(random01(i,j,salt+k*5+2)*4)); break; }
        }
    } else if(random01(i,j,salt+1)<.9f) {
        for(int at=1;at<=4;at++) {
            float cx0=x0+cs*(.1f+.8f*random01(i,j,salt+at*2));
            float cz0=z0+cs*(.1f+.8f*random01(i,j,salt+at*2+1));
            valid_spot(cx0,cz0,&ok);
            if(ok) {
                for(int k=1;k<=3;k++) {
                    float x=cx0+(random01(i,j,salt+20+k)-.5f)*500;
                    float z=cz0+(random01(i,j,salt+30+k)-.5f)*500;
                    float gy=valid_spot(x,z,&ok);
                    if(ok) make_building(c,x,z,gy,30+random01(i,j,salt+40+k)*30,220+random01(i,j,salt+50+k)*200,(int)(random01(i,j,salt+60+k)*4));
                }
                break;
            }
        }
    }
}

/* Small deterministic cell cache: the source Lua game kept 400 cells per class.
 * Open addressing avoids regenerating terrain objects every rendered frame. */
#define CELL_CACHE_SIZE 512
typedef struct { int valid, i, j; ObjectCell cell; } CellCacheEntry;
static CellCacheEntry cell_cache[3][CELL_CACHE_SIZE];
static int cell_cache_count[3]={0,0,0};
static ObjectCell *get_cell(int cls,int i,int j) {
    if(cell_cache_count[cls]>400) {
        memset(cell_cache[cls],0,sizeof(cell_cache[cls]));
        cell_cache_count[cls]=0;
    }
    uint32_t hash=((uint32_t)i*73856093u ^ (uint32_t)j*19349663u) % CELL_CACHE_SIZE;
    for(unsigned probe=0;probe<CELL_CACHE_SIZE;probe++) {
        CellCacheEntry *entry=&cell_cache[cls][(hash+probe)%CELL_CACHE_SIZE];
        if(entry->valid && entry->i==i && entry->j==j) return &entry->cell;
        if(!entry->valid) {
            entry->valid=1;entry->i=i;entry->j=j;
            generate_cell(cls,i,j,&entry->cell);
            cell_cache_count[cls]++;
            return &entry->cell;
        }
    }
    /* Defensive fallback; the cache is reset well before reaching this. */
    memset(cell_cache[cls],0,sizeof(cell_cache[cls]));cell_cache_count[cls]=1;
    generate_cell(cls,i,j,&cell_cache[cls][hash].cell);
    cell_cache[cls][hash].valid=1;cell_cache[cls][hash].i=i;cell_cache[cls][hash].j=j;
    return &cell_cache[cls][hash].cell;
}

typedef struct {
    int kind; /* 1 building, 2 tree, 3 cloud */
    float x,z,d2;
    Building b; Tree t;
    float y,k;
} RenderItem;
static RenderItem render_items[MAX_ITEMS]; static int render_item_count=0;
static int compare_items(const void *aa,const void *bb) {
    const RenderItem *a=(const RenderItem*)aa,*b=(const RenderItem*)bb;
    return a->d2<b->d2?1:(a->d2>b->d2?-1:0);
}
static void add_building_item(const Building *b,float lim2) {
    float dx=b->x-cam_pos.x,dz=b->z-cam_pos.z,d2=dx*dx+dz*dz;
    if(d2>=lim2 || dx*syw+dz*cyw < -b->width*2 || render_item_count>=MAX_ITEMS) return;
    RenderItem *it=&render_items[render_item_count++]; memset(it,0,sizeof(*it)); it->kind=1;it->x=b->x;it->z=b->z;it->d2=d2;it->b=*b;
}
static void add_tree_item(const Tree *t) {
    float dx=t->x-cam_pos.x,dz=t->z-cam_pos.z,d2=dx*dx+dz*dz;
    if(d2>=2400.0f*2400.0f || dx*syw+dz*cyw<0 || render_item_count>=MAX_ITEMS) return;
    RenderItem *it=&render_items[render_item_count++]; memset(it,0,sizeof(*it));it->kind=2;it->x=t->x;it->z=t->z;it->d2=d2;it->t=*t;
}
static void collect_render_items(void) {
    static int gather_age=99;
    static float gather_x=0,gather_z=0;
    float moved_x=cam_pos.x-gather_x,moved_z=cam_pos.z-gather_z;
    int rebuild=(gather_age>=4 || moved_x*moved_x+moved_z*moved_z>40000.0f);
    if(rebuild) {
        render_item_count=0;
        float agl=cam_pos.y-cam_ground;
        int rad[3]={quality==0?3:2,quality==0?4:2,quality==0?3:2};
        float lim[3]={quality==0?2700:(quality==1?1800:1200),quality==0?9000:(quality==1?6000:4500),quality==0?23000:(quality==1?15000:12000)};
        for(int cls=0;cls<3;cls++) if(agl<lim[cls]) {
            int ci=(int)floorf(cam_pos.x/cell_size[cls]),cj=(int)floorf(cam_pos.z/cell_size[cls]);
            float lim2=lim[cls]*lim[cls];
            for(int i=ci-rad[cls];i<=ci+rad[cls];i++) for(int j=cj-rad[cls];j<=cj+rad[cls];j++) {
                float mx=(i+.5f)*cell_size[cls]-cam_pos.x,mz=(j+.5f)*cell_size[cls]-cam_pos.z;
                float reach=lim[cls]+cell_size[cls];
                if(mx*mx+mz*mz>=reach*reach || mx*syw+mz*cyw<-.8f*cell_size[cls]) continue;
                ObjectCell *c=get_cell(cls,i,j);
                for(int q=0;q<c->nb;q++) add_building_item(&c->buildings[q],lim2);
                if(cls==0) for(int q=0;q<c->nt;q++) add_tree_item(&c->trees[q]);
            }
        }
        if(quality==0 && agl<9000) {
            int ci=(int)floorf(cam_pos.x/2000),cj=(int)floorf(cam_pos.z/2000);
            for(int i=ci-3;i<=ci+3;i++) for(int j=cj-3;j<=cj+3;j++) if(random01(i,j,41)<=.35f) {
                float x=(i+random01(i,j,42))*2000,z=(j+random01(i,j,44))*2000;
                float dx=x-cam_pos.x,dz=z-cam_pos.z,d2=dx*dx+dz*dz;
                if(d2<9000.0f*9000.0f && dx*syw+dz*cyw>0 && render_item_count<MAX_ITEMS) {
                    RenderItem *it=&render_items[render_item_count++];memset(it,0,sizeof(*it));it->kind=3;it->x=x;it->z=z;it->d2=d2;
                    it->y=420+random01(i,j,43)*350;it->k=1+random01(i,j,45)*1.2f;
                }
            }
        }
        qsort(render_items,(size_t)render_item_count,sizeof(RenderItem),compare_items);
        gather_x=cam_pos.x;gather_z=cam_pos.z;gather_age=0;
    } else {
        for(int i=0;i<render_item_count;i++) {
            float dx=render_items[i].x-cam_pos.x,dz=render_items[i].z-cam_pos.z;
            render_items[i].d2=dx*dx+dz*dz;
        }
    }
    gather_age++;
}

/* ------------------------- quality / camera reset ---------------------- */
static int ring_count(void) { return quality==0?7:6; }
static int ring_half_width(void) { return quality==0?6:(quality==1?5:4); }
static float ring_step(int k) { return (quality==0?60.0f:(quality==1?100.0f:140.0f))*powf(2.0f,(float)k); }

/* Persistent per-ring height cache.  The original Lua version retained
 * terrain heights across frames; doing the same here avoids thousands of
 * repeated sinf/cosf evaluations while the camera moves through a tile. */
#define TERRAIN_CACHE_SIZE 2048
typedef struct { int valid, i, j; float height; } TerrainHeightEntry;
static TerrainHeightEntry terrain_height_cache[NRING][TERRAIN_CACHE_SIZE];
static unsigned terrain_height_cache_count[NRING];
static void clear_terrain_height_cache(void) {
    memset(terrain_height_cache,0,sizeof(terrain_height_cache));
    memset(terrain_height_cache_count,0,sizeof(terrain_height_cache_count));
}
static float cached_terrain_height(int ring,int i,int j,float x,float z) {
    if(terrain_height_cache_count[ring]>1500) {
        memset(terrain_height_cache[ring],0,sizeof(terrain_height_cache[ring]));
        terrain_height_cache_count[ring]=0;
    }
    uint32_t hash=((uint32_t)i*73856093u ^ (uint32_t)j*19349663u) % TERRAIN_CACHE_SIZE;
    for(unsigned probe=0;probe<TERRAIN_CACHE_SIZE;probe++) {
        TerrainHeightEntry *entry=&terrain_height_cache[ring][(hash+probe)%TERRAIN_CACHE_SIZE];
        if(entry->valid && entry->i==i && entry->j==j) return entry->height;
        if(!entry->valid) {
            entry->valid=1;entry->i=i;entry->j=j;
            entry->height=terrain_height(x,z);
            terrain_height_cache_count[ring]++;
            return entry->height;
        }
    }
    return terrain_height(x,z);
}
static void set_quality(int q) {
    q%=3;
    if(q!=quality) clear_terrain_height_cache();
    quality=q;
    fog_end=quality==0?9500:(quality==1?6500:6500);
}
static void update_camera(float dt,int snap) {
    float k1=snap?1:MIN(1,4*dt), k2=snap?1:MIN(1,3*dt);
    cam_yaw+=(player.yaw-cam_yaw)*k1;
    cam_sp+=(clampf(player.pitch,-1.1f,1.1f)-cam_sp)*k2;
    float cs=cosf(cam_sp);
    cam_pos.x=player.x-sinf(cam_yaw)*cs*cam_dist;
    cam_pos.z=player.z-cosf(cam_yaw)*cs*cam_dist;
    cam_ground=terrain_height(cam_pos.x,cam_pos.z);
    cam_pos.y=MAX(player.y-sinf(cam_sp)*cam_dist+cam_dist*.3f,cam_ground+3);
    cam_pitch=clampf(cam_sp*.92f-.2f,-1.3f,1.3f);
    /* Thin-air haze range expands with altitude, matching the Lua renderer. */
    float fog_base=quality==0?9500.0f:6500.0f;
    fog_end=fog_base*MIN(7.0f,1.0f+MAX(0.0f,cam_pos.y)/5000.0f);
}
static void reset_game(void) {
    const PlaneDef *pl=&planes[current_plane];
    player=(Player){0}; player.x=0;player.y=pl->gear?pl->wheel:pl->start_alt;
    player.z=-50;player.ground=0;player.fuel=pl->fuel_capacity;
    if(pl->has_fuel) { player.y=pl->start_alt;player.speed=pl->start_speed;player.pitch=pl->start_pitch; }
    cam_dist=pl->camera*camera_multipliers[camera_distance];
    crashed=0;paused=0;show_help=1;crash_message[0]=0;
    trail_count=0;trail_clock=0;cam_yaw=0;cam_sp=player.pitch;
    update_camera(1,1);
}
static void crash_game(const char *msg) {
    crashed=1;snprintf(crash_message,sizeof(crash_message),"%s",msg);
    player.speed=0;player.vy=0;player.flame=0;
}

/* ------------------------------ physics -------------------------------- */
static int player_on_ground(void) {
    const PlaneDef *pl=&planes[current_plane];
    return pl->gear && player.y<=player.ground+pl->wheel+.05f;
}
static void check_obstacles(float agl) {
    const PlaneDef *pl=&planes[current_plane];
    for(int cls=0;cls<3;cls++) if(agl<obstacle_height[cls]) {
        int ci=(int)floorf(player.x/cell_size[cls]),cj=(int)floorf(player.z/cell_size[cls]);
        for(int i=ci-1;i<=ci+1;i++) for(int j=cj-1;j<=cj+1;j++) {
            ObjectCell *c=get_cell(cls,i,j);
            for(int q=0;q<c->nb;q++) {
                Building *b=&c->buildings[q];
                if(fabsf(player.x-b->x)<b->width+pl->rad && fabsf(player.z-b->z)<b->width+pl->rad && player.y-pl->wheel<b->ground+b->height) { crash_game("Hit a building!");return; }
            }
            if(cls==0) for(int q=0;q<c->nt;q++) {
                Tree *t=&c->trees[q];
                if(fabsf(player.x-t->x)<pl->rad && fabsf(player.z-t->z)<pl->rad && player.y-pl->wheel<t->ground+t->height) { crash_game("Hit a tree!");return; }
            }
        }
    }
}
static void physics_step(float dt) {
    const PlaneDef *pl=&planes[current_plane];
    float wheel=pl->wheel;
    float gh0=player.ground; int onground=pl->gear && player.y<=gh0+wheel+.05f;
    float u=MAX(0,player.y)/MAX(pl->alt_full,1);u=MIN(u,1);
    float vmax=pl->vsl+(pl->valt-pl->vsl)*powf(u,pl->exp);
    float thr=player.throttle;
    if(pl->has_fuel) { if(player.fuel<=0) thr=0; else player.fuel=MAX(0,player.fuel-thr*dt); }
    player.flame=thr;
    float v=player.speed,ratio=v/MAX(vmax,1);
    float a=pl->thrust*(thr-ratio*ratio)-pl->linear*(1-thr)*v-pl->gravity*sinf(player.pitch);
    if(onground) a-=3;
    player.speed=MAX(0,v+a*dt);
    prop_angle+=dt*(8+thr*70);
    float sink=0;
    if(!onground && player.speed<pl->stall) { player.pitch-=.8f*dt;sink=(pl->stall-player.speed)*.6f; }
    player.pitch=clampf(player.pitch,-1.45f,1.45f);
    if(!onground) { float w=MIN(pl->w0,pl->turn_k/MAX(player.speed,1));player.yaw+=sinf(player.roll)*w*dt; }
    float vh=player.speed*cosf(player.pitch);
    player.vy=player.speed*sinf(player.pitch)-sink;
    int rolling=onground && !(player.speed>=pl->rotate && player.pitch>.05f);
    if(rolling) { player.vy=0;player.pitch=clampf(player.pitch,0,.35f);player.roll=0; }
    player.x+=vh*sinf(player.yaw)*dt;player.z+=vh*cosf(player.yaw)*dt;
    float gh1=terrain_height(player.x,player.z),tv=(gh1-gh0)/MAX(dt,.0001f);player.ground=gh1;
    if(rolling) {
        player.y=gh1+wheel;
        if(tv>25 && player.speed>20) { crash_game("Hit a hillside!");return; }
    } else {
        player.y+=player.vy*dt;
        if(player.y<=gh1+wheel) {
            float rel=player.vy-tv,slope=atanf(tv/MAX(vh,5));
            if(!pl->gear || rel < -pl->max_sink || fabsf(player.roll)>.4f || player.pitch-slope<-.25f) {
                player.y=gh1+wheel;
                crash_game(gh1<=WATER_LEVEL+.01f?"Crashed into the water!":"CRASHED into the ground!");return;
            }
            player.y=gh1+wheel;player.pitch=MAX(player.pitch,0);player.roll*=.5f;
        }
    }
    float agl=player.y-wheel-gh1;
    check_obstacles(agl); if(crashed) return;
    trail_clock+=dt;
    if(trail_clock>.07f) {
        trail_clock=0;
        if(player.y>gh1+wheel+3 && player.speed>20) {
            set_plane_trig();Vec3 t=plane_rotate(v3(0,0,-pl->tail));
            if(trail_count<TRAIL_LEN) trail_count++;
            for(int i=trail_count-1;i>0;i--) trail[i]=trail[i-1];
            trail[0]=vadd(v3(player.x,player.y,player.z),t);
        } else if(trail_count>0) trail_count--;
    }
}
static void update_game(float dt) {
    if(!crashed && !paused) {
        int n=(int)ceilf(player.speed*dt/30);n=CLAMP(n,1,6);
        float h=dt/n;for(int i=0;i<n;i++) { physics_step(h);if(crashed) break; }
    }
    update_camera(dt,0);
}

/* --------------------------- terrain renderer -------------------------- */
static void terrain_rgb(float h1,float h2,float h3,float h4,float s,float cx,float cz,int *rr,int *gg,int *bb) {
    float r,g,b;
    if(h1<=WATER_LEVEL && h2<=WATER_LEVEL && h3<=WATER_LEVEL && h4<=WATER_LEVEL) {r=28;g=80;b=140;}
    else {
        float ha=(h1+h2+h3+h4)*.25f;
        float gx=((h2+h3)-(h1+h4))/(2*s),gz=((h4+h3)-(h1+h2))/(2*s);
        float sl=sqrtf(gx*gx+gz*gz),dot=(.8f-gx*.45f-gz*.4f)/sqrtf(1+sl*sl);
        if(dot<0) dot=0;
        float shade=.32f+.78f*dot;
        if(ha<WATER_LEVEL+12) {r=205;g=193;b=142;}
        else {
            float hz=random01((int)floorf(cx/240),(int)floorf(cz/240),50);
            if(hz<.30f && ha<420) {r=46;g=98;b=50;}
            else if(hz>.86f && ha<200) {r=178;g=168;b=88;}
            else if(hz>.78f && ha<200) {r=128;g=110;b=72;}
            else {r=94;g=150;b=72;}
            if(ha>330) {float u=MIN(1,(ha-330)/170);r+=(128-r)*u;g+=(118-g)*u;b+=(108-b)*u;}
            if(sl>.35f) {float u=MIN(1,(sl-.35f)/.3f);r+=(120-r)*u;g+=(112-g)*u;b+=(102-b)*u;}
            if(ha>560) {float u=MIN(1,(ha-560)/80);r+=(238-r)*u;g+=(242-g)*u;b+=(248-b)*u;}
        }
        r*=shade;g*=shade;b*=shade;
    }
    *rr=CLAMP((int)(r+.5f),0,255);*gg=CLAMP((int)(g+.5f),0,255);*bb=CLAMP((int)(b+.5f),0,255);
}
static void draw_background(void) {
    float hy=CY+FOCAL*tanf(cam_pitch),ua=clampf(cam_pos.y/38000,0,1);
    float tr=40+(6-40)*ua,tg=100+(10-100)*ua,tb=200+(38-200)*ua;
    int bot=CLAMP((int)hy,0,SH);
    if(bot>0) for(int k=0;k<12;k++) {
        float ym=(k+.5f)*bot/12.0f,t=clampf((hy-ym)/(FOCAL*.9f),0,1);t=powf(t,.7f);
        set_color_f(172+(tr-172)*t,200+(tg-200)*t,225+(tb-225)*t);
        fill_rect(0,(int)(k*bot/12.0f),SW,(int)(bot/12.0f)+2);
    }
    float x1=.55f*cyw-.74f*syw,z1=.55f*syw+.74f*cyw;
    float y2=.38f*cpt-z1*spt,z2=.38f*spt+z1*cpt;
    if(z2>.05f) {
        float sx=CX+FOCAL*x1/z2,sy=CY-FOCAL*y2/z2;
        if(sx>-40&&sx<SW+40&&sy>-40&&sy<SH+40) {
            set_color_f(190-120*ua,215-130*ua,240-120*ua);fill_arc(sx,sy,30,30);
            color(235,238,225);fill_arc(sx,sy,19,19);color(255,252,225);fill_arc(sx,sy,12,12);
        }
    }
    if(hy<SH) {
        float hzf=clampf((cam_pos.y-800)/2500,0,1),gr=84+(172-84)*hzf,gg=130+(200-130)*hzf,gb=66+(225-66)*hzf;
        int gy0=MAX(0,(int)hy),remain=SH-gy0;
        for(int k=0;k<8;k++) {
            float ym=gy0+(k+.5f)*remain/8.0f,t=clampf((ym-hy)/(FOCAL*.5f),0,1);t=powf(t,.6f);
            set_color_f(172+(gr-172)*t,200+(gg-200)*t,225+(gb-225)*t);
            fill_rect(0,gy0+(int)(k*remain/8.0f),SW,(int)(remain/8.0f)+2);
        }
    }
}
typedef struct { float height; Vec3 camera; unsigned char valid; } TerrainVertex;
static void draw_terrain(void) {
    int half=ring_half_width(),side=2*half;
    float maxdist=quality==0?23000:(quality==1?15000:16000);
    for(int k=ring_count()-1;k>=0;k--) {
        TerrainVertex vertices[13][13]={0};
        float s=ring_step(k);int ci=(int)floorf(cam_pos.x/s),cj=(int)floorf(cam_pos.z/s);
        float fine=s*.5f;int fci=(int)floorf(cam_pos.x/fine),fcj=(int)floorf(cam_pos.z/fine);
        float hole_x0=(fci-half)*fine,hole_x1=(fci+half)*fine;
        float hole_z0=(fcj-half)*fine,hole_z1=(fcj+half)*fine;
        for(int oi=0;oi<side;oi++) {
            int ix=(fabsf(syw)>fabsf(cyw) && syw>0)?side-1-oi:oi;
            for(int oj=0;oj<side;oj++) {
                int jx=(oj<half?oj:side-1-(oj-half));
                int j=jx-half,i=ix-half;
                float x0=(ci+i)*s,z0=(cj+j)*s;
                if(k<ring_count()-1 && x0>=hole_x0 && x0+s<=hole_x1 && z0>=hole_z0 && z0+s<=hole_z1) continue;
                float mx=x0+s*.5f-cam_pos.x,mz=z0+s*.5f-cam_pos.z,dh2=mx*mx+mz*mz;
                if(dh2>maxdist*maxdist) continue;
                float forward=mx*syw+mz*cyw,lat=mx*cyw-mz*syw,rad=s*1.5f;
                if(cam_pitch>-.35f && (forward < -rad || fabsf(lat)>forward*.8f+rad*1.3f)) continue;
                int ai=i+half,bj=j+half;
                TerrainVertex *v[4]={&vertices[ai][bj],&vertices[ai+1][bj],&vertices[ai+1][bj+1],&vertices[ai][bj+1]};
                float wx[4]={x0,x0+s,x0+s,x0},wz[4]={z0,z0,z0+s,z0+s};
                int vix[4]={ci+i,ci+i+1,ci+i+1,ci+i};
                int vjz[4]={cj+j,cj+j,cj+j+1,cj+j+1};
                for(int q=0;q<4;q++) if(!v[q]->valid) {
                    v[q]->height=cached_terrain_height(k,vix[q],vjz[q],wx[q],wz[q]);
                    v[q]->camera=to_camera(v3(wx[q],v[q]->height,wz[q]));
                    v[q]->valid=1;
                }
                if(v[0]->camera.z<NEAR_Z && v[1]->camera.z<NEAR_Z && v[2]->camera.z<NEAR_Z && v[3]->camera.z<NEAR_Z) continue;
                int r,g,b;terrain_rgb(v[0]->height,v[1]->height,v[2]->height,v[3]->height,s,x0+s*.5f,z0+s*.5f,&r,&g,&b);
                float dy=cam_pos.y-v[0]->height,t=fog_amount(sqrtf(dh2+dy*dy));
                float d=sqrtf(dh2);if(d>maxdist*.6f) t=MAX(t,powf((d-maxdist*.6f)/(maxdist*.4f),2));
                Vec3 polygon[4]={v[0]->camera,v[1]->camera,v[2]->camera,v[3]->camera};
                fog_color(r,g,b,t);fill_camera(polygon,4);
            }
        }
    }
}

/* ------------------------- scenery drawing ----------------------------- */
static void draw_building(const Building *b,float d2) {
    float dy=cam_pos.y-b->ground,d=sqrtf(d2+dy*dy),fog=fog_amount(d);
    if(fog>.985f) return;
    float y0=b->ground-4,y1=b->ground+b->height;
    float x0=b->x-b->width,x1=b->x+b->width,z0=b->z-b->width,z1=b->z+b->width;
    if(d>3500) {
        Vec3 c=to_camera(v3(b->x,y0,b->z));if(c.z<NEAR_Z) return;
        float scale=FOCAL/c.z,hp=(y1-y0)*scale,wp=MAX(2,(int)(b->width*2*scale));
        if(hp<1.2f) return;
        fog_color(b->r*.62f,b->g*.62f,b->b*.62f,fog);
        fill_rect((int)(CX+ c.x*scale-wp*.5f),(int)(CY-c.y*scale-hp),wp,(int)hp+1);return;
    }
    int near=(quality==0 && d<700),nf=MIN((int)(b->height/16),12);
    if(cam_pos.x<x0) {
        fog_color(b->r*.45f,b->g*.45f,b->b*.45f,fog);draw_world_quad(v3(x0,y0,z0),v3(x0,y0,z1),v3(x0,y1,z1),v3(x0,y1,z0));
        if(near) for(int k=1;k<=nf;k++) { fog_color(b->r*.27f,b->g*.27f,b->b*.27f,fog);line3(v3(x0,b->ground+k*16,z0),v3(x0,b->ground+k*16,z1)); }
    } else if(cam_pos.x>x1) {
        fog_color(b->r*.70f,b->g*.70f,b->b*.70f,fog);draw_world_quad(v3(x1,y0,z0),v3(x1,y0,z1),v3(x1,y1,z1),v3(x1,y1,z0));
        if(near) for(int k=1;k<=nf;k++) { fog_color(b->r*.42f,b->g*.42f,b->b*.42f,fog);line3(v3(x1,b->ground+k*16,z0),v3(x1,b->ground+k*16,z1)); }
    }
    if(cam_pos.z<z0) {
        fog_color(b->r*.45f,b->g*.45f,b->b*.45f,fog);draw_world_quad(v3(x0,y0,z0),v3(x1,y0,z0),v3(x1,y1,z0),v3(x0,y1,z0));
        if(near) for(int k=1;k<=nf;k++) {fog_color(b->r*.27f,b->g*.27f,b->b*.27f,fog);line3(v3(x0,b->ground+k*16,z0),v3(x1,b->ground+k*16,z0));}
    } else if(cam_pos.z>z1) {
        fog_color(b->r*.67f,b->g*.67f,b->b*.67f,fog);draw_world_quad(v3(x0,y0,z1),v3(x1,y0,z1),v3(x1,y1,z1),v3(x0,y1,z1));
        if(near) for(int k=1;k<=nf;k++) {fog_color(b->r*.40f,b->g*.40f,b->b*.40f,fog);line3(v3(x0,b->ground+k*16,z1),v3(x1,b->ground+k*16,z1));}
    }
    if(cam_pos.y>y1) {fog_color(b->r*.92f,b->g*.92f,b->b*.92f,fog);draw_world_quad(v3(x0,y1,z0),v3(x1,y1,z0),v3(x1,y1,z1),v3(x0,y1,z1));}
}
static void draw_tree(const Tree *tr,float d2) {
    Vec3 c=to_camera(v3(tr->x,tr->ground,tr->z));if(c.z<5) return;
    float s=FOCAL/c.z,sx=CX+c.x*s,yb=CY-c.y*s,hs=tr->height*s;
    if(hs<1.5f || sx < -hs || sx>SW+hs) return;
    float dy=cam_pos.y-tr->ground,fog=fog_amount(sqrtf(d2+dy*dy));if(fog>.95f) return;
    if(d2>900*900) {
        fog_color(36,100,48,fog);float p[]={sx-hs*.3f,yb,sx+hs*.3f,yb,sx,yb-hs,sx-hs*.3f,yb};fill_poly2(p,4);return;
    }
    float tw=MAX(1,hs*.08f);fog_color(90,60,35,fog);fill_rect((int)(sx-tw),(int)(yb-hs*.3f),(int)(tw*2)+1,(int)(hs*.3f)+1);
    fog_color(30,92,44,fog);float a[]={sx-hs*.30f,yb-hs*.22f,sx+hs*.30f,yb-hs*.22f,sx,yb-hs*.72f,sx-hs*.30f,yb-hs*.22f};fill_poly2(a,4);
    fog_color(42,115,56,fog);float b[]={sx-hs*.22f,yb-hs*.5f,sx+hs*.22f,yb-hs*.5f,sx,yb-hs,sx-hs*.22f,yb-hs*.5f};fill_poly2(b,4);
}
static const float cloud_blobs[7][3]={{0,0,1},{-1.3f,-.1f,.75f},{1.3f,-.05f,.8f},{.5f,.45f,.7f},{-.6f,.4f,.65f},{2.2f,-.2f,.5f},{-2.1f,-.15f,.5f}};
static void draw_cloud(const RenderItem *it) {
    Vec3 c=to_camera(v3(it->x,it->y,it->z));if(c.z<100) return;
    float s=FOCAL/c.z,sx=CX+c.x*s,sy=CY-c.y*s,rr=it->k*100*s;
    if(rr<1.5f || sx<-rr*3.5f || sx>SW+rr*3.5f || sy<-rr*2 || sy>SH+rr*2) return;
    float fog=fog_amount(sqrtf(it->d2+(cam_pos.y-it->y)*(cam_pos.y-it->y)));if(fog>.95f) return;
    fog_color(186,196,214,fog);fill_arc(sx,sy+rr*.15f,rr*2.4f,rr*.55f);
    fog_color(250,250,253,fog);for(int i=0;i<7;i++) fill_arc(sx+cloud_blobs[i][0]*rr,sy-cloud_blobs[i][1]*rr,cloud_blobs[i][2]*rr,cloud_blobs[i][2]*rr*.7f);
}
static void draw_objects(void) {
    for(int i=0;i<render_item_count;i++) {
        RenderItem *it=&render_items[i];
        if(it->kind==1) draw_building(&it->b,it->d2);
        else if(it->kind==2) draw_tree(&it->t,it->d2);
        else draw_cloud(it);
    }
}
static void draw_runway(void) {
    float z0=-100,z1=1000,zc=clampf(cam_pos.z,z0,z1);
    float d=sqrtf(cam_pos.x*cam_pos.x+(cam_pos.z-zc)*(cam_pos.z-zc));
    float dmax=quality==0?23000:(quality==1?15000:16000);if(d>dmax*.9f) return;
    if(d>1600) for(int i=1;i<=8;i++) {float f=i/9.0f,ray=cam_pos.y+(2-cam_pos.y)*f;if(terrain_height(cam_pos.x*(1-f),cam_pos.z+(zc-cam_pos.z)*f)>ray) return;}
    float fog=fog_amount(sqrtf(d*d+cam_pos.y*cam_pos.y));fog_color(58,58,64,fog);draw_world_quad(v3(-15,.05f,z0),v3(15,.05f,z0),v3(15,.05f,z1),v3(-15,.05f,z1));
    fog_color(225,225,225,fog);draw_world_quad(v3(-14.2f,.06f,z0),v3(-13.4f,.06f,z0),v3(-13.4f,.06f,z1),v3(-14.2f,.06f,z1));
    draw_world_quad(v3(13.4f,.06f,z0),v3(14.2f,.06f,z0),v3(14.2f,.06f,z1),v3(13.4f,.06f,z1));
    if(d<1200 && cam_pos.y<400) {
        for(int z=-60;z<=940;z+=50) if(fabsf(z+12-cam_pos.z)<800) draw_world_quad(v3(-.8f,.07f,z),v3(.8f,.07f,z),v3(.8f,.07f,z+25),v3(-.8f,.07f,z+25));
        for(int k=0;k<=5;k++) {float x=-12+k*4;draw_world_quad(v3(x,.07f,-92),v3(x+2,.07f,-92),v3(x+2,.07f,-72),v3(x,.07f,-72));draw_world_quad(v3(x,.07f,972),v3(x+2,.07f,972),v3(x+2,.07f,992),v3(x,.07f,992));}
    }
}

/* ---------------------------- aircraft meshes -------------------------- */
typedef struct {
    Vec3 v[MAX_VERT],normal,center;
    int n,r,g,b,alt_r,alt_g,alt_b;
    unsigned flags; /* 1 backface cull, 2 gear, 4 flame, 8 afterburner */
    float bias,fz;
} Face;
typedef struct { Face f[MAX_FACE]; int count; } Model;
static Model models[3];
static void add_face(Model *m,const Vec3 *v,int n,int r,int g,int b,unsigned flags,int ar,int ag,int ab,float bias,float fz) {
    if(m->count>=MAX_FACE || n<3 || n>MAX_VERT) return;
    Face *f=&m->f[m->count++];memset(f,0,sizeof(*f));f->n=n;f->r=r;f->g=g;f->b=b;f->flags=flags;f->alt_r=ar;f->alt_g=ag;f->alt_b=ab;f->bias=bias;f->fz=fz;
    for(int i=0;i<n;i++) {f->v[i]=v[i];f->center=vadd(f->center,vmul(v[i],1.0f/n));}
    f->normal=vnorm(vcross(vsub(v[1],v[0]),vsub(v[2],v[0])));
}
static void face4(Model *m,int r,int g,int b,unsigned flags,Vec3 a,Vec3 c,Vec3 d,Vec3 e) {Vec3 v[4]={a,c,d,e};add_face(m,v,4,r,g,b,flags,0,0,0,0,0);}
static void face4_alt(Model *m,int r,int g,int b,int ar,int ag,int ab,unsigned flags,Vec3 a,Vec3 c,Vec3 d,Vec3 e) {Vec3 v[4]={a,c,d,e};add_face(m,v,4,r,g,b,flags,ar,ag,ab,0,0);}
static void face_ex(Model *m,int r,int g,int b,unsigned flags,float bias,float fz,const Vec3 *v,int n) {add_face(m,v,n,r,g,b,flags,0,0,0,bias,fz);}
static void add_mirror(Model *m,int r,int g,int b,unsigned flags,int ar,int ag,int ab,float bias,const Vec3 *v,int n) {
    add_face(m,v,n,r,g,b,flags,ar,ag,ab,bias,0);
    Vec3 w[MAX_VERT];for(int i=0;i<n;i++) {Vec3 q=v[n-1-i];w[i]=v3(-q.x,q.y,q.z);}add_face(m,w,n,r,g,b,flags,ar,ag,ab,bias,0);
}
typedef struct {float z,w,top,bottom;} Station;
static void build_fuselage(Model *m,const Station *st,int n,int tr,int tg,int tb,int sr,int sg,int sb,int br,int bg,int bb,int nose) {
    for(int i=0;i<n-1;i++) {
        Station a=st[i],b=st[i+1];int ctop=(nose&&i==0)?205:tr,cside=(nose&&i==0)?185:sr;
        face4(m,ctop,nose&&i==0?45:tg,nose&&i==0?40:tb,1,v3(-a.w,a.top,a.z),v3(a.w,a.top,a.z),v3(b.w,b.top,b.z),v3(-b.w,b.top,b.z));
        face4(m,cside,nose&&i==0?40:sg,nose&&i==0?36:sb,1,v3(a.w,a.top,a.z),v3(a.w,a.bottom,a.z),v3(b.w,b.bottom,b.z),v3(b.w,b.top,b.z));
        face4(m,br,bg,bb,1,v3(a.w,a.bottom,a.z),v3(-a.w,a.bottom,a.z),v3(-b.w,b.bottom,b.z),v3(b.w,b.bottom,b.z));
        face4(m,cside,nose&&i==0?40:sg,nose&&i==0?36:sb,1,v3(-a.w,a.bottom,a.z),v3(-a.w,a.top,a.z),v3(-b.w,b.top,b.z),v3(-b.w,b.bottom,b.z));
    }
}
static void octagon(Model *m,float x,float y,float z,float r,int red,int green,int blue,unsigned flags,float fz) {
    Vec3 v[8];for(int i=0;i<8;i++) {float a=i*(float)M_PI/4+.3927f;v[i]=v3(x+r*cosf(a),y+r*sinf(a),z);}
    face_ex(m,red,green,blue,flags,0,fz,v,8);
}
static void build_prop_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{4,.35f,.35f,-.35f},{2.2f,.75f,.75f,-.65f},{-.4f,.70f,.90f,-.60f},{-4.8f,.20f,.30f,-.10f}};
    build_fuselage(m,st,4,238,238,244,222,224,232,150,155,165,1);
    Vec3 wing[]={{.7f,-.15f,1.8f},{5,.05f,.8f},{5,.05f,-.5f},{.7f,-.15f,-.9f}};add_mirror(m,215,52,46,0,0,0,0,0,wing,4);
    Vec3 tail[]={{.3f,.1f,-3.8f},{2.4f,.15f,-4.6f},{2.4f,.15f,-5.3f},{.3f,.1f,-5}};add_mirror(m,215,52,46,0,0,0,0,0,tail,4);
    Vec3 fin[]={{0,.3f,-3.2f},{0,1.9f,-4.7f},{0,1.9f,-5.3f},{0,.1f,-5}};add_face(m,fin,4,215,52,46,0,0,0,0,0,0);
    for(int s=-1;s<=1;s+=2) {float x=s*1.3f;face4(m,95,95,100,0,v3(x-.06f,-.1f,.9f),v3(x+.06f,-.1f,.9f),v3(x+.06f,-1.15f,.9f),v3(x-.06f,-1.15f,.9f));face4(m,28,28,32,0,v3(x-.14f,-1,-.0f+.9f),v3(x+.14f,-1,.9f),v3(x+.14f,-1.5f,.9f),v3(x-.14f,-1.5f,.9f));}
    face4(m,80,125,195,0,v3(-.45f,.78f,1.7f),v3(.45f,.78f,1.7f),v3(.5f,1.2f,.5f),v3(-.5f,1.2f,.5f));
    face4(m,60,100,170,0,v3(-.5f,1.2f,.5f),v3(.5f,1.2f,.5f),v3(.45f,1.05f,-1.5f),v3(-.45f,1.05f,-1.5f));
    face4(m,226,229,236,0,v3(-.45f,1.05f,-1.5f),v3(.45f,1.05f,-1.5f),v3(.35f,.7f,-1.5f),v3(-.35f,.7f,-1.5f));
}
static void build_f18_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{8.6f,.10f,.12f,-.12f},{5.8f,.50f,.55f,-.45f},{3.2f,.78f,.92f,-.70f},{-.5f,1.15f,.88f,-.78f},{-4.8f,1.10f,.72f,-.72f},{-8.4f,.90f,.50f,-.55f}};
    build_fuselage(m,st,6,10,55,160,8,42,128,235,188,28,0);
    face4(m,70,70,78,1,v3(-.9f,.5f,-8.4f),v3(.9f,.5f,-8.4f),v3(.9f,-.55f,-8.4f),v3(-.9f,-.55f,-8.4f));
    Vec3 wing[]={{1.1f,-.1f,1.8f},{5.7f,.15f,-.6f},{5.7f,.15f,-2.6f},{1.1f,-.1f,-3.6f}};add_mirror(m,14,60,170,0,235,188,28,0,wing,4);
    Vec3 tail[]={{1.3f,-.1f,-5.2f},{4,0,-7.3f},{4,0,-8.4f},{1.3f,-.1f,-8.2f}};add_mirror(m,14,60,170,0,235,188,28,0,tail,4);
    Vec3 fin[]={{.95f,.7f,-3.4f},{1.8f,3,-6},{1.8f,3,-7.5f},{.95f,.7f,-7.8f}};add_mirror(m,12,52,150,0,0,0,0,0,fin,4);
    face4(m,60,80,115,0,v3(-.5f,.92f,5.2f),v3(.5f,.92f,5.2f),v3(.42f,1.48f,3.6f),v3(-.42f,1.48f,3.6f));
    face4(m,50,68,105,0,v3(-.42f,1.48f,3.6f),v3(.42f,1.48f,3.6f),v3(.36f,1.32f,1.3f),v3(-.36f,1.32f,1.3f));
    face4(m,70,92,128,0,v3(.5f,.92f,5.2f),v3(.42f,1.48f,3.6f),v3(.36f,1.32f,1.3f),v3(.85f,.9f,1.3f));
    face4(m,10,55,160,0,v3(-.36f,1.32f,1.3f),v3(.36f,1.32f,1.3f),v3(.8f,.88f,0),v3(-.8f,.88f,0));
    for(int s=-1;s<=1;s+=2) {float x=s*.5f;octagon(m,x,0,-8.45f,.46f,60,60,66,0,0);octagon(m,x,0,-8.48f,.30f,20,20,24,0,0);octagon(m,x,0,-9.4f,.38f,255,130,30,4,-8.5f);octagon(m,x,0,-10.4f,.24f,255,235,170,4,-8.5f);octagon(m,x,0,-12.6f,.14f,150,190,255,12,-8.5f);}
    for(int s=-1;s<=1;s+=2) {float x=s*1.6f;face4(m,95,95,100,2,v3(x-.07f,-.6f,-.4f),v3(x+.07f,-.6f,-.4f),v3(x+.07f,-1.4f,-.4f),v3(x-.07f,-1.4f,-.4f));face4(m,28,28,32,2,v3(x-.17f,-1.15f,-.4f),v3(x+.17f,-1.15f,-.4f),v3(x+.17f,-1.65f,-.4f),v3(x-.17f,-1.65f,-.4f));}
    face4(m,95,95,100,2,v3(-.06f,-.5f,5),v3(.06f,-.5f,5),v3(.06f,-1.3f,5),v3(-.06f,-1.3f,5));
    face4(m,28,28,32,2,v3(-.12f,-1.15f,5),v3(.12f,-1.15f,5),v3(.12f,-1.65f,5),v3(-.12f,-1.65f,5));
}
static void build_x43_model(Model *m) {
    memset(m,0,sizeof(*m));
    Station st[]={{1.9f,.04f,.06f,-.06f},{.2f,.60f,.13f,-.26f},{-1.85f,.76f,.13f,-.26f}};
    build_fuselage(m,st,3,215,218,226,180,183,192,55,58,66,1);
    face4(m,60,60,68,1,v3(-.76f,.13f,-1.85f),v3(.76f,.13f,-1.85f),v3(.76f,-.26f,-1.85f),v3(-.76f,-.26f,-1.85f));
    Vec3 duct[]={{.4f,-.26f,.4f},{.4f,-.56f,.4f},{.4f,-.56f,-1.85f},{.4f,-.26f,-1.85f}};add_mirror(m,34,34,40,1,0,0,0,0,duct,4);
    face4(m,34,34,40,0,v3(-.4f,-.56f,-1.85f),v3(.4f,-.56f,-1.85f),v3(.4f,-.56f,.4f),v3(-.4f,-.56f,.4f));
    Vec3 fin[]={{.55f,.13f,-.9f},{.62f,.85f,-1.55f},{.62f,.85f,-1.85f},{.55f,.13f,-1.85f}};add_mirror(m,235,235,240,0,0,0,0,0,fin,4);
    Vec3 ctl[]={{.76f,-.02f,-.7f},{1.05f,-.02f,-1.45f},{1.05f,-.02f,-1.85f},{.76f,-.02f,-1.85f}};add_mirror(m,235,235,240,0,120,122,130,0,ctl,4);
    face4(m,230,90,30,0,v3(-.09f,.131f,.6f),v3(.09f,.131f,.6f),v3(.09f,.131f,-1.7f),v3(-.09f,.131f,-1.7f));
    Vec3 flame1[4]={v3(-.38f,-.28f,-2.6f),v3(.38f,-.28f,-2.6f),v3(.38f,-.54f,-2.6f),v3(-.38f,-.54f,-2.6f)};
    Vec3 flame2[4]={v3(-.22f,-.32f,-3.6f),v3(.22f,-.32f,-3.6f),v3(.22f,-.50f,-3.6f),v3(-.22f,-.50f,-3.6f)};
    Vec3 flame3[4]={v3(-.12f,-.36f,-5),v3(.12f,-.36f,-5),v3(.12f,-.46f,-5),v3(-.12f,-.46f,-5)};
    face_ex(m,255,140,40,4,0,-1.85f,flame1,4);face_ex(m,255,240,180,4,0,-1.85f,flame2,4);face_ex(m,160,200,255,12,0,-1.85f,flame3,4);
}

typedef struct {int index;float z;Vec3 cam[MAX_VERT];} FaceDraw;
static FaceDraw face_draws[MAX_FACE+4];
static int compare_faces(const void *aa,const void *bb) {const FaceDraw*a=aa,*b=bb;return a->z<b->z?1:(a->z>b->z?-1:0);}
static void draw_plane(void) {
    const PlaneDef *pl=&planes[current_plane];Model *m=&models[current_plane];
    Vec3 e1=plane_rotate(v3(1,0,0)),e2=plane_rotate(v3(0,1,0)),e3=plane_rotate(v3(0,0,1));
    Vec3 ce1=cam_linear(e1),ce2=cam_linear(e2),ce3=cam_linear(e3),origin=to_camera(v3(player.x,player.y,player.z));
    Vec3 dxp=v3(cam_pos.x-player.x,cam_pos.y-player.y,cam_pos.z-player.z);
    float k1=vdot(e1,dxp),k2=vdot(e2,dxp),k3=vdot(e3,dxp);
    float fl=player.flame,fs=0;
    if(fl>.02f) {fs=.4f+.8f*fl;if(fl>=.75f) fs*=1.8f;fs*=1+.1f*sinf(frame_no*2.3f);}
    int count=0;
    for(int i=0;i<m->count;i++) {
        Face *f=&m->f[i];if((f->flags&2) && !gear_down) continue;
        if(f->flags&4) {if(fl<=.02f || ((f->flags&8)&&fl<.75f)) continue;}
        if((f->flags&1) && vdot(f->normal,vsub(dxp,f->center))<=0) continue;
        FaceDraw *d=&face_draws[count++];d->index=i;d->z=0;
        for(int j=0;j<f->n;j++) {
            Vec3 v=f->v[j];if(f->flags&4) v.z=f->fz+(v.z-f->fz)*fs;
            Vec3 c=vadd(origin,vadd(vmul(ce1,v.x),vadd(vmul(ce2,v.y),vmul(ce3,v.z))));
            d->cam[j]=c;d->z+=c.z/f->n;
        }
        d->z-=f->bias;
    }
    /* simple spinning propeller blades */
    if(pl->prop) for(int blade=0;blade<2;blade++) {
        float a=prop_angle+blade*(float)M_PI/2,c=cosf(a),s=sinf(a),r=1.25f,w=.08f;
        Vec3 v[4]={v3(-r*c+w*s,-r*s-w*c,4.15f),v3(r*c+w*s,r*s-w*c,4.15f),v3(r*c-w*s,r*s+w*c,4.15f),v3(-r*c-w*s,-r*s+w*c,4.15f)};
        FaceDraw *d=&face_draws[count++];d->index=-1;d->z=0;
        for(int j=0;j<4;j++) {Vec3 c0=vadd(origin,vadd(vmul(ce1,v[j].x),vadd(vmul(ce2,v[j].y),vmul(ce3,v[j].z))));d->cam[j]=c0;d->z+=c0.z*.25f;}
    }
    qsort(face_draws,(size_t)count,sizeof(FaceDraw),compare_faces);
    for(int q=0;q<count;q++) {
        FaceDraw *d=&face_draws[q];
        if(d->index<0) color(35,35,40);
        else {
            Face *f=&m->f[d->index];float br=(f->flags&4)?1:.55f+.45f*fabsf(f->normal.x*k1+f->normal.y*k2+f->normal.z*k3);
            int r=f->r,g=f->g,b=f->b;
            if((f->alt_r||f->alt_g||f->alt_b) && vdot(f->normal,vsub(dxp,f->center))<0) {r=f->alt_r;g=f->alt_g;b=f->alt_b;}
            set_color_f(r*br,g*br,b*br);
        }
        int n=d->index<0?4:m->f[d->index].n;fill_camera(d->cam,n);
    }
    if(crashed) {
        Vec3 c=to_camera(v3(player.x,player.y+1.5f*pl->scale,player.z));
        if(c.z>NEAR_Z) {float s=FOCAL/c.z*MAX(.5f,pl->scale),sx=CX+c.x*FOCAL/c.z,sy=CY-c.y*FOCAL/c.z,fl2=1+.15f*sinf(frame_no*.9f);color(55,55,58);fill_arc(sx,sy-9*s,7*s*fl2,7*s*fl2);color(205,45,20);fill_arc(sx,sy-2*s,7*s*fl2,6*s*fl2);color(255,140,20);fill_arc(sx,sy-2*s,4.8f*s*fl2,4.2f*s*fl2);color(255,232,90);fill_arc(sx,sy-s,2.5f*s*fl2,2.2f*s*fl2);}
    }
}
static void draw_shadow(void) {
    const PlaneDef *pl=&planes[current_plane];float wheel=pl->wheel;
    if(player.y-wheel-player.ground>600) return;
    static const float shape[16][2]={{0,4.2f},{.5f,1.2f},{4.6f,.9f},{4.6f,-.4f},{.6f,-.6f},{.6f,-3},{1.9f,-4.8f},{1.9f,-5.4f},{0,-5.2f},{-1.9f,-5.4f},{-1.9f,-4.8f},{-.6f,-3},{-.6f,-.6f},{-4.6f,-.4f},{-4.6f,.9f},{-.5f,1.2f}};
    Vec3 v[16];float cy=cosf(player.yaw),sy=sinf(player.yaw);
    for(int i=0;i<16;i++) {float x=shape[i][0]*pl->scale,z=shape[i][1]*pl->scale;v[i]=to_camera(v3(player.x+x*cy+z*sy,player.ground+.2f,player.z-x*sy+z*cy));}
    color(30,46,30);fill_camera(v,16);
}
static void draw_trail(void) {
    const PlaneDef *pl=&planes[current_plane];
    for(int i=0;i<trail_count;i++) {Vec3 c=to_camera(trail[i]);if(c.z>6) {float s=FOCAL/c.z,age=trail_count-1-i,r=(.3f+age*.07f)*pl->scale*s;if(r>=.8f) {fog_color(245,245,248,(age/14)*.8f);fill_arc(CX+c.x*s,CY-c.y*s,r,r);}}}
}

/* -------------------------------- HUD ----------------------------------- */
static void draw_tape(void) {
    color(0,0,0);fill_rect(0,0,SW,15);gui_gc_setFont(g_gc,Regular9);
    float hdg=fmodf(player.yaw*180.0f/(float)M_PI+3600,360),base=floorf(hdg/5)*5;
    color(255,255,255);
    for(int k=-11;k<=11;k++) {
        float ang=base+k*5,x=CX+(ang-hdg)*3.4f;if(x<=6||x>=SW-6) continue;
        int a=((int)ang%360+360)%360;
        if(a%10==0) {line2(x,0,x,4);if(a%30==0) {char label[8];if(a==0) strcpy(label,"N");else if(a==90) strcpy(label,"E");else if(a==180) strcpy(label,"S");else if(a==270) strcpy(label,"W");else snprintf(label,sizeof(label),"%d",a/10);text_at(label,(int)(x-text_width(label,Regular9)*.5f),4,Regular9);}}
        else line2(x,0,x,2);
    }
    color(255,220,0);float p[]={CX-4,15,CX+4,15,CX,10,CX-4,15};fill_poly2(p,4);
}
static void draw_adi(int x,int y,int s) {
    gui_gc_clipRect(g_gc,x,y,s,s,GC_CRO_SET);color(90,150,225);fill_rect(x,y,s,s);
    float shift=player.pitch*s*.9f,sr=sinf(player.roll),cr=cosf(player.roll),cx=x+s*.5f,cy=y+s*.5f;
    float hx=cx+shift*sr,hy=cy+shift*cr,L=s*2;
    color(130,90,50);float p[]={hx-cr*L,hy+sr*L,hx+cr*L,hy-sr*L,hx+cr*L+sr*L,hy-sr*L+cr*L,hx-cr*L+sr*L,hy+sr*L+cr*L,hx-cr*L,hy+sr*L};fill_poly2(p,5);
    color(255,255,255);line2(hx-cr*L,hy+sr*L,hx+cr*L,hy-sr*L);
    color(255,220,0);line2(cx-14,cy,cx-5,cy);line2(cx+5,cy,cx+14,cy);line2(cx-1,cy,cx+1,cy);line2(cx,cy-1,cx,cy+1);
    gui_gc_clipRect(g_gc,0,0,0,0,GC_CRO_RESET);color(255,255,255);draw_rect(x,y,s,s);
}
static void draw_hud(void) {
    const PlaneDef *pl=&planes[current_plane];draw_tape();draw_adi(6,SH-76,44);
    gui_gc_setFont(g_gc,Regular9);int bx=SW-16,by=34,bw=8,bh=70;
    color(0,0,0);fill_rect(bx-2,by-12,bw+4,bh+(pl->has_fuel?26:14));color(255,255,255);text_at("THR",bx-5,by-11,Regular9);draw_rect(bx,by,bw,bh);
    int fh=(int)(bh*player.throttle);if(fh>0) {color(60,220,90);fill_rect(bx+1,by+bh-fh+1,bw-1,fh);}
    if(pl->has_fuel) {color(255,255,255);text_at("FUEL",bx-6,by+bh+3,Regular9);char buf[12];snprintf(buf,sizeof(buf),"%d%%",(int)(player.fuel/pl->fuel_capacity*100));text_at(buf,bx-4,by+bh+13,Regular9);}
    color(0,0,0);fill_rect(0,SH-28,SW,28);color(255,255,255);
    float agl=MAX(0,player.y-pl->wheel-player.ground),mach=player.speed/speed_of_sound(MAX(0,player.y));int vs=(int)floorf(player.vy+.5f);
    char a[120],b[90];snprintf(a,sizeof(a),"SPD %d km/h   MACH %.2f   ALT %d m   AGL %d m",(int)(player.speed*3.6f),mach,(int)player.y,(int)agl);
    snprintf(b,sizeof(b),"%s   VS %s%d m/s   %s",pl->short_name,vs>=0?"+":"",vs,quality==0?"HIGH":(quality==1?"MED":"LOW"));
    text_at(a,6,SH-27,Regular9);text_at(b,6,SH-15,Regular9);
    if(!crashed&&!paused) {
        if(agl>.5f && player.speed<pl->stall && frame_no%12<7) {color(255,60,60);text_center("STALL",24,Bold11);}
        else if(agl>.5f && agl<80+player.speed*.5f && player.vy<-12 && frame_no%12<7) {color(255,160,40);text_center("PULL UP",24,Bold11);}
        else if(pl->has_fuel && player.fuel<=0 && frame_no%16<8) {color(255,200,60);text_center("BURNOUT - GLIDING",24,Bold11);}
    }
    if(show_help) {
        color(0,0,0);fill_rect(24,26,SW-48,128);color(255,255,255);draw_rect(24,26,SW-48,128);
        text_center(pl->name,30,Bold10);text_at("+ / -  throttle     Up / Down  pitch",34,47,Regular9);
        text_at("Left / Right  bank / steer",34,60,Regular9);text_at("C level   V camera   G quality",34,73,Regular9);
        text_at("P  change aircraft",34,86,Regular9);text_at(pl->note,34,102,Regular9);text_center("Press + to start",130,Bold9);
    }
    if(paused) {color(255,255,255);text_center("PAUSED",40,Bold11);}
    if(crashed) {color(0,0,0);fill_rect(40,60,SW-80,52);color(255,255,255);draw_rect(40,60,SW-80,52);color(255,80,80);text_center(crash_message,68,Bold10);color(255,255,255);text_center("Press R to try again",90,Regular9);}
}

/* ------------------------------- input ---------------------------------- */
typedef struct {const t_key *key;int previous;} KeyLatch;
static int key_edge(KeyLatch *k) {int now=isKeyPressed(*k->key)?1:0;int edge=now&&!k->previous;k->previous=now;return edge;}
static KeyLatch k_plus={&KEY_NSPIRE_PLUS,0},k_minus={&KEY_NSPIRE_MINUS,0},k_c={&KEY_NSPIRE_C,0},k_i={&KEY_NSPIRE_I,0},k_v={&KEY_NSPIRE_V,0},k_g={&KEY_NSPIRE_G,0},k_p={&KEY_NSPIRE_P,0},k_r={&KEY_NSPIRE_R,0},k_esc={&KEY_NSPIRE_ESC,0},k_enter={&KEY_NSPIRE_ENTER,0};
static void handle_input(float dt) {
    const PlaneDef *pl=&planes[current_plane];int onground=player_on_ground();float scale=dt/.03f;
    int up=isKeyPressed(KEY_NSPIRE_UP),down=isKeyPressed(KEY_NSPIRE_DOWN),left=isKeyPressed(KEY_NSPIRE_LEFT),right=isKeyPressed(KEY_NSPIRE_RIGHT);
    float sgn=inverted?-1:1;
    if(!crashed&&!paused) {
        if(up) player.pitch=MIN(1.2f,player.pitch+pl->pitch_step*scale*sgn);
        if(down) player.pitch=MAX(-1.2f,player.pitch-pl->pitch_step*scale*sgn);
        if(left) {if(onground) {if(player.speed>1) player.yaw-=.04f*scale;} else player.roll=MAX(-1.2f,player.roll-pl->roll_step*scale);}
        if(right) {if(onground) {if(player.speed>1) player.yaw+=.04f*scale;} else player.roll=MIN(1.2f,player.roll+pl->roll_step*scale);}
    }
    if(key_edge(&k_plus)) {player.throttle=MIN(1,player.throttle+.1f);show_help=0;}
    if(key_edge(&k_minus)) player.throttle=MAX(0,player.throttle-.1f);
    if(key_edge(&k_c)) {player.roll=0;player.pitch=0;}
    if(key_edge(&k_i)) inverted=!inverted;
    if(key_edge(&k_v)) {camera_distance=(camera_distance+1)%3;cam_dist=pl->camera*camera_multipliers[camera_distance];}
    if(key_edge(&k_g)) set_quality((quality+1)%3);
    if(key_edge(&k_p)) {current_plane=(current_plane+1)%3;reset_game();}
    if(key_edge(&k_r)||key_edge(&k_esc)) reset_game();
    if(key_edge(&k_enter)) paused=!paused;
}

/* -------------------------------- main ---------------------------------- */
int main(void) {
    assert_ndless_rev(0);
    g_gc=gui_gc_global_GC();
    if(!g_gc) {show_msgbox("FlightSim","Could not get the Ndless graphic context.");return 1;}
    if(gui_gc_begin(g_gc)<0) {show_msgbox("FlightSim","Could not initialize the graphic context.");return 1;}
    gui_gc_setPen(g_gc,GC_PS_THIN,GC_PM_SMOOTH);
    build_prop_model(&models[0]);build_f18_model(&models[1]);build_x43_model(&models[2]);
    set_quality(0);current_plane=0;reset_game();
    clock_t last=clock();
    int clock_available=(last!=(clock_t)-1),clock_stalls=0;
    while(1) {
        float dt=0.03f;
        if(clock_available) {
            clock_t now=clock();
            if(now==(clock_t)-1) clock_available=0;
            else if(now>last) {
                dt=(float)(now-last)/(float)CLOCKS_PER_SEC;
                last=now;clock_stalls=0;
            } else if(++clock_stalls<128) {
                idle();
                continue;
            } else {
                clock_available=0;
            }
        }
        if(!clock_available) msleep(1);
        if(dt<.005f) dt=.005f;
        if(dt>.1f) dt=.1f;
        handle_input(dt);
        update_game(dt);
        frame_no++;
        cyw=cosf(cam_yaw);syw=sinf(cam_yaw);cpt=cosf(cam_pitch);spt=sinf(cam_pitch);
        set_plane_trig();
        const PlaneDef *pl=&planes[current_plane];
        gear_down=(player.y-pl->wheel-player.ground)<8 || player.speed<pl->stall*1.5f;
        draw_background();
        draw_terrain();
        collect_render_items();
        draw_objects();
        draw_runway();
        draw_shadow();
        draw_plane();
        draw_trail();
        draw_hud();
        gui_gc_blit_to_screen(g_gc);
    }
    /* The Ndless application remains in its main loop until the OS exits it. */
    gui_gc_finish(g_gc);
    return 0;
}
