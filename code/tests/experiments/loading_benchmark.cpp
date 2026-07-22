// =============================================================================
// loading_benchmark.cpp  —  Simple vs Detailed EP-FFD loading benchmark
// -----------------------------------------------------------------------------
// Generates a suite of SMALL 3D loading sub-problems (synthetic difficulty grid
// + the 4 paper32 EP-FFD-failing routes) and solves each with BOTH:
//   * SIMPLE   EP-FFD : greedy first-fit, 3-EP rule, NO backtracking
//                       (mirrors LoadingValidator::pack)
//   * DETAILED EP-FFD : exhaustive DFS over (item order x orientation x 3-EP)
//                       (mirrors LoadingValidator::pack_backtrack)
// Both share IDENTICAL constraint code (geometry, overlap, stability>=75%,
// fragility two-way, Y-axis LIFO) and the IDENTICAL original 3-EP candidate
// rule. The only difference is greedy-no-undo vs backtracking.
//
// For each instance we record: feasibility, #placed, DFS nodes, and wall-clock
// runtime (averaged over many repeats for sub-millisecond stability).
//
// Outputs:
//   <prefix>_results.csv   one row per instance
//   <prefix>_packings.json found packings for cases where detailed beats simple
//
// USAGE: loading_benchmark [out_prefix=bench] [repeats_greedy=4000] [repeats_detailed=400]
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

namespace {
constexpr double EPS = 1e-6;

struct BoxType { double L, W, H; bool fragile; const char* name; };
struct Vehicle { double L, W, H; std::string tag; };
struct BoxInst { int id; int type_idx; int group; };

struct Instance {
    std::string         name;
    std::string         family;     // "synthetic" | "paper32"
    Vehicle             veh;
    std::vector<BoxType> types;
    std::vector<BoxInst> boxes;
    double              fill   = 0;  // total box volume / vehicle volume
    int                 n_frag = 0;
    int                 n_groups = 1;
};

// ---- oriented dims: all 6 axis permutations, deduped --------------------
struct Dim { double dx, dy, dz; };
std::vector<Dim> orientations(const BoxType& b) {
    std::array<Dim,6> all = {{
        {b.L,b.W,b.H},{b.L,b.H,b.W},{b.W,b.L,b.H},
        {b.W,b.H,b.L},{b.H,b.L,b.W},{b.H,b.W,b.L}
    }};
    std::vector<Dim> out;
    for (auto& d : all) {
        bool dup=false;
        for (auto& e : out)
            if (std::fabs(d.dx-e.dx)<EPS && std::fabs(d.dy-e.dy)<EPS && std::fabs(d.dz-e.dz)<EPS){dup=true;break;}
        if(!dup) out.push_back(d);
    }
    return out;
}

struct Placed { int id, type_idx, group; double x,y,z,dx,dy,dz; bool fragile; };

inline bool ov1(double a0,double a1,double b0,double b1){return (a0+EPS<b1)&&(b0+EPS<a1);}
inline bool fits(const Placed&p,const Vehicle&v){
    return p.x>=-EPS&&p.y>=-EPS&&p.z>=-EPS&&p.x+p.dx<=v.L+EPS&&p.y+p.dy<=v.W+EPS&&p.z+p.dz<=v.H+EPS;
}
inline bool collides(const Placed&p,const std::vector<Placed>&P){
    for(auto&q:P) if(ov1(p.x,p.x+p.dx,q.x,q.x+q.dx)&&ov1(p.y,p.y+p.dy,q.y,q.y+q.dy)&&ov1(p.z,p.z+p.dz,q.z,q.z+q.dz))return true;
    return false;
}
inline bool frag_viol(const Placed&p,const std::vector<Placed>&P){
    // no non-fragile resting on a fragile top, checked both directions
    if(p.fragile){
        double top=p.z+p.dz;
        for(auto&q:P){ if(q.fragile)continue; if(std::fabs(q.z-top)>EPS)continue;
            if(ov1(p.x,p.x+p.dx,q.x,q.x+q.dx)&&ov1(p.y,p.y+p.dy,q.y,q.y+q.dy))return true; }
    } else {
        for(auto&q:P){ if(!q.fragile)continue; double qt=q.z+q.dz; if(std::fabs(qt-p.z)>EPS)continue;
            if(ov1(p.x,p.x+p.dx,q.x,q.x+q.dx)&&ov1(p.y,p.y+p.dy,q.y,q.y+q.dy))return true; }
    }
    return false;
}
bool insufficient_support(const Placed&p,const std::vector<Placed>&P,double alpha=0.75){
    if(p.z<=EPS) return false;
    double base=p.dx*p.dy; if(base<=EPS) return false;
    std::vector<std::array<double,4>> r;
    for(auto&q:P){ if(std::fabs(q.z+q.dz-p.z)>EPS)continue;
        double x0=std::max(p.x,q.x),y0=std::max(p.y,q.y),x1=std::min(p.x+p.dx,q.x+q.dx),y1=std::min(p.y+p.dy,q.y+q.dy);
        if(x0+EPS<x1&&y0+EPS<y1) r.push_back({x0,y0,x1,y1}); }
    if(r.empty()) return true;
    std::vector<double> xs,ys; for(auto&a:r){xs.push_back(a[0]);xs.push_back(a[2]);ys.push_back(a[1]);ys.push_back(a[3]);}
    std::sort(xs.begin(),xs.end());xs.erase(std::unique(xs.begin(),xs.end()),xs.end());
    std::sort(ys.begin(),ys.end());ys.erase(std::unique(ys.begin(),ys.end()),ys.end());
    double cov=0;
    for(size_t i=0;i+1<xs.size();++i)for(size_t j=0;j+1<ys.size();++j){
        double cx=0.5*(xs[i]+xs[i+1]),cy=0.5*(ys[j]+ys[j+1]);
        for(auto&a:r) if(cx>a[0]-EPS&&cx<a[2]+EPS&&cy>a[1]-EPS&&cy<a[3]+EPS){cov+=(xs[i+1]-xs[i])*(ys[j+1]-ys[j]);break;}
    }
    return cov+EPS < alpha*base;
}
// incremental Y-axis LIFO (door at high Y; group 0 unloaded first = near door)
inline bool lifo_viol(const Placed&p,const std::vector<Placed>&P){
    for(auto&q:P){
        if(!(ov1(p.x,p.x+p.dx,q.x,q.x+q.dx)&&ov1(p.z,p.z+p.dz,q.z,q.z+q.dz)))continue;
        if(q.group<p.group){ if(q.y<p.y-EPS) return true; }      // q earlier -> must be higher Y
        else if(q.group>p.group){ if(q.y>p.y+EPS) return true; } // q later  -> must be lower  Y
    }
    return false;
}
inline bool feasible(const Placed&p,const Vehicle&v,const std::vector<Placed>&P){
    if(!fits(p,v))return false;
    if(collides(p,P))return false;
    if(frag_viol(p,P))return false;
    if(insufficient_support(p,P))return false;
    if(lifo_viol(p,P))return false;
    return true;
}

// ---- EP machinery -------------------------------------------------------
struct EP{double x,y,z;};
inline bool same_ep(const EP&a,const EP&b){return std::fabs(a.x-b.x)<EPS&&std::fabs(a.y-b.y)<EPS&&std::fabs(a.z-b.z)<EPS;}
void sort_eps(std::vector<EP>&e){std::sort(e.begin(),e.end(),[](const EP&a,const EP&b){if(a.z!=b.z)return a.z<b.z;if(a.y!=b.y)return a.y<b.y;return a.x<b.x;});}
std::vector<EP> spawn(const std::vector<EP>&cur,size_t used,const Placed&b,const Vehicle&v,const std::vector<Placed>&all){
    std::vector<EP> n; for(size_t i=0;i<cur.size();++i) if(i!=used) n.push_back(cur[i]);
    const EP c[3]={{b.x+b.dx,b.y,b.z},{b.x,b.y+b.dy,b.z},{b.x,b.y,b.z+b.dz}};
    for(auto&e:c){ if(e.x>v.L+EPS||e.y>v.W+EPS||e.z>v.H+EPS)continue;
        bool sw=false; for(auto&p:all) if(e.x>p.x+EPS&&e.x<p.x+p.dx-EPS&&e.y>p.y+EPS&&e.y<p.y+p.dy-EPS&&e.z>p.z+EPS&&e.z<p.z+p.dz-EPS){sw=true;break;}
        if(sw)continue; bool dup=false; for(auto&f:n) if(same_ep(f,e)){dup=true;break;} if(!dup)n.push_back(e);
    }
    sort_eps(n); return n;
}

// item sort key: group asc, non-fragile first, base-area desc, volume desc
std::vector<int> sorted_order(const Instance&I){
    std::vector<int> idx(I.boxes.size()); for(size_t i=0;i<idx.size();++i)idx[i]=(int)i;
    std::stable_sort(idx.begin(),idx.end(),[&](int a,int b){
        const auto&ba=I.boxes[a];const auto&bb=I.boxes[b];
        if(ba.group!=bb.group)return ba.group<bb.group;
        const auto&ta=I.types[ba.type_idx];const auto&tb=I.types[bb.type_idx];
        if(ta.fragile!=tb.fragile)return !ta.fragile;
        double area_a=std::max({ta.L*ta.W,ta.L*ta.H,ta.W*ta.H}),area_b=std::max({tb.L*tb.W,tb.L*tb.H,tb.W*tb.H});
        if(std::fabs(area_a-area_b)>EPS)return area_a>area_b;
        return ta.L*ta.W*ta.H>tb.L*tb.W*tb.H;
    });
    return idx;
}

struct Outcome{bool feasible=false;int placed=0;long long nodes=0;std::vector<Placed> pack;};

// SIMPLE EP-FFD: greedy first-fit, no undo
Outcome run_simple(const Instance&I){
    Outcome o; auto order=sorted_order(I);
    std::vector<EP> eps={{0,0,0}}; std::vector<Placed> placed;
    for(int oi:order){
        const auto&bi=I.boxes[oi];const auto&bt=I.types[bi.type_idx];auto ors=orientations(bt);
        bool ok=false;
        for(size_t k=0;k<eps.size()&&!ok;++k){
            for(auto&d:ors){
                Placed p{bi.id,bi.type_idx,bi.group,eps[k].x,eps[k].y,eps[k].z,d.dx,d.dy,d.dz,bt.fragile};
                if(feasible(p,I.veh,placed)){placed.push_back(p);eps=spawn(eps,k,p,I.veh,placed);ok=true;break;}
            }
        }
        if(!ok)break;
    }
    o.placed=(int)placed.size(); o.feasible=(o.placed==(int)I.boxes.size()); o.pack=placed; return o;
}

// DETAILED EP-FFD: backtracking DFS over (order x orientation x EP)
Outcome run_detailed(const Instance&I,long long budget){
    Outcome o; const size_t N=I.boxes.size();
    std::vector<char> used(N,0); std::vector<Placed> placed; long long nodes=0; bool hit=false;
    std::function<bool(std::vector<EP>&)> dfs=[&](std::vector<EP>&eps)->bool{
        if(nodes>=budget){hit=true;return false;} ++nodes;
        if(placed.size()==N)return true;
        for(size_t i=0;i<N;++i){ if(used[i])continue; const auto&bi=I.boxes[i];const auto&bt=I.types[bi.type_idx];auto ors=orientations(bt);
            for(auto&d:ors){ for(size_t k=0;k<eps.size();++k){ if(nodes>=budget){hit=true;return false;}
                Placed p{bi.id,bi.type_idx,bi.group,eps[k].x,eps[k].y,eps[k].z,d.dx,d.dy,d.dz,bt.fragile};
                if(!feasible(p,I.veh,placed))continue;
                used[i]=1; placed.push_back(p); std::vector<EP> nx=spawn(eps,k,p,I.veh,placed);
                if(dfs(nx))return true; placed.pop_back(); used[i]=0;
            } }
        }
        return false;
    };
    std::vector<EP> e0={{0,0,0}}; bool ok=dfs(e0);
    o.feasible=ok; o.placed=(int)placed.size(); o.nodes=nodes; o.pack=placed; return o;
}

double time_us(const std::function<void()>&fn,int repeats){
    auto t0=std::chrono::steady_clock::now();
    for(int i=0;i<repeats;++i) fn();
    auto t1=std::chrono::steady_clock::now();
    return std::chrono::duration<double,std::micro>(t1-t0).count()/repeats;
}

// ---------------- instance suites ---------------------------------------
const Vehicle V1{370,187,193,"V1_large"};
const Vehicle V2{217,171,155,"V2_small"};
const Vehicle V3{150,120,120,"V3_tiny"};

// paper box catalog
BoxType T1{140,70,70,false,"t1"};   // non-fragile
BoxType T2{120,60,70,true ,"t2"};   // fragile
BoxType T3{100,100,80,false,"t3"};
BoxType T4{90,50,60,true ,"t4"};

void finalize(Instance&I){
    double vol=0;int frag=0;int mg=0;
    for(auto&b:I.boxes){const auto&t=I.types[b.type_idx];vol+=t.L*t.W*t.H;if(t.fragile)++frag;mg=std::max(mg,b.group);}
    I.fill=vol/(I.veh.L*I.veh.W*I.veh.H); I.n_frag=frag; I.n_groups=mg+1;
}

std::vector<Instance> paper32_routes(){
    std::vector<Instance> v;
    { Instance I; I.name="P_V1"; I.family="paper32"; I.veh=V1; I.types={T1,T2};
      I.boxes={{1,0,1},{2,1,1},{3,0,1},{4,0,1},{5,0,1},{6,0,0},{7,0,0}}; finalize(I); v.push_back(I); }
    { Instance I; I.name="P_V2"; I.family="paper32"; I.veh=V1; I.types={T1,T2};
      I.boxes={{8,0,1},{9,0,1},{10,0,1},{11,0,1},{12,0,1},{13,1,0},{14,1,0}}; finalize(I); v.push_back(I); }
    { Instance I; I.name="D_V2"; I.family="paper32"; I.veh=V1; I.types={T1,T2};
      I.boxes={{19,0,0},{20,0,0},{21,1,0},{22,1,1},{23,1,1},{24,1,1},{25,0,1},{26,0,1}}; finalize(I); v.push_back(I); }
    { Instance I; I.name="D_V3"; I.family="paper32"; I.veh=V2; I.types={T1,T2};
      I.boxes={{27,1,0},{28,1,0},{29,0,1},{30,0,1},{31,0,1}}; finalize(I); v.push_back(I); }
    return v;
}

std::vector<Instance> synthetic_suite(){
    std::vector<Instance> v; std::mt19937_64 rng(12345);
    std::vector<BoxType> catalog={T1,T2,T3,T4};
    std::vector<int> Ns={3,4,5,6,7,8,9,10};
    int sid=0;
    for(int N:Ns){
        for(int rep=0;rep<6;++rep){
            // vehicle choice biased so larger N gets larger trucks but stays tight
            Vehicle veh = (N<=5)? V3 : (N<=9? V2 : V1);
            // visit groups: 1..3
            int ng = 1 + (int)(rng()% (N>=6?3:2));
            Instance I; I.types=catalog; I.veh=veh;
            for(int i=0;i<N;++i){
                int t=(int)(rng()%catalog.size());
                int g=(int)(rng()%ng);
                I.boxes.push_back({1000*sid+i, t, g});
            }
            finalize(I);
            // keep volume-feasible instances only (fill<=0.98) so a packing can exist
            if(I.fill>0.98){ --rep; continue; }
            std::ostringstream nm; nm<<"S"<<sid<<"_N"<<N<<"_g"<<I.n_groups<<"_f"<<(int)(I.fill*100);
            I.name=nm.str(); I.family="synthetic";
            v.push_back(I); ++sid;
        }
    }
    return v;
}

void dump_packing_json(std::ofstream&js,const Instance&I,const Outcome&det,bool&first){
    if(!first) js<<",\n"; first=false;
    js<<"  {\"name\":\""<<I.name<<"\",\"family\":\""<<I.family<<"\","
      <<"\"vehicle\":{\"L\":"<<I.veh.L<<",\"W\":"<<I.veh.W<<",\"H\":"<<I.veh.H<<",\"tag\":\""<<I.veh.tag<<"\"},"
      <<"\"fill\":"<<I.fill<<",\"boxes\":[";
    for(size_t i=0;i<det.pack.size();++i){const auto&p=det.pack[i];
        js<<(i?",":"")<<"{\"id\":"<<p.id<<",\"group\":"<<p.group<<",\"fragile\":"<<(p.fragile?"true":"false")
          <<",\"x\":"<<p.x<<",\"y\":"<<p.y<<",\"z\":"<<p.z<<",\"dx\":"<<p.dx<<",\"dy\":"<<p.dy<<",\"dz\":"<<p.dz<<"}";
    }
    js<<"]}";
}

} // namespace

int main(int argc,char**argv){
    std::string prefix = (argc>1)?argv[1]:"bench";
    int rep_g = (argc>2)?std::stoi(argv[2]):4000;
    int rep_d = (argc>3)?std::stoi(argv[3]):400;
    const long long BUDGET = 500'000;

    std::vector<Instance> all;
    for(auto&I:paper32_routes()) all.push_back(I);
    for(auto&I:synthetic_suite()) all.push_back(I);

    std::ofstream csv(prefix+"_results.csv");
    csv<<"name,family,N,vehicle,fill,n_frag,n_groups,"
       <<"simple_feasible,simple_placed,simple_us,"
       <<"detailed_feasible,detailed_placed,detailed_nodes,detailed_us,"
       <<"detailed_wins\n";
    std::ofstream js(prefix+"_packings.json"); js<<"[\n"; bool firstj=true;

    int n_simple_ok=0,n_detailed_ok=0,n_wins=0;
    std::printf("%-22s %-9s %3s %-9s %5s %3s %3s | %-6s %5s %8s | %-6s %5s %9s %9s | win\n",
        "instance","family","N","vehicle","fill","fr","gr","simpl","plcd","us","detl","plcd","nodes","us");
    for(auto&I:all){
        using clk=std::chrono::steady_clock;
        auto us=[](clk::duration d){return std::chrono::duration<double,std::micro>(d).count();};
        // simple: time the correctness run, repeat only if cheap
        auto ts=clk::now(); Outcome s=run_simple(I); double us_s=us(clk::now()-ts);
        if(us_s<50.0){ auto a=clk::now(); for(int i=0;i<rep_g;++i){volatile bool r=run_simple(I).feasible;(void)r;} us_s=us(clk::now()-a)/rep_g; }
        // detailed: time the correctness run, repeat only if cheap (expensive cases run once)
        auto td=clk::now(); Outcome d=run_detailed(I,BUDGET); double us_d=us(clk::now()-td);
        if(us_d<50.0){ auto a=clk::now(); for(int i=0;i<rep_d;++i){volatile bool r=run_detailed(I,BUDGET).feasible;(void)r;} us_d=us(clk::now()-a)/rep_d; }
        bool win = d.feasible && !s.feasible;
        if(s.feasible)++n_simple_ok; if(d.feasible)++n_detailed_ok; if(win)++n_wins;
        csv<<I.name<<","<<I.family<<","<<I.boxes.size()<<","<<I.veh.tag<<","
           <<I.fill<<","<<I.n_frag<<","<<I.n_groups<<","
           <<(s.feasible?1:0)<<","<<s.placed<<","<<us_s<<","
           <<(d.feasible?1:0)<<","<<d.placed<<","<<d.nodes<<","<<us_d<<","
           <<(win?1:0)<<"\n";
        std::printf("%-22s %-9s %3d %-9s %5.2f %3d %3d | %-6s %5d %8.3f | %-6s %5d %9lld %9.3f | %s\n",
            I.name.c_str(),I.family.c_str(),(int)I.boxes.size(),I.veh.tag.c_str(),I.fill,I.n_frag,I.n_groups,
            s.feasible?"YES":"no",s.placed,us_s, d.feasible?"YES":"no",d.placed,d.nodes,us_d, win?"<<":"");
        if(win) dump_packing_json(js,I,d,firstj);
    }
    js<<"\n]\n";
    csv.close(); js.close();

    std::printf("\nSummary: %zu instances | simple feasible=%d | detailed feasible=%d | detailed-only wins=%d\n",
        all.size(),n_simple_ok,n_detailed_ok,n_wins);
    std::printf("CSV: %s_results.csv   packings: %s_packings.json\n",prefix.c_str(),prefix.c_str());
    return 0;
}
