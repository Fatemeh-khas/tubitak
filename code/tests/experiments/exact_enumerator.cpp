// =============================================================================
// exact_enumerator.cpp — CPLEX-free EXACT solver for small 3L-MVRPCD instances.
//
// Enumerates every pickup route-set and every delivery route-set, reusing the
// project's validated components for the hard checks:
//   * Route::is_feasible()  -> time windows + stage deadline (b_p/b_d) + capacity
//   * LoadingValidator       -> full 3D loading (fit/overlap/support/fragility/LIFO)
//   * cross-dock sync        -> delivery start = max(feeder pickup finish) + tau
// and returns the proven optimum (min fixed+routing cost) or INFEASIBLE.
//
// Intended for the SA instances (<= ~6+6 nodes). Validates against CPLEX:
// on 44.dat it must reproduce Z*=1293.
//
// USAGE: exact_enumerator <converted_instance.dat>
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Types.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <limits>
#include <map>
#include <unordered_map>
#include <vector>
using namespace acoalns;

static Problem*           P        = nullptr;
static LoadingValidator*  VAL_SMALL = nullptr;  // cheap tier: proves most routes fast
static LoadingValidator*  VAL_BIG   = nullptr;  // escalation tier: only for budget-hit routes
static const double INF = std::numeric_limits<double>::infinity();

// Cheap necessary-condition prune: total box volume of a route must not exceed
// the vehicle's interior volume. Rejects over-stuffed candidate routes instantly
// so they never reach the (expensive) backtracking packer.
static double route_item_volume(Stage st, int vid, const std::vector<int>& seq){
    double v = 0.0;
    for (int node : seq) {
        for (int iid : P->items_at(node)) {
            const auto& it = P->items()[iid];
            const bool rel = (st == Stage::Pickup) ? (it.from_node == node)
                                                   : (it.to_node   == node);
            if (!rel) continue;
            const auto& bt = P->box_types()[it.box_type];
            v += bt.L * bt.W * bt.H;
        }
    }
    return v;
}

struct SRoute {            // a single-vehicle route candidate
    int          type_id;
    int          vehicle_id;
    std::vector<int> seq;  // node ids
    unsigned     mask;     // bitmask over stage-local node indices
    double       cost;     // f_cost + v_cost*distance
    double       finish;   // arrival back at cross-dock (pickup only; t_start=0)
};

// representative vehicle id + availability per (stage,type)
static std::map<std::pair<int,int>,int> rep_vid;     // (stage,type_id)->vehicle_id
static std::map<std::pair<int,int>,int> avail;       // (stage,type_id)->count

static std::unordered_map<std::string,bool> load_cache;
static bool loading_ok(Stage st,int vid,const std::vector<int>& seq){
    std::string k=std::to_string((int)st)+"|"+std::to_string(vid);
    for(int n:seq){k+="_";k+=std::to_string(n);}
    auto it=load_cache.find(k); if(it!=load_cache.end()) return it->second;

    // (1) Cheap volume prune.
    const auto& vt = P->vehicle_types()[P->fleet()[vid].type_id];
    const double cvol = vt.L_int * vt.W_int * vt.H_int;
    if (route_item_volume(st,vid,seq) > cvol + 1e-6) { load_cache[k]=false; return false; }

    Route r(*P,vid,st); r.set_nodes(seq);

    // (2) Tiered backtracking. The small-budget pass resolves the common case:
    //     - feasible            -> trust (greedy/backtrack found a packing)
    //     - infeasible, no hit  -> trust (DFS exhausted the 3-EP tree = a proof)
    //     Only an INCONCLUSIVE result (budget_hit) escalates to the big budget.
    //     This avoids the old false-infeasible: tight routes (e.g. the 8-box
    //     consolidated delivery 4->1->5) need ~0.2-2.2M nodes, far above the
    //     previous flat 40k cap, and were wrongly rejected -> +1 vehicle.
    const auto p1 = VAL_SMALL->validate(r);
    bool f;
    if (p1.feasible)              f = true;
    else if (!p1.dfs_budget_hit)  f = false;                       // proven infeasible, cheap
    else                          f = VAL_BIG->validate(r).feasible; // ambiguous -> escalate
    load_cache[k]=f; return f;
}

// Enumerate feasible single routes for a stage over node ids [lo..hi].
static std::vector<SRoute> single_routes(Stage st,int lo,int hi){
    std::vector<SRoute> out;
    const int n=hi-lo+1;
    std::vector<int> types; for(auto&kv:avail) if(kv.first.first==(int)st) types.push_back(kv.first.second);
    for(unsigned mask=1; mask<(1u<<n); ++mask){
        std::vector<int> base;
        for(int b=0;b<n;++b) if(mask&(1u<<b)) base.push_back(lo+b);
        std::sort(base.begin(),base.end());
        do {
            for(int t: types){
                int vid=rep_vid[{(int)st,t}];
                Route r(*P,vid,st); r.set_nodes(base);
                if(st==Stage::Pickup){
                    if(!r.is_feasible()) continue;          // timing+cap (t_start=0)
                    if(r.arrival_at_depot() > P->T_pickup_max() - P->tau() + 1e-9) continue; // f_p<=b_p
                    if(!loading_ok(st,vid,base)) continue;
                    const auto& vt=r.vehicle_type();
                    out.push_back({t,vid,base,mask,vt.f_cost+vt.v_cost*r.total_distance(),r.arrival_at_depot()});
                } else {
                    // delivery: cheap pre-filter (volume/weight; time@t_start=0
                    // is generous since deliveries start early) before loading DFS.
                    if(!r.is_feasible()) continue;
                    if(!loading_ok(st,vid,base)) continue;
                    const auto& vt=r.vehicle_type();
                    out.push_back({t,vid,base,mask,vt.f_cost+vt.v_cost*r.total_distance(),0.0});
                }
            }
        } while(std::next_permutation(base.begin(),base.end()));
    }
    return out;
}

// ---- pickup covers (with Pareto reduction on finish-vector + cost) ----
struct PCover { std::array<double,32> finish; double cost; std::vector<const SRoute*> routes; };
static std::vector<PCover> pcovers;
static const std::vector<SRoute>* PSR=nullptr;
static int g_lo_p, g_hi_p; static unsigned full_p;
static std::map<std::pair<int,int>,int> avail_run;

static std::vector<const SRoute*> pcur;
static void rec_pickup(unsigned covered,double cost,std::array<double,32>& finish,
                       std::vector<int>& used_counts_dummy){
    if(covered==full_p){ pcovers.push_back({finish,cost,pcur}); return; }
    // lowest uncovered local bit
    int lb=0; while(covered&(1u<<lb)) ++lb;
    for(const auto& R:*PSR){
        if(!(R.mask&(1u<<lb))) continue;          // must cover lowest uncovered
        if(R.mask&covered) continue;              // disjoint
        auto key=std::make_pair((int)Stage::Pickup,R.type_id);
        if(avail_run[key]<=0) continue;
        avail_run[key]--;
        std::array<double,32> f2=finish;
        for(int nd:R.seq) f2[nd]=R.finish;
        pcur.push_back(&R);
        rec_pickup(covered|R.mask,cost+R.cost,f2,used_counts_dummy);
        pcur.pop_back();
        avail_run[key]++;
    }
}

// ---- delivery covers (structure only; timing checked in combine) ----
struct DCover { std::vector<const SRoute*> routes; double cost; };
static std::vector<DCover> dcovers;
static const std::vector<SRoute>* DSR=nullptr;
static unsigned full_d;
static void rec_deliv(unsigned covered,std::vector<const SRoute*>& cur,double cost){
    if(covered==full_d){ dcovers.push_back({cur,cost}); return; }
    int lb=0; while(covered&(1u<<lb)) ++lb;
    for(const auto& R:*DSR){
        if(!(R.mask&(1u<<lb))) continue;
        if(R.mask&covered) continue;
        auto key=std::make_pair((int)Stage::Delivery,R.type_id);
        if(avail_run[key]<=0) continue;
        avail_run[key]--; cur.push_back(&R);
        rec_deliv(covered|R.mask,cur,cost+R.cost);
        cur.pop_back(); avail_run[key]++;
    }
}

int main(int argc,char**argv){
    setvbuf(stdout,nullptr,_IONBF,0);
    if(argc<2){ fprintf(stderr,"usage: exact_enumerator <instance.dat>\n"); return 2; }
    Problem prob=Problem::load(argv[1]); P=&prob;
    // Two EpBacktrack validators sharing a tiered budget (see loading_ok).
    // NOTE on runtime: tight feasible routes (e.g. the 8-box consolidated
    // delivery 4->1->5) are NOT found by greedy under any sort strategy and
    // need ~0.2-2.2M backtracking nodes. The old flat 40k cap aborted on them
    // and reported false-infeasible (-> +1 vehicle, wrong optimum). The tiers
    // below fix correctness; because single_routes validates every permutation
    // of every subset, a full proven run can take minutes on the 6+6 instances.
    LoadingValidator::Params lp; lp.mode=LoadingValidator::SearchMode::EpBacktrack;
    lp.max_items_for_deep=64; lp.deep_try_greedy_first=true;
    lp.stability_alpha=1.0;   // FULL (100%) support from below, matching the OPL/MILP model (not the 0.75 default)
    LoadingValidator::Params lp_small=lp; lp_small.max_dfs_nodes=300000ULL;      // cheap proof tier
    LoadingValidator::Params lp_big  =lp; lp_big.max_dfs_nodes=5000000ULL;       // escalation tier (>= observed 2.2M)
    LoadingValidator val_small(prob,lp_small), val_big(prob,lp_big);
    VAL_SMALL=&val_small; VAL_BIG=&val_big;

    for(const auto& v:prob.fleet()){
        auto key=std::make_pair((int)v.stage,v.type_id);
        avail[key]++; if(!rep_vid.count(key)) rep_vid[key]=v.id;
    }
    const int np=prob.n_pickup(), nd=prob.n_delivery();
    const int p_lo=1, p_hi=np, d_lo=np+1, d_hi=np+nd;

    auto psr=single_routes(Stage::Pickup,p_lo,p_hi);
    auto dsr=single_routes(Stage::Delivery,d_lo,d_hi);
    printf("feasible single routes: pickup=%zu delivery=%zu\n",psr.size(),dsr.size());fflush(stdout);

    // pickup covers
    PSR=&psr; full_p=(1u<<np)-1; avail_run=avail;
    std::array<double,32> f0; f0.fill(0.0); std::vector<int> dummy;
    rec_pickup(0u,0.0,f0,dummy);
    // Pareto-reduce pickup covers (min finish[], min cost)
    std::sort(pcovers.begin(),pcovers.end(),[](const PCover&a,const PCover&b){return a.cost<b.cost;});
    std::vector<PCover> pkeep;
    for(auto& c:pcovers){
        bool dom=false;
        for(auto& k:pkeep){
            bool le=k.cost<=c.cost+1e-9; if(!le) continue;
            bool all=true; for(int i=p_lo;i<=p_hi;++i) if(k.finish[i]>c.finish[i]+1e-9){all=false;break;}
            if(all){dom=true;break;}
        }
        if(!dom) pkeep.push_back(c);
    }
    printf("pickup covers: %zu (pareto %zu)\n",pcovers.size(),pkeep.size());

    // delivery covers
    DSR=&dsr; full_d=(1u<<nd)-1; avail_run=avail;
    std::vector<const SRoute*> cur;
    rec_deliv(0u,cur,0.0);
    printf("delivery covers: %zu\n",dcovers.size());

    // precompute feeders (pickup node ids) per delivery single route
    std::unordered_map<const SRoute*,std::vector<int>> feeders;
    for(const auto& R:dsr){
        std::vector<int> f;
        for(int dn:R.seq){ const auto& l=prob.pickups_serving_delivery(dn); f.insert(f.end(),l.begin(),l.end()); }
        std::sort(f.begin(),f.end()); f.erase(std::unique(f.begin(),f.end()),f.end());
        feeders[&R]=f;
    }

    // combine
    double best=INF; double tau=prob.tau();
    const PCover* bestP=nullptr; const DCover* bestD=nullptr;
    for(const auto& pc:pkeep){
        for(const auto& dc:dcovers){
            double total=pc.cost+dc.cost;
            if(total>=best) continue;
            bool ok=true;
            for(const SRoute* dr:dc.routes){
                double ts=2.0*tau;
                for(int pn:feeders[dr]) ts=std::max(ts,pc.finish[pn]+2.0*tau);
                Route r(prob,dr->vehicle_id,Stage::Delivery);
                r.set_nodes(dr->seq); r.set_t_start(ts);
                if(!r.is_feasible()){ ok=false; break; }
                if(r.arrival_at_depot() > prob.T_delivery_max() - tau + 1e-9){ ok=false; break; } // f_d<=b_d
            }
            if(ok){ best=total; bestP=&pc; bestD=&dc; }
        }
    }
    if(best==INF){ printf("RESULT: INFEASIBLE\n"); return 0; }
    printf("RESULT: OPTIMUM = %.0f\n",best);
    int nv=(int)bestP->routes.size()+(int)bestD->routes.size();
    printf("vehicles=%d  (deadline b_d=%.0f)\n",nv,prob.T_delivery_max());
    printf("PICKUP:\n");
    for(auto* R:bestP->routes){ Route r(prob,R->vehicle_id,Stage::Pickup); r.set_nodes(R->seq);
        printf("  type%d dist=%.0f finish=%.1f nodes:",R->type_id,r.total_distance(),r.arrival_at_depot());
        for(int n:R->seq)printf(" %d",n); printf("\n"); }
    printf("DELIVERY:\n");
    for(auto* R:bestD->routes){ double ts=2.0*tau; for(int pn:feeders[R]) ts=std::max(ts,bestP->finish[pn]+tau);
        Route r(prob,R->vehicle_id,Stage::Delivery); r.set_nodes(R->seq); r.set_t_start(ts);
        printf("  type%d t_start=%.1f return=%.1f%s feas=%d nodes:",R->type_id,ts,r.arrival_at_depot(),
            (r.arrival_at_depot()>prob.T_delivery_max()+1e-6?" PAST-DEADLINE":""),(int)r.is_feasible());
        for(int n:R->seq)printf(" %d",n); printf("\n"); }
    return 0;
}
