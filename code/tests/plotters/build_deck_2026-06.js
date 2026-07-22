const pptxgen = require("pptxgenjs");
const ASSET = "/sessions/eager-adoring-feynman/mnt/1001/1001/04_Results/assets/";
const FIGR  = "/sessions/eager-adoring-feynman/mnt/1001/1001/THESIS PROGRESS PRESENTATION/figures_report/";

const NAVY="1E2761", TEAL="1C7293", ICE="CADCFC", INK="1F2A44", GRAY="5B6472",
      LIGHT="F2F6FC", PANEL="E9F0FA", WHITE="FFFFFF", GREEN="2E8B57", RED="C0392B", GOLD="B8860B";
const HF="Georgia", BF="Calibri";

const p = new pptxgen();
p.layout = "LAYOUT_WIDE"; const W=13.3, H=7.5;
p.author="Salih Cebeci"; p.title="ACO-ALNS / EP-FFD - Thesis Progress Report";

function header(s, kicker, title){
  s.background={color:WHITE};
  s.addText(kicker.toUpperCase(), {x:0.6,y:0.42,w:11.8,h:0.3,fontFace:BF,fontSize:12,color:TEAL,bold:true,charSpacing:2,margin:0});
  s.addText(title, {x:0.6,y:0.72,w:12.1,h:0.9,fontFace:HF,fontSize:27,color:NAVY,bold:true,margin:0});
}
function bullets(s, items, o){ o=o||{};
  const arr=items.map((t)=>({text:t.t!==undefined?t.t:t,options:{
     bullet:(t.b===false)?false:{code:"2022"}, indentLevel:t.lvl||0,
     bold:!!t.bold, color:t.color||INK, fontSize:t.fs||o.fs||16, breakLine:true, paraSpaceAfter:t.sa!==undefined?t.sa:8}}));
  s.addText(arr,{x:o.x||0.7,y:o.y||1.8,w:o.w||7.4,h:o.h||5.0,fontFace:BF,valign:"top",margin:0});
}
function imgFit(s, file, x, y, maxW, maxH, ratio){ let w=maxW, h=w/ratio; if(h>maxH){h=maxH; w=h*ratio;}
  s.addImage({path:file, x:x+(maxW-w)/2, y:y+(maxH-h)/2, w:w, h:h}); }
function card(s,x,y,w,h,fill){
  s.addShape(p.shapes.ROUNDED_RECTANGLE,{x,y,w,h,fill:{color:fill||PANEL},line:{color:ICE,width:1},rectRadius:0.08,
    shadow:{type:"outer",color:"000000",blur:5,offset:2,angle:135,opacity:0.10}}); }
function chip(s,x,y,txt,col){ s.addShape(p.shapes.OVAL,{x,y,w:0.5,h:0.5,fill:{color:col||TEAL}});
  s.addText(txt,{x,y,w:0.5,h:0.5,align:"center",valign:"middle",fontFace:HF,fontSize:16,bold:true,color:WHITE,margin:0}); }
function tbl(s, rows, opt){
  const td=rows.map((r,ri)=>r.map(c=>({text:String(c),options:{
    bold:ri===0, color:ri===0?WHITE:INK, fill:{color:ri===0?NAVY:(ri%2?LIGHT:WHITE)},
    fontFace:ri===0?HF:BF, fontSize:ri===0?(opt.hfs||14):(opt.fs||13.5), align:opt.align||"center", valign:"middle"}})));
  s.addTable(td,{x:opt.x,y:opt.y,w:opt.w,colW:opt.colW,rowH:opt.rowH||0.5,border:{pt:0.5,color:ICE},margin:3});
}

// ===== 1 TITLE =====
let s=p.addSlide(); s.background={color:NAVY};
s.addShape(p.shapes.RECTANGLE,{x:0,y:0,w:W,h:0.18,fill:{color:TEAL}});
s.addText("DOCTORAL THESIS  ·  PROGRESS REPORT  ·  SEMESTER 11",{x:0.9,y:1.4,w:11.5,h:0.4,fontFace:BF,fontSize:14,color:ICE,bold:true,charSpacing:3,margin:0});
s.addText("A Hybrid Ant Colony - Adaptive Large Neighbourhood Search Method, with Extreme-Point Loading",
  {x:0.9,y:1.95,w:11.5,h:1.6,fontFace:HF,fontSize:33,color:WHITE,bold:true,margin:0});
s.addText("for the Three-Dimensional Loading Multi-Vehicle Routing Problem with Cross-Docking (3L-MVRPCD)",
  {x:0.9,y:3.65,w:11.5,h:0.8,fontFace:BF,fontSize:18,color:ICE,margin:0});
s.addShape(p.shapes.LINE,{x:0.95,y:4.75,w:3.2,h:0,line:{color:TEAL,width:2}});
s.addText([{text:"Salih Cebeci",options:{bold:true,breakLine:true,color:WHITE,fontSize:18}},
           {text:"Industrial Engineering (Ph.D.)  ·  June 2026",options:{color:ICE,fontSize:14}}],{x:0.9,y:4.95,w:9,h:1,fontFace:BF,margin:0});

// ===== 2 CONTENTS =====
s=p.addSlide(); header(s,"Overview","Contents");
const outline=[["1","Research context and problem definition"],["2","Exact model and solution approach"],
  ["3","Algorithm: operators, ant colony, loading"],["4","Parameters and infeasibility handling"],
  ["5","Computational results and analysis"],["6","Schedule, outcomes, and future work"]];
outline.forEach((o,i)=>{const col=i%2,row=Math.floor(i/2);const x=0.8+col*6.2,y=1.9+row*1.55;
  card(s,x,y,5.7,1.25,LIGHT); chip(s,x+0.3,y+0.37,o[0],TEAL);
  s.addText(o[1],{x:x+1.05,y:y,w:4.4,h:1.25,valign:"middle",fontFace:BF,fontSize:16,color:INK,bold:true,margin:0});});

// ===== 3 RESEARCH CONTEXT =====
s=p.addSlide(); header(s,"Context","Research context and contribution");
const evo=[["VRPCD","routing with a cross-dock"],["MVRPCD","+ many-to-many orders, time windows"],["3L-MVRPCD","+ three-dimensional loading"]];
evo.forEach((e,i)=>{const x=0.8+i*4.0; card(s,x,1.9,3.5,1.5, i===2?PANEL:LIGHT);
  s.addText(e[0],{x:x,y:2.05,w:3.5,h:0.5,align:"center",fontFace:HF,fontSize:18,bold:true,color:i===2?TEAL:NAVY,margin:0});
  s.addText(e[1],{x:x+0.2,y:2.6,w:3.1,h:0.8,align:"center",fontFace:BF,fontSize:13.5,color:INK,valign:"top",margin:0});
  if(i<2) s.addText("→",{x:x+3.5,y:2.2,w:0.5,h:0.6,align:"center",fontSize:24,bold:true,color:GRAY,margin:0});});
bullets(s,[
 {t:"The combined routing-and-loading problem with cross-docking and time windows is NP-hard.",bold:true},
 {t:"Two-track approach: an exact mixed-integer / constraint-programming model (small instances) and a novel hybrid ACO-ALNS metaheuristic (larger instances).",},
 {t:"Benchmarks planned on 3L-MVRPCD and related problems: 2L-MVRPCD, MVRPCD, 2L-HFCVRP.",},
 {t:"Originality: a newly formulated problem and an integrated routing-and-loading solution method.",bold:true,color:NAVY},
],{w:11.7,y:3.7,fs:15.5});

// ===== 4 PROBLEM =====
s=p.addSlide(); header(s,"Problem","Problem definition: the 3L-MVRPCD");
bullets(s,[
 {t:"Goods are collected at pickup points and distributed to delivery points through a central cross-dock depot.",bold:true},
 {t:"A fleet of vehicles with limited three-dimensional cargo space and weight capacity is used.",bold:true},
 {t:"Each request consists of boxes of a given type (size, weight, fragility).",bold:true},
 {t:"Constraints:",bold:true,color:NAVY,sa:4},
 {t:"delivery time windows at each node",lvl:1,fs:14},
 {t:"vehicle weight and volume limits",lvl:1,fs:14},
 {t:"loading rules: no overlap, support from below, fragile items on top, last-in-first-out unloading",lvl:1,fs:14},
 {t:"cross-dock timing: a delivery vehicle waits for the pickups that supply it",lvl:1,fs:14},
 {t:"Objective: minimise total vehicle cost (fixed cost + distance cost).",bold:true,color:NAVY},
],{w:6.9,y:1.75});
card(s,8.0,1.9,4.7,4.6,LIGHT);
s.addText("Routing and loading are coupled",{x:8.0,y:2.1,w:4.7,h:0.5,align:"center",fontFace:HF,fontSize:18,bold:true,color:NAVY,margin:0});
s.addText("A route is valid only if its boxes also fit in the vehicle under all loading rules. The routing and loading sub-problems cannot be solved separately - this coupling is the core difficulty.",
 {x:8.3,y:2.75,w:4.1,h:2.3,fontFace:BF,fontSize:15,color:INK,valign:"top",margin:0});
s.addText("Test instances: paper32, p01-p06, and a graded set g1-g5 (10-120 nodes).",
 {x:8.3,y:5.4,w:4.1,h:1.0,fontFace:BF,fontSize:13,italic:true,color:GRAY,valign:"top",margin:0});

// ===== 5 EXACT MODEL =====
s=p.addSlide(); header(s,"Exact model","An exact model for small instances");
bullets(s,[
 {t:"A mixed-integer / constraint-programming model represents the full problem exactly.",bold:true},
 {t:"It encodes routing, cross-dock timing, time windows, and all 3-D loading rules together.",},
 {t:"Solved with CPLEX / CP Optimizer; used as ground truth to validate the heuristic.",},
 {t:"Practical only on small instances: the number of variables and constraints grows quickly, so solution time and memory rise sharply with problem size.",color:INK},
 {t:"This is why a heuristic is needed for larger instances - and why the comparison work is demanding.",bold:true,color:NAVY},
],{w:7.2,y:1.8,fs:16});
card(s,8.4,1.95,4.3,4.3,NAVY);
s.addText("Role in the project",{x:8.4,y:2.15,w:4.3,h:0.4,align:"center",fontFace:HF,fontSize:16,bold:true,color:ICE,margin:0});
bullets(s,[{t:"Defines the problem precisely.",color:WHITE},
 {t:"Provides optimal reference solutions.",color:WHITE},
 {t:"Anchors the sensitivity analysis.",color:WHITE},
 {t:"Basis of the modelling paper.",color:WHITE}],{x:8.7,y:2.7,w:3.8,h:3.4,fs:15});

// ===== 6 APPROACH =====
s=p.addSlide(); header(s,"Approach","Solution approach: a three-component hybrid method");
const layers=[["Ant colony (ACO)","Several candidate solutions (“ants”) share a memory (“pheromone”) that guides the search broadly.",TEAL],
 ["Neighbourhood search (ALNS)","Repeatedly removes and reinserts parts of a solution to improve it.",NAVY],
 ["Loading check (EP-FFD)","A fast rule that places boxes at free corner points to verify loading feasibility (about 1 ms).",TEAL]];
layers.forEach((l,i)=>{const x=0.8+i*4.05;card(s,x,2.0,3.7,3.3,LIGHT);
  s.addShape(p.shapes.RECTANGLE,{x:x,y:2.0,w:3.7,h:0.7,fill:{color:l[2]}});
  s.addText(l[0],{x:x+0.15,y:2.0,w:3.4,h:0.7,align:"center",valign:"middle",fontFace:HF,fontSize:17,bold:true,color:WHITE,margin:0});
  s.addText(l[1],{x:x+0.25,y:2.9,w:3.2,h:2.3,fontFace:BF,fontSize:15,color:INK,valign:"top",margin:0});});
s.addText("About 5,500 lines of C++17 with no third-party dependencies; all planned phases complete (~300 tests pass).",
 {x:0.8,y:5.65,w:11.7,h:0.6,align:"center",fontFace:BF,fontSize:16,italic:true,bold:true,color:NAVY,margin:0});

// ===== 7 INITIAL SOLUTION =====
s=p.addSlide(); header(s,"Algorithm","Building the initial solution (savings heuristic)");
bullets(s,[
 {t:"Each ant builds a starting solution with the Clarke-Wright savings method:",bold:true,color:NAVY},
 {t:"create an empty route per vehicle and assign nodes,",lvl:1,fs:15},
 {t:"merge feasible routes to use fewer vehicles and lower cost.",lvl:1,fs:15},
 {t:"The ACO-ALNS loop then improves this starting solution.",},
 {t:"Randomised tie-breaking gives each ant a different start (diversity across the swarm).",},
 {t:"On a few very tightly constrained instances the first stage may fail to place every node - a known robustness point, now handled gracefully (see later).",color:INK},
],{w:11.6,y:1.85,fs:16});

// ===== 8 FLOW =====
s=p.addSlide(); header(s,"Algorithm","Outline of one search iteration");
const steps=["Build an initial solution (savings heuristic)","Remove part of the solution (“destroy”)","Reinsert the removed nodes (“repair”)",
 "Feasibility repair R1 / R2  (if a node remains unplaced)","Acceptance test  (threshold rule)","Local search  (including LS1 and LS2)","Update the pheromone memory"];
steps.forEach((t,i)=>{const y=1.85+i*0.75; chip(s,0.8,y,String(i+1),i===3?TEAL:NAVY);
  card(s,1.5,y,8.1,0.6,i===3?PANEL:LIGHT);
  s.addText(t,{x:1.75,y:y,w:7.8,h:0.6,valign:"middle",fontFace:BF,fontSize:15,bold:i===3,color:INK,margin:0});});
card(s,9.95,1.85,2.85,4.9,NAVY);
s.addText("Remark",{x:9.95,y:2.0,w:2.85,h:0.4,align:"center",fontFace:HF,fontSize:16,bold:true,color:ICE,margin:0});
s.addText("The repair step never accepts a route whose boxes do not fit. Infeasibility therefore appears as an unplaced node, which is exactly where methods R1 and R2 act.",
 {x:10.2,y:2.55,w:2.4,h:4.0,fontFace:BF,fontSize:14,color:WHITE,valign:"top",margin:0});

// ===== 9 PROGRESS =====
s=p.addSlide(); header(s,"This reporting period","Progress in this period");
const news=[["Four proposal methods","R1 / R2 (feasibility repair) and LS1 / LS2 (local improvement) implemented, integrated, and tested.",GREEN],
 ["Infeasibility handling corrected","Tightly constrained instances that previously stopped the program now return a clear infeasible result.",GREEN],
 ["Penalty acceptance designed","A controllable scheme for temporarily accepting infeasible solutions was specified.",TEAL],
 ["Swarm contribution assessed","The effect of the ant colony component was measured and new figures prepared.",TEAL]];
news.forEach((n,i)=>{const col=i%2,row=Math.floor(i/2);const x=0.8+col*6.2,y=1.9+row*2.25;
  card(s,x,y,5.7,2.0,LIGHT); s.addShape(p.shapes.RECTANGLE,{x:x,y:y,w:0.12,h:2.0,fill:{color:n[2]}});
  s.addText(n[0],{x:x+0.35,y:y+0.2,w:5.1,h:0.5,fontFace:HF,fontSize:18,bold:true,color:NAVY,margin:0});
  s.addText(n[1],{x:x+0.35,y:y+0.8,w:5.1,h:1.1,fontFace:BF,fontSize:14.5,color:INK,valign:"top",margin:0});});

// ===== 10 FOUR METHODS =====
s=p.addSlide(); header(s,"Proposal methods","The four routing-and-loading methods");
const m=[["R1 - Vehicle upgrade","Repair","Rebuild an infeasible route on the cheapest larger unused vehicle.",TEAL],
 ["R2 - Eject / re-insert","Repair","Open an unused vehicle, or eject the largest box, to place the missing node.",TEAL],
 ["LS1 - Vehicle downgrade","Improvement","Use a smaller unused vehicle that still fits, to reduce fixed cost.",NAVY],
 ["LS2 - Route merge","Improvement","Merge two same-stage routes when feasible and strictly cheaper.",NAVY]];
m.forEach((c,i)=>{const col=i%2,row=Math.floor(i/2);const x=0.8+col*6.2,y=1.8+row*1.9;
  card(s,x,y,5.7,1.65,LIGHT);
  s.addText(c[1].toUpperCase(),{x:x+0.3,y:y+0.16,w:5,h:0.3,fontFace:BF,fontSize:11,bold:true,color:c[3],charSpacing:1,margin:0});
  s.addText(c[0],{x:x+0.3,y:y+0.46,w:5.1,h:0.5,fontFace:HF,fontSize:18,bold:true,color:NAVY,margin:0});
  s.addText(c[2],{x:x+0.3,y:y+0.96,w:5.1,h:0.6,fontFace:BF,fontSize:13.5,color:INK,valign:"top",margin:0});});
s.addText("Each method validates only the routes it changes and rolls back if the result is worse or infeasible.  Result: p01 240.3 -> 236.3, paper32 1360 -> 1321, all feasible.",
 {x:0.8,y:5.65,w:11.7,h:0.7,align:"center",fontFace:BF,fontSize:14.5,bold:true,italic:true,color:GREEN,margin:0});

// ===== 11 OPERATORS =====
s=p.addSlide(); header(s,"Neighbourhood search","Removal and insertion operators");
card(s,0.8,1.9,5.7,4.4,LIGHT);
s.addText("Removal operators (5)",{x:1.1,y:2.1,w:5,h:0.4,fontFace:HF,fontSize:18,bold:true,color:NAVY,margin:0});
bullets(s,["random - diversification","worst - removes highest-cost nodes","related (Shaw) - removes similar nodes","route destruction - can drop a vehicle","sequential - a block within a route (added here)"],{x:1.2,y:2.65,w:5.1,h:3.4,fs:14.5});
card(s,6.8,1.9,5.7,4.4,LIGHT);
s.addText("Insertion operators (3)",{x:7.1,y:2.1,w:5,h:0.4,fontFace:HF,fontSize:18,bold:true,color:TEAL,margin:0});
bullets(s,["random insertion - diversification","greedy insertion - cost + pheromone score","regret-k insertion - look-ahead (k = 3)"],{x:7.2,y:2.65,w:5.0,h:1.7,fs:14.5});
s.addText("The four removal operators and three insertion operators follow the proposal (Ropke & Pisinger 2006; Shaw 1998; Ji et al. 2023); the sequential removal is added here. Around four nodes are removed each time, keeping repair fast and the search local.",
  {x:7.2,y:4.4,w:5.0,h:1.9,fontFace:BF,fontSize:13,color:INK,valign:"top",margin:0});

// ===== 12 ACO =====
s=p.addSlide(); header(s,"Ant colony","The pheromone (memory) component");
bullets(s,[
 {t:"Pheromone is a shared memory of good past choices. Two memories are kept: over node pairs and over operators.",bold:true,color:NAVY},
 {t:"It guides which operator to apply and where to reinsert removed nodes.",},
 {t:"MAX-MIN Ant System bounds (Stützle & Hoos) keep pheromone within a fixed range, preventing premature convergence.",},
 {t:"Reward values 5 / 2 / 0 reinforce a new best, a feasible result, or other outcomes.",},
 {t:"Pheromone is applied through scoring, not as a separate operator.",},
],{w:6.9,y:1.8,fs:16});
card(s,8.0,1.95,4.7,4.4,NAVY);
s.addText("References",{x:8.0,y:2.15,w:4.7,h:0.4,align:"center",fontFace:HF,fontSize:17,bold:true,color:ICE,margin:0});
bullets(s,["Ant colony optimisation - Dorigo (1992)","MAX-MIN system - Stützle & Hoos","Neighbourhood search - Ropke & Pisinger (2006)","Related removal - Shaw (1998)","Operator set - Ji et al. (2023)"],
  {x:8.4,y:2.7,w:4.0,h:3.4,fs:14.5,color:WHITE});

// ===== 13 LOADING RULES =====
s=p.addSlide(); header(s,"Loading","Three-dimensional loading rules (EP-FFD)");
bullets(s,[
 {t:"Boxes are ordered by visit sequence, fragility, base area, and volume, then placed at free corner points.",bold:true,color:NAVY},
 {t:"Each placement is checked against the loading rules:",bold:true,sa:4},
],{w:11.6,y:1.8,fs:16});
const rules=[["No overlap","boxes may not intersect"],["Full support","100% of a box's base rests on the surface below"],
 ["Fragility","no non-fragile box on top of a fragile one"],["LIFO unloading","later pickups are unloaded first"],
 ["Weight & volume","within the vehicle's limits"],["Geometry","boxes fit inside the cargo space"]];
rules.forEach((r,i)=>{const col=i%3,row=Math.floor(i/3);const x=0.8+col*3.95,y=3.0+row*1.55;
  card(s,x,y,3.7,1.35,LIGHT);
  s.addText(r[0],{x:x+0.25,y:y+0.15,w:3.3,h:0.4,fontFace:HF,fontSize:16,bold:true,color:TEAL,margin:0});
  s.addText(r[1],{x:x+0.25,y:y+0.6,w:3.25,h:0.65,fontFace:BF,fontSize:13.5,color:INK,valign:"top",margin:0});});

// ===== 14 PARAMETERS =====
s=p.addSlide(); header(s,"Design","Parameters and default values");
tbl(s,[["Parameter","Default","Meaning / reason"],
 ["number of ants","8-10","parallel exploration; more did not help here"],
 ["evaporation rate","0.10","how fast pheromone fades (literature default)"],
 ["pheromone weight","1.0","influence of pheromone in scoring"],
 ["acceptance tolerance","0.05 -> 0","worse moves early, greedy at the end"],
 ["local-search prob.","0.30","captures most of the benefit at lower cost"],
 ["reward values","5 / 2 / 0","best / feasible / other"],
 ["regret depth k","3","look-ahead in regret insertion"]],
 {x:0.9,y:1.95,w:11.5,colW:[3.0,2.0,6.5],rowH:0.5,align:"left"});
s.addText("All parameters are set at run time - experiments change them without recompiling the program.",
 {x:0.9,y:6.25,w:11.5,h:0.5,fontFace:BF,fontSize:14,italic:true,color:GRAY,margin:0});

// ===== 15 ACCEPTANCE =====
s=p.addSlide(); header(s,"Design","Acceptance rule and reward values");
card(s,0.8,1.95,6.0,2.2,PANEL);
s.addText("Acceptance rule",{x:1.1,y:2.1,w:5,h:0.4,fontFace:HF,fontSize:17,bold:true,color:NAVY,margin:0});
s.addText([{text:"A new solution is accepted if   Z' ≤ Z × (1 + θ).",options:{bold:true,breakLine:true,fontSize:17,color:TEAL}},
 {text:"The tolerance θ decreases linearly from 0.05 to 0, so the method becomes strictly greedy at the end.",options:{fontSize:14,color:INK}}],
 {x:1.1,y:2.6,w:5.5,h:1.5,fontFace:BF,valign:"top",margin:0});
card(s,0.8,4.35,6.0,2.0,PANEL);
s.addText("Reward values  5 / 2 / 0",{x:1.1,y:4.5,w:5,h:0.4,fontFace:HF,fontSize:17,bold:true,color:NAVY,margin:0});
s.addText("5 for a new best solution, 2 for a feasible improvement, 0 otherwise. (This corrects the earlier “5 / 2 / 1”.)",
 {x:1.1,y:5.0,w:5.5,h:1.2,fontFace:BF,fontSize:15,color:INK,valign:"top",margin:0});
card(s,7.1,1.95,5.4,4.4,NAVY);
s.addText("Note on the symbol θ",{x:7.35,y:2.15,w:5,h:0.5,fontFace:HF,fontSize:18,bold:true,color:ICE,margin:0});
s.addText([{text:"In the proposal, θ is a tabu length (an alternative plan).",options:{breakLine:true,fontSize:15,color:WHITE}},
 {text:"\nIn the program, θ is the acceptance tolerance.",options:{breakLine:true,fontSize:15,color:WHITE}},
 {text:"\nThe same symbol has two meanings; this presentation uses the acceptance-tolerance meaning.",options:{fontSize:15,color:ICE}}],
 {x:7.35,y:2.8,w:4.9,h:3.4,fontFace:BF,valign:"top",margin:0});

// ===== 16 INFEASIBILITY =====
s=p.addSlide(); header(s,"Infeasibility","How the method handles infeasibility");
const tree=[["Standard repair","never accepts a route whose boxes do not fit, so infeasibility appears as an unplaced node",NAVY],
 ["R1 then R2","try a larger vehicle, then move the node to another vehicle",TEAL],
 ["Still unplaced?","currently: reject the candidate and restore the previous solution",GRAY]];
tree.forEach((t,i)=>{const y=1.95+i*1.05; card(s,0.8,y,7.6,0.9,LIGHT);
  s.addShape(p.shapes.RECTANGLE,{x:0.8,y:y,w:0.12,h:0.9,fill:{color:t[2]}});
  s.addText([{text:t[0]+"  -  ",options:{bold:true,color:NAVY}},{text:t[1],options:{color:INK}}],
    {x:1.1,y:y,w:7.1,h:0.9,valign:"middle",fontFace:BF,fontSize:15,margin:0});
  if(i<2) s.addText("▼",{x:4.4,y:y+0.88,w:0.4,h:0.18,fontSize:11,color:GRAY,align:"center",margin:0});});
card(s,8.7,1.95,3.9,4.2,PANEL);
s.addText("Still open (design)",{x:8.95,y:2.15,w:3.5,h:0.4,fontFace:HF,fontSize:16,bold:true,color:NAVY,margin:0});
bullets(s,["penalty-based acceptance","rule for adding vehicles","restoring after vehicle removal","tabu search (alternative plan)"],{x:9.0,y:2.7,w:3.4,h:3.2,fs:14});

// ===== 17 GRACEFUL =====
s=p.addSlide(); header(s,"Infeasibility - new","Robust handling of infeasible instances");
bullets(s,[
 {t:"Previously, tightly constrained instances stopped the program with an error (“could not place node N”).",bold:true,color:RED},
 {t:"Correction: an unplaceable node is recorded, and the solution is marked infeasible.",bold:true,color:GREEN},
 {t:"The program no longer stops; it returns a clear infeasible result and the search can continue.",fs:15},
 {t:"Infeasibility is reported through the solution status (feasible = false; unplaced nodes > 0).",fs:15},
 {t:"Valid results are unchanged: paper32 = 1321 and p01 = 236.30.",bold:true,color:NAVY},
],{w:5.7,y:1.8,fs:15});
imgFit(s, ASSET+"infeasibility_tightness.png", 6.7, 1.95, 6.0, 4.6, 1.71);

// ===== 18 PENALTY =====
s=p.addSlide(); header(s,"Infeasibility - new","Penalty-based acceptance (controllable)");
card(s,0.8,1.95,6.2,1.5,PANEL);
s.addText("penalised cost = base cost + penalty(unplaced) + penalty(overload) + penalty(lateness)",
 {x:1.0,y:2.1,w:5.8,h:0.8,fontFace:HF,fontSize:15,bold:true,color:TEAL,valign:"middle",margin:0});
s.addText("Acceptance uses the penalised cost; the best feasible solution is stored separately.",
 {x:1.0,y:2.85,w:5.8,h:0.5,fontFace:BF,fontSize:13.5,color:INK,margin:0});
bullets(s,[
 {t:"Three modes (a run-time parameter):",bold:true,color:NAVY},
 {t:"Off - the current strict behaviour (exactly reproduced)",lvl:1,fs:14.5},
 {t:"Static - fixed penalty weights",lvl:1,fs:14.5},
 {t:"Adaptive - penalty weights adjust automatically",lvl:1,fs:14.5},
],{w:6.0,y:3.65,fs:15});
card(s,7.2,1.95,5.4,4.4,NAVY);
s.addText("Why this design",{x:7.45,y:2.15,w:5,h:0.4,fontFace:HF,fontSize:17,bold:true,color:ICE,margin:0});
bullets(s,[{t:"Only the acceptance step changes; R1 / R2 and restore are unchanged.",color:WHITE},
 {t:"All weights are explicit parameters (no hard-coded constants).",color:WHITE},
 {t:"Enables a direct comparison: penalty off versus on.",color:WHITE},
 {t:"The adaptive form follows established methods (Gendreau; Cordeau).",color:WHITE}],{x:7.45,y:2.7,w:4.9,h:3.4,fs:14.5});

// ===== 19 IMPLEMENTATION STATUS =====
s=p.addSlide(); header(s,"Status","Implementation status");
const st=[["~5,500","lines of C++17, no third-party libraries",TEAL],
 ["~300","unit / integration tests pass",NAVY],
 ["100%","of planned phases complete",GREEN]];
st.forEach((c,i)=>{const x=0.8+i*4.05; card(s,x,2.0,3.7,2.6,LIGHT);
  s.addText(c[0],{x:x,y:2.25,w:3.7,h:1.0,align:"center",fontFace:HF,fontSize:40,bold:true,color:NAVY,margin:0});
  s.addText(c[1],{x:x+0.25,y:3.35,w:3.2,h:1.0,align:"center",fontFace:BF,fontSize:14,color:GRAY,valign:"top",margin:0});
  s.addShape(p.shapes.RECTANGLE,{x:x,y:2.0,w:3.7,h:0.1,fill:{color:c[2]}});});
s.addText("The hybrid metaheuristic now runs end-to-end; every planned component (operators, the four proposal methods, ACO and loading layers) is implemented and validated against the exact model.",
 {x:0.8,y:5.1,w:11.7,h:1.0,align:"center",fontFace:BF,fontSize:15,italic:true,color:INK,margin:0});

// ===== 20 RESULTS (callouts) =====
s=p.addSlide(); header(s,"Results","Validation against the exact optimum");
const stat=[["paper32","1321","optimum 1293  ·  gap 2.17%",TEAL],
 ["p01","236.30","from 240.31  ·  10 of 10 feasible",NAVY],
 ["feasibility","100%","every run, every random seed",GREEN]];
stat.forEach((c,i)=>{const x=0.8+i*4.05; card(s,x,2.1,3.7,3.2,LIGHT);
  s.addText(c[0].toUpperCase(),{x:x,y:2.3,w:3.7,h:0.4,align:"center",fontFace:BF,fontSize:14,bold:true,color:c[3],charSpacing:1,margin:0});
  s.addText(c[1],{x:x,y:2.8,w:3.7,h:1.1,align:"center",fontFace:HF,fontSize:44,bold:true,color:NAVY,margin:0});
  s.addText(c[2],{x:x+0.2,y:4.05,w:3.3,h:1.0,align:"center",fontFace:BF,fontSize:14,color:GRAY,valign:"top",margin:0});});
s.addText("With the optional backtracking loading, the gap to the exact optimum closes to 0% (1293) on the reference instance.",
 {x:0.8,y:5.6,w:11.7,h:0.7,align:"center",fontFace:BF,fontSize:15,italic:true,bold:true,color:GREEN,margin:0});

// ===== 21 MULTI-RUN TABLE =====
s=p.addSlide(); header(s,"Results","Solution quality over multiple runs");
tbl(s,[["Instance","Nodes","Runs","Initial Z","Best Z","Mean Z","Std","Feasible"],
 ["paper32","13","10","1360","1321","1321","0","10 / 10"],
 ["p01","8","10","240.31","236.30","236.30","0","10 / 10"],
 ["g2 (medium)","20","10","-","414.52","415.01","0.50","10 / 10"],
 ["example","34","multi","782.72","612.63","615.66","3.02","all"]],
 {x:0.8,y:2.0,w:11.7,colW:[2.4,1.2,1.2,1.7,1.6,1.6,1.0,1.0],rowH:0.55});
bullets(s,[
 {t:"On the small validation instances the method is effectively deterministic (std 0) - stable and reproducible, not lucky.",fs:15},
 {t:"On medium example instances the runs improve the starting solution by 5-25% (e.g. 782.72 -> 612.63).",fs:15,bold:true,color:NAVY},
],{x:0.8,y:4.7,w:11.7,fs:15});

// ===== 22 SOLUTION TIME =====
s=p.addSlide(); header(s,"Results","Solution time and scaling");
const sp=[["~0.2 s","heuristic best on paper32",TEAL],["~110 min","CPLEX exact on the same instance",NAVY],["~4 orders","of magnitude faster",GREEN]];
sp.forEach((c,i)=>{const x=0.8+i*4.05; card(s,x,2.0,3.7,2.4,LIGHT);
  s.addText(c[0],{x:x,y:2.2,w:3.7,h:1.0,align:"center",fontFace:HF,fontSize:34,bold:true,color:NAVY,margin:0});
  s.addText(c[1],{x:x+0.25,y:3.25,w:3.2,h:1.0,align:"center",fontFace:BF,fontSize:14,color:GRAY,valign:"top",margin:0});
  s.addShape(p.shapes.RECTANGLE,{x:x,y:2.0,w:3.7,h:0.1,fill:{color:c[2]}});});
bullets(s,[
 {t:"Quality gap at that speed is 2.17%, closing to 0% with backtracking loading.",fs:15},
 {t:"Time grows with size, driven mainly by the 3-D packing: a fraction of a second up to ~40 nodes, about 31 seconds at 120 nodes.",fs:15,bold:true,color:NAVY},
],{x:0.8,y:4.7,w:11.7,fs:15});

// ===== 23 GAP =====
s=p.addSlide(); header(s,"Results","The optimality gap comes from the loading heuristic, not the model");
bullets(s,[
 {t:"Our model agrees with the reference mathematical model: all 35 constraint checks pass on the published optimal solution.",bold:true},
 {t:"The 2.17% gap comes from the greedy loading rule, which places boxes one at a time and does not revise earlier placements.",bold:true},
 {t:"With a limited backtracking search in the loading step, all 7 routes load and the cost falls to exactly 1293.",bold:true,color:GREEN},
 {t:"Over 52 small instances, backtracking loading solved 25/52 vs 10/52 for greedy, and was never worse.",fs:15},
 {t:"Backtracking is applied selectively (only small routes where greedy fails) to keep the method fast.",fs:15},
],{w:11.6,y:1.85,fs:15.5});
card(s,0.8,5.5,11.7,1.1,PANEL);
s.addText([{text:"Interpretation:  ",options:{bold:true,color:NAVY}},
 {text:"the gap is a known property of greedy corner-point packing, not a modelling error; the optimum is reachable.",options:{color:INK}}],
 {x:1.1,y:5.6,w:11.1,h:0.9,valign:"middle",fontFace:BF,fontSize:15,margin:0});

// ===== 24 EXACT OPTIMA =====
s=p.addSlide(); header(s,"Exact model","Optimal reference solutions (newly generated)");
tbl(s,[["Instance","Pickup nodes","Delivery nodes","Optimal cost","Pickup vehicles","Delivery vehicles"],
 ["1","4","4","687","3","1"],
 ["2","5","4","716","3","1"],
 ["3","5","5","1016","4","2"]],
 {x:0.9,y:2.0,w:11.5,colW:[1.7,2.2,2.2,2.0,1.7,1.7],rowH:0.55});
bullets(s,[
 {t:"As size grows the optimal cost rises (687, 716, 1016) and more vehicles are used.",fs:15},
 {t:"The cross-dock structure is clear: several pickup vehicles gather orders, fewer delivery vehicles redistribute them.",fs:15},
 {t:"Every solution respects all 3-D loading rules; these optima are ground truth for checking the heuristic.",fs:15,bold:true,color:NAVY},
],{x:0.9,y:4.4,w:11.5,fs:15});

// ===== 25 CONVERGENCE =====
s=p.addSlide(); header(s,"Analysis","Convergence behaviour");
imgFit(s, ASSET+"g3_n40_long_clear.png", 0.7, 1.9, 7.0, 4.7, 1.73);
bullets(s,[
 {t:"On small instances the best solution is found within one or two iterations (consistent).",fs:15},
 {t:"A longer run on a 40-node instance shows a gradual decrease:",bold:true,color:NAVY},
 {t:"782.6 -> 756.1 over 8 iterations.",lvl:1,fs:15,color:TEAL,bold:true},
 {t:"Note: on larger instances a single local-search pass dominates one iteration, so the time limit is only approximate.",fs:14},
],{x:8.0,y:2.0,w:4.7,fs:15});

// ===== 26 SENSITIVITY =====
s=p.addSlide(); header(s,"Analysis","Parameter sensitivity: local search is the main factor");
imgFit(s, ASSET+"plot_lsprob_g2_vs_g3.png", 7.4, 1.95, 5.3, 4.5, 1.59);
bullets(s,[
 {t:"Local search is the main driver of solution quality:",bold:true,color:NAVY},
 {t:"on g3, 0% improvement without it, 1.8% with it",lvl:1,fs:15,color:TEAL,bold:true},
 {t:"it also reduces the variation between runs",lvl:1,fs:15},
 {t:"The other parameters (number of ants, evaporation, pheromone weight, tolerance) have little effect here, because local search already reaches the best value on these instances.",fs:15},
 {t:"At least 10 runs per setting; over 200 runs, all feasible.",fs:14,color:GRAY},
],{x:0.7,y:1.95,w:6.5,fs:15});

// ===== 27 SWARM =====
s=p.addSlide(); header(s,"Analysis","Contribution of the ant colony component");
imgFit(s, ASSET+"swarm_ablation.png", 0.7, 1.95, 7.3, 3.7, 2.29);
bullets(s,[
 {t:"Under equal computational effort, and with local search disabled, the swarm did not improve solution quality on these instances.",bold:true,color:RED},
 {t:"The swarm still contributes:",bold:true,color:NAVY},
 {t:"consistency with the proposal's design",lvl:1,fs:14},
 {t:"diverse starting solutions (robustness)",lvl:1,fs:14},
 {t:"expected benefit on harder instances (future work)",lvl:1,fs:14},
],{x:8.1,y:2.0,w:4.6,fs:15});
s.addText("The result is reported as observed, and the role of the swarm is discussed accordingly.",
 {x:0.7,y:5.95,w:7.3,h:0.6,fontFace:BF,fontSize:13.5,italic:true,color:GRAY,align:"center",margin:0});

// ===== 28 INSTANCE GENERATION =====
s=p.addSlide(); header(s,"Instances","Instance generation and feasibility screening");
bullets(s,[
 {t:"Two supporting tools were written: an instance generator and a format converter.",bold:true,color:NAVY},
 {t:"Shortcut: a new instance is first checked by the fast heuristic for any feasible solution; only those that pass are sent to the slow exact model.",},
 {t:"This avoids long exact-solver runs on infeasible instances and supports the sensitivity analysis.",},
 {t:"Time-window width is the main factor for feasibility: wide windows feasible at all sizes; very tight windows or dense loads tend to fail.",bold:true,color:INK},
],{w:7.4,y:1.85,fs:15.5});
card(s,8.6,1.95,4.0,3.0,NAVY);
s.addText("Feasible instance set",{x:8.6,y:2.2,w:4.0,h:0.4,align:"center",fontFace:HF,fontSize:16,bold:true,color:ICE,margin:0});
s.addText("61",{x:8.6,y:2.7,w:4.0,h:0.8,align:"center",fontFace:HF,fontSize:34,bold:true,color:WHITE,margin:0});
s.addText("generated and screened",{x:8.6,y:3.5,w:4.0,h:0.3,align:"center",fontFace:BF,fontSize:12,color:ICE,margin:0});
s.addText("26",{x:8.6,y:3.85,w:4.0,h:0.8,align:"center",fontFace:HF,fontSize:34,bold:true,color:WHITE,margin:0});
s.addText("curated feasible (1+1 up to 6+6 nodes)",{x:8.7,y:4.65,w:3.8,h:0.4,align:"center",fontFace:BF,fontSize:12,color:ICE,margin:0});

// ===== 29 SENSITIVITY DESIGN =====
s=p.addSlide(); header(s,"Sensitivity","Sensitivity-analysis design (exact model)");
const grp=[["Loading","fragility ratio, box rotation, LIFO rule, box sizes",TEAL],
 ["Cross-docking","handling time, pickup-to-delivery order density",NAVY],
 ["Routing","time-window width, capacity, fleet size, costs",TEAL]];
grp.forEach((g,i)=>{const x=0.8+i*4.05; card(s,x,1.95,3.7,2.6,LIGHT);
  s.addShape(p.shapes.RECTANGLE,{x:x,y:1.95,w:3.7,h:0.6,fill:{color:g[2]}});
  s.addText(g[0],{x:x,y:1.95,w:3.7,h:0.6,align:"center",valign:"middle",fontFace:HF,fontSize:17,bold:true,color:WHITE,margin:0});
  s.addText(g[1],{x:x+0.25,y:2.7,w:3.2,h:1.7,fontFace:BF,fontSize:14,color:INK,valign:"top",margin:0});});
bullets(s,[
 {t:"Each parameter is varied around a baseline, one at a time, and ranked by its effect on total cost.",bold:true},
 {t:"Design, test instances, and tools are in place; the full runs need the CPLEX / CP Optimizer license and are in progress.",fs:15},
],{x:0.8,y:4.9,w:11.7,fs:15.5});

// ===== 30 FINDINGS =====
s=p.addSlide(); header(s,"Discussion","Findings and limitations");
const find=[["Instances are easy for local search","Small and medium instances converge to the same result, so swarm and pheromone effects are not visible.",GOLD],
 ["The time limit is approximate","Checked only between iterations; one local-search pass may exceed it (an 80-node case took 17.7 s for a 2 s limit).",GOLD],
 ["Greedy loading limit","Z = 1321 is the greedy limit; the optimum requires backtracking loading.",GOLD],
 ["Infeasibility now handled","Infeasible construction is reported as a result, not a program error.",GREEN]];
find.forEach((n,i)=>{const col=i%2,row=Math.floor(i/2);const x=0.8+col*6.2,y=1.9+row*2.25;
  card(s,x,y,5.7,2.0,LIGHT); s.addShape(p.shapes.RECTANGLE,{x:x,y:y,w:0.12,h:2.0,fill:{color:n[2]}});
  s.addText(n[0],{x:x+0.35,y:y+0.2,w:5.1,h:0.5,fontFace:HF,fontSize:17,bold:true,color:NAVY,margin:0});
  s.addText(n[1],{x:x+0.35,y:y+0.8,w:5.1,h:1.1,fontFace:BF,fontSize:14,color:INK,valign:"top",margin:0});});

// ===== 31 TIMELINE =====
s=p.addSlide(); header(s,"Schedule","Compliance with the proposal: 30 of 36 months");
imgFit(s, FIGR+"timeline.png", 0.7, 1.85, 11.9, 2.7, 2.88);
bullets(s,[
 {t:"The algorithm is on schedule: fully implemented, including all operators and the four proposal methods, and validated against the exact model.",fs:15},
 {t:"Behind schedule: the comparison with other algorithms, delayed by earlier difficulties with the exact model.",fs:15,bold:true,color:NAVY},
 {t:"Plan: close this gap and return to the planned timeline within the remaining six months.",fs:15},
],{x:0.8,y:4.8,w:11.7,fs:15});

// ===== 32 OUTCOMES =====
s=p.addSlide(); header(s,"Outcomes","Outcomes and publications");
card(s,0.8,1.95,11.7,1.8,LIGHT); s.addShape(p.shapes.RECTANGLE,{x:0.8,y:1.95,w:0.12,h:1.8,fill:{color:GREEN}});
s.addText("Paper 1 - modelling",{x:1.1,y:2.15,w:11,h:0.4,fontFace:HF,fontSize:17,bold:true,color:NAVY,margin:0});
s.addText("“Defining and Modeling the 3L-MVRPCD Problem” - prepared; under revision with the advisor; submitted separately as a PDF. Strengthened this period with several exact optimal solutions and a sensitivity analysis.",
 {x:1.1,y:2.6,w:11.2,h:1.1,fontFace:BF,fontSize:14.5,color:INK,valign:"top",margin:0});
card(s,0.8,3.95,11.7,1.8,LIGHT); s.addShape(p.shapes.RECTANGLE,{x:0.8,y:3.95,w:0.12,h:1.8,fill:{color:TEAL}});
s.addText("Paper 2 - algorithm (in preparation)",{x:1.1,y:4.15,w:11,h:0.4,fontFace:HF,fontSize:17,bold:true,color:NAVY,margin:0});
s.addText("The algorithm-side results from this period - the completed hybrid metaheuristic, the parameter study, the loading-level reproduction of the exact optimum, and the convergence results - are being assembled into a second paper.",
 {x:1.1,y:4.6,w:11.2,h:1.1,fontFace:BF,fontSize:14.5,color:INK,valign:"top",margin:0});

// ===== 33 FUTURE WORK =====
s=p.addSlide(); header(s,"Plan","Future work");
bullets(s,[
 {t:"Compare against other methods in the literature (AMP, ALNS/TS, AMP-BFS, ALNS/TS-BFS, ALNS-LSP), on 3L-MVRPCD and related problems.",bold:true},
 {t:"Tune parameters on larger and harder instances, where the pheromone parameters should matter more.",bold:true},
 {t:"Make backtracking loading the standard behaviour, so the full algorithm reaches the optimum directly.",},
 {t:"Speed up the local search and 3-D packing so larger instances converge within the time budget.",},
 {t:"Complete the sensitivity-analysis runs on a licensed machine.",},
 {t:"Finish the algorithm paper, complementing the modelling paper.",},
],{w:11.6,y:1.9,fs:16});

// ===== 34 SUMMARY =====
s=p.addSlide(); s.background={color:NAVY};
s.addShape(p.shapes.RECTANGLE,{x:0,y:0,w:W,h:0.18,fill:{color:TEAL}});
s.addText("Summary",{x:0.9,y:0.8,w:11,h:0.8,fontFace:HF,fontSize:32,bold:true,color:WHITE,margin:0});
bullets(s,[
 {t:"The hybrid metaheuristic is complete: all operators and the four proposal methods (R1, R2, LS1, LS2) implemented and tested.",color:WHITE},
 {t:"Validated against the exact model; the optimum (1293) is reachable with backtracking loading, while 1321 is the greedy limit.",color:WHITE},
 {t:"Very fast: about 0.2 s versus ~110 min for the exact solver on the reference instance.",color:WHITE},
 {t:"Infeasibility handling made robust; a controllable penalty-based acceptance was designed.",color:WHITE},
 {t:"Local search is the main quality factor; the swarm provides robustness and follows the proposal.",color:WHITE},
 {t:"At 30 of 36 months: algorithm on schedule; comparison work to be completed next.",color:WHITE},
],{x:0.9,y:1.8,w:11.5,fs:16});
s.addShape(p.shapes.LINE,{x:0.95,y:6.45,w:3.0,h:0,line:{color:TEAL,width:2}});
s.addText("Thank you for your attention.",{x:0.9,y:6.62,w:11,h:0.5,fontFace:HF,fontSize:17,italic:true,color:ICE,margin:0});

p.writeFile({fileName:"/tmp/deck/Thesis_Monitoring_2026-06.pptx"}).then(f=>console.log("WROTE",f));
