#!/usr/bin/env python3
"""M2.5.4 Stage D2: high-box-workload vs below-threshold stratification of the interactive recordings.
Usage: python3 Tools/d2_profile_strata.py <directory containing the recording *.jsonl files>
Read-only: opens the recordings for reading, prints to stdout, writes nothing. Dependencies: Python 3, numpy.
Primary classifier (timing-based workload classification): box_contact.physical_us > THRESH_US (default 1000 us) = "high-box-workload"; otherwise "below-threshold" (the report's convenient term "riding" is only a label for this group).
It uses the measured box-contact processing time only. It does not directly measure active collision-box corners and does not establish that the motorcycle is physically fallen or riding; those readings are inferences.
Independent physical-state cross-check (section 3, not timing based): |roll_angle| > 0.8 rad or chassis y < 0.40 m.
"""
import json,glob,sys,functools
import numpy as np
BUDGET=8333.0;THRESH_US=1000.0
runs={}
for f in sorted(glob.glob(sys.argv[1]+"/*.jsonl")):
    S=[r for r in map(json.loads,open(f)) if r["type"]=="step"];runs[f.split("_")[-1][:-6]]=S
ALL=[s for S in runs.values() for s in S]
g=lambda s,*k:functools.reduce(lambda a,b:a[b],k,s)
def arr(S,*k):return np.array([g(s,*k) for s in S],float)
def q(a):return " ".join("%s=%.0f"%(n,np.percentile(a,p)) for n,p in(("med",50),("p95",95),("p99",99)))
def split(S,th=THRESH_US):return arr(S,"profile","classes","box_contact","physical_us")>th
print("== 1. BIMODALITY of box_contact.physical_us (ALL steps)")
bp=arr(ALL,"profile","classes","box_contact","physical_us")
print("percentiles 50/75/90/95/99/100:",np.percentile(bp,[50,75,90,95,99,100]).round(0))
for lo,hi in((0,300),(300,500),(500,1000),(1000,1500),(1500,2000),(2000,6000)):print("  steps with %4d <= x < %4d us: %5d"%(lo,hi,((bp>=lo)&(bp<hi)).sum()))
print("\n== 2. THRESHOLD SENSITIVITY (high-box-workload = box physical > threshold)")
tot=arr(ALL,"profile","total_us");over=tot>BUDGET
print("thr_us high_box_workload_n high_box_workload_% | below-threshold med p95 p99 over% | high-box-workload med p95 p99 over% | over-budget steps that are high-box-workload %")
for th in(200,300,500,1000,1500,2000,3000):
    m=bp>th
    print("%6d %8d %7.1f | %s %.1f | %s %.1f | %.1f"%(th,m.sum(),100*m.mean(),q(tot[~m]),100*(tot[~m]>BUDGET).mean(),q(tot[m]),100*(tot[m]>BUDGET).mean(),100*m[over].mean()))
print("\n== 3. INDEPENDENT CLASSIFIER (not timing based)")
roll=np.abs(arr(ALL,"roll_angle"));y=np.array([s["chassis"]["position"][1] for s in ALL]);prim=bp>THRESH_US
for name,m in(("|roll|>0.8",roll>0.8),("chassis_y<0.40",y<0.40),("either",(roll>0.8)|(y<0.40))):
    print("%-15s n=%d agree_with_primary=%.2f%% (primary-only %d, other-only %d)"%(name,m.sum(),100*(m==prim).mean(),(prim&~m).sum(),(m&~prim).sum()))
print("below-threshold |roll| median %.3f max %.3f ; high-box-workload |roll| median %.3f min %.3f"%(np.median(roll[~prim]),roll[~prim].max(),np.median(roll[prim]),roll[prim].min()))
print("\n== 4. PER-RUN (primary classifier): totals in us")
print("run      n  high_box_workload_n high_box_workload_% first_high_box_workload_step episodes | below-threshold: med p95 p99 over% | high-box-workload: med p95 p99 | over-budget share high-box-workload%")
for k,S in runs.items():
    m=split(S);t=arr(S,"profile","total_us");idx=np.where(m)[0];ep=int((np.diff(idx)>1).sum()+1) if len(idx) else 0
    print("%s %5d %6d %7.1f %10d %8d | %s %.1f | %s | %.1f"%(k,len(S),m.sum(),100*m.mean(),idx[0] if len(idx) else -1,ep,q(t[~m]),100*(t[~m]>BUDGET).mean(),q(t[m]),100*m[t>BUDGET].mean()))
print("\n== 5. PHASES, BELOW-THRESHOLD vs HIGH-BOX-WORKLOAD vs ALL (us per step: med/p95)")
m=prim
def row(name,*k):
    a=arr(ALL,*k);print("%-26s below-threshold %7.0f/%7.0f  high-box-workload %7.0f/%7.0f  all %7.0f/%7.0f"%(name,np.median(a[~m]),np.percentile(a[~m],95),np.median(a[m]),np.percentile(a[m],95),np.median(a),np.percentile(a,95)))
row("total","profile","total_us")
for p in("forces","integrate_velocities","solver_prepare","solver_physical","solver_split","post_solve"):row(p,"profile","phases_us",p)
print("\n== 6. CONSTRAINT CLASSES, BELOW-THRESHOLD vs HIGH-BOX-WORKLOAD (prepare / physical / split, med and p95)")
for c in("hinge","prismatic","tire_patch_front","tire_patch_rear","box_contact"):
    for st in("prepare","physical","split"):row(c+"."+st,"profile","classes",c,st+"_us")
print("\n== 7. TIRE SUB-PHASES, BELOW-THRESHOLD vs HIGH-BOX-WORKLOAD")
for w in("front","rear"):
    for t in("active_rows","sampling_us","row_build_us","row_prepare_us","tire_prepare_us","normal_rows_us","aggregate_us","tangential_us"):row(w+"."+t,"profile","tire",w,t)
fr=arr(ALL,"profile","tire","front","active_rows")
print("\nfront active_rows==0 (front wheel unloaded): below-threshold %.1f%% of below-threshold steps, high-box-workload %.1f%% of high-box-workload steps"%(100*(fr[~m]==0).mean(),100*(fr[m]==0).mean()))
print("\n== 8. COST PER ROW-VISIT (below-threshold, us per row per iteration, median)")
for c in("hinge","prismatic","tire_patch_front","tire_patch_rear"):
    r=arr(ALL,"profile","classes",c,"rows");p=arr(ALL,"profile","classes",c,"physical_us");sp=arr(ALL,"profile","classes",c,"split_us");k=(~m)&(r>0)
    print("%-18s physical %.3f  split %.3f"%(c,np.median(p[k]/(20*r[k])),np.median(sp[k]/(20*r[k]))))
for w in("front","rear"):
    X=arr(ALL,"profile","tire",w,"active_rows")[~m];Y=arr(ALL,"profile","tire",w,"normal_rows_us")[~m];kk,b=np.polyfit(X,Y,1)
    ag=arr(ALL,"profile","tire",w,"aggregate_us")[~m];ph=arr(ALL,"profile","classes","tire_patch_"+w,"physical_us")[~m]
    print("%s normal_rows_us ~ %.1f*rows + %.1f  (%.3f us/row/iter); aggregate share of tire physical (below-threshold median ratio) %.3f"%(w,kk,b,kk/20,np.median(ag[ph>0]/ph[ph>0])))
print("\n== 9. STEERING MOTOR / HINGE (ALL)")
me=np.array([g(s,"steering","motor","enabled") for s in ALL]);hp=arr(ALL,"profile","classes","hinge","physical_us")
print("motor enabled %.1f%% of steps; hinge physical median motor-on %.0f vs motor-off %.0f us"%(100*me.mean(),np.median(hp[me]),np.median(hp[~me])))
