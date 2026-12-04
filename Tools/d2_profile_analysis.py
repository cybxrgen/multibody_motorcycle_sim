#!/usr/bin/env python3
"""M2.5.4 Stage D2: recompute timing distributions from raw JSONL step records (combined workload).
Usage: python3 Tools/d2_profile_analysis.py <directory containing the recording *.jsonl files>
Read-only: opens the recordings for reading, prints to stdout, writes nothing. Dependencies: Python 3, numpy.
"""
import json,glob,sys,os
import numpy as np
def P(a,q):return float(np.percentile(a,q))
def stat(a):
    a=np.asarray(a,float);return f"n={len(a)} med={P(a,50):.1f} p95={P(a,95):.1f} p99={P(a,99):.1f} max={a.max():.1f}"
def rk(x):
    """Average ranks (1-based); tied values share the mean of the positions they occupy (Spearman with ties)."""
    x=np.asarray(x,float).ravel();n=len(x)
    if n==0:return np.zeros(0)
    order=np.argsort(x,kind="mergesort");xs=x[order]
    _,first,counts=np.unique(xs,return_index=True,return_counts=True)
    r=np.empty(n);r[order]=np.repeat(first+(counts+1)/2.0,counts);return r
def sp(x,y):
    x=np.asarray(x,float);y=np.asarray(y,float)
    return float("nan") if x.std()==0 or y.std()==0 else float(np.corrcoef(rk(x),rk(y))[0,1])
def main():
    d=sys.argv[1];files=sorted(glob.glob(os.path.join(d,"*.jsonl")))
    runs={}
    for f in files:
        S=[];F=[];meta=None;end=None
        for l in open(f):
            r=json.loads(l);t=r["type"]
            if t=="session":meta=r
            elif t=="step":S.append(r)
            elif t=="frame":F.append(r)
            elif t=="end":end=r
        runs[meta["session_id"]]=dict(meta=meta,S=S,F=F,end=end)
    print("== METADATA / COMPLETENESS")
    for k,v in runs.items():
        m=v["meta"];S=v["S"]
        print(k,"schema",m["schema_version"],"commit",m["git_commit"][:12],m["git_commit_source"],"debug",m["system"]["debug_build"],
         "steps",len(S),"completed",sum(s["completed"] for s in S),"fault",sum(s["fault"] is not None for s in S),
         "mode",sorted({s["steering"]["mode"] for s in S}),"drops",v["end"]["records_dropped"],"wfail",v["end"]["write_failures"],
         "steps==end",len(S)==v["end"]["steps"],"contig",[s["step"] for s in S]==list(range(len(S))),
         "in_frame_all",all(s["in_frame"] for s in S),"profiled",sum("profile" in s and s["profile"] is not None for s in S))
        print("  overhead_ms",v["end"]["recorder_overhead_ms"],"sim",m["simulation"]["solver_iterations"],m["simulation"]["physics_rate_hz"])
    def col(S,path):
        out=[]
        for s in S:
            x=s
            for p in path.split("."):x=x[p]
            out.append(x)
        return np.array(out,float)
    paths={"total_us":"profile.total_us","core_us":"profile.core_us","unclassified":"profile.unclassified_us","duration_ms*1000":"duration_ms"}
    ph=list(runs[next(iter(runs))]["S"][0]["profile"]["phases_us"])
    cl=list(runs[next(iter(runs))]["S"][0]["profile"]["classes"])
    tf=["sampling_us","row_build_us","row_prepare_us","tire_prepare_us","normal_rows_us","aggregate_us","tangential_us"]
    def allS():return [s for v in runs.values() for s in v["S"]]
    sets=dict(runs=[(k,v["S"]) for k,v in runs.items()]+[("ALL",allS())])
    for title,items in [("TOTAL",{k:p for k,p in paths.items()}),
       ("PHASES",{p:"profile.phases_us."+p for p in ph}),
       ("CLASS (prepare/physical/split/finish)",{f"{c}.{st}":f"profile.classes.{c}.{st}_us" for c in cl for st in("prepare","physical","split","finish")}),
       ("TIRE",{f"{w}.{t}":f"profile.tire.{w}.{t}" for w in("front","rear") for t in tf})]:
        print("\n==",title,"(us; total row ms*1000 for duration)")
        for name,path in items.items():
            for rid,S in sets["runs"]:
                a=col(S,path)*(1000 if name.startswith("duration") else 1)
                print(f"{name:34s}{rid:10s}",stat(a))
    print("\n== WORKLOAD FIELDS (distinct values & counts, ALL)")
    A=allS()
    for p in ["profile.solver.constraints","profile.solver.rows","profile.solver.physical_iterations","profile.solver.split_iterations"]+[f"profile.classes.{c}.{k}" for c in cl for k in("constraints","rows")]+[f"profile.tire.{w}.active_rows" for w in("front","rear")]:
        a=col(A,p);u,c=np.unique(a,return_counts=True);print(f"{p:50s}",dict(zip(u.astype(int).tolist(),c.tolist())) if len(u)<=14 else f"min={a.min()} max={a.max()}")
    print("\n== BOX CONTACT PHYSICAL: distribution")
    bp=col(A,"profile.classes.box_contact.physical_us")
    print({q:P(bp,q) for q in(50,75,90,95,97,99,99.5,99.9,100)})
    med=P(bp,50)
    for th in(1.5,2,3,5):print(f">{th}x median:",int((bp>th*med).sum()),f"({100*(bp>th*med).mean():.2f}%)")
    bc=col(A,"profile.classes.box_contact.constraints");br=col(A,"profile.classes.box_contact.rows")
    print("spearman vs box constraints",sp(bp,bc),"rows",sp(bp,br))
    for g in sorted(set(bc)):print(" constraints",int(g),stat(bp[bc==g]))
    print("\n== SPIKE ATTRIBUTION: ratio-to-median of other metrics on box-physical>p95 steps vs rest")
    hi=bp>P(bp,95)
    for name,path in [("total","profile.total_us"),("hinge.phys","profile.classes.hinge.physical_us"),("prism.phys","profile.classes.prismatic.physical_us"),("front.phys","profile.classes.tire_patch_front.physical_us"),("rear.phys","profile.classes.tire_patch_rear.physical_us"),("box.prep","profile.classes.box_contact.prepare_us"),("box.split","profile.classes.box_contact.split_us"),("integrate","profile.phases_us.integrate_velocities"),("forces","profile.phases_us.forces")]:
        a=col(A,path);m=P(a,50);print(f"{name:12s} hi/med={np.median(a[hi])/m:.3f} lo/med={np.median(a[~hi])/m:.3f} spearman_vs_boxphys={sp(a,bp):.3f}")
    idx=np.arange(len(bp));print("spearman box phys vs global step order",sp(idx,bp))
    print("box phys by quartile of step order (within-run):")
    for k,v in runs.items():
        b=col(v["S"],"profile.classes.box_contact.physical_us");q=np.array_split(b,4);print(" ",k,[round(float(np.median(x)),1) for x in q],[round(P(x,95),1) for x in q])
    print("\n== CORRELATIONS (spearman) with total_us / box phys / solver_physical")
    tot=col(A,"profile.total_us");sphys=col(A,"profile.phases_us.solver_physical")
    sig={"throttle":"inputs.throttle","brake":"inputs.brake","steer_in":"inputs.steering","|steer_rate|":"steering_rate","|roll_rate|":"roll_rate","|roll|":"roll_angle","wheel_spin_f":"wheel_spin.front","wheel_spin_r":"wheel_spin.rear","front_active":"profile.tire.front.active_rows","rear_active":"profile.tire.rear.active_rows","sim_time":"sim_time"}
    for n,p in sig.items():
        x=col(A,p);x=np.abs(x) if n.startswith("|") else x
        print(f"{n:14s} total={sp(x,tot):+.3f} boxphys={sp(x,bp):+.3f} solverphys={sp(x,sphys):+.3f}")
    sp_lin=np.linalg.norm(np.array([s["chassis"]["linear_velocity"] for s in A],float),axis=1)
    print(f"{'|v|':14s} total={sp(sp_lin,tot):+.3f} boxphys={sp(sp_lin,bp):+.3f} solverphys={sp(sp_lin,sphys):+.3f}  (v median {np.median(sp_lin):.2f} max {sp_lin.max():.2f})")
    print("\n== TAIL: steps over budget 8333us, and what drives them")
    over=tot>8333;print("over budget:",int(over.sum()),f"({100*over.mean():.1f}%)")
    for name,path in [("solver_physical","profile.phases_us.solver_physical"),("solver_prepare","profile.phases_us.solver_prepare"),("solver_split","profile.phases_us.solver_split")]:
        a=col(A,path);print(f"{name:16s} med(over)={np.median(a[over]):.0f} med(under)={np.median(a[~over]):.0f}")
    for name,path in [("hinge.phys","profile.classes.hinge.physical_us"),("front.phys","profile.classes.tire_patch_front.physical_us"),("rear.phys","profile.classes.tire_patch_rear.physical_us"),("box.phys","profile.classes.box_contact.physical_us")]:
        a=col(A,path);print(f"{name:12s} med(over)={np.median(a[over]):.0f} med(under)={np.median(a[~over]):.0f}")
    print("\n== NESTING CHECK (tire sub-phases vs class stages, median ratio)")
    for w,c in(("front","tire_patch_front"),("rear","tire_patch_rear")):
        n=col(A,f"profile.tire.{w}.normal_rows_us");ag=col(A,f"profile.tire.{w}.aggregate_us");tg=col(A,f"profile.tire.{w}.tangential_us")
        ph_=col(A,f"profile.classes.{c}.physical_us");pr=col(A,f"profile.classes.{c}.prepare_us")
        parts=sum(col(A,f"profile.tire.{w}.{t}") for t in("sampling_us","row_build_us","row_prepare_us","tire_prepare_us"))
        print(w,"med physical",np.median(ph_),"med normal",np.median(n),"med (agg+tang) ",np.median(ag+tg),"med (normal+agg+tang)/physical",np.median((n+ag+tg)/ph_),
          "| prepare med",np.median(pr),"med sampling+rowbuild+rowprep+tireprep",np.median(parts),"ratio",np.median(parts/pr))
    print("\n== PHASE SUM CHECK: sum of phases vs core_us (max abs diff us)",float(np.abs(sum(col(A,"profile.phases_us."+p) for p in ph)-col(A,"profile.core_us")).max()))
    print("class-sum vs solver phase (median of class_sum/phase):")
    for st,phn in(("prepare","solver_prepare"),("physical","solver_physical"),("split","solver_split")):
        cs=sum(col(A,f"profile.classes.{c}.{st}_us") for c in cl);print(" ",st,float(np.median(cs/col(A,"profile.phases_us."+phn))))
    print("\n== FRAME vs STEP (ALL)")
    Fa=[f for v in runs.values() for f in v["F"]]
    fm=np.array([f["frame_ms"] for f in Fa]);fp=np.array([f["fps"] for f in Fa]);st=np.array([f["steps"] for f in Fa]);sm=np.array([f["script_ms"] for f in Fa])
    print("frames",len(Fa),"frame_ms",stat(fm),"fps med",np.median(fp),"steps/frame",dict(zip(*[x.tolist() for x in np.unique(st,return_counts=True)])),"script_ms",stat(sm))
    print("dropped_total_s per run:",{k:v["F"][-1]["dropped_total_s"] for k,v in runs.items()},"fps<50 frames:",int((fp<50).sum()),"fps<30:",int((fp<30).sum()))
    print("\n== PERCENTILE METHOD CHECK on total_us (linear vs nearest-rank) ALL")
    for q in(50,95,99):print(q,P(tot,q),float(np.percentile(tot,q,method="nearest")))

if __name__=="__main__":main()
