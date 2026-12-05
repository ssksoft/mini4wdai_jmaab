# -*- coding: utf-8 -*-
"""Speed-aware control (real_v3) against the old control (real_v2) for a slow, a middle and a fast car.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/speed_control.py        (about 4 min)

The three cars are fitted to the first two laps of the real runs at 17:26, 17:59 and 19:30 on 2026-12-04.
Printed per car: finished runs, median of the 5-lap total [s].
"""
import sys,os,random,tempfile,statistics as st
sys.dont_write_bytecode=True
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+"/3dsim/MiniAI_PySim/sil")
CARS={"slow(17:26)":((2.30,),[(1.0,.18,.06)]),
 "mid(17:59)":((2.70,),[(1.0,.06,.06),(1.1,.12,.02),(1.1,.18,.06),(1.1,.12,.06)]),
 "fast(19:30)":((2.67,),[(1.3,0.,.03),(1.5,.18,.03),(1.4,.18,.03),(1.4,.06,.03)])}
def sim(a):
    import run_headless as RH, sil_core
    ctl,P,(k,fr,mw),voc,mass,mt,dz,seed,*r=a
    sil_core.MOTORS["x"]=("x",7.0*k,13*0.1259*k,0.5/k**2); sil_core.DRIVE_FRICTION["x"]=max(0,fr); sil_core.BATTERIES["x"]=("x",voc,r[0] if r else 0.25)
    args=[R+"/3dsim/MiniAI_PySim/controllers/%s.py"%ctl,"--motor","x","--battery","x","--laps","5","--timeout","15","--quiet","--seed",str(seed),
      "--out",os.path.join(tempfile.gettempdir(),"c3o_%d"%os.getpid()),"--mass",str(mass),"--param","RUN_S=13"]
    for n,v in P.items(): args+=["--param","%s=%s"%(n,v)]
    for n,v in (("com_dz",-0.008+dz),("mu_wall",mw),("mu_tire",mt)): args+=["--design","%s=%s"%(n,v)]
    r=RH.main(args); return r["total"] if r["outcome"]=="ok" else None
def scen(n,seed):
    rnd=random.Random(seed); o={}
    for c,(v,L) in CARS.items():
        o[c]=[(L[i%len(L)],v[0]+rnd.gauss(0,.04),.137+rnd.gauss(0,.001),rnd.gauss(1,.04),rnd.gauss(0,.0015),i+seed*1000) for i in range(n)]
    return o
def run(ex,C,n,seed):
    sc=scen(n,seed); J=[(c,P)+s for c,P in C for L in sc.values() for s in L]
    O=list(ex.map(sim,J,chunksize=4)); i=0; out=[]
    for c,P in C:
        row=[]
        for name in sc:
            x=[y for y in O[i:i+n] if y]; i+=n
            row.append((len(x),round(st.median(x),2) if x else None))
        out.append((c,P,row))
    return out
def show(out,n):
    print("n=%d  "%n+"  ".join(CARS))
    for c,P,row in out: print(c,P,"  |  ".join("%d %s"%r for r in row),flush=True)
if __name__=="__main__":
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max(2,os.cpu_count()-2)) as ex:
        V=lambda vr,b,vm:("real_v3",dict(V_RAMP=vr,BRAKE_S=b,V_MAX=vm,CAP_DUTY=0.0))
        C=[("real_v2",{}),("real_v2",{"RUN_DUTY":.7}),V(2.8,.12,3.5),V(2.8,.12,3.8),V(3.2,.06,3.8),V(3.2,.06,4.2)]
        show(run(ex,C,60,77),60)
