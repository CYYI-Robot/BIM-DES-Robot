from experiments import *
from experiments import _run
import collections
if __name__=="__main__":
    pool=Pool(2); rows=[]
    for g in(38,52,66):
        m,S=load(f"out/x.ifc",gir=g)
        for s,au in itertools.product([1,3,5],[False,True]):
            rows.append(dict(girder_bolts=g,bolts=len(m["mem"]),setup=s,auto=au,**best(pool,m,S["lift"],s,1,au,Robot(),n1=100)))
    d=pd.DataFrame(rows); d.to_csv("out/E4_joint_size.csv",index=False,encoding="utf-8-sig"); print(d.pivot_table(index=["auto","girder_bolts"],columns="setup",values="dT").round(1).to_string())
    m,S=load("out/steel_tier.ifc"); des.simulate(m); rows=[]
    for s,au in((3,False),(3,True)):
        for nm,st in(("로봇 100%",S["lift"]),):
            r=pd.DataFrame(pool.map(_run,[dict(m=m,stations=fleet(st,1),mode="hybrid",setup=s,auto_move=au,seed=i+1000) for i in range(200)])); b=pd.DataFrame(pool.map(_run,[dict(m=m,seed=i+1000) for i in range(200)]))
            rows.append(dict(case=nm,setup=s,auto=au,T=r["T"].mean(),manual=b["T"].mean(),dT=100*(1-r["T"].mean()/b["T"].mean())))
        o=best(pool,m,S["lift"],s,1,au,Robot(),n1=200); R=rank(m,S["lift"],o["vs"],Robot())[:o["K"]]; idx=np.concatenate([x["bolts"] for x in R])
        rows.append(dict(case="최적 배분",setup=s,auto=au,T=o["T"],T5=o["T5"],T95=o["T95"],dT=o["dT"],share=o["share"],n=o["n_st"],kind=str(collections.Counter(m["kind"][idx].tolist())),med=np.median([len(x["bolts"]) for x in R])))
    d=pd.DataFrame(rows); d.to_csv("out/E6_full_vs_optimal.csv",index=False,encoding="utf-8-sig"); print(d.to_string())
    print({k:int((m["kind"]==k).sum()) for k in("COLUMN","GIRDER","BEAM")})
