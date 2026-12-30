"""생성기 검증: 수작업으로 코딩한 des.simulate와 생성 모델의 비교, 구조 검사가 오류를 잡는지 확인"""
import copy,json,sys,numpy as np,pandas as pd,des,drill,ifc_reader,feasibility,make_ifc,generator as g
from experiments import rank,fleet
from des import Robot
if __name__=="__main__":
    make_ifc.build("out/steel_tier.ifc"); C=[("steel","out/steel_tier.ifc",lambda m:feasibility.stations(m,"lift"),Robot())]+[(k,f"out/ceiling_{k}.ifc",drill.stations,drill.ROB) for k in("runs","uniform","corridor")]
    rows=[]
    for nm,p,st,rob in C:
        m=ifc_reader.read(p); des.simulate(m); S=st(m); R=rank(m,S,3,rob); pr=g.profile(sorted(set(m["members"].values())),rob)
        for frac in(0,.3,.7,1):
            for k in(1,2):
                for s in(.5,3,6):
                    for mode in("attended","autonomous","dedicated"):
                        pl=fleet(R[:round(frac*len(R))],k)
                        if (not pl and (k>1 or s>.5 or mode!="attended")) : continue
                        M=g.generate(m,pl,pr,s,"autonomous" if mode=="autonomous" else "attended","after_robot" if mode=="dedicated" else "parallel"); bad=g.check(M); assert not bad,bad
                        a=[g.execute(M,seed=i) for i in range(20)]; b=[des.simulate(m,pl,"first" if mode=="dedicated" else "hybrid" if pl else "manual",setup=s,auto_move=mode=="autonomous",robot=rob,seed=i) for i in range(20)]
                        d=np.array([x["T"]-y["T"] for x,y in zip(a,b)]); assert all(x["done"]==len(m["mem"]) for x in a)
                        lb=max(g.bounds(M).values()); T=np.mean([x["T"] for x in a])
                        rows.append(dict(case=nm,frac=frac,robots=k,setup=s,mode=mode,activities=len(M["activities"]),arcs=len(M["arcs"]),T_gen=T,T_hand=np.mean([y["T"] for y in b]),max_abs_diff=np.abs(d).max(),n_exact=int((np.abs(d)<1e-6).sum()),bound=lb,over_bound=T/lb))
    D=pd.DataFrame(rows); D.to_csv("out/G1_equivalence.csv",index=False); print(D.groupby(["case","mode"])[["max_abs_diff","n_exact"]].agg(["max","min"])); print("models",len(D),"runs",20*len(D),"exact",D.n_exact.sum(),"max diff",D.max_abs_diff.max(),"rel mean",((D.T_gen-D.T_hand)/D.T_hand).abs().max(),"min T/bound",D.over_bound.min())
    # 오류 주입
    M0=g.generate(m,fleet(R[:50],1),pr,3); inj={}
    def t(n,f): M=copy.deepcopy(M0); f(M); inj[n]=g.check(M)
    t("작업점 삭제",lambda M:M["activities"][1]["points"].pop()); t("작업점 중복",lambda M:M["activities"][1]["points"].append(M["activities"][3]["points"][0]))
    t("순환",lambda M:M["arcs"].append((M["activities"][3]["id"],M["activities"][0]["id"]))); t("없는 자원",lambda M:M["activities"][0]["res"].append("crane"))
    t("끊긴 선",lambda M:M["arcs"].append(("a00000","zzz"))); t("재배치 누락",lambda M:M["arcs"].pop(0)); print(inj)
