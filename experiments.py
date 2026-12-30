import json,os,numpy as np,pandas as pd,itertools,pickle
from multiprocessing import Pool
import make_ifc,ifc_reader,feasibility,des
from des import Robot,BOLT,MOVE,REF
mean=lambda t:sum(t)/3
def load(path,**k):
    if k.pop("rebuild",True): make_ifc.build(path,**k)
    m=ifc_reader.read(path); return m,{p:feasibility.stations(m,p) for p in("deck","lift")}
def rank(m,sts,setup,rob):
    """스테이션 순위: 로봇 점유시간당 절감되는 인력조 시간(부재 전체를 맡으면 이동시간 절감 포함)"""
    nom=m["nom"]
    def sc(s):
        c=np.bincount(m["mi"][s["bolts"]]); cr=0
        for i in np.nonzero(c)[0]:
            x=m["nm"][i]; k=m["members"][x]; cr+=mean(BOLT[k])*c[i]/REF[k]+(mean(MOVE[k]) if c[i]==nom[x] else 0)
        return cr/(setup+len(s["bolts"])*(rob.cycle+rob.retry_s*(rob.tries-1))/60)
    return sorted(sts,key=sc,reverse=True)
def fleet(sts,k): return [dict(s,platform=f"{s['platform']}#{i%k+1}") for i,s in enumerate(sts)]
import generator
def _run(a): return generator.run(**a)   # 배분 탐색은 생성된 모델로 실행한다
FR=[0,.02,.05,.08,.12,.16,.2,.25,.3,.35,.4,.45,.5,.6,.7,.85,1]
def best(pool,m,sts,setup,k,auto,rob,n0=6,n1=0,mode="hybrid",mscale=1.,obj="T"):
    des.simulate(m)   # 색인 준비
    best_=None
    for vs in (0,1,3,8):                        # 여러 순위 기준으로 배분안을 만들고 DES로 최선을 선택
        o=_best(pool,m,rank(m,sts,vs,rob),setup,k,auto,rob,n0,mode,mscale,obj); o["vs"]=vs
        if best_ is None or o["obj"]<best_["obj"]: best_=o
    out=best_; R=rank(m,sts,out["vs"],rob); K=out["K"]
    mk=lambda K,s:dict(m=m,stations=fleet(R[:K],k),mode=mode if K else "manual",setup=setup,auto_move=auto,robot=rob,seed=s,mscale=mscale)
    if n1:
        full=pd.DataFrame(pool.map(_run,[mk(K,s+1000) for s in range(n1)],chunksize=8)); base=pd.DataFrame(pool.map(_run,[mk(0,s+1000) for s in range(n1)],chunksize=8))
        out.update({c:full[c].mean() for c in("T","person_h","crew_util","robot_util","share","n_st")},T5=full["T"].quantile(.05),T95=full["T"].quantile(.95),
            dT=100*(1-full["T"].mean()/base["T"].mean()),dP=100*(1-full.person_h.mean()/base.person_h.mean())); assert (full.done==len(m["mem"])).all()
    return out
def _best(pool,m,R,setup,k,auto,rob,n0,mode,mscale,obj):
    Ks=sorted({round(f*len(R)) for f in FR})
    mk=lambda K,s:dict(m=m,stations=fleet(R[:K],k),mode=mode if K else "manual",setup=setup,auto_move=auto,robot=rob,seed=s,mscale=mscale)
    res=pool.map(_run,[mk(K,s) for K in Ks for s in range(n0)],chunksize=6)
    v=np.array([r[obj] for r in res]).reshape(len(Ks),n0).mean(1); K=Ks[v.argmin()]
    return dict(K=K,frac=K/len(R),obj=v.min(),manual=v[0])
if __name__=="__main__":
    pool=Pool(); log={}
    m,S=load("out/steel_tier.ifc")
    # ---------- V1 문헌 재현 ----------
    b=pd.DataFrame(pool.map(_run,[dict(m=m,seed=s) for s in range(1000)]))
    n={"COLUMN":12,"GIRDER":51,"BEAM":162}; an=sum(n[k]*(mean(BOLT[k])+mean(MOVE[k])) for k in n)
    log["V1"]=dict(des=b["T"].mean(),sd=b["T"].std(),analytic=an,analytic_member={k:n[k]*(mean(BOLT[k])+mean(MOVE[k])) for k in n},paper=1370,paper_member=dict(COLUMN=136,GIRDER=929,BEAM=306),diary_pd=12,paper_pd=11.42,des_pd_4=b["T"].mean()/480*4)
    # ---------- V2 독립 구현(이벤트 엔진 없이 직접 합산) ----------
    r=np.random.default_rng(9); alt=sum(r.triangular(*BOLT[k],(20000,n[k])).sum(1)+r.triangular(*MOVE[k],(20000,n[k])).sum(1) for k in n)
    log["V2"]=dict(mean=alt.mean(),sd=alt.std())
    # ---------- V3 로봇 사이클 ----------
    q=[Robot().run(np.random.default_rng(s),56)*60/56 for s in range(5000)]; log["V3"]=dict(cycle=np.mean(q),p5=np.quantile(q,.05),p95=np.quantile(q,.95),jfe=20)
    # ---------- 형상 적용성 ----------
    log["feas"]={p:dict(stations=len(s),bolts=int(sum(len(x["bolts"]) for x in s)),median=float(np.median([len(x["bolts"]) for x in s])),mx=max(len(x["bolts"]) for x in s)) for p,s in S.items()}
    # ---------- E1 셋업시간별 대안 비교 ----------
    A=[("데크 대차 1대, 인력 셋업","deck",1,False),("고소작업대 1대, 인력 셋업","lift",1,False),("고소작업대 2대, 인력 셋업","lift",2,False),("고소작업대 1대, 자율 이동","lift",1,True),("고소작업대 2대, 자율 이동","lift",2,True)]
    rows=[]
    for (nm,p,k,au),s in itertools.product(A,[0,.5,1,1.5,2,3,4,5,6,8,10]):
        rows.append(dict(alt=nm,setup=s,**best(pool,m,S[p],s,k,au,Robot(),n1=200)))
    E1=pd.DataFrame(rows); E1.to_csv("out/E1_setup_sweep.csv",index=False,encoding="utf-8-sig"); print(E1[["alt","setup","share","T","dT","dP","robot_util"]].round(2).to_string())
    # ---------- E2 전담 운용(로봇 선행) 노무량 ----------
    rows=[]
    for cyc,s in itertools.product([10,15,20],[0,.5,1,2,3,5]):
        rows.append(dict(cycle=cyc,setup=s,**best(pool,m,S["lift"],s,1,False,Robot(cycle=cyc),mode="first",n1=100,obj="person_h")))
    E2=pd.DataFrame(rows); E2.to_csv("out/E2_dedicated_operator.csv",index=False,encoding="utf-8-sig"); print(E2[["cycle","setup","share","person_h","dP","dT"]].round(2).to_string())
    # ---------- E3 손익분기 지도 ----------
    rows=[]
    for cyc,s,au in itertools.product([5,10,15,20,25,30,40],[0,1,2,3,4,5,6],[False,True]):
        o=best(pool,m,S["lift"],s,1,au,Robot(cycle=cyc),n1=60); rows.append(dict(cycle=cyc,setup=s,auto=au,**o))
    E3=pd.DataFrame(rows); E3.to_csv("out/E3_breakeven_map.csv",index=False,encoding="utf-8-sig"); print(E3.pivot_table(index=["auto","cycle"],columns="setup",values="dT").round(1).to_string())
    # ---------- E4 접합부 규모(IFC 자체를 다시 생성) ----------
    rows=[]
    for gir,s,au in itertools.product([38,52,66],[1,3,5],[False,True]):
        mm,SS=load(f"out/joint_g{gir}.ifc",gir=gir) if (s,au)==(1,False) else (mm,SS); rows.append(dict(girder_bolts=gir,bolts=len(mm["mem"]),setup=s,auto=au,**best(pool,mm,SS["lift"],s,1,au,Robot(),n1=100)))
    E4=pd.DataFrame(rows); E4.to_csv("out/E4_joint_size.csv",index=False,encoding="utf-8-sig"); print(E4[["girder_bolts","bolts","setup","auto","share","dT"]].round(2).to_string())
    # ---------- E5 민감도(3분 셋업 기준) ----------
    rows=[]
    for au in(False,True):
        for nm,rob,ms,reach in [("기준",Robot(),1,None),("인력 시간 ×1.31 (논문 표4 총계에 맞춤)",Robot(),1370/an,None),("인력 시간 ×0.8",Robot(),.8,None),("재시도 1.8회 (하부플랜지)",Robot(tries=1.8),1,None),
            ("성공률 13/14 (슬래브 시험)",Robot(ok=(13,14)),1,None),("도달거리 1.0 m",Robot(),1,1.0),("도달거리 1.8 m",Robot(),1,1.8)]:
            ss=feasibility.stations(m,"lift",reach=reach) if reach else S["lift"]
            rows.append(dict(auto=au,case=nm,stations=len(ss),coverage=sum(len(x["bolts"]) for x in ss)/len(m["mem"]),**best(pool,m,ss,3,1,au,rob,mscale=ms,n1=100)))
    E5=pd.DataFrame(rows); E5.to_csv("out/E5_sensitivity.csv",index=False,encoding="utf-8-sig"); print(E5[["auto","case","stations","coverage","share","T","dT"]].round(3).to_string())
    json.dump(log,open("out/validation.json","w"),ensure_ascii=False,indent=1,default=float); print(json.dumps(log,ensure_ascii=False,default=float))
