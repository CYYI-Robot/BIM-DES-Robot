"""실제 건물에서 생성기 시험: (1) 조건·설계 변경 시 자동 재생성 (2) 활동 단위를 정하는 방식 비교
사용: python gen_real.py <DigitalHub/Version_2 폴더>"""
import sys,time,copy,collections,numpy as np,pandas as pd,shapely
from multiprocessing import Pool
import des,drill,ifc_reader,generator as g
from real_bim import prepare,runs,anchors,write,stations
from experiments import best,fleet,rank
if __name__=="__main__":
    t0=time.time(); lv,slab,ob,seg,skip,*_=prepare(sys.argv[1]); t_geo=time.time()-t0; pool=Pool(); pr=g.profile(["HANGER"],drill.ROB); print("형상 추출",round(t_geo,1),"초")
    def model(seg,ph="칸막이 전",mult=1.,R=.9,s=3.,rel="attended",p="real/gen.ifc",full=True):
        t=[time.time()]; A,_=anchors(runs(seg)[0],slab,lv,mult); write(p,A,lv); m=ifc_reader.read(p); t.append(time.time())
        S=stations(m,ob[ph],slab,R=R); t.append(time.time()); des.simulate(m); M=g.generate(m,fleet(S,1),pr,s,rel); bad=g.check(M); assert not bad; t.append(time.time())
        T=g.execute(M)["T"]; t.append(time.time()); return m,S,M,np.diff(t)
    # 설계 변경: 가장 긴 사각 덕트 경로를 옆으로 1 m 이동 / 삭제
    R,_=runs(seg); A0,_=anchors(R,slab,lv); top=A0[A0.kind=="RECT"].groupby("run").size().idxmax(); rect=R[int(top[1:])]; print("앵커가 가장 많은 덕트 경로",top,(A0.run==top).sum(),"개"); ids={y[4]["id"] for y in rect[1]}; n=rect[1][0][3]; L=max(y[1] for y in rect[1])-rect[1][0][0]; print("변경한 경로",len(ids),"구간",round(L,1),"m")
    def shift(d):
        o=[]
        for s in seg:
            if s["id"] in ids: s=dict(s,c=s["c"]+np.r_[n*d,0])
            o.append(s)
        return o
    rows=[]; base=None
    for nm,kw in [("base",{}),("partitions built first",dict(ph="칸막이 후")),("support spacing x0.8",dict(mult=.8)),("support spacing x1.25",dict(mult=1.25)),("work radius 1.2 m",dict(R=1.2)),("autonomous relocation",dict(rel="autonomous")),("largest duct run moved 1 m",dict(sg=shift(1.))),("largest duct run removed",dict(sg=[s for s in seg if s["id"] not in ids]))]:
        sg=kw.pop("sg",seg); m,S,M,t=model(sg,**kw); c=collections.Counter(a["type"] for a in M["activities"])
        key=lambda a:(a["type"],tuple(a["res"]),tuple(sorted(tuple(np.round(m["pos"][i],2)) for i in a["points"]))); K=collections.Counter(key(a) for a in M["activities"] if a["type"] in("ROBOT_WORK","CREW_WORK"))
        if base is None: base=K; g.save(M,"real/generated_model.json"); mb,Sb=m,S
        same=sum((K&base).values()); rows.append(dict(case=nm,points=M["n_points"],positions=len(S),reach=sum(len(x["bolts"]) for x in S)/M["n_points"],**c,arcs=len(M["arcs"]),reused=same/sum(K.values()),t_points=t[0],t_positions=t[1],t_network=t[2],t_run=t[3]))
    D=pd.DataFrame(rows); D.to_csv("real/G2_regeneration.csv",index=False); print(D.round(3).to_string())
    # (2) 활동 단위 비교. 같은 앵커와 같은 DES를 쓰고 로봇 방문 단위만 바꾼다
    m=mb; P=m["pos"]; none={k:(shapely.Polygon(),shapely.Polygon()) for k in lv}; hi=[z for z in range(len(P)) if 2.65<=P[z,2]-m["lvl"][z]<=5]
    el=[]; 
    for x in np.unique(m["mem"]):
        ix=np.array([i for i in hi if m["mem"][i]==x]); 
        if len(ix): el.append(dict(xyz=P[ix].mean(0),bolts=ix,platform="jaibot"))
    V=[("element: one visit per service run",el),("reach, walls ignored",stations(m,none,slab)),("reach, walls checked (this method)",Sb)]; out=[]
    for nm,S in V:
        for s in(1,3,5):
            for au in(False,True):
                b=best(pool,m,S,s,1,au,drill.ROB,n1=60); cov=sum(len(x["bolts"]) for x in S); out.append(dict(unit=nm,visits=len(S),per=cov/len(S),reach=cov/len(P),setup=s,auto=au,dT=b["dT"],share=b["share"]))
    # 부재 단위 계획이 실제로 가능한가: 각 경로를 한 위치에서 모두 닿을 수 있는지
    d=[np.ptp(P[e["bolts"]][:,:2],axis=0) for e in el]; ok=0
    for e in el:
        q=P[e["bolts"]][:,:2]; ok+=shapely.minimum_bounding_radius(shapely.MultiPoint(q))<=.9
    print("한 위치에서 다 닿는 경로",ok,"/",len(el),"; 그 경로의 앵커",sum(len(e["bolts"]) for e in el if shapely.minimum_bounding_radius(shapely.MultiPoint(P[e["bolts"]][:,:2]))<=.9))
    # 부재 단위로 고른 배분을 실제 필요한 위치 수로 다시 실행
    for s in(1,3,5):
        Rk=None; b=best(pool,m,el,s,1,False,drill.ROB,n1=0); pick=rank(m,el,b["vs"],drill.ROB)[:b["K"]]; keep=set(np.concatenate([e["bolts"] for e in pick]).tolist()) if pick else set()
        only=dict(m,lvl=np.where(np.isin(np.arange(len(P)),list(keep)),m["lvl"],999.)); real=stations(only,ob["칸막이 전"],slab)   # 배정된 앵커만 놓고 위치를 다시 최적화
        man=np.mean([des.simulate(m,seed=i)["T"] for i in range(40)]); T=np.mean([des.simulate(m,fleet(real,1),"hybrid",setup=s,robot=drill.ROB,seed=i)["T"] for i in range(40)])
        out.append(dict(unit="element plan executed at real positions",visits=len(real),per=sum(len(x["bolts"]) for x in real)/max(1,len(real)),reach=np.nan,setup=s,auto=False,dT=100*(1-T/man),share=sum(len(x["bolts"]) for x in real)/len(P)))
    O=pd.DataFrame(out); O.to_csv("real/G3_activity_unit.csv",index=False); print(O.round(2).to_string())
