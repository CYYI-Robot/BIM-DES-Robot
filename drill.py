"""두 번째 공종: 천장 앵커 천공. ifc_reader.read, des.simulate, experiments.best를 그대로 재사용하고
공종별로 다른 것(IFC 생성, 작업영역 규칙, 작업시간)만 여기서 정의한다."""
import sys,json,itertools,numpy as np,pandas as pd,ifcopenshell,ifcopenshell.guid as g
from multiprocessing import Pool
import des,ifc_reader
SEC=75/60                                             # 수작업 1인 홀당 시간(분). Brosque 2022: 약 75초
des.BOLT["HANGER"]=(SEC*.8,SEC,SEC*1.2); des.REF["HANGER"]=1; des.MOVE["HANGER"]=(0,.0005,.001)   # 이동은 75초에 포함
from experiments import best,rank,fleet,_run
ROB=des.Robot(cycle=50,tries=1.,retry_s=0,ok=(6476,6676))   # 약 50초/홀, 재작업 3%
def layout(kind,n,area,seed=1):
    r=np.random.default_rng(seed); L=area**.5
    if kind=="uniform": return [("H%03d"%(i//10),p) for i,p in enumerate(r.uniform(.3,L-.3,(n,2)))]
    # 배관·덕트 경로를 따라 2점 지지 행거. corridor는 경로를 폭 6 m 복도 두 줄에 집중
    out=[];k=0
    while len(out)<n:
        ax=k%2 if kind=="runs" else 0
        c=r.uniform(.5,L-.5) if kind=="runs" else r.choice([L*.25,L*.75])+r.uniform(-3,3)
        sp=r.choice([1.5,2.,2.4]); w=r.choice([.2,.4,.8]); a=r.uniform(.3,L*.3); b=a+r.uniform(L*.35,L*.68)
        for t in np.arange(a,min(b,L-.3),sp):
            for q in(-w/2,w/2):
                p=(t,c+q) if ax==0 else (c+q,t); out.append((f"H{k:03d}",np.clip(p,.2,L-.2)))
        k+=1
    return out[:n]
def build(path,pts,area,h=3.65):
    f=ifcopenshell.file(schema="IFC4"); C=f.create_entity; gid=g.new; L=area**.5
    P=lambda *v:C("IfcCartesianPoint",[float(x) for x in v]); D=lambda *v:C("IfcDirection",[float(x) for x in v])
    ax=lambda o,z=None,x=None:C("IfcAxis2Placement3D",P(*o),D(*z) if z else None,D(*x) if x else None); lp=lambda o,z=None,x=None:C("IfcLocalPlacement",None,ax(o,z,x))
    ctx=C("IfcGeometricRepresentationContext",None,"Model",3,1e-5,ax((0,0,0)))
    prj=C("IfcProject",gid(),None,"Ceiling anchors (synthetic layout)",None,None,None,None,[ctx],C("IfcUnitAssignment",[C("IfcSIUnit",None,"LENGTHUNIT",None,"METRE")]))
    b=C("IfcBuilding",gid(),None,"B",None,None,lp((0,0,0))); C("IfcRelAggregates",gid(),None,None,None,prj,[b])
    st=[C("IfcBuildingStorey",gid(),None,n,None,None,lp((0,0,z)),None,None,"ELEMENT",float(z)) for n,z in(("F1",0),("F2",h))]; C("IfcRelAggregates",gid(),None,None,None,b,st)
    slab=C("IfcSlab",gid(),None,"Slab",None,None,lp((0,0,h)),None,None,"FLOOR"); ins=[slab]
    for x in np.arange(1,L,(L-2)/3):
        for y in np.arange(1,L,(L-2)/3): ins.append(C("IfcColumn",gid(),None,"C",None,None,lp((x,y,0))))
    runs={}
    for nm,p in pts: runs.setdefault(nm,[]).append(p)
    for nm,ps in runs.items():
        pipe=C("IfcPipeSegment",gid(),None,nm,None,None,lp((0,0,h-.6))); ins.append(pipe); fs=[]
        for p in ps:
            fa=C("IfcMechanicalFastener",gid(),None,nm+"/ANCHOR",None,"M12",lp((p[0],p[1],h),(0,0,-1),(1,0,0)),None,None,.012,None,"ANCHORBOLT")
            V=lambda k,t,v:C("IfcPropertySingleValue",k,None,C(t,v),None)
            ps_=C("IfcPropertySet",gid(),None,"BimDes_BoltGroup",None,[V("Face","IfcLabel","SOFFIT"),V("JointKind","IfcLabel","HANGER"),V("Rows","IfcInteger",1),V("Cols","IfcInteger",1),V("RowPitch","IfcReal",0.),V("ColPitch","IfcReal",0.)])
            C("IfcRelDefinesByProperties",gid(),None,None,None,[fa],ps_); fs.append(fa)
        C("IfcRelConnectsWithRealizingElements",gid(),None,nm,None,None,slab,pipe,fs,"ANCHORED"); ins+=fs
    C("IfcRelContainedInSpatialStructure",gid(),None,None,None,ins,st[0]); f.write(path)
def stations(m,R=.9,hr=(2.65,5.0),grid=.3):
    """Jaibot 작업영역: 지름 1.8 m, 천장고 2.65~5.0 m. 집합피복은 볼팅과 동일한 탐욕법."""
    P=m["pos"]; h=P[:,2]-min(m["levels"]); ok=np.where((h>=hr[0])&(h<=hr[1])&(m["nrm"][:,2]<-.9))[0]
    hi=P[:,:2].max(0)+.6; G=np.stack(np.meshgrid(np.arange(0,hi[0],grid),np.arange(0,hi[1],grid)),-1).reshape(-1,2)
    G=G[np.abs(G[:,None]-m["cols"][None]).max(-1).min(1)>.6]
    cov=((G[:,None]-P[ok][None,:,:2])**2).sum(-1)<=R*R; left=np.ones(len(ok),bool); out=[]
    while True:
        c=(cov&left).sum(1); k=c.argmax()
        if c[k]==0: return out
        s=cov[k]&left; out.append(dict(xyz=G[k],bolts=ok[s],platform="jaibot")); left&=~s
def case(kind,n=1669,area=754,path="out/ceiling.ifc"):
    build(path,layout(kind,n,area),area); m=ifc_reader.read(path); des.simulate(m); assert len(m["mem"])==n; return m,stations(m)
if __name__=="__main__":
    pool=Pool(); log={}; rows=[]; day=480
    for kind in("runs","uniform","corridor"):
        m,S=case(kind,path=f"out/ceiling_{kind}.ifc"); N=len(m["mem"]); cov=sum(len(s["bolts"]) for s in S); npos=N/len(S)
        # (1) 하루 309홀(현장 실적)이 되려면 재배치 1회에 몇 분이 드는가 = 로봇 외 손실을 모두 재배치로 돌린 상한
        s_imp=(cov*(480/309)-cov*50/60)/len(S)
        # (2) 전담 운용: 운전자 1인 + 로봇
        def ded(s,k=60): return np.mean([des.simulate(m,fleet(S,1),"first",setup=s,robot=ROB,seed=i)["T"] for i in range(k)])
        T=ded(s_imp); man=np.mean([des.simulate(m,seed=i)["T"] for i in range(60)])
        # 전담 운용 손익분기(재배치 시간): 로봇 총시간 = 수작업 총시간
        lo,hi=0,20
        for _ in range(14):
            mid=(lo+hi)/2; lo,hi=(mid,hi) if ded(mid,10)<man else (lo,mid)
        log[kind]=dict(holes=N,covered=cov/N,stations=len(S),holes_per_station=npos,implied_relocation_min=s_imp,des_holes_per_day=N/T*day,manual_h=man/60,dedicated_h=T/60,breakeven_dedicated=lo)
        for s,au in itertools.product([0,.5,1,1.5,2,3,4,5,6,8],[False,True]):
            rows.append(dict(layout=kind,setup=s,auto=au,**best(pool,m,S,s,1,au,ROB,n1=60)))
        val=sorted((len(s["bolts"])*SEC for s in S),reverse=True); log[kind].update(best_station_crew_min=val[0],top5_crew_min=float(np.mean(val[:max(1,len(val)//20)])))
    E=pd.DataFrame(rows); E.to_csv("out/D1_drilling_setup_sweep.csv",index=False,encoding="utf-8-sig")
    print(E.pivot_table(index=["layout","auto"],columns="setup",values="dT").round(1).to_string()); print(E.pivot_table(index=["layout","auto"],columns="setup",values="share").round(2).to_string())
    # (3) 보정에 쓰지 않은 현장: DPR 의료센터 10,000홀/13,935 m2, 하루 500홀
    s=log["runs"]["implied_relocation_min"]; a=754; n=round(10000/13935*a)
    for kind in("runs","uniform","corridor"):
        m,S=case(kind,n,a); T=np.mean([des.simulate(m,fleet(S,1),"first",setup=log[kind]["implied_relocation_min"],robot=ROB,seed=i)["T"] for i in range(60)]); log["DPR_"+kind]=dict(holes=n,holes_per_station=n/len(S),pred_per_day=n/T*day,reported=500)
    json.dump(log,open("out/drilling_validation.json","w"),ensure_ascii=False,indent=1,default=float); print(json.dumps(log,indent=0,default=float))
