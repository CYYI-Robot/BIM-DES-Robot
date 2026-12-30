"""두 번째 실제 건물: buildingSMART Medical-Dental Clinic (CC BY 4.0). 1층 천장(2층 합성 데크 슬래브 하부)만 대상.
사용: python second_building.py <Clinic_*.ifc 폴더>
지붕은 콘크리트가 아닌 금속 데크이므로 제외한다."""
import sys,json,collections,numpy as np,pandas as pd,ifcopenshell,trimesh,shapely,ifcopenshell.util.element as ue
from multiprocessing import Pool
import real_bim as rb,ifc_reader,des,drill
from experiments import best,fleet,rank
def material(e):
    q={k:v for d in ue.get_psets(e).values() for k,v in d.items()}; return str(q.get("Material"))+str(q.get("Pipe Segment"))
def load(folder):
    s=ifcopenshell.open(f"{folder}/Clinic_Structural.ifc"); a=ifcopenshell.open(f"{folder}/Clinic_Architectural.ifc")
    sl=[e for e in s.by_type("IfcSlab") if e.Name.startswith("Floor:")]; ms=[rb.mesh(e) for e in sl]
    for e,m in zip(sl,ms): print(e.Name,m.bounds.round(2).tolist(),"watertight",m.is_watertight)
    slab=trimesh.util.concatenate(ms)
    hard=[rb.mesh(e) for e in s.by_type("IfcColumn")+s.by_type("IfcWall")]; beams=[rb.mesh(e) for e in s.by_type("IfcBeam")]
    light=[rb.mesh(e) for e in a.by_type("IfcWall")]; ok=lambda v:[x for x in v if x is not None]
    seg=[]; skip=0; mats=collections.Counter()
    for k in("HVAC","Plumbing"):
        f=ifcopenshell.open(f"{folder}/Clinic_{k}.ifc")
        for e in f.by_type("IfcFlowSegment"):
            nm=e.Name.rsplit(":",1)[0]
            if "Flex" in nm: mats["flex 제외"]+=1; continue
            m=rb.mesh(e)
            if m is None: skip+=1; continue
            v=m.vertices; c=(v.min(0)+v.max(0))/2; u=np.linalg.svd(v-v.mean(0),full_matrices=False)[2][0]; t=(v-c)@u; q=(v-c)-np.outer(t,u); h=np.array([-u[1],u[0],0]); w=np.ptp(q@h) if np.linalg.norm(h)>.5 else 0
            if "Rect" in nm: kind="RECT"
            elif "Duct" in nm: kind="ROUND"
            else:
                mt=material(e); kind="HT" if "lastic" in mt else "PIPE"; mats[nm.split(":")[1],kind,"재질 "+("표시" if any(x in mt for x in("lastic","opper","teel","ron")) else "없음")]+=1
            seg.append(dict(sys=k,kind=kind,c=c,u=u,L=np.ptp(t),w=w,top=v[:,2].max(),bot=v[:,2].min(),id=e.GlobalId))
    return slab,ok(hard),ok(beams),ok(light),seg,skip,mats

def compare(pool,m,S,ob,slab,tag,setups=(1,3,5)):
    """활동 단위 비교와, 부재 단위 배분을 실제 위치로 다시 실행한 결과 (gen_real.py와 같은 절차)"""
    P=m["pos"]; hi=[i for i in range(len(P)) if 2.65<=P[i,2]-m["lvl"][i]<=5]; el=[]; out=[]
    for x in np.unique(m["mem"]):
        ix=np.array([i for i in hi if m["mem"][i]==x])
        if len(ix): el.append(dict(xyz=P[ix].mean(0),bolts=ix,platform="jaibot"))
    fit=[shapely.minimum_bounding_radius(shapely.MultiPoint(P[e["bolts"]][:,:2]))<=.9 for e in el]
    none={k:(shapely.Polygon(),shapely.Polygon()) for k in ob}
    for nm,V in(("element",el),("reach, walls ignored",rb.stations(m,none,slab)),("reach, walls checked",S)):
        for s in setups:
            b=best(pool,m,V,s,1,False,drill.ROB,n1=60); out.append(dict(b=tag,unit=nm,visits=len(V),setup=s,dT=b["dT"],share=b["share"]))
    for s in setups:
        b=best(pool,m,el,s,1,False,drill.ROB,n1=0); pick=rank(m,el,b["vs"],drill.ROB)[:b["K"]]; keep=set(np.concatenate([e["bolts"] for e in pick]).tolist()) if pick else set()
        only=dict(m,lvl=np.where(np.isin(np.arange(len(P)),list(keep)),m["lvl"],999.)); real=rb.stations(only,ob,slab)
        man=np.mean([des.simulate(m,seed=i)["T"] for i in range(40)]); T=np.mean([des.simulate(m,fleet(real,1),"hybrid",setup=s,robot=drill.ROB,seed=i)["T"] for i in range(40)])
        out.append(dict(b=tag,unit="element plan at real positions",visits=len(real),setup=s,dT=100*(1-T/man),share=sum(len(x["bolts"]) for x in real)/len(P)))
    return out,dict(runs=len(el),fit=sum(fit),fit_anchors=int(sum(len(e["bolts"]) for e,f in zip(el,fit) if f)))
def generator_T(g,m,S,K,s,sd): return g.run(m=m,stations=fleet(S[:K],1),mode="hybrid" if K else "manual",setup=s,auto_move=False,robot=drill.ROB,seed=sd)["T"]
def dedicated(m,S):
    T=lambda s:np.mean([des.simulate(m,fleet(S,1),"first",setup=s,robot=drill.ROB,seed=i)["T"] for i in range(12)]); man=np.mean([des.simulate(m,seed=i)["T"] for i in range(12)]); a,b=0,20
    for _ in range(13): c=(a+b)/2; a,b=(c,b) if T(c)<man else(a,c)
    return a,man
def study(pool,seg,slab,lv,ob,tag,rule,drop=None,full=True,ph=None):
    rb.RULE=rule; A,_=rb.anchors(rb.runs(seg)[0],slab,lv,1.); A=A[A.fl.isin(ob)]; cut=0
    if drop is not None: k=shapely.intersects_xy(drop,A.x.values,A.y.values); cut=int(k.sum()); A=A[~k]
    p=f"real/{tag}_{rule}.ifc"; rb.write(p,A,sorted(ob)); m=ifc_reader.read(p); des.simulate(m); S=rb.stations(m,ob,slab); n=[len(x["bolts"]) for x in S]; a,man=dedicated(m,S)
    info=dict(b=tag,rule=rule,phase=ph,anchors=len(A),on_beam=cut,kinds=A.groupby("kind").size().to_dict(),positions=len(S),reach=sum(n)/len(A),per=np.mean(n),single=np.mean(np.array(n)<=2),manual_h=man/60,dedicated_breakeven=a); rows=[]
    for s in((0,.27,1,1.58,2,2.68,3,4,5,6,8) if full else(1,3,5,8)):
        for au in(False,True):
            b=best(pool,m,S,s,1,au,drill.ROB,n1=60); rows.append(dict(b=tag,rule=rule,phase=ph,setup=s,auto=au,dT=b["dT"],share=b["share"]))
    return m,S,A,info,rows
if __name__=="__main__":
    pool=Pool(); info=[]; R=[]; C=[]
    slab,hard,beams,light,seg,skip,mats=load(sys.argv[1]); fp=shapely.unary_union([shapely.box(*b.bounds[0][:2],*b.bounds[1][:2]) if min(np.ptp(b.bounds[:,0]),np.ptp(b.bounds[:,1]))<.4 else shapely.MultiPoint(b.vertices[:,:2]).minimum_rotated_rectangle for b in beams if 4.2<b.bounds[1][2]<4.6]); print("2층 바닥보",sum(4.2<b.bounds[1][2]<4.6 for b in beams),"면적",round(fp.area,1))
    ob={ph:{0.:(rb.section(ms,1.5),rb.section(ms+beams,4.17))} for ph,ms in(("before",hard),("after",hard+light))}; print("단면",[(k,round(v[0.][0].area,1),round(v[0.][1].area,1)) for k,v in ob.items()])
    for ph,rule,full in(("before","base",True),("after","base",False),("before","standard",False)):
        m,S,A,i,r=study(pool,seg,slab,[0.,4.57],ob[ph],"clinic",rule,fp,full,ph); info.append(i); R+=r; print(i,flush=True)
        if full:
            A.to_csv("real/clinic_anchors.csv",index=False); c,f=compare(pool,m,S,ob[ph],slab,"clinic"); C+=c; print(f); print(pd.DataFrame(c).round(2).to_string(),flush=True)
            import generator as g; bad=0
            for s in(0,1,3,8):
                for K in(0,40,len(S)):
                    for sd in range(5): bad+=abs(generator_T(g,m,S,K,s,sd)-des.simulate(m,fleet(S[:K],1),"hybrid" if K else "manual",setup=s,robot=drill.ROB,seed=sd)["T"])>1e-9
            print("생성 모델과 des.py 불일치",bad,"/ 60")
    lv,sl2,ob2,seg2,*_=rb.prepare(sys.argv[2]); m,S,A,i,r=study(pool,seg2,sl2,lv,ob2["칸막이 전"],"digitalhub","standard",None,False,"before"); info.append(i); R+=r; print(i); c,f=compare(pool,m,S,ob2["칸막이 전"],sl2,"digitalhub_standard"); C+=c; print(f); print(pd.DataFrame(c).round(2).to_string())
    D=pd.DataFrame(R); D.to_csv("real/B1_second_building.csv",index=False); pd.DataFrame(C).to_csv("real/B2_activity_unit.csv",index=False); json.dump(info,open("real/B0_info.json","w"),indent=1,default=float)
    print(D.pivot_table(index=["b","rule","phase","auto"],columns="setup",values="dT").round(1).to_string()); print(D.pivot_table(index=["b","rule","phase","auto"],columns="setup",values="share").round(2).to_string())
