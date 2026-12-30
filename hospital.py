"""Third building: West Riverside Hospital (W. Solihin, Open IFC Model Repository, CC BY 3.0). Composite decks between Level 1 and Level 7A.
usage: python hospital.py <folder with str.ifc arc.ifc mech.ifc plumb.ifc sprinkle.ifc>"""
import sys,os,json,pickle,collections,numpy as np,pandas as pd,ifcopenshell,trimesh,shapely
import real_bim as rb,second_building as sb
LV=[0.,6.,11.,16.,21.,26.]
def segs(folder,k,off=None):
    f=ifcopenshell.open(f"{folder}/{k}.ifc"); out=[]; c0=collections.Counter()
    for e in f.by_type("IfcFlowSegment"):
        nm=e.Name.rsplit(":",1)[0]
        if "Flex" in nm: c0["flex excluded"]+=1; continue
        m=rb.mesh(e)
        if m is None: c0["no geometry"]+=1; continue
        v=m.vertices; c=(v.min(0)+v.max(0))/2; u=np.linalg.svd(v-v.mean(0),full_matrices=False)[2][0]; t=(v-c)@u; q=(v-c)-np.outer(t,u); h=np.array([-u[1],u[0],0]); w=np.ptp(q@h) if np.linalg.norm(h)>.5 else 0
        kind="RECT" if "Rect" in nm else "ROUND" if "Duct" in nm else "HT" if "PVC" in nm else "PIPE"; c0[kind]+=1
        out.append(dict(sys=k,kind=kind,c=c,u=u,L=np.ptp(t),w=w,top=v[:,2].max(),bot=v[:,2].min(),id=e.GlobalId))
    return out,c0
def load(folder,cache="/tmp/hospital.pkl"):
    if os.path.exists(cache): return pickle.load(open(cache,"rb"))
    s=ifcopenshell.open(f"{folder}/str.ifc"); a=ifcopenshell.open(f"{folder}/arc.ifc"); ok=lambda v:[x for x in v if x is not None]
    slabs=[(e.Name,rb.mesh(e)) for e in s.by_type("IfcSlab")]; hard=ok([rb.mesh(e) for e in s.by_type("IfcColumn")+s.by_type("IfcWall")]); beams=ok([rb.mesh(e) for e in s.by_type("IfcBeam")]); light=ok([rb.mesh(e) for e in a.by_type("IfcWall")])
    seg={k:segs(folder,k) for k in("mech","plumb","sprinkle")}; r=(slabs,hard,beams,light,seg); pickle.dump(r,open(cache,"wb")); return r
Z0=165.81; FL=[0.,6.,11.,16.,21.,26.]          # Level 1..6, m above Level 1; soffits of the decks above are 0.15 m below the next level
def shift(m): m=m.copy(); m.apply_translation([0,0,-Z0]); return m
def model(folder,systems=("mech","plumb"),stage="before"):
    """same steps as second_building.py. Returns anchors (all levels), obstacles and decks. Points under a steel beam are removed level by level."""
    slabs,hard,beams,light,seg=load(folder)
    deck=trimesh.util.concatenate([shift(m) for n,m in slabs if "150mm Concrete With" in n or "slab on 300mm base:" in n]); H=[shift(m) for m in hard]; B=[shift(m) for m in beams]; W=[shift(m) for m in light]
    S=[dict(x,c=x["c"]-[0,0,Z0],top=x["top"]-Z0,bot=x["bot"]-Z0) for k in systems for x in seg[k][0]]
    A,st=rb.anchors(rb.runs(S)[0],deck,FL,1.); keep=np.ones(len(A),bool); ob={}
    for i,fl in enumerate(FL):
        so=FL[i+1]-.15 if i+1<len(FL) else None; q=(A.fl==fl).values
        if so is None: keep&=~q; continue
        keep&=~(q&(abs(A.z.values-so)>.05)); near=[b for b in B if abs(b.bounds[1][2]-so)<.08]
        fp=shapely.unary_union([shapely.box(*b.bounds[0][:2],*b.bounds[1][:2]) if min(np.ptp(b.bounds[:,0]),np.ptp(b.bounds[:,1]))<.4 else shapely.MultiPoint(b.vertices[:,:2]).minimum_rotated_rectangle for b in near])
        u=q&shapely.intersects_xy(fp,A.x.values,A.y.values); st["under steel L%d"%(i+1)]=int((u&keep).sum()); keep&=~u
        if i in(1,2,3,4):
            ms=H if stage=="before" else H+W; ob[fl]=(rb.section([m for m in ms if m.bounds[0][2]<fl+1.5<m.bounds[1][2]],fl+1.5),rb.section([m for m in ms+near if m.bounds[0][2]<so-.3<m.bounds[1][2]],so-.3))
    return A[keep].reset_index(drop=True),ob,deck,st
def case(folder,tag,systems=("mech","plumb"),stage="before"):
    import ifc_reader,des
    A,ob,deck,st=model(folder,systems,stage); A=A[A.fl.isin(ob)].reset_index(drop=True); p=f"real/{tag}.ifc"; rb.write(p,A,sorted(ob)); m=ifc_reader.read(p); des.simulate(m); S=rb.stations(m,ob,deck); return m,S,A,ob,deck
def info(m,S):
    n=np.array([len(x["bolts"]) for x in S]); a,man=sb.dedicated(m,S); return dict(anchors=len(m["mem"]),positions=len(S),reach=n.sum()/len(m["mem"]),per=n.mean(),le2=float((n<=2).mean()),manual_h=man/60,dedicated_breakeven=a)
if __name__=="__main__":
    import time; from multiprocessing import Pool; import generator as g,des,drill; from experiments import best,rank,fleet; import plan_robustness as pr
    F=sys.argv[1]; pool=Pool(); t0=time.time(); log={}; R=[]; P=lambda *a:print(round(time.time()-t0),*a,flush=True)
    m,S,A,ob,deck=case(F,"hospital_base"); A.drop(columns="src").to_csv("real/hospital_anchors.csv",index=False); log["base"]=info(m,S); log["base"]["kinds"]=A.groupby("kind").size().to_dict(); P(log["base"])
    def sweep(m,S,tag,ss,modes=(False,True)):
        for s in ss:
            for au in modes: b=best(pool,m,S,s,1,au,drill.ROB,n1=60); R.append(dict(case=tag,setup=s,auto=au,dT=b["dT"],share=b["share"],K=b["K"])); P(R[-1])
    sweep(m,S,"base",(1,3,5,8))
    for fl in sorted(ob):                                                       # each level on its own
        q=A[A.fl==fl].reset_index(drop=True); rb.write("/tmp/l.ifc",q,[fl]); ml=__import__("ifc_reader").read("/tmp/l.ifc"); des.simulate(ml); Sl=rb.stations(ml,{fl:ob[fl]},deck); log[f"level{fl:.0f}"]=info(ml,Sl); P(fl,log[f"level{fl:.0f}"]); sweep(ml,Sl,f"level{fl:.0f}",(3,),(False,))
    bad=sum(abs(sb.generator_T(g,m,S,K,s,sd)-des.simulate(m,fleet(S[:K],1),"hybrid" if K else "manual",setup=s,robot=drill.ROB,seed=sd)["T"])>1e-9 for s in(0,1,3,8) for K in(0,200,len(S)) for sd in range(5)); log["mismatch_of_60"]=bad; P("mismatch",bad)
    c,f=sb.compare(pool,m,S,ob,deck,"hospital"); log["fit"]=f; pd.DataFrame(c).to_csv("real/H2_activity_unit.csv",index=False); P(f); print(pd.DataFrame(c).round(2).to_string(),flush=True)
    for tag,sy,stg in(("hospital_sprinklers",("mech","plumb","sprinkle"),"before"),("hospital_after",("mech","plumb"),"after")):
        m2,S2,*_=case(F,tag,sy,stg); log[tag]=info(m2,S2); P(tag,log[tag]); sweep(m2,S2,tag,(3,),(False,))
    pd.DataFrame(R).to_csv("real/H1_hospital.csv",index=False); json.dump(log,open("real/H0_info.json","w"),indent=1,default=float)
