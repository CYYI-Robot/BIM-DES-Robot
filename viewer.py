"""Exports an IFC building, its derived work points, robot positions and one simulated run to a browser viewer.
usage: python viewer.py digitalhub <DigitalHub/Version_2 folder>
       python viewer.py clinic <folder with Clinic_*.ifc>
       python viewer.py hospital <folder with str.ifc arc.ifc mech.ifc plumb.ifc>
then:  python -m http.server 8000 --directory viewer   and open http://localhost:8000/?m=digitalhub"""
import sys,os,json,glob,collections,multiprocessing,numpy as np,ifcopenshell,ifcopenshell.geom as G,ifcopenshell.util.element as ue
CAT={"IfcSlab":"Slabs","IfcRoof":"Roof","IfcCovering":"Coverings","IfcColumn":"Columns","IfcBeam":"Beams","IfcMember":"Beams","IfcFooting":"Slabs","IfcDoor":"Doors","IfcWindow":"Windows and glazing","IfcCurtainWall":"Windows and glazing","IfcPlate":"Windows and glazing","IfcStair":"Stairs","IfcStairFlight":"Stairs","IfcRailing":"Stairs"}
def heavy(e,path):
    """same split as in real_bim.py and second_building.py: walls that stand before the partitions are built"""
    return "Structural" in path or path.endswith("str.ifc") or ("Clinic" not in path and not path.endswith("arc.ifc") and any(w in (e.Name or "") for w in("STB","Leichtbeton","WD")))
def category(e,disc,path):
    if disc=="Ventilation" and path.endswith("mech.ifc") and e.is_a().startswith("IfcPipe"): return "Heating"
    if disc!="Building": return disc
    if (e.Name or "").startswith("Sohle"): return None        # 1 mm ground surfaces outside the building
    if e.is_a("IfcWall"): return "Walls" if heavy(e,path) else "Partitions"
    return CAT.get(e.is_a())
def props(e):
    q={}
    for d in ue.get_psets(e).values():
        for k,v in d.items():
            if k!="id" and isinstance(v,(str,int,float)) and str(v).strip(): q.setdefault(k,round(v,3) if isinstance(v,float) else v)
    return q
def export(name,files,floors,soffit,dz=0.,skip=False):
    """files: [(path,discipline)]; floors: storey elevations used in the study"""
    s=G.settings(); s.set("use-world-coords",True); s.set("disable-opening-subtractions",skip); V=[];F=[];els=[];nv=nf=0; info=[]
    for path,disc in files:
        f=ifcopenshell.open(path); cnt=collections.Counter(e.is_a() for e in f.by_type("IfcElement") if not e.is_a("IfcOpeningElement")); info.append(dict(file=os.path.basename(path),schema=f.schema,discipline=disc,mb=round(os.path.getsize(path)/1e6,1),classes=cnt.most_common(6),elements=sum(cnt.values())))
        ex=f.by_type("IfcOpeningElement")+f.by_type("IfcSpace")+(f.by_type("IfcSite")); ex=ex+(f.by_type("IfcFurniture")+f.by_type("IfcBuildingElementProxy") if skip else []); it=G.iterator(s,f,multiprocessing.cpu_count(),exclude=ex)
        if not it.initialize(): continue
        while True:
            g=it.get(); e=f.by_id(g.id); c=category(e,disc,path)
            if c:
                v=np.array(g.geometry.verts,np.float32).reshape(-1,3); v[:,2]-=dz; t=np.array(g.geometry.faces,np.uint32).reshape(-1,3)
                if len(t):
                    zc=(v[:,2].min()+v[:,2].max())/2; z0=v[:,2].min(); fl=max([i for i,z in enumerate(floors) if zc>=z-.3],default=-1)
                    if fl>=0 and zc>soffit[fl]+(0.1 if disc!="Building" else 0) and fl+1<len(floors): fl=fl+1 if zc>=floors[fl+1]-.8 and disc=="Building" and c=="Slabs" else fl
                    els.append(dict(g=e.GlobalId,k=e.is_a(),n=e.Name or "",c=c,f=fl,o=int(nf*3),m=int(len(t)*3),p=props(e) if e.is_a("IfcFlowSegment") else None,file=os.path.basename(path)))
                    V.append(v); F.append(t+nv); nv+=len(v); nf+=len(t)
            if not it.next(): break
        print(path,nv,nf,flush=True)
    d=f"viewer/{name}"; os.makedirs(d,exist_ok=True); V=np.concatenate(V); F=np.concatenate(F)
    V.astype("<f4").tofile(d+"/v.bin"); F.astype("<u4").tofile(d+"/f.bin"); json.dump(dict(name=name,files=info,floors=floors,soffit=soffit,elements=els,box=[V.min(0).tolist(),V.max(0).tolist()]),open(d+"/model.json","w"))
def simulation(name,m,S,A,pool,label,setup=3.):
    import des,drill,generator as g; from experiments import best,fleet,rank
    b=best(pool,m,S,setup,1,False,drill.ROB,n1=60); plan=rank(m,S,b["vs"],drill.ROB)[:b["K"]]
    M=g.generate(m,fleet(plan,1),g.profile(["HANGER"],drill.ROB),setup,"attended"); assert not g.check(M); tr=[]; o=g.execute(M,1000,tr); man=des.simulate(m,seed=1000)["T"]
    act={a["id"]:a for a in M["activities"]}; os.makedirs(f"viewer/{name}",exist_ok=True); assert np.allclose(m["pos"],A[["x","y","z"]].values,atol=1e-6)
    json.dump(dict(label=label,setup=setup,T=o["T"],manual=man,saving=b["dT"],K=b["K"],n_act=len(M["activities"]),n_arc=len(M["arcs"]),anchors=[[round(float(v),3) for v in p]+[float(z),str(x),str(s)] for p,z,x,s in zip(m["pos"],m["lvl"],m["mem"],A.src)],
        stations=[dict(xyz=[float(v) for v in s["xyz"]],b=[int(i) for i in s["bolts"]]) for s in S],plan=[dict(xyz=[float(v) for v in s["xyz"]],b=[int(i) for i in s["bolts"]]) for s in plan],
        trace=[dict(t=e[0],id=e[1],r=e[2],s=e[3],e=e[4],n=e[5],b=act[e[1]]["points"],xyz=act[e[1]].get("xyz"),m=act[e[1]].get("member")) for e in tr]),open(f"viewer/{name}/run.json","w")); print(name,"plan",b["K"],"saving",round(b["dT"],2),"T",o["T"],"manual",man,"done",o["done"])
if __name__=="__main__":
    from multiprocessing import Pool
    import real_bim as rb,ifc_reader
    name,folder=sys.argv[1:3]; pool=Pool()
    if name=="digitalhub":
        lv,slab,ob,seg,*_=rb.prepare(folder); A,_=rb.anchors(rb.runs(seg)[0],slab,lv); rb.write("real/view.ifc",A,lv); m=ifc_reader.read("real/view.ifc"); A=A.sort_values(["run","fl"],kind="stable")
        S=rb.stations(m,ob["칸막이 전"],slab); fs=[(f"{folder}/DigitalHub_FM-{k}_v2.ifc",d) for k,d in(("ARC","Building"),("LFT","Ventilation"),("HZG","Heating"),("SAN","Sanitary"))]; sof=[-.37,3.5,7.4]
    elif name=="hospital":
        import hospital as h
        m,S,A,ob,deck=h.case(folder,"hospital_base"); A=A.sort_values(["run","fl"],kind="stable"); lv=h.FL; sof=[z-.15 for z in h.FL[1:]]+[30.85]; fs=[(f"{folder}/{k}.ifc",d) for k,d in(("arc","Building"),("str","Building"),("mech","Ventilation"),("plumb","Plumbing"))]
        simulation(name,m,S,A,pool,"Services only, before partitions"); export(name,fs,lv,sof,h.Z0,True); sys.exit()
    else:
        import shapely,second_building as sb
        slab,hard,beams,light,seg,*_=sb.load(folder); lv=[0.,4.57]; fp=shapely.unary_union([shapely.box(*b.bounds[0][:2],*b.bounds[1][:2]) if min(np.ptp(b.bounds[:,0]),np.ptp(b.bounds[:,1]))<.4 else shapely.MultiPoint(b.vertices[:,:2]).minimum_rotated_rectangle for b in beams if 4.2<b.bounds[1][2]<4.6])
        ob={0.:(rb.section(hard,1.5),rb.section(hard+beams,4.17))}; A,_=rb.anchors(rb.runs(seg)[0],slab,lv); A=A[A.fl.isin(ob)]; A=A[~shapely.intersects_xy(fp,A.x.values,A.y.values)]; rb.write("real/view.ifc",A,[0.]); m=ifc_reader.read("real/view.ifc"); A=A.sort_values(["run","fl"],kind="stable")
        S=rb.stations(m,ob,slab); fs=[(f"{folder}/Clinic_{k}.ifc",d) for k,d in(("Architectural","Building"),("Structural","Building"),("HVAC","Ventilation"),("Plumbing","Plumbing"))]; sof=[4.47,8.6]
    simulation(name,m,S,A,pool,"Services only, before partitions"); export(name,fs,lv,sof)
