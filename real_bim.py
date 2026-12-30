"""실제 건물 IFC(RWTH DigitalHub V2, MIT)에 적용: 배관·덕트 -> 지지 앵커 도출 -> 거치 위치 -> DES
사용: python real_bim.py <DigitalHub/Version_2 폴더>"""
import sys,json,itertools,collections,numpy as np,pandas as pd,ifcopenshell,ifcopenshell.geom as G,trimesh,shapely
from shapely.ops import unary_union
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from multiprocessing import Pool
import ifcopenshell.util.element as ue,ifcopenshell.guid as gd
import des,ifc_reader,drill; from experiments import best,fleet
SET=G.settings(); SET.set("use-world-coords",True)
CU=[(15,1.25),(18,1.5),(22,2.),(28,2.25),(35,2.75),(42,3.),(54,3.5),(64,4.),(76.1,4.25),(88.9,4.75),(159,5.)]   # DIN EN 806-4 표(구리), 스테인리스에도 준용
def mesh(e):
    try: g=G.create_shape(SET,e).geometry
    except Exception: return None
    return trimesh.Trimesh(np.array(g.verts).reshape(-1,3),np.array(g.faces).reshape(-1,3),process=True)
RULE="base"   # "standard": DW/144(2013) 표 16·17의 최대 간격, 배수관은 제조사(Ostendorf HT Safe 07/2024) 표
HTT=[(50,.5),(75,.8),(90,.9),(110,1.1),(125,1.25),(160,1.6)]
def spacing(kind,d):
    if RULE=="standard":
        if kind=="RECT": return 3. if d<=1. else 2.5
        if kind=="ROUND": return 3.
        if kind=="HT": return next((s for m,s in HTT if d*1000<=m+6),1.6)
    if kind=="RECT": return 2.
    if kind=="HT": return 10*d                                    # 제조사 관행 10 x 외경
    if kind=="PIPE": return next((s for m,s in CU if d*1000<=m+.5),5.)
    return 2. if d<=.18 else 1.5 if d<=.33 else 1.2               # 원형 덕트 최대 간격
def segments(folder):
    out=[]; skip=0
    for k in("HZG","LFT","SAN"):
        f=ifcopenshell.open(f"{folder}/DigitalHub_FM-{k}_v2.ifc")
        for e in f.by_type("IfcFlowSegment"):
            m=mesh(e); nm=e.Name.rsplit(":",1)[0]
            if m is None: skip+=1; continue
            v=m.vertices; c=(v.min(0)+v.max(0))/2; u=np.linalg.svd(v-v.mean(0),full_matrices=False)[2][0]
            t=(v-c)@u; L=np.ptp(t); q=(v-c)-np.outer(t,u); h=np.array([-u[1],u[0],0]); w=np.ptp(q@h) if np.linalg.norm(h)>.5 else 0
            rect=nm.startswith("Rechteck"); kind="HT" if "HT" in nm else "PIPE" if k!="LFT" else("RECT" if rect else "ROUND")
            out.append(dict(sys=k,kind=kind,c=c,u=u,L=L,w=w,top=v[:,2].max(),bot=v[:,2].min(),id=e.GlobalId))
    return out,skip
def runs(seg):
    """같은 직선 위의 수평 구간을 이음쇠 간격(0.6 m 이하)까지 이어 하나의 경로로 병합"""
    g=collections.defaultdict(list); stat=collections.Counter()
    for s in seg:
        if abs(s["u"][2])>.2: stat["수직"]+=1; continue
        if s["L"]<.7*max(s["w"],.05): stat["짧은 이음 구간"]+=1; continue
        a=np.arctan2(s["u"][1],s["u"][0])%np.pi; a=0 if a>np.pi-.02 else a; d=np.array([np.cos(a),np.sin(a)]); n=np.array([-d[1],d[0]])
        g[s["sys"],s["kind"],round(a/.035),round(s["c"][:2]@n/.08),round(s["c"][2]/.15),round(s["w"]/.03)].append((s["c"][:2]@d-s["L"]/2,s["c"][:2]@d+s["L"]/2,d,n,s)); stat["수평"]+=1
    R=[]
    for k,v in g.items():
        v.sort(key=lambda x:x[0]); cur=[v[0]]
        for x in v[1:]:
            if x[0]-max(y[1] for y in cur)<=.6: cur.append(x)
            else: R.append((k,cur)); cur=[x]
        R.append((k,cur))
    return R,stat
def anchors(R,slab,levels,mult=1.):
    out=[]; stat=collections.Counter(); ray=trimesh.ray.ray_triangle.RayMeshIntersector(slab)
    for i,(k,v) in enumerate(R):
        a,b=v[0][0],max(x[1] for x in v); d,n=v[0][2],v[0][3]; w=np.mean([x[4]["w"] for x in v]); off=np.mean([x[4]["c"][:2]@n for x in v]); top=np.mean([x[4]["top"] for x in v]); L=b-a
        if L<.5: stat["0.5 m 미만 경로"]+=1; continue
        sp=spacing(k[1],w)
        N=int(np.ceil(L/(sp*mult))); two=k[1]=="RECT" or(k[1]=="ROUND" and w>.33); src=";".join(x[4]["id"] for x in v)
        for j in range(N):
            p=(a+(j+.5)*L/N)*d+off*n; fl=max([z for z in levels if z<=top],default=None)
            if fl is None or top-fl<2.: stat["바닥·벽 배관"]+=1; continue
            for q in((-1,1) if two else(0,)):
                P=p+q*(w/2+.05)*n; z,_,_=ray.intersects_location([[P[0],P[1],top-.02]],[[0,0,1]])
                if not len(z) or z[:,2].min()-top>1.5: stat["위에 콘크리트 없음"]+=1; continue
                out.append(dict(run=f"R{i:04d}",x=P[0],y=P[1],z=z[:,2].min(),fl=fl,sys=k[0],kind=k[1],src=src)); stat["앵커"]+=1
    return pd.DataFrame(out),stat
def write(path,A,levels):
    f=ifcopenshell.file(schema="IFC4"); C=f.create_entity; gid=gd.new
    P=lambda *v:C("IfcCartesianPoint",[float(x) for x in v]); D=lambda *v:C("IfcDirection",[float(x) for x in v]); lp=lambda o,z=None,x=None:C("IfcLocalPlacement",None,C("IfcAxis2Placement3D",P(*o),D(*z) if z else None,D(*x) if x else None))
    ctx=C("IfcGeometricRepresentationContext",None,"Model",3,1e-5,C("IfcAxis2Placement3D",P(0,0,0)))
    prj=C("IfcProject",gid(),None,"Anchors derived from RWTH DigitalHub V2",None,None,None,None,[ctx],C("IfcUnitAssignment",[C("IfcSIUnit",None,"LENGTHUNIT",None,"METRE")]))
    b=C("IfcBuilding",gid(),None,"DigitalHub",None,None,lp((0,0,0))); C("IfcRelAggregates",gid(),None,None,None,prj,[b])
    st={z:C("IfcBuildingStorey",gid(),None,f"L{z:+.2f}",None,None,lp((0,0,z)),None,None,"ELEMENT",float(z)) for z in levels}; C("IfcRelAggregates",gid(),None,None,None,b,list(st.values())); ins=collections.defaultdict(list)
    for (r,fl),g in A.groupby(["run","fl"]):
        sl=C("IfcSlab",gid(),None,"soffit",None,None,lp((0,0,g.z.iloc[0]))); pi=C("IfcPipeSegment" if g.kind.iloc[0] in("HT","PIPE") else "IfcDuctSegment",gid(),None,f"{r}_{fl:+.2f}",None,None,lp((0,0,0))); fs=[]; pi.Description=str(g.src.iloc[0]) if "src" in g else None   # 원본 IFC 배관·덕트의 GlobalId
        for a in g.itertuples():
            fa=C("IfcMechanicalFastener",gid(),None,r,None,"M12",lp((a.x,a.y,a.z),(0,0,-1),(1,0,0)),None,None,.012,None,"ANCHORBOLT"); V=lambda k,t,v:C("IfcPropertySingleValue",k,None,C(t,v),None)
            ps=C("IfcPropertySet",gid(),None,"BimDes_BoltGroup",None,[V("Face","IfcLabel","SOFFIT"),V("JointKind","IfcLabel","HANGER"),V("Rows","IfcInteger",1),V("Cols","IfcInteger",1),V("RowPitch","IfcReal",0.),V("ColPitch","IfcReal",0.)])
            C("IfcRelDefinesByProperties",gid(),None,None,None,[fa],ps); fs.append(fa)
        C("IfcRelConnectsWithRealizingElements",gid(),None,r,None,None,sl,pi,fs,"ANCHORED"); ins[fl]+=[sl,pi]+fs
    ins[levels[0]].append(C("IfcColumn",gid(),None,"far",None,None,lp((-999,-999,0))))     # 판독기가 기둥 목록을 요구. 실제 장애물은 아래 obstacles()
    for z,v in ins.items(): C("IfcRelContainedInSpatialStructure",gid(),None,None,None,v,st[z])
    f.write(path)
def section(ms,z):
    """수평 단면. 끊긴 윤곽선을 임의로 닫지 않도록, 선분으로 면을 만든 뒤 실제로 부재 안에 있는 면만 남긴다."""
    P=[]
    for m in ms:
        if not m.bounds[0][2]<z<m.bounds[1][2]: continue
        q=trimesh.intersections.mesh_plane(m,[0,0,1],[0,0,z])
        if not len(q): continue
        ln=unary_union(shapely.set_precision(shapely.linestrings(np.round(q[:,:,:2],4)),1e-3))
        for p in shapely.get_parts(shapely.polygonize([ln])):
            r=p.representative_point(); up=m.ray.intersects_location([[r.x,r.y,z]],[[0,0,1.]])[0].reshape(-1,3); dn=m.ray.intersects_location([[r.x,r.y,z]],[[0,0,-1.]])[0].reshape(-1,3)
            if len(np.unique(up[:,2].round(3)))%2==1 or len(np.unique(dn[:,2].round(3)))%2==1: P.append(p)
    return unary_union(P).buffer(.005) if P else shapely.Polygon()
def stations(m,obst,slab,R=.9,clr=.45,grid=.25):
    """Jaibot 작업영역에 실제 벽·기둥을 반영. obst[층]=(바닥 높이 단면, 천장 높이 단면)"""
    P=m["pos"]; out=[]; ray=trimesh.ray.ray_triangle.RayMeshIntersector(slab); lost=0
    for fl,(low,high) in obst.items():
        ix=np.where((m["lvl"]==fl)&(P[:,2]-fl>=2.65)&(P[:,2]-fl<=5.))[0]
        if not len(ix): continue
        lo,hi=P[ix,:2].min(0)-1,P[ix,:2].max(0)+1; g=np.stack(np.meshgrid(np.arange(lo[0],hi[0],grid),np.arange(lo[1],hi[1],grid)),-1).reshape(-1,2)
        g=g[cKDTree(P[ix,:2]).query(g,distance_upper_bound=R*1.001)[0]<=R]
        g=g[~shapely.intersects_xy(low.buffer(clr),g[:,0],g[:,1])]                              # 벽·기둥 이격
        o=np.c_[g,np.full(len(g),fl+1.)]; h=ray.intersects_first(o,np.tile([0,0,-1.],(len(o),1)))>=0 # 바닥 슬래브 위
        zz=np.full(len(o),9.); loc,ri,_=ray.intersects_location(o,np.tile([0,0,-1.],(len(o),1))); np.minimum.at(zz,ri,o[ri,2]-loc[:,2]); g=g[h&(zz<1.4)]
        cov=cdist(g,P[ix,:2],"sqeuclidean")<=R*R; a,b=np.nonzero(cov); shapely.prepare(high)
        cov[a,b]=~shapely.intersects(shapely.linestrings(np.stack([g[a],P[ix][b,:2]],1)),high)      # 벽 너머 천공 금지
        left=np.ones(len(ix),bool)
        while len(g):
            c=(cov&left).sum(1);k=c.argmax()
            if c[k]==0: break
            s=cov[k]&left; out.append(dict(xyz=np.r_[g[k],fl],bolts=ix[s],platform="jaibot")); left&=~s
        lost+=left.sum()
    return out
def prepare(folder):
    a=ifcopenshell.open(f"{folder}/DigitalHub_FM-ARC_v2.ifc"); lv=[-3.37,-.15,3.75]
    sl=[mesh(e) for e in a.by_type("IfcSlab") if ("Geschossdecke:STB" in e.Name or "Bodenplatte" in e.Name)]; slab=trimesh.util.concatenate([s for s in sl if s])
    hard,light=[],[]
    for e in a.by_type("IfcWall")+a.by_type("IfcColumn")+a.by_type("IfcBeam"):
        x=mesh(e)
        if x is None: continue
        n=e.Name; (hard if any(w in n for w in("STB","Leichtbeton","WD")) or e.is_a("IfcColumn") else light).append(x)
    sof={-3.37:-.37,-.15:3.5,3.75:7.4}; ob={k:{fl:(section(ms,fl+1.5),section(ms,sof[fl]-.3)) for fl in lv} for k,ms in(("칸막이 전",hard),("칸막이 후",hard+light))}
    seg,skip=segments(folder); return lv,slab,ob,seg,skip,len(hard),len(light)
if __name__=="__main__":
    folder=sys.argv[1]; pool=Pool(); lv,slab,ob,seg,skip,nh,nl=prepare(folder); R,st=runs(seg); log=dict(segments=len(seg),geom_fail=skip,seg_stat=st,runs=len(R),hard=nh,light=nl); rows=[]; ded=[]
    for mult in(1.,.8,1.25):
        A,s2=anchors(R,slab,lv,mult); p=f"real/digitalhub_anchors_{mult}.ifc"; write(p,A,lv); m=ifc_reader.read(p); des.simulate(m); N=len(m["mem"]); assert N==len(A)
        log[f"anchors_{mult}"]=dict(stat=s2,by_floor=A.groupby("fl").size().to_dict(),by_kind=A.groupby("kind").size().to_dict())
        if mult==1: A.to_csv("real/anchors.csv",index=False)
        for ph,o in ob.items():
            S=stations(m,o,slab); cov=sum(len(x["bolts"]) for x in S); n=[len(x["bolts"]) for x in S]
            if mult==1: pd.DataFrame([dict(x=x["xyz"][0],y=x["xyz"][1],fl=x["xyz"][2],n=len(x["bolts"])) for x in S]).to_csv(f"real/stations_{'before' if ph=='칸막이 전' else 'after'}.csv",index=False)
            T=lambda s,k=12:np.mean([des.simulate(m,fleet(S,1),"first",setup=s,robot=drill.ROB,seed=i)["T"] for i in range(k)]); man=np.mean([des.simulate(m,seed=i)["T"] for i in range(12)]); a,b=0,20
            for _ in range(13): c=(a+b)/2; a,b=(c,b) if T(c)<man else(a,c)
            ded.append(dict(spacing=mult,phase=ph,holes=N,reach=cov/N,stations=len(S),per_station=cov/len(S),median=np.median(n),single=np.mean(np.array(n)<=2),manual_h=man/60,breakeven=a,**{f"per_day_{s}":N/T(s)*480 for s in(.5,1,2,4)}))
            for s,au in itertools.product([0,.5,1,2,3,4,5,6,8] if mult==1 else [1,3],[False,True]): rows.append(dict(spacing=mult,phase=ph,setup=s,auto=au,**best(pool,m,S,s,1,au,drill.ROB,n1=60)))
    E=pd.DataFrame(rows); E.to_csv("real/R1_setup_sweep.csv",index=False,encoding="utf-8-sig"); F=pd.DataFrame(ded); F.to_csv("real/R2_dedicated.csv",index=False,encoding="utf-8-sig")
    json.dump(log,open("real/log.json","w"),ensure_ascii=False,indent=1,default=float); print(json.dumps(log,ensure_ascii=False,default=float)); print(F.round(2).to_string()); print(E.pivot_table(index=["spacing","phase","auto"],columns="setup",values="dT").round(1).to_string()); print(E.pivot_table(index=["spacing","phase","auto"],columns="setup",values="share").round(2).to_string())
