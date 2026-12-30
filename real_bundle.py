"""설비 앵커 단독 대 매단 천장 행거까지 묶은 통합 천공 (칸막이 전). 행거 격자 0.9 x 1.0 m는 가정"""
import sys; from real_bim import *
if __name__=="__main__":
    folder=sys.argv[1]; pool=Pool(); lv,slab,ob,seg,*_=prepare(folder); R,_=runs(seg); A,_=anchors(R,slab,lv); a=ifcopenshell.open(f"{folder}/DigitalHub_FM-ARC_v2.ifc"); ray=trimesh.ray.ray_triangle.RayMeshIntersector(slab); add=[]
    for i,e in enumerate(a.by_type("IfcCovering")):
        if "Abgehängte Decke" not in e.Name: continue
        x=mesh(e); f=x.triangles[x.face_normals[:,2]<-.9][:,:,:2]; pg=unary_union([shapely.Polygon(t).buffer(.002) for t in f]); b=pg.bounds; top=x.bounds[1][2]; fl=max(z for z in lv if z<=top)
        q=np.stack(np.meshgrid(np.arange(b[0]+.3,b[2],1.),np.arange(b[1]+.3,b[3],.9)),-1).reshape(-1,2); q=q[shapely.contains_xy(pg,q[:,0],q[:,1])]
        for p in q:
            z,_,_=ray.intersects_location([[p[0],p[1],top]],[[0,0,1]])
            if len(z) and z[:,2].min()-top<1.5: add.append(dict(run=f"C{i:03d}_{int((p[1]-b[1])/.9):02d}",x=p[0],y=p[1],z=z[:,2].min(),fl=fl,sys="ARC",kind="CEILING"))
    B=pd.concat([A,pd.DataFrame(add)],ignore_index=True); out=[]; print("천장 행거",len(add))
    for nm,D in(("설비만",A),("설비+매단 천장",B)):
        p=f"real/bundle_{'mep' if nm=='설비만' else 'all'}.ifc"; write(p,D,lv); m=ifc_reader.read(p); des.simulate(m); S=stations(m,ob["칸막이 전"],slab); cov=sum(len(s["bolts"]) for s in S)
        for s,au in itertools.product([0,1,2,3,4,5,6,8],[False,True]): out.append(dict(scope=nm,holes=len(D),stations=len(S),per_station=cov/len(S),reach=cov/len(D),setup=s,auto=au,**best(pool,m,S,s,1,au,drill.ROB,n1=40)))
    O=pd.DataFrame(out); O.to_csv("real/R3_bundling.csv",index=False,encoding="utf-8-sig"); print(O.groupby("scope")[["holes","stations","per_station","reach"]].first()); print(O.pivot_table(index=["scope","auto"],columns="setup",values="dT").round(1).to_string())
