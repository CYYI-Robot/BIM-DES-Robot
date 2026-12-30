"""IFC -> 볼트 단위 작업 목록. 파일 이름이나 생성 코드의 변수는 쓰지 않고 IFC 관계만 읽는다."""
import numpy as np, ifcopenshell, ifcopenshell.util.placement as up, ifcopenshell.util.element as ue
def read(path):
    f=ifcopenshell.open(path); B=[]; members={}; edges=[]; guid={}
    for rel in f.by_type("IfcRelConnectsWithRealizingElements"):
        new=rel.RelatedElement                       # 이 접합으로 설치되는 부재
        kind=None; edges.append((rel.RelatingElement.GlobalId,new.GlobalId)); guid[new.Name]=new.GlobalId
        for fa in rel.RealizingElements:
            p=ue.get_pset(fa,"BimDes_BoltGroup"); kind=p["JointKind"]
            M=up.get_local_placement(fa.ObjectPlacement); u,v,n,o=M[:3,0],M[:3,1],M[:3,2],M[:3,3]
            z=ue.get_container(fa).Elevation
            for r in range(p["Rows"]):
                for c in range(p["Cols"]):
                    B.append((o+u*(c-(p["Cols"]-1)/2)*p["ColPitch"]+v*(r-(p["Rows"]-1)/2)*p["RowPitch"],n,z,kind,p["Face"],new.Name,fa.GlobalId))
        members[new.Name]=kind
    cols=[up.get_local_placement(c.ObjectPlacement)[:3,3] for c in f.by_type("IfcColumn")]
    return dict(pos=np.array([b[0] for b in B]),nrm=np.array([b[1] for b in B]),lvl=np.array([b[2] for b in B]),
        kind=np.array([b[3] for b in B]),face=np.array([b[4] for b in B]),mem=np.array([b[5] for b in B]),members=members,
        pid=np.array([b[6] for b in B]),guid=guid,edges=edges,cols=np.unique(np.round(cols,3)[:,:2],axis=0),
        levels=sorted({s.Elevation for s in f.by_type("IfcBuildingStorey")}))
