"""현장 1개 절(3개 층)을 IFC4로 재구성. 접합부 볼트군을 IfcMechanicalFastener와
IfcRelConnectsWithRealizingElements로 표현한다."""
import sys, ifcopenshell, ifcopenshell.guid as g
NX,NY,H=4,3,4.2
def build(path, col=96, gir=52, beam=6, bay=9.0):
    f=ifcopenshell.file(schema="IFC4"); C=f.create_entity; gid=g.new
    P=lambda *v:C("IfcCartesianPoint",[float(x) for x in v]); D=lambda *v:C("IfcDirection",[float(x) for x in v])
    ax=lambda o,z=None,x=None:C("IfcAxis2Placement3D",P(*o),D(*z) if z else None,D(*x) if x else None)
    ctx=C("IfcGeometricRepresentationContext",None,"Model",3,1e-5,ax((0,0,0)))
    un=C("IfcUnitAssignment",[C("IfcSIUnit",None,"LENGTHUNIT",None,"METRE"),C("IfcSIUnit",None,"PLANEANGLEUNIT",None,"RADIAN")])
    prj=C("IfcProject",gid(),None,"Steel tier (reconstructed)",None,None,None,None,[ctx],un)
    lp=lambda o,z=None,x=None:C("IfcLocalPlacement",None,ax(o,z,x))
    b=C("IfcBuilding",gid(),None,"Building",None,None,lp((0,0,0)))
    C("IfcRelAggregates",gid(),None,None,None,prj,[b])
    st=[C("IfcBuildingStorey",gid(),None,f"F{i}",None,None,lp((0,0,i*H)),None,None,"ELEMENT",i*H) for i in range(4)]
    C("IfcRelAggregates",gid(),None,None,None,b,st); inside={i:[] for i in range(4)}
    def member(cls,name,a,e,sec,fl):
        d=[e[i]-a[i] for i in range(3)]; L=sum(v*v for v in d)**.5; z=[v/L for v in d]
        x=(1,0,0) if abs(z[2])>.9 else (-z[1],z[0],0)
        prof=C("IfcIShapeProfileDef","AREA",sec[0],C("IfcAxis2Placement2D",P(0,0),None),*[float(s) for s in sec[1:]])
        sol=C("IfcExtrudedAreaSolid",prof,ax((0,0,0)),D(0,0,1),L)
        rep=C("IfcProductDefinitionShape",None,None,[C("IfcShapeRepresentation",ctx,"Body","SweptSolid",[sol])])
        m=C(cls,gid(),None,name,None,None,lp(a,z,x),rep,None); inside[fl].append(m); return m
    def bolts(name,kind,m1,m2,groups,fl):
        fs=[]
        for face,o,n,u,nr,nc,pr,pc in groups:   # o=중심, n=접근 방향(외향 법선), u=열 방향
            fa=C("IfcMechanicalFastener",gid(),None,f"{name}/{face}",None,"TS-M22",lp(o,n,u),None,None,0.022,None,"BOLT")
            V=lambda k,t,v:C("IfcPropertySingleValue",k,None,C(t,v),None)
            ps=C("IfcPropertySet",gid(),None,"BimDes_BoltGroup",None,[V("Face","IfcLabel",face),V("JointKind","IfcLabel",kind),
              V("Rows","IfcInteger",nr),V("Cols","IfcInteger",nc),V("RowPitch","IfcReal",pr),V("ColPitch","IfcReal",pc)])
            C("IfcRelDefinesByProperties",gid(),None,None,None,[fa],ps); fs.append(fa); inside[fl].append(fa)
        C("IfcRelConnectsWithRealizingElements",gid(),None,name,None,None,m1,m2,fs,"BOLTED")
    SC=("H400x400",.4,.4,.013,.021); SG=("H700x300",.3,.7,.013,.024); SB=("H500x200",.2,.5,.010,.016)
    X=[i*bay for i in range(NX)]; Y=[j*bay for j in range(NY)]; cols={}
    k=col//3
    for i,x in enumerate(X):
        for j,y in enumerate(Y):
            nm=f"C{i}{j}"; lo=member("IfcColumn",nm+"_lower",(x,y,0),(x,y,1.1),SC,0); up=member("IfcColumn",nm,(x,y,1.1),(x,y,3*H+1.1),SC,0); cols[i,j]=up
            # 플랜지 외면(±y) 2면 + 웨브(+x) 1면, 이음 높이 1.1 m
            nr=8; z=1.1; rest=col-2*k
            bolts("J_"+nm,"COLUMN",lo,up,[("FLANGE+",(x,y+.2,z),(0,1,0),(1,0,0),k//4,4,.07,.09),("FLANGE-",(x,y-.2,z),(0,-1,0),(1,0,0),k//4,4,.07,.09),
                  ("WEB",(x+.01,y,z),(1,0,0),(0,1,0),rest//4,4,.07,.07)],0)
    def split(n):  # 한쪽 단부 볼트를 상·하 플랜지와 웨브로 분배
        e=n//2; w=2*round(e*.19); top=(e-w+1)//2; return top,w,e-w-top
    for F in (1,2,3):
        z=F*H; gz=z-.35
        def girder(nm,a,e,c1,c2):
            ux=[(e[i]-a[i])/bay for i in range(3)]; s=(-ux[1],ux[0],0); br=1.0
            m=member("IfcBeam",nm,[a[i]+ux[i]*br for i in range(3)],[e[i]-ux[i]*br for i in range(3)],SG,F)
            t,w,bt=split(gir)
            for q,(c,sg) in enumerate(((c1,1),(c2,-1))):
                o=[(a if q==0 else e)[i]+sg*ux[i]*br for i in range(3)]
                bolts(f"J_{nm}_{q}","GIRDER",c,m,[("TOP",(o[0],o[1],z),(0,0,1),ux,*((2,t//2) if t%2==0 else (1,t)),.18,.07),
                   ("WEB",(o[0]+s[0]*.01,o[1]+s[1]*.01,gz),s,ux,w//2,2,.09,.07),("BOTTOM",(o[0],o[1],z-.7),(0,0,-1),ux,*((2,bt//2) if bt%2==0 else (1,bt)),.18,.07)],F)
            return m
        gx={}
        for j,y in enumerate(Y):
            for i in range(NX-1): gx[i,j]=girder(f"G{F}X{i}{j}",(X[i],y,gz),(X[i+1],y,gz),cols[i,j],cols[i+1,j])
        for i,x in enumerate(X):
            for j in range(NY-1): girder(f"G{F}Y{i}{j}",(x,Y[j],gz),(x,Y[j+1],gz),cols[i,j],cols[i,j+1])
        for i in range(NX-1):
            for j in range(NY-1):
                for b_ in range(9):
                    x=X[i]+bay*(b_+1)/10; bz=z-.25; nm=f"B{F}{i}{j}{b_}"
                    m=member("IfcBeam",nm,(x,Y[j]+.15,bz),(x,Y[j+1]-.15,bz),SB,F)
                    for q,(y,gm) in enumerate(((Y[j]+.25,gx[i,j]),(Y[j+1]-.25,gx[i,j+1]))):
                        bolts(f"J_{nm}_{q}","BEAM",gm,m,[("WEB",(x+.005,y,bz),(1,0,0),(0,1,0),beam//2,1,.09,.07)],F)
    for i in range(4):
        if inside[i]: C("IfcRelContainedInSpatialStructure",gid(),None,None,None,inside[i],st[i])
    f.write(path); return path
if __name__=="__main__": build(sys.argv[1] if len(sys.argv)>1 else "out/steel_tier.ifc")
