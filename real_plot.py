import sys,pandas as pd,numpy as np,matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from real_bim import prepare
from matplotlib.path import Path
from matplotlib.patches import PathPatch
from shapely.geometry.polygon import orient
plt.rcParams.update({"font.family":"Noto Sans CJK KR","axes.unicode_minus":False,"font.size":11,"text.color":"#191919","axes.labelcolor":"#666666","xtick.color":"#666666","ytick.color":"#666666"})
_,_,ob,*_=prepare(sys.argv[1]); A=pd.read_csv("real/anchors.csv"); S=pd.read_csv("real/stations_before.csv"); fl=-.15; A=A[abs(A.fl-fl)<.01]; S=S[abs(S.fl-fl)<.01]
f=plt.figure(figsize=(14,10)); a=f.add_axes([.05,.55,.92,.4]); b=f.add_axes([.07,.07,.52,.35])
def geo(g,c,z):
    for p in getattr(g,"geoms",[g]):
        if p.geom_type=="Polygon": p=orient(p); a.add_patch(PathPatch(Path.make_compound_path(*[Path(np.array(r.coords)) for r in [p.exterior,*p.interiors]]),fc=c,lw=0,zorder=z))
geo(ob["칸막이 후"][fl][0],"#d9d9d9",1); geo(ob["칸막이 전"][fl][0],"#8a8a8a",2)
for s in S.itertuples(): a.add_patch(plt.Circle((s.x,s.y),.9,fc="#257de0",alpha=.10,ec="#257de0",lw=.6,zorder=3))
a.scatter(A.x,A.y,s=7,color="#f47230",zorder=4,lw=0); a.set_aspect("equal"); a.axis("off")
a.set_title(f"DigitalHub 1층: 배관·덕트에서 도출한 천장 앵커 {len(A)}개와 로봇 거치 위치 {len(S)}곳",loc="left",fontsize=14,pad=8)
h=[plt.Line2D([],[],marker="o",ls="",color="#f47230",ms=5,label="앵커"),plt.Line2D([],[],marker="o",ls="",mfc="#dbe9fb",mec="#257de0",ms=12,label="로봇 작업영역 (지름 1.8 m)"),plt.Line2D([],[],marker="s",ls="",color="#8a8a8a",label="콘크리트·조적 벽, 기둥"),plt.Line2D([],[],marker="s",ls="",color="#d9d9d9",label="경량 칸막이")]
a.legend(handles=h,frameon=False,ncol=4,loc="upper center",bbox_to_anchor=(.5,.02),labelcolor="#666666")
y=pd.read_csv("out/D1_drilling_setup_sweep.csv"); y=y[(y.layout=="runs")&~y.auto]; r=pd.read_csv("real/R3_bundling.csv"); r=r[~r.auto]
for x,d,c,m,t,dy in((y.setup,y["dT"],"#c2c2c2","D","가상 배치 (이전 실험)",0),(r[r.scope!="설비만"].setup,r[r.scope!="설비만"]["dT"],"#f47230","s","실제 BIM: 설비 + 매단 천장",0),(r[r.scope=="설비만"].setup,r[r.scope=="설비만"]["dT"],"#257de0","o","실제 BIM: 설비만",0)):
    b.plot(x,d,color=c,marker=m,lw=2,ms=6); b.text(8.2,d.iloc[-1],t,va="center")
b.set(xlabel="로봇 재배치 1회 소요시간 (분, 사람이 옮김)",ylabel="인력 대비 작업시간 단축 (%)",ylim=(-1,52),xlim=(-.1,8.1)); b.grid(axis="y",color="#e7e7e7",lw=.8); b.set_axisbelow(True); b.tick_params(length=0)
for s in b.spines.values(): s.set_visible(False)
b.set_title("가상 배치는 로봇 효과를 부풀렸다",loc="left",fontsize=14,pad=10)
f.text(.05,.005,"모델: RWTH Aachen University E3D DigitalHub V2 (MIT). 앵커는 모델에 없어 지지 간격 기준으로 도출, 매단 천장 행거 격자 0.9×1.0 m는 가정. 시뮬레이션 결과이며 현장 실측이 아님.",fontsize=9.5,color="#666666")
f.savefig("real/digitalhub.png",dpi=140,facecolor="white")
