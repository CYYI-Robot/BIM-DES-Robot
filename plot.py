import pandas as pd,matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
plt.rcParams.update({"font.family":"Noto Sans CJK KR","axes.unicode_minus":False,"font.size":11,"text.color":"#191919","axes.labelcolor":"#666666","xtick.color":"#666666","ytick.color":"#666666"})
e=pd.read_csv("out/E1_setup_sweep.csv"); h=pd.read_csv("out/E3_breakeven_map.csv")
f,(a,b)=plt.subplots(1,2,figsize=(14,5.8),gridspec_kw=dict(width_ratios=[1.15,1],wspace=.42))
for alt,c,ls,lab in[("고소작업대 2대, 자율 이동","#f47230","-","로봇 2대, 자율 이동"),("고소작업대 1대, 자율 이동","#f47230","--","로봇 1대, 자율 이동"),("고소작업대 2대, 인력 셋업","#257de0","-","로봇 2대, 인력 셋업"),("고소작업대 1대, 인력 셋업","#257de0","--","로봇 1대, 인력 셋업")]:
    d=e[e.alt==alt]; a.plot(d.setup,d["dT"],color=c,ls=ls,lw=2,label=lab)
for x,y,t in((10.15,31.9,"2대 자율"),(10.15,18.6,"1대 자율")): a.text(x,y,t,va="center",color="#191919")
a.set(xlim=(0,11.6),ylim=(-1,52),xlabel="로봇 재배치 1회 소요시간 (분)",ylabel="인력 대비 작업시간 단축 (%)",xticks=range(0,11,2)); a.grid(axis="y",color="#e7e7e7",lw=.8); a.set_axisbelow(True)
a.legend(frameon=False,loc="upper right",ncol=2,fontsize=9.5,bbox_to_anchor=(1.0,1.02),labelcolor="#666666")
a.set_title("인력이 옮기면 재배치 6~8분에서 이점이 사라진다",loc="left",fontsize=13,pad=14)
p=h[~h.auto].pivot_table(index="cycle",columns="setup",values="dT").sort_index(ascending=False)
cm=LinearSegmentedColormap.from_list("b",["#ffffff","#cce3fd","#84b9f3","#257de0","#0e3d7e"])
b.imshow(p.values,cmap=cm,vmin=0,vmax=40,aspect="auto")
for i in range(p.shape[0]):
    for j in range(p.shape[1]):
        v=p.values[i,j]; b.text(j,i,f"{v:.0f}",ha="center",va="center",color="#ffffff" if v>24 else "#191919")
b.set(xticks=range(p.shape[1]),xticklabels=[f"{c:.0f}" for c in p.columns],yticks=range(p.shape[0]),yticklabels=[f"{c:.0f}" for c in p.index],xlabel="재배치 1회 소요시간 (분, 인력 셋업)",ylabel="볼트당 사이클 (초, 재시도 제외)")
i=list(p.index).index(15); b.add_patch(plt.Rectangle((-.5,i-.5),p.shape[1],1,fill=False,ec="#191919",lw=1.6)); b.text(p.shape[1]-.42,i,"JFE\n현장값",va="center",fontsize=9.5)
b.set_title("로봇 1대의 단축률(%): 재배치가 속도보다 중요",loc="left",fontsize=13,pad=14)
for x in(a,b):
    for s in x.spines.values(): s.set_visible(False)
    x.tick_params(length=0)
a.spines["bottom"].set_visible(True); a.spines["bottom"].set_color("#c2c2c2")
f.text(.07,-.03,"철골 1개 절(기둥 12·거더 51·작은보 162본, 볼트 4,776개) 시뮬레이션 평균. 인력: 임태경 외(2011) 현장 실측, 로봇: JFE 技報 No.58(2026). 재배치 시간은 공개 데이터가 없어 변수로 처리.",fontsize=9.5,color="#666666")
f.savefig("out/results.png",dpi=160,bbox_inches="tight",facecolor="white")
