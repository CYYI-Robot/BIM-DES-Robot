import pandas as pd,matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.family":"Noto Sans CJK KR","axes.unicode_minus":False,"font.size":11,"text.color":"#191919","axes.labelcolor":"#666666","xtick.color":"#666666","ytick.color":"#666666"})
e=pd.read_csv("out/E1_setup_sweep.csv"); d=pd.read_csv("out/D1_drilling_setup_sweep.csv"); r=pd.read_csv("out/D2_common_rule.csv")
f,(a,b)=plt.subplots(1,2,figsize=(13.5,5.6),gridspec_kw=dict(wspace=.28))
x=e[(e.alt=="고소작업대 1대, 인력 셋업")&(e.setup<=8)]; a.plot(x.setup,x["dT"],color="#257de0",lw=2,marker="o",ms=6)
y=d[(d.layout=="runs")&(~d.auto)]; a.plot(y.setup,y["dT"],color="#f47230",lw=2,marker="s",ms=6)
z=d[~d.auto].groupby("setup")["dT"]; a.fill_between(z.min().index,z.min(),z.max(),color="#f47230",alpha=.15,lw=0)
a.text(4.1,46,"천장 천공 (띠: 배치 3종 범위)"); a.text(3.3,14.5,"철골 볼팅")
a.set(xlabel="로봇 재배치 1회 소요시간 (분)",ylabel="인력 대비 작업시간 단축 (%)",ylim=(-1,60),xlim=(-.1,8.3)); a.set_title("재배치가 길수록 이점이 줄어드는 경향은 같다",loc="left",fontsize=13,pad=12)
b.plot([0,65],[0,65],color="#c2c2c2",lw=1)
for t,c,m in(("볼팅","#257de0","o"),("천공","#f47230","s")):
    q=r[r.trade==t]; b.scatter(q.rule,q.des,s=48,color=c,marker=m,edgecolor="#ffffff",lw=1,label={"볼팅":"철골 볼팅","천공":"천장 천공"}[t],zorder=3)
b.text(50,55.5,"일치선",color="#666666",ha="right"); b.legend(frameon=False,loc="upper left",labelcolor="#666666")
b.set(xlabel="간이식이 예측한 단축률 (%)",ylabel="DES가 계산한 단축률 (%)",xlim=(-1,66),ylim=(-1,66)); b.set_title("간이식은 순서를 맞히지만 항상 낙관적이다",loc="left",fontsize=13,pad=12)
for q in(a,b):
    q.grid(color="#e7e7e7",lw=.8); q.set_axisbelow(True); q.tick_params(length=0)
    for s in q.spines.values(): s.set_visible(False)
f.text(.07,-.03,"로봇 1대, 왼쪽은 인력이 로봇을 옮기는 경우. 천공은 754 m²·1,669홀 구역(수량은 Brosque 2022, 구멍 배치는 가상). 두 그림 모두 시뮬레이션 결과이며 현장 실측이 아님.",fontsize=9.5,color="#666666")
f.savefig("out/two_trades.png",dpi=160,bbox_inches="tight",facecolor="white")
