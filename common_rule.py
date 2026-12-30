"""두 공종 공통 규칙 검증: 시뮬레이션 없이 쓰는 간이식이 DES 결과(단축률)를 예측하는가.
간이식: 위치 K곳을 맡길 때 T = max(인력: 전체 - 절감 + K*재배치, 로봇: K*재배치 + 작업), K는 T가 최소인 값"""
import json,numpy as np,pandas as pd,ifc_reader,feasibility,des,drill
from des import Robot; from experiments import rank,mean,fleet
def value(m,s):
    c=np.bincount(m["mi"][s["bolts"]]); v=0
    for i in np.nonzero(c)[0]:
        x=m["nm"][i];k=m["members"][x]; v+=mean(des.BOLT[k])*c[i]/des.REF[k]+(mean(des.MOVE[k]) if c[i]==m["nom"][x] else 0)
    return v
def work(m): return sum(mean(des.BOLT[m["members"][x]])*n/des.REF[m["members"][x]]+mean(des.MOVE[m["members"][x]]) for x,n in m["nom"].items())
def predict(m,S,s,auto,rob):
    W=work(m); best=W
    for vs in(0,1,3,8):
        R=rank(m,S,vs,rob); v=np.cumsum([value(m,x) for x in R]); n=np.cumsum([len(x["bolts"]) for x in R]); K=np.arange(1,len(R)+1)
        t=n*(rob.cycle+rob.retry_s*(rob.tries-1))/60; best=min(best,np.maximum(W-v+(0 if auto else K*s),K*s+t).min())
    return 100*(1-best/W)
if __name__=="__main__":
    rows=[]; m=ifc_reader.read("out/steel_tier.ifc"); des.simulate(m); S=feasibility.stations(m,"lift"); e=pd.read_csv("out/E1_setup_sweep.csv")
    for alt,au in(("고소작업대 1대, 인력 셋업",False),("고소작업대 1대, 자율 이동",True)):
        for _,r in e[e.alt==alt].iterrows(): rows.append(dict(trade="볼팅",case="철골",auto=au,setup=r.setup,des=r["dT"],rule=predict(m,S,r.setup,au,Robot())))
    print("볼팅 최대 위치 절감시간(분)",max(value(m,s) for s in S))
    d=pd.read_csv("out/D1_drilling_setup_sweep.csv")
    for k in("runs","uniform","corridor"):
        m=ifc_reader.read(f"out/ceiling_{k}.ifc"); des.simulate(m); S=drill.stations(m)
        for _,r in d[d.layout==k].iterrows(): rows.append(dict(trade="천공",case=k,auto=bool(r.auto),setup=r.setup,des=r["dT"],rule=predict(m,S,r.setup,r.auto,drill.ROB)))
    D=pd.DataFrame(rows); D["err"]=D.rule-D.des; D.to_csv("out/D2_common_rule.csv",index=False,encoding="utf-8-sig")
    print(D.groupby(["trade","case","auto"]).err.agg(["mean",lambda x:x.abs().mean(),lambda x:x.abs().max(),"size"]).round(2)); print("전체 MAE",D.err.abs().mean(),"상관",D.des.corr(D.rule),"n",len(D))
    print(D[D.trade=="볼팅"].round(1).to_string())
    # 현장별 역산 재배치 시간
    out=[]
    for site,n,perday,net in(("Brosque 2022 (309홀/일)",1669,309,50),("DPR (500홀/일)",541,500,50)):
        for k in("runs","uniform","corridor"):
            m,S=drill.case(k,n,754,"out/_t.ifc"); out.append(dict(site=site,layout=k,per_station=n/len(S),reloc=(n*480/perday-n*net/60)/len(S)))
    print(pd.DataFrame(out).round(2).to_string()); pd.DataFrame(out).to_csv("out/D3_implied_relocation.csv",index=False,encoding="utf-8-sig")
    # 비교 기준(순작업 대 하루 실적)에 따른 로봇/수작업 시간비. 수작업 270초는 두바이, 288초는 DPR(3개 조 300홀/일 → 조당 100홀/일)
    print({"순작업 50/75":50/75,"두바이 실적 86.5/270":86.5/270,"DPR 57.6/288":57.6/288,"혼용(로봇 실적 93.2/수작업 순작업 75)":93.2/75})
