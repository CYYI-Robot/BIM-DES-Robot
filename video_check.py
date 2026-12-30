"""공개 영상에서 잰 재배치 시간을 모델에 적용. 측정값은 data/video_measurements.csv
(1) nLink 영상: 첫 위치와 첫 재배치로 보정 -> 나머지 9홀과 재배치 1회의 소요시간 예측
(2) 실제 건물(DigitalHub, 설비 앵커, 칸막이 전)에서 관측 범위의 단축률
사용: python video_check.py"""
import numpy as np,pandas as pd,csv
from multiprocessing import Pool
import des,ifc_reader,drill,generator as g,shapely
from experiments import best,fleet
# ---- 영상 1 (nLink, 2015). 시각은 영상 초. 89.55~104.55초는 5배속
W=[32.0,41.5,51.0,60.5,70.25]            # 드릴이 천장에서 물러나기 시작한 시각(첫 위치)
D=[24.5,34.1,43.6,53.1,62.6]              # 드릴이 천장에 멈춘 시각(첫 위치)
W5=[91.1,93.0,94.9,96.8,98.7]             # 두 번째 위치, 5배속 구간
X5=(89.55,104.55); real=lambda t:t if t<X5[0] else X5[0]+(t-X5[0])*5 if t<X5[1] else X5[0]+(X5[1]-X5[0])*5+t-X5[1]
cyc=np.diff(W).mean(); speed=cyc/np.diff(W5).mean(); mv=np.mean([d-w for w,d in zip(W[:-1],D[1:])])
idle1=real(89.5)-real(70.25); idle2=real(102.15)-real(98.7); r1,r2=idle1-mv,idle2-mv
# 고정 규칙 재판독: 신호가 중앙값의 3배를 넘는 구간의 시작과 끝 (0.1초, 배속 구간은 0.04초 간격)
A1=[(31.8,33.8),(41.5,43.4),(51.0,52.8),(60.5,62.2)]; A5=[(91.02,91.42),(92.94,93.34),(94.86,95.22),(96.74,97.10)]
a1=(89.5-70.2)-np.mean([b-a for a,b in A1]); a2=5*((102.02-98.7)-np.mean([b-a for a,b in A5]))
obs_total=real(128.3)-real(22.5); obs_rest=real(128.3)-real(89.5)
if __name__=="__main__":
    print(dict(cycle=cyc,speed=speed,move=mv,idle1=idle1,idle2=idle2,net1=r1,net2=r2,mean=(r1+r2)/2,total=obs_total,rule1=a1,rule2=a2))
    # 14홀, 30 cm 간격 직선. 위치 산출부터 생성기를 그대로 사용
    P=np.c_[np.arange(14)*.3,np.zeros(14),np.full(14,3.)]; m=dict(pos=P,nrm=np.tile([0,0,-1.],(14,1)),mem=np.array(["L"]*14),members={"L":"HANGER"},guid={"L":"L"},pid=np.arange(14).astype(str),edges=[("S","L")],lvl=np.zeros(14))
    gx=np.arange(0,4,.05); left=set(range(14)); S=[]
    while left:                               # 같은 탐욕적 집합피복. 한 위치 5홀(1.2 m)이 닿는 반경 0.6 m
        q=max(gx,key=lambda x:(sum(abs(P[i,0]-x)<=.601 for i in left),-x)); b=np.array([i for i in sorted(left) if abs(P[i,0]-q)<=.601]); S.append(dict(xyz=(q,0,0),bolts=b,platform="nlink")); left-=set(b.tolist())
    n=[len(s["bolts"]) for s in S]; print("위치",len(S),"위치당",n)
    rob=des.Robot(cycle=cyc,tries=1.,retry_s=0,ok=(10**6,10**6)); pr=g.profile(["HANGER"],rob)
    run=lambda S,s:np.mean([g.execute(g.generate(m2,S,pr,s/60,"autonomous"),seed=i)["T"]*60 for i in range(400)])
    ix=np.concatenate([s["bolts"] for s in S[1:]]); k={int(a):j for j,a in enumerate(ix)}; m2=dict(m,pos=P[ix],mem=m["mem"][ix],pid=m["pid"][ix]); S2=[dict(s,bolts=np.array([k[int(i)] for i in s["bolts"]])) for s in S[1:]]
    pred=run(S2,r1)-r1-mv                     # 첫 재배치는 이미 끝난 상태에서 시작, 마지막 구멍 뒤 이동은 제외
    print("예측(나머지)",round(pred,1),"관측",round(obs_rest,1),"오차 %",round(100*(pred/obs_rest-1),1))
    # ---- (2) 실제 건물
    pool=Pool(); m=ifc_reader.read("real/digitalhub_anchors_1.0.ifc"); des.simulate(m); c=pd.read_csv("real/stations_before.csv"); import json
    M=json.load(open("real/generated_model.json")); S=[]                # 저장된 기본 모델에서 위치와 작업점을 복원
    for a,b in zip(M["activities"][:-1],M["activities"][1:]):
        if a["type"]=="RELOCATE": S.append(dict(xyz=np.array(a["xyz"]),bolts=np.array(b["points"]),platform="jaibot"))
    assert len(S)==355; m=dict(m); m["pos"]=m["pos"]
    out=[]; # 영상 2(앙카로봇). 같은 리프트의 두 하강: 화면 15.75~16.55초와 10.3~10.9초. 두 번째가 최고 배속 3배라 해도 첫 하강은 3*10.9/15.75=2.08배 이하
    cap=round(3*10.9/15.75,1); lo=(45+16.5*3)/60; hi=(26*cap+19*3+16.5*3)/60; print('하강 구간 배속 상한',cap,'재배치 범위(분)',lo,hi)
    for nm,s,au in [("manual push, observed",(r1+r2)/120,False),("lift and drive, low",lo,True),("lift and drive, high",hi,True),("lift and drive if attended, low",lo,False),("lift and drive if attended, high",hi,False)]:
        o=best(pool,m,S,s,1,au,drill.ROB,n1=60); d=np.mean([g.run(m,fleet(S,1),"first",setup=s,robot=drill.ROB,seed=i)["T"] for i in range(20)]); man=np.mean([g.run(m,seed=i)["T"] for i in range(20)])
        out.append(dict(case=nm,relocation_min=s,auto=au,saving=o["dT"],share=o["share"],dedicated=100*(1-d/man)))
    O=pd.DataFrame(out); O.to_csv("real/V1_observed_relocation.csv",index=False); print(O.round(2).to_string())
