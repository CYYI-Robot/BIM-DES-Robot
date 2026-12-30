"""1분 안에 끝나는 확인용: IFC 생성 -> 판독 -> 로봇 거치 위치 -> 인력/협업 DES"""
import os,numpy as np,make_ifc,ifc_reader,feasibility,des
from experiments import rank,fleet
if __name__=="__main__":
    os.makedirs("out",exist_ok=True); make_ifc.build("out/demo.ifc"); m=ifc_reader.read("out/demo.ifc"); des.simulate(m)
    S=feasibility.stations(m,"lift"); print(f"부재 {len(m['members'])}본, 볼트 {len(m['mem'])}개, 거치 위치 {len(S)}곳")
    R=rank(m,S,3,des.Robot()); run=lambda **k:np.mean([des.simulate(m,seed=i,**k)["T"] for i in range(50)])
    b=run(); print(f"인력 2인조: {b:.0f}분")
    for n in(20,50,len(R)):
        for au in(False,True): t=run(stations=fleet(R[:n],1),mode="hybrid",setup=3,auto_move=au); print(f"거치 {n:3d}곳, {'자율 이동' if au else '인력 셋업'} 3분: {t:.0f}분 ({100*(1-t/b):+.0f}% 단축)")
