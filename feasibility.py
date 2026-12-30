"""형상 기반 로봇 적용성: 도달거리, 접근 방향, 데크 차폐, 기둥 간섭 -> 거치 위치(스테이션) 탐색."""
import numpy as np
REACH,MARGIN,TOOL,MOUNT,CLR=1.418,.90,.30,.60,.45
def stations(m,platform,reach=REACH,grid=.3):
    """platform='deck': 데크 위 이동대차 / 'lift': 아래층에서 올라오는 고소작업대. 탐욕적 집합피복."""
    P,N=m["pos"],m["nrm"]; lo=P[:,:2].min(0)-1.2; hi=P[:,:2].max(0)+1.2
    G=np.stack(np.meshgrid(np.arange(lo[0],hi[0],grid),np.arange(lo[1],hi[1],grid)),-1).reshape(-1,2)
    d=np.abs(G[:,None]-m["cols"][None]).max(-1).min(1); G=G[d>CLR]
    out=[]; lv=m["levels"]; T=P+N*TOOL
    for i,z in enumerate(lv):
        hs=[z+MOUNT] if platform=="deck" else [z+h for h in np.arange(MOUNT,(lv[i+1]-z-.6) if i+1<len(lv) else MOUNT+.01,.3)]
        top=lv[i+1] if i+1<len(lv) else 1e9
        # 이 층에 선 로봇이 다룰 수 있는 볼트: 바닥 데크 위쪽, 윗층 데크 아래쪽
        idx=np.where((P[:,2]>=z-.005)&(P[:,2]<top-.005))[0]
        if not len(idx): continue
        S=np.array([(x,y,h) for h in hs for x,y in G]); cov=np.zeros((len(S),len(idx)),bool)
        for a in range(0,len(S),4000):
            v=S[a:a+4000,None]-T[idx][None]; out_=((S[a:a+4000,None]-P[idx][None])*N[idx][None]).sum(-1)
            cov[a:a+4000]=((v**2).sum(-1)<=(reach*MARGIN)**2)&(out_>=.10)
        keep=cov.any(1); S,cov=S[keep],cov[keep]; left=np.ones(len(idx),bool)
        while len(S):
            c=(cov&left).sum(1); k=c.argmax()
            if c[k]==0: break
            sel=cov[k]&left; out.append(dict(xyz=S[k],bolts=idx[sel],platform=platform)); left&=~sel
    return out
