"""작업(task) 수준 DES 자동 생성·실행 (SimPy). 시간 단위: 분."""
import os, numpy as np, simpy
# 임태경·손창백·이동은(2011). 표 3: 부재당 요소작업 시간(삼각분포, 분). 표 4: 한 절의 본볼팅 소요시간(분)과 부재 수.
# 표 3을 합하면 1,046분, 표 4는 1,370분(기둥 136, 거더 929, 작은보 306)이다. 표 4를 기준으로 삼고, 표 3의 분포 모양은 유지한 채 부재 종류별 평균을 맞춘다.
_W3={"COLUMN":(6,7,8),"GIRDER":(9,10,11),"BEAM":(.5,1,1.5)}
_M3={"COLUMN":(1,1.2,2),"GIRDER":(2,2.5,3),"BEAM":(.5,1,1.2)}
_T4={"COLUMN":(136,12),"GIRDER":(929,51),"BEAM":(306,162)}
STEEL_SCALE={k:(1. if os.environ.get("STEEL_TIMES")=="table3" else t/n/(sum(_W3[k])/3+sum(_M3[k])/3)) for k,(t,n) in _T4.items()}
BOLT={k:tuple(x*STEEL_SCALE[k] for x in v) for k,v in _W3.items()}
REF={"COLUMN":96,"GIRDER":52,"BEAM":6}   # 실측 시간이 대응하는 부재당 볼트 수
MOVE={k:tuple(x*STEEL_SCALE[k] for x in v) for k,v in _M3.items()}
tri=lambda r,t:r.triangular(*t)
class Robot:
    def __init__(s,cycle=15.,tries=1.4,retry_s=12.5,ok=(60,61)): s.cycle,s.tries,s.retry_s,s.ok=cycle,tries,retry_s,ok   # 12.5=(20-15)/(1.4-1)
    def run(s,r,n):
        extra=r.geometric(1/s.tries,n)-1
        return ((s.cycle*r.triangular(.8,1,1.2,n)).sum()+s.retry_s*extra.sum())/60
def simulate(m,stations=(),mode="manual",setup=3.,auto_move=False,nmin=1,robot=None,seed=0,trace=None,mscale=1.):
    """mode: manual | hybrid(인력 2인조와 로봇 병행) | first(전담 1인+로봇 선행 후 2인조 마무리).
    setup: 스테이션당 재배치 시간. auto_move=False면 인력조가 재배치를 수행."""
    r=np.random.default_rng(seed); env=simpy.Environment(); crew=simpy.PriorityResource(env,1); robot=robot or Robot()
    st=[s for s in stations if len(s["bolts"])>=nmin] if mode!="manual" else []
    taken=np.zeros(len(m["mem"]),bool); fleets={}
    for s in st:
        b=s["bolts"][~taken[s["bolts"]]]; taken[b]=True
        if len(b)>=nmin: fleets.setdefault(s["platform"],[]).append(b)
        else: taken[b]=False
    if "mi" not in m:                                  # 부재 색인은 한 번만 계산
        nmz,m["mi"]=np.unique(m["mem"],return_inverse=True); m["nm"]=[str(x) for x in nmz]
        m["nom"]=dict(zip(m["nm"],np.bincount(m["mi"]).tolist()))
    nom=m["nom"]
    pok=r.beta(robot.ok[0]+.5,robot.ok[1]-robot.ok[0]+.5); busy=dict(crew=0.,robot=0.); done=[0]; log=lambda *a: trace.append(a) if trace is not None else None
    def manual(mem,n):
        k=m["members"][mem]; t=(tri(r,BOLT[k])*n/REF[k]+tri(r,MOVE[k]))*mscale
        with crew.request(priority=1) as q:
            yield q; a=env.now; yield env.timeout(t); busy["crew"]+=t; done[0]+=n; log("인력",a,env.now,mem,n)
    def crew_plan(tasks):
        for t in tasks: yield env.process(manual(*t))
    def rob(name,sts,fails):
        for b in sts:
            if auto_move or mode=="first": yield env.timeout(setup)
            else:
                with crew.request(priority=0) as q:
                    yield q; a=env.now; yield env.timeout(setup); busy["crew"]+=setup; log("셋업",a,env.now,name,0)
            t=robot.run(r,len(b)); a=env.now; yield env.timeout(t); busy["robot"]+=t; log(name,a,env.now,"",len(b))
            f=b[r.random(len(b))>pok]; done[0]+=len(b)-len(f)
            for x in f: fails.append(m["nm"][m["mi"][x]])
    order={"COLUMN":0,"GIRDER":1,"BEAM":2}
    def main():
        cnt={m["nm"][i]:int(c) for i,c in enumerate(np.bincount(m["mi"][~taken],minlength=len(m["nm"]))) if c}
        todo=sorted(cnt.items(),key=lambda t:(order.get(m["members"][t[0]],9),t[0])); fails=[]
        rs=[env.process(rob(k,v,fails)) for k,v in fleets.items()]
        if mode=="first":
            yield simpy.AllOf(env,rs); main.t1=env.now
        c=env.process(crew_plan(todo)); yield simpy.AllOf(env,rs+[c])
        agg={}
        for x in fails: agg[x]=agg.get(x,0)+1
        yield env.process(crew_plan(sorted(agg.items())))
    main.t1=0.; env.run(env.process(main())); T=env.now
    ph=(main.t1*1*max(1,len(fleets))+(T-main.t1)*2)/60 if mode=="first" else T*2/60
    return dict(T=T,person_h=ph,crew_util=busy["crew"]/T,robot_util=busy["robot"]/T/max(1,len(fleets)),share=taken.mean(),n_st=sum(map(len,fleets.values())),done=done[0])
