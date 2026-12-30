"""BIM -> DES 모델 생성기.
입력: ifc_reader.read()의 작업점, 로봇 위치 집합, 작업 배분, 공종 프로파일
출력: 활동·선후행·자원으로 된 명시적 모델(JSON으로 저장 가능). 아래 execute()는 공종을 모르는 범용 해석기다."""
import json,collections,numpy as np,simpy,des
def support_rank(edges):
    """IFC 접합 관계(지지 부재 -> 설치 부재) 그래프에서 부재의 깊이. 순환이 있으면 오류."""
    kids=collections.defaultdict(set); deg=collections.Counter(); nodes=set()
    for a,b in set(edges):
        nodes|={a,b}
        if b not in kids[a]: kids[a].add(b); deg[b]+=1
    q=[n for n in nodes if not deg[n]]; rank={n:0 for n in q}; seen=0
    while q:
        a=q.pop(); seen+=1
        for b in kids[a]:
            rank[b]=max(rank.get(b,0),rank[a]+1); deg[b]-=1
            if not deg[b]: q.append(b)
    if seen!=len(nodes): raise ValueError("지지 관계에 순환이 있습니다")
    return rank
def profile(kinds,robot):
    """공종 프로파일. 공종마다 달라지는 값은 여기에만 있다."""
    return dict(crew={k:dict(work=des.BOLT[k],ref=des.REF[k],move=des.MOVE[k]) for k in kinds},
                robot=dict(cycle=robot.cycle,tries=robot.tries,retry_s=robot.retry_s,ok=robot.ok))
def generate(m,plan,prof,setup,relocation="attended",crew_start="parallel"):
    """plan: 로봇에 맡긴 위치 목록[{xyz,bolts,platform}]. relocation: attended | autonomous. crew_start: parallel | after_robot"""
    A=[];E=[]; R={"crew":1}; add=lambda **k:(A.append(dict(id=f"a{len(A):05d}",**k)),A[-1]["id"])[1]
    rank=support_rank(m["edges"]); taken=np.zeros(len(m["mem"]),bool); last={}; robot_work=[]
    for s in plan:                                                             # 규칙 1: 로봇 위치 -> 재배치 + 작업
        b=s["bolts"][~taken[s["bolts"]]]
        if not len(b): continue
        taken[b]=True; r=s["platform"]; R[r]=1; pts=[int(i) for i in b]
        res=[r]+(["crew"] if relocation=="attended" and crew_start=="parallel" else [])
        mv=add(type="RELOCATE",res=res,prio=0,dur=["const",setup],points=[],xyz=[float(v) for v in s["xyz"]])
        wk=add(type="ROBOT_WORK",res=[r],prio=0,dur=["cycles",len(b)],points=pts)
        E.append((mv,wk))
        if r in last: E.append((last[r],mv))                                   # 규칙 2: 한 로봇은 한 위치씩
        last[r]=wk; robot_work.append(wk)
    left=collections.defaultdict(list)
    for i in np.where(~taken)[0]: left[str(m["mem"][i])].append(int(i))
    prev=None                                                                  # 규칙 3: 남은 작업점 -> 부재별 인력 작업, 지지 관계 순
    for x in sorted(left,key=lambda x:(rank[m["guid"][x]],x)):
        c=add(type="CREW_WORK",res=["crew"],prio=1,dur=["member",m["members"][x],len(left[x])],points=left[x],member=x,guid=m["guid"][x])
        if prev: E.append((prev,c))
        elif crew_start=="after_robot": E+= [(w,c) for w in last.values()]
        prev=c
    A.append(dict(id="rework",type="REWORK",res=["crew"],prio=1,dur=["failed"],points=[]))   # 규칙 4: 실패한 작업점은 실행 중에 인력 작업으로 생성
    E+=[(w,"rework") for w in list(last.values())+([prev] if prev else [])]
    return dict(activities=A,arcs=E,resources=R,profile=prof,n_points=len(m["mem"]),
                point_guid=[str(g) for g in m["pid"]],point_member=[str(x) for x in m["mem"]],members={k:str(v) for k,v in m["members"].items()})
def check(M):
    """실행 전 구조 검사. 문제 목록을 돌려준다(비어 있으면 통과)."""
    bad=[]; ids=[a["id"] for a in M["activities"]]; S=set(ids); c=collections.Counter(p for a in M["activities"] for p in a["points"])
    if len(S)!=len(ids): bad.append("중복 활동")
    if set(c)!=set(range(M["n_points"])): bad.append("빠진 작업점")
    if any(v>1 for v in c.values()): bad.append("중복 배정된 작업점")
    if any(r not in M["resources"] for a in M["activities"] for r in a["res"]) or any(not a["res"] for a in M["activities"]): bad.append("정의되지 않은 자원")
    if any(a not in S or b not in S for a,b in M["arcs"]): bad.append("끊긴 선후행"); return bad
    deg=collections.Counter(b for _,b in M["arcs"]); nx=collections.defaultdict(list); [nx[a].append(b) for a,b in M["arcs"]]
    q=[i for i in ids if not deg[i]]; n=0
    while q:
        a=q.pop(); n+=1
        for b in nx[a]:
            deg[b]-=1
            if not deg[b]: q.append(b)
    if n!=len(ids): bad.append("순환 선후행")
    typ={a["id"]:a["type"] for a in M["activities"]}
    pre=collections.defaultdict(set); [pre[b].add(typ.get(a)) for a,b in M["arcs"]]
    if any(t=="ROBOT_WORK" and "RELOCATE" not in pre[i] for i,t in typ.items()): bad.append("재배치 없는 로봇 작업")
    return bad
def execute(M,seed=0,trace=None):
    """활동 네트워크를 그대로 실행하는 범용 해석기 (SimPy)"""
    r=np.random.default_rng(seed); env=simpy.Environment(); P=M["profile"]; q=P["robot"]; ok=q["ok"]
    res={k:simpy.PriorityResource(env,v) for k,v in M["resources"].items()}; busy=collections.Counter(); done=[0]; fails=[]
    pok=r.beta(ok[0]+.5,ok[1]-ok[0]+.5); rob=des.Robot(q["cycle"],q["tries"],q["retry_s"],q["ok"]); fin={a["id"]:env.event() for a in M["activities"]}
    pre=collections.defaultdict(list); [pre[b].append(fin[a]) for a,b in M["arcs"]]
    def member(k,n): c=P["crew"][k]; return des.tri(r,c["work"])*n/c["ref"]+des.tri(r,c["move"])
    def use(a,t):
        qs=[res[x].request(priority=a["prio"]) for x in a["res"]]
        for z in qs: yield z
        s=env.now; yield env.timeout(t)
        for x,z in zip(a["res"],qs): res[x].release(z); busy[x]+=t
        if trace is not None: trace.append((a["type"],a["id"],"+".join(a["res"]),s,env.now,len(a["points"])))
    def act(a):
        if pre[a["id"]]: yield simpy.AllOf(env,pre[a["id"]])
        d=a["dur"]
        if d[0]=="failed":
            for x,n in sorted(collections.Counter(M["point_member"][i] for i in fails).items()): yield from use(a,member(M["members"][x],n)); done[0]+=n
        else:
            yield from use(a,d[1] if d[0]=="const" else rob.run(r,d[1]) if d[0]=="cycles" else member(d[1],d[2]))
            if a["type"]=="ROBOT_WORK": f=[i for i,u in zip(a["points"],r.random(len(a["points"]))) if u>pok]; fails.extend(f); done[0]+=len(a["points"])-len(f)
            else: done[0]+=len(a["points"])
        fin[a["id"]].succeed()
    for a in M["activities"]: env.process(act(a))
    env.run(); assert all(e.triggered for e in fin.values()); return dict(T=env.now,done=done[0],busy=dict(busy))
def bounds(M,setup=None):
    """평균 소요시간으로 계산한 자원 부하 하한(분). 어떤 실행 순서에서도 이보다 짧을 수 없다."""
    P=M["profile"]; q=P["robot"]; load=collections.Counter(); mean=lambda t:sum(t)/3
    for a in M["activities"]:
        d=a["dur"]
        if d[0]=="failed": continue
        t=d[1] if d[0]=="const" else d[1]*(q["cycle"]+q["retry_s"]*(q["tries"]-1))/60 if d[0]=="cycles" else mean(P["crew"][d[1]]["work"])*d[2]/P["crew"][d[1]]["ref"]+mean(P["crew"][d[1]]["move"])
        for x in a["res"]: load[x]+=t
    return dict(load)
def save(M,path): json.dump(M,open(path,"w"),ensure_ascii=False)
def run(m,stations=(),mode="manual",setup=3.,auto_move=False,robot=None,seed=0,mscale=1.):
    """실험용 진입점: 배분안 하나를 모델로 생성 -> 구조 검사 -> 실행. 결과 형식은 des.simulate와 같다."""
    robot=robot or des.Robot(); ded=mode=="first"; plan=list(stations) if mode!="manual" else []
    P=profile(sorted(set(m["members"].values())),robot)
    if mscale!=1: P["crew"]={k:dict(work=[x*mscale for x in v["work"]],ref=v["ref"],move=[x*mscale for x in v["move"]]) for k,v in P["crew"].items()}
    M=generate(m,plan,P,setup,"autonomous" if auto_move else "attended","after_robot" if ded else "parallel"); bad=check(M)
    if bad: raise ValueError(bad)
    tr=[]; o=execute(M,seed,tr); T=o["T"]; k=len(M["resources"])-1; n=sum(len(a["points"]) for a in M["activities"] if a["type"]=="ROBOT_WORK"); t1=max([e[4] for e in tr if e[0]=="ROBOT_WORK"],default=0.)
    rb=sum(e[4]-e[3] for e in tr if e[0]=="ROBOT_WORK")
    return dict(T=T,person_h=(t1*max(1,k)+(T-t1)*2)/60 if ded else T*2/60,crew_util=o["busy"].get("crew",0)/T,robot_util=rb/T/max(1,k),share=n/M["n_points"],n_st=sum(a["type"]=="RELOCATE" for a in M["activities"]),done=o["done"])
