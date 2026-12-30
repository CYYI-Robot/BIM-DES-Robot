"""How the split of work and a wrong guess of the relocation time affect the saving (ceiling drilling, three buildings).
usage: python plan_robustness.py <DigitalHub/Version_2 folder> <folder with Clinic_*.ifc> <hospital folder>
Writes real/P1_split.csv (crew, robot everywhere, simple rule, best split) and real/P2_wrong_guess.csv (planned vs actual relocation time)."""
import sys,numpy as np,pandas as pd,shapely
from multiprocessing import Pool
import real_bim as rb,second_building as sb,ifc_reader,des,drill
from experiments import best,rank,fleet,_run
N=200; SEED=5000; S_=(1,3,5,8)
def cases(dh,cl,ho=None):
    lv,slab,ob,*_=rb.prepare(dh); m=ifc_reader.read("real/digitalhub_anchors_1.0.ifc"); des.simulate(m); yield "digitalhub",m,rb.stations(m,ob["칸막이 전"],slab)
    slab,hard,beams,*_=sb.load(cl); m=ifc_reader.read("real/clinic_base.ifc"); des.simulate(m); yield "clinic",m,rb.stations(m,{0.:(rb.section(hard,1.5),rb.section(hard+beams,4.17))},slab)
    if ho:
        import hospital; m,S,*_=hospital.case(ho,"hospital_base"); yield "hospital",m,S
def T(pool,m,st,s,auto): return np.array([r["T"] for r in pool.map(_run,[dict(m=m,stations=fleet(st,1),mode="hybrid" if st else "manual",setup=s,auto_move=auto,robot=drill.ROB,seed=SEED+i) for i in range(N)],chunksize=8)])
def main(dh,cl,ho=None):
    pool=Pool(); A=[]; B=[]
    for nm,m,S in cases(dh,cl,ho):
        n=np.array([len(x["bolts"]) for x in S]); man=T(pool,m,[],1,False); print(nm,"positions",len(S),"anchors",len(m["mem"]),"reached",n.sum(),"manual",man.mean(),flush=True)
        def add(plan,st,s,auto):
            t=T(pool,m,st,s,auto); d=100*(1-t/man); A.append(dict(building=nm,plan=plan,setup=s,auto=auto,visits=len(st),share=sum(len(x["bolts"]) for x in st)/len(m["mem"]),saving=100*(1-t.mean()/man.mean()),lo=np.quantile(d,.05),hi=np.quantile(d,.95)))
        plans={}
        for s in S_:
            for auto in(False,True):
                b=best(pool,m,S,s,1,auto,drill.ROB); P=rank(m,S,b["vs"],drill.ROB)[:b["K"]]; add("best",P,s,auto); add("all",S,s,auto)
                if not auto: plans[s]=P
            r=[x for x in rank(m,S,s,drill.ROB) if len(x["bolts"])*drill.SEC>s]; add("rule",r,s,False)      # visit only if the crew needs longer for the anchors than for the move
        for p in S_:
            for a in S_: t=T(pool,m,plans[p],a,False); B.append(dict(building=nm,planned=p,actual=a,visits=len(plans[p]),saving=100*(1-t.mean()/man.mean())))
    a=pd.DataFrame(A); b=pd.DataFrame(B); a.to_csv("real/P1_split.csv",index=False); b.to_csv("real/P2_wrong_guess.csv",index=False)
    print(a.round(2).to_string()); print(b.pivot_table(index=["building","planned"],columns="actual",values="saving").round(1).to_string())
if __name__=="__main__": main(*sys.argv[1:4])
