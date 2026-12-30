import sys; sys.path.insert(0,'.')
import json,numpy as np,pandas as pd,hospital,ifc_reader,des,real_bim as rb
D={}
for n in('digitalhub','clinic'): D[n]=[len(s['b']) for s in json.load(open(f'viewer/{n}/run.json'))['stations']]
m,S,A,ob,deck=hospital.case(sys.argv[1],'hospital_base'); n=np.array([len(x['bolts']) for x in S]); f=np.array([x['xyz'][2] for x in S]); D['hospital']=n
for fl in sorted(ob): D[f'L{fl:.0f}']=n[f==fl]
sv=dict(digitalhub=21.7,clinic=31.2,hospital=25.7,L6=23.0,L11=29.3,L16=27.0,L21=25.6)
r=[]
for k,v in D.items():
    v=np.sort(np.array(v))[::-1]; c=v.cumsum()/v.sum(); r.append(dict(k=k,save=sv[k],mean=v.mean(),med=np.median(v),ge4=v[v>=4].sum()/v.sum(),ge5=v[v>=5].sum()/v.sum(),ge6=v[v>=6].sum()/v.sum(),top25=c[len(v)//4-1],mean_top25=v[:len(v)//4].mean(),half=(np.searchsorted(c,.5)+1)/ (v.sum()/2), dens_half=v.sum()/2/(np.searchsorted(c,.5)+1)))
d=pd.DataFrame(r); print(d.round(2).to_string()); print(d.drop(columns='k').corr()['save'].round(2).to_string())
q=d[d.k!='hospital']; print('6 layouts r',np.corrcoef(q.save,q.dens_half)[0,1],np.corrcoef(q.save,q['mean'])[0,1])
b=pd.DataFrame(A); print(m['pos'][:,2].min())
