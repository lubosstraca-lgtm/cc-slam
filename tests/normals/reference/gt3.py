import numpy as np
from scipy.spatial import cKDTree
g=dict(np.load("gt.npz")); xyz=g["xyz"]; lab=g["lab"].copy(); Ng=g["Ng"].copy()
tree=cKDTree(xyz)
for it in range(8):
    un=np.where(lab<0)[0]
    dist,ix=tree.query(xyz[un],k=20,workers=-1)
    cl=lab[ix]; valid=(cl>=0)&(dist<0.03)
    pd=np.abs(((xyz[un][:,None,:]-xyz[ix])*Ng[ix]).sum(2)); pd[~valid]=np.inf
    b=pd.argmin(1); r=np.arange(len(un)); ok=pd[r,b]<0.003
    lab[un[ok]]=cl[r,b][ok]; Ng[un[ok]]=Ng[ix[r,b][ok]]
    print(it,ok.sum(),(lab>=0).mean())
    if ok.sum()==0: break
m=lab>=0; li=np.where(m)[0]; t2=cKDTree(xyz[li])
dd,ix=t2.query(xyz[li],k=60,distance_upper_bound=0.2,workers=-1)
ed=np.full(len(li),0.2)
for j in range(60):
    v=np.isfinite(dd[:,j]); jj=np.minimum(ix[:,j],len(li)-1); other=v&(lab[li[jj]]!=lab[li]); upd=other&(dd[:,j]<ed); ed[upd]=dd[upd,j]
edge=np.full(len(xyz),np.nan); edge[li]=ed
print("edge dist pct",np.percentile(ed,[0.5,1,2,5,10]).round(3), "n<2cm",(ed<0.02).sum(),"n<5cm",(ed<0.05).sum())
g.update(lab=lab,Ng=Ng,edge=edge); np.savez("gt.npz",**g)
