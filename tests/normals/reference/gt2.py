import numpy as np, time
from scipy.spatial import cKDTree
import nrmlib as L
d=np.load("gt_stage1.npz"); xyz=d["xyz"]; gt=d["gt"]; lab=d["labels"].copy(); n=len(xyz)
Ng=np.zeros((n,3))
def local_fit(ids):
    p=xyz[ids]; t=cKDTree(p); k=min(150,len(ids))
    out=np.empty((len(ids),3))
    for i in range(0,len(ids),100000):
        _,ix=t.query(p[i:i+100000],k=k,workers=-1); w,v,_=L._cov_eig(p[ix]); out[i:i+100000]=v[:,:,0]
    return out
for l in np.unique(lab[lab>=0]):
    ids=np.where(lab==l)[0]; Ng[ids]=local_fit(ids)
print("labeled",(lab>=0).mean())
# assign unlabeled points near labeled surfaces (edges) by plane distance
tree=cKDTree(xyz); un=np.where(lab<0)[0]
dist,ix=tree.query(xyz[un],k=40,workers=-1)
cl=lab[ix]; valid=(cl>=0)&(dist<0.05)
pd=np.abs(((xyz[un][:,None,:]-xyz[ix])*Ng[ix]).sum(2)); pd[~valid]=np.inf
b=pd.argmin(1); r=np.arange(len(un)); ok=pd[r,b]<0.002
lab[un[ok]]=cl[r,b][ok]; Ng[un[ok]]=Ng[ix[r,b][ok]]
print("after edge assign labeled",(lab>=0).mean())
# orientation GT: per label, majority toward sensor
tt,T=L.load_traj("/mnt/user-data/uploads/pokus/presovx_traj.las")
X0,Y0,Z0=-261310.0,-1208700.0,270.0; T=T-np.array([X0,Y0,Z0])
S=L.sensor_positions(gt,tt,T); print(L.validate_time_base(gt,tt,S,xyz))
ray=S-xyz; ray/=np.linalg.norm(ray,axis=1,keepdims=True)
for l in np.unique(lab[lab>=0]):
    ids=np.where(lab==l)[0]
    # align local normals to label mean direction first, then majority vote toward sensor
    ref=Ng[ids[0]]; s=np.sign(Ng[ids]@ref); s[s==0]=1; Ng[ids]*=s[:,None]
    vote=np.sign((Ng[ids]*ray[ids]).sum(1)).mean()
    if vote<0: Ng[ids]*=-1
    frac=((Ng[ids]*ray[ids]).sum(1)>0).mean()
    print(l,len(ids),"mean n",Ng[ids].mean(0).round(2),"frac pointing to sensor %.4f"%frac)
# edge distance
m=lab>=0; li=np.where(m)[0]; t2=cKDTree(xyz[li])
dd,ix=t2.query(xyz[li],k=60,distance_upper_bound=0.2,workers=-1)
ed=np.full(len(li),0.2)
for j in range(60):
    v=np.isfinite(dd[:,j]); jj=np.minimum(ix[:,j],len(li)-1); other=v&(lab[li[jj]]!=lab[li]); upd=other&(dd[:,j]<ed); ed[upd]=dd[upd,j]
edge=np.full(n,np.nan); edge[li]=ed
print("edge dist pct",np.percentile(ed,[1,5,10,25,50]).round(3))
np.savez("gt.npz",xyz=xyz,gt=gt,lab=lab,Ng=Ng,edge=edge,S=S)
