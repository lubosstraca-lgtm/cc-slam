import numpy as np, time
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import nrmlib as L
d=np.load("sub_1cm.npz"); xyz=d["xyz"]; gt=d["gt"]
m=(xyz[:,2]>0.2)&(xyz[:,2]<6.5)          # drop ghost points below floor & roof seen through openings
xyz=xyz[m]; gt=gt[m]; n=len(xyz); print("pts",n)
t0=time.time(); tree=cKDTree(xyz)
N,curv,sig,nb=L.pca_normals(xyz,30,tree); print("pca",time.time()-t0)
k=12; dist,idx=tree.query(xyz,k=k,workers=-1)
rows=[];cols=[]
for j in range(1,k):
    q=idx[:,j]; good=(np.abs((N*N[q]).sum(1))>np.cos(np.radians(4)))&(np.abs(((xyz-xyz[q])*N).sum(1))<0.003)&(dist[:,j]<0.03)&(curv<0.003)&(curv[q]<0.003)
    r=np.where(good)[0]; rows.append(r); cols.append(q[r])
rows=np.concatenate(rows);cols=np.concatenate(cols)
_,lab=connected_components(coo_matrix((np.ones(len(rows)),(rows,cols)),shape=(n,n)),directed=False)
cnt=np.bincount(lab); big=np.where(cnt>=3000)[0]; print("comps>=3000:",len(big))
labels=np.full(n,-1); planes={}
for i,b in enumerate(big):
    s=np.where(lab==b)[0]; p=xyz[s]; c=p.mean(0); u,sv,vt=np.linalg.svd(p-c,full_matrices=False); nn=vt[2]
    r=(p-c)@nn; planes[i]=(c,nn); labels[s]=i
    print(i,len(s),"normal",nn.round(3),"rms mm",(np.sqrt((r**2).mean())*1000).round(2),"p99 mm",(np.percentile(np.abs(r),99)*1000).round(2), "bbox",p.min(0).round(1),p.max(0).round(1))
np.savez("gt_stage1.npz",xyz=xyz,gt=gt,labels=labels,N=N,curv=curv,sig=sig)
