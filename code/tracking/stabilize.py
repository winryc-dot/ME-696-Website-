import cv2,numpy as np,sys,json
from config import CFG
def transforms(path,ref_t=12.0,ds=0.5):
    cap=cv2.VideoCapture(path); fps=cap.get(cv2.CAP_PROP_FPS); grays=[]
    while True:
        ok,fr=cap.read()
        if not ok: break
        g=cv2.cvtColor(cv2.resize(fr,None,fx=ds,fy=ds,interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY); grays.append(g)
    n=len(grays); rel=[np.eye(3)]   # rel[k]: maps frame k coords -> frame k-1 coords
    for k in range(1,n):
        a,b=grays[k-1],grays[k]
        p=cv2.goodFeaturesToTrack(b,400,0.01,8)
        if p is None: rel.append(np.eye(3)); continue
        q,st,_=cv2.calcOpticalFlowPyrLK(b,a,p,None,winSize=(21,21),maxLevel=3)
        good=st.ravel()==1
        M,inl=cv2.estimateAffinePartial2D(p[good],q[good],method=cv2.RANSAC,ransacReprojThreshold=1.5)
        if M is None: M=np.array([[1,0,0],[0,1,0]],float)
        A=np.vstack([M,[0,0,1]]); A[:2,2]/=ds; rel.append(A)
    r=int(round(ref_t*fps)); T=[None]*n; T[r]=np.eye(3)      # T[k]: frame k -> reference frame r
    for k in range(r+1,n): T[k]=T[k-1]@rel[k]
    for k in range(r-1,-1,-1): T[k]=T[k+1]@np.linalg.inv(rel[k+1])
    return T,fps,n
if __name__=='__main__':
    i=int(sys.argv[1]); c=CFG[i]; T,fps,n=transforms('/mnt/user-data/uploads/'+c['f'])
    np.save(f'T{i}.npy',np.array(T)); tr=np.array([t[:2,2] for t in T]); sc=np.array([np.hypot(t[0,0],t[1,0]) for t in T])
    print(i,'n',n,'shift range x',tr[:,0].min().round(),tr[:,0].max().round(),'y',tr[:,1].min().round(),tr[:,1].max().round(),'scale',sc.min().round(3),sc.max().round(3))
