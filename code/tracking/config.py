import cv2,numpy as np,sys,json
CFG={1:dict(f='Height_1.mov',h=44,p0=(1047,552),pxmm=14.3),2:dict(f='Height_2.mov',h=48,p0=(1210,422),pxmm=14.6),
     3:dict(f='Height_3.mov',h=52,p0=(1290,390),pxmm=14.8),4:dict(f='Height_4.mov',h=56,p0=(1200,457),pxmm=15.0),5:dict(f='Height_5.MOV',h=60,p0=(1190,532),pxmm=14.8)}
def detect(fr,prev,R=(170,110,60)):
    x0,y0=int(prev[0]),int(prev[1]); xa,xb,ya,yb=max(0,x0-R[0]),x0+R[0],max(0,y0-R[1]),y0+R[2]
    roi=fr[ya:yb,xa:xb]; hsv=cv2.cvtColor(roi,cv2.COLOR_BGR2HSV)
    m=((hsv[...,2]<128)&(hsv[...,1]<105)).astype(np.uint8)
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8)); m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    n,lab,st,cen=cv2.connectedComponentsWithStats(m)
    best=None
    for k in range(1,n):
        a=st[k,4]
        if a<120 or a>8000: continue
        c=cen[k]+[xa,ya]; d=np.hypot(*(c-np.array(prev)))
        sc=a-2*d
        if best is None or sc>best[0]: best=(sc,k,c,a)
    if best is None: return None
    _,k,c,a=best; ys,xs=np.where(lab==k); pts=np.stack([xs+xa,ys+ya],1).astype(np.float32)
    rect=cv2.minAreaRect(pts); hull=cv2.convexHull(pts)
    mu=cv2.moments((lab==k).astype(np.uint8)); ang=0.5*np.degrees(np.arctan2(2*mu['mu11'],mu['mu20']-mu['mu02']))
    return dict(c=c.tolist(),area=int(a),ang=float(-ang),hull=hull.reshape(-1,2).tolist(),bot=float(ys.max()+ya),top=float(ys.min()+ya),left=float(xs.min()+xa),right=float(xs.max()+xa))
def run(i):
    c=CFG[i]; cap=cv2.VideoCapture('/mnt/user-data/uploads/'+c['f']); fps=cap.get(cv2.CAP_PROP_FPS)
    # start search at t=12 s position, then go to frame 0 and track forward with a wider first search
    out=[]; prev=c['p0']; n=0; miss=0
    while True:
        ok,fr=cap.read()
        if not ok: break
        r=detect(fr,c['p0'],R=(120,95,45))
        if r: r['t']=n/fps; out.append(r)
        else: miss+=1; out.append(None)
        n+=1
    return out,fps,miss
if __name__=='__main__':
    i=int(sys.argv[1]); out,fps,miss=run(i)
    json.dump(dict(fps=fps,track=out),open(f'track{i}.json','w'))
    ok=[o for o in out if o]; xs=np.array([o['c'][0] for o in ok]); ys=np.array([o['c'][1] for o in ok]); ar=np.array([o['area'] for o in ok])
    print(i,'frames',len(out),'miss',miss,'fps',round(fps,2),'x range',xs.min().round(),xs.max().round(),'y range',ys.min().round(),ys.max().round(),'area med',np.median(ar),'min',ar.min(),'max',ar.max())
