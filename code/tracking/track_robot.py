# Find the robot in every ruler-locked frame. Robot = grey pixels clearly darker than the per-pixel median
# background (low saturation, so the blue-tinted reflection in the clear sheet is left out), merged within 1.6 mm.
import cv2,numpy as np,sys,json
from config import CFG, path, px_per_mm, find_tick_row
i=int(sys.argv[1]); c=CFG[i]; SURF=c['surf']
f=path(c['robot']); W=np.load(f'W{i}.npy')
_cap=cv2.VideoCapture(f); _cap.set(1,int(_cap.get(7))//2); _ok,_fr=_cap.read(); _g=cv2.cvtColor(_fr,cv2.COLOR_BGR2GRAY).astype(float)
G=dict(pxmm=round(px_per_mm(_g,find_tick_row(_g)),3))
cap=cv2.VideoCapture(f); fps=cap.get(5); ya,yb=SURF-140,SURF+60
band=[];k=0
while True:
    ok,fr=cap.read()
    if not ok: break
    st=cv2.warpAffine(fr,W[k],(1920,1080),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP,borderMode=cv2.BORDER_REPLICATE)
    band.append(st[ya:yb].copy()); k+=1
band=np.array(band); V=np.array([cv2.cvtColor(b,cv2.COLOR_BGR2HSV)[...,2] for b in band])
bg=np.median(V[::2],0).astype(np.float32); bgc=np.median(band[::2],0).astype(np.float32)
rows=[]; prev=None; lost=0
for k in range(len(band)):
    hs=cv2.cvtColor(band[k],cv2.COLOR_BGR2HSV); Vk=hs[...,2].astype(np.float32); dc=np.linalg.norm(band[k].astype(np.float32)-bgc,axis=2); m=((dc>40)&(bg-Vk>30)&(hs[...,1]<75)&((Vk>60)|(bg>175))).astype(np.uint8)
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8)); m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((9,9),np.uint8))
    nn,lab,st,cen=cv2.connectedComponentsWithStats(m); best=None
    for j in range(1,nn):
        a=st[j,4]; bot=st[j,1]+st[j,3]
        if a<60 or a>15000 or cen[j][1]>140+25 or st[j,0]<60 or st[j,0]+st[j,2]>1860: continue
        dd=0 if prev is None else np.hypot(*(cen[j]-prev))
        if prev is not None and dd>(250 if lost>10 else 100): continue
        sc=a-4*dd
        if best is None or sc>best[0]: best=(sc,j)
    if best:
        j=best[1]; R=1.6*G['pxmm']
        sel=[q for q in range(1,nn) if st[q,4]>=25 and np.hypot(*(cen[q]-cen[j]))<R and cen[q][1]<140+40]
        mk=np.isin(lab,sel).astype(np.uint8); ys,xs=np.where(mk); pts=np.stack([xs,ys+ya],1).astype(np.float32)
        mu=cv2.moments(mk); ang=-0.5*np.degrees(np.arctan2(2*mu['mu11'],mu['mu20']-mu['mu02']))
        cc=np.array([mu['m10']/mu['m00'],mu['m01']/mu['m00']])
        c=np.array([cc[0],cc[1]+ya]); prev=cc.copy(); lost=0
        rows.append(dict(t=k/fps,c=c.tolist(),area=int(mk.sum()),ang=float(ang),hull=cv2.convexHull(pts).reshape(-1,2).tolist(),det=1))
    else:
        lost+=1; rows.append(dict(t=k/fps,det=0))
json.dump(dict(fps=fps,surf=SURF,pxmm=G['pxmm'],rows=rows),open(f'trk{i}.json','w'))
ok=[r for r in rows if r['det']]; xs=np.array([r['c'][0] for r in ok]); ar=np.array([r['area'] for r in ok])
print(i,'frames',len(rows),'det',len(ok),'x first',xs[:5].round(),'x last',xs[-5:].round(),'min/max',xs.min().round(),xs.max().round(),'area med',np.median(ar),ar.min(),ar.max())
