import cv2,numpy as np,sys,subprocess
from config import CFG
PEAK={1:40.6,2:27.7,3:14.8,4:8.1,5:5.9}
CW,CH=720,404; S=1.5
SHIFT={1:(60,-60),2:(40,-60),3:(140,-90),4:(140,-90),5:(140,-80)}   # crop centre offset from the robot's start point (px)
def redmask(img):
    hsv=cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
    return ((((hsv[...,0]<10)|(hsv[...,0]>165))&(hsv[...,1]>90)&(hsv[...,2]>70)).astype(np.float32))
def warp(fr,M): return cv2.warpAffine(fr,M[:2],(CW,CH),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(30,30,34))
def locked(fr,A,ref_mask,win):
    crop=warp(fr,A); m=redmask(crop)
    (dx,dy),resp=cv2.phaseCorrelate(ref_mask*win,m*win)
    if resp>0.05 and abs(dx)<120 and abs(dy)<120:
        A=np.array([[1,0,-dx],[0,1,-dy],[0,0,1]])@A; crop=warp(fr,A)
    return crop,A
def box(img,lines,x,y,font=0.55):
    for j,(txt,col) in enumerate(lines):
        (w,h),_=cv2.getTextSize(txt,cv2.FONT_HERSHEY_SIMPLEX,font,1)
        cv2.rectangle(img,(x,y+j*24-17),(x+w+10,y+j*24+7),(20,20,24),-1); cv2.putText(img,txt,(x+5,y+j*24),cv2.FONT_HERSHEY_SIMPLEX,font,col,1,cv2.LINE_AA)
def run(i,out_mp4):
    c=CFG[i]; T=np.load(f'T{i}.npy'); px=c['pxmm']; sx,sy=SHIFT[i]
    cx,cy=c['p0'][0]+sx,c['p0'][1]+sy
    Off=np.array([[1,0,-(cx-CW/2)],[0,1,-(cy-CH/2)],[0,0,1]])
    cap=cv2.VideoCapture('/mnt/user-data/uploads/'+c['f']); fps=cap.get(cv2.CAP_PROP_FPS); n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    r0=int(round(12.0*fps)); cap.set(cv2.CAP_PROP_POS_FRAMES,r0); ok,fr0=cap.read()
    ref=warp(fr0,Off@T[r0]); ref_mask=redmask(ref); win=cv2.createHanningWindow((CW,CH),cv2.CV_32F)
    # pass 1: board-locked background (75th percentile of brightness), so holes and print are not mistaken for the robot
    cap.set(cv2.CAP_PROP_POS_FRAMES,0); samples=[]; k=0; As=[]
    while True:
        ok,fr=cap.read()
        if not ok: break
        crop,A=locked(fr,Off@T[k],ref_mask,win); As.append(A)
        if k%8==0: samples.append(cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)[...,2])
        k+=1
    bgV=np.percentile(np.array(samples),75,axis=0).astype(np.float32)
    # pass 2: detect + render
    cap.set(cv2.CAP_PROP_POS_FRAMES,0); W,H=int(CW*S),int(CH*S)
    ff=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s',f'{W}x{H}','-r',str(fps),'-i','-','-vf','format=yuv420p','-c:v','libx264','-preset','veryfast','-crf','26','-movflags','+faststart',out_mp4],stdin=subprocess.PIPE)
    start=np.array([c['p0'][0]-(cx-CW/2), c['p0'][1]-(cy-CH/2)]); prev=start.copy(); last=None; lost=0; origin=None; rows=[]; trail=[]
    for k in range(len(As)):
        ok,fr=cap.read()
        if not ok: break
        crop=warp(fr,As[k]); hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV); V=hsv[...,2].astype(np.float32)
        m=((bgV-V>45)&(V<150)&(hsv[...,1]<120)).astype(np.uint8)
        m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8)); m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((7,7),np.uint8))
        nn,lab,st,cen=cv2.connectedComponentsWithStats(m); best=None; R=(150 if last is None else 90) if lost>15 or last is None else 30
        for j in range(1,nn):
            a=st[j,4]
            if a<70 or a>3000: continue
            d=np.hypot(*(cen[j]-prev))
            if d>R: continue
            sc=a-3*d
            if best is None or sc>best[0]: best=(sc,j)
        r=None
        if best:
            j=best[1]; ys,xs=np.where(lab==j); pts=np.stack([xs,ys],1).astype(np.float32)
            mu=cv2.moments((lab==j).astype(np.uint8)); ang=-0.5*np.degrees(np.arctan2(2*mu['mu11'],mu['mu20']-mu['mu02']))
            r=dict(c=cen[j].copy(),area=int(st[j,4]),ang=float(ang),hull=cv2.convexHull(pts).reshape(-1,2))
        if r is not None: prev=r['c']; last=r; lost=0
        else: lost+=1
        if last is not None and origin is None: origin=last['c'].copy()
        big=cv2.resize(crop,(W,H),interpolation=cv2.INTER_CUBIC); t=k/fps
        info=[(f'HEIGHT {i}: magnet {c["h"]} mm below the robot',(240,240,240)),(f't = {t:5.1f} s    magnet turns {t/7.0:4.2f}',(240,240,240))]
        if last is not None:
            xmm=(last['c'][0]-origin[0])/px; zmm=-(last['c'][1]-origin[1])/px
            rows.append([round(t,3),round(xmm,3),round(zmm,3),round(last['ang'],1),last['area'],int(r is not None)])
            trail.append(tuple((last['c']*S).astype(int))); trail=trail[-180:]
            for a,b in zip(trail[:-1],trail[1:]):
                if abs(a[0]-b[0])+abs(a[1]-b[1])<70: cv2.line(big,a,b,(0,220,255),2,cv2.LINE_AA)
            col=(0,220,255) if r is not None else (120,120,120)
            cv2.polylines(big,[(last['hull']*S).astype(np.int32)],True,col,2,cv2.LINE_AA)
            lx,ly=int(last['c'][0]*S)+28,int(last['c'][1]*S)-28
            box(big,[(f'({xmm:+.1f}, {zmm:+.1f}) mm',col)],min(lx,W-170),max(ly,130),0.55)
            info.append((f'x {xmm:+.2f} mm   z {zmm:+.2f} mm   axis {last["ang"]:+4.0f} deg',(0,220,255)))
        info.append((f'peak field at robot (sensor below it): {PEAK[i]} mT',(140,200,255)))
        box(big,info,12,30)
        L=int(px*S*2); cv2.line(big,(20,H-34),(20+L,H-34),(240,240,240),3); cv2.putText(big,'2 mm',(28+L,H-28),cv2.FONT_HERSHEY_SIMPLEX,0.5,(240,240,240),1,cv2.LINE_AA)
        txt='EXPERIMENT | robot tracked automatically | view locked to the sensor board'
        (tw,_),_=cv2.getTextSize(txt,cv2.FONT_HERSHEY_SIMPLEX,0.45,1); cv2.rectangle(big,(W-tw-22,H-24),(W-6,H-4),(20,20,24),-1); cv2.putText(big,txt,(W-tw-16,H-9),cv2.FONT_HERSHEY_SIMPLEX,0.45,(230,230,230),1,cv2.LINE_AA)
        ins=cv2.resize(fr,(288,162)); Minv=np.linalg.inv(As[k]); q=np.array([[0,0,1],[CW,0,1],[CW,CH,1],[0,CH,1]])@Minv.T
        cv2.polylines(ins,[(q[:,:2]*288/fr.shape[1]).astype(np.int32)],True,(0,220,255),1); cv2.rectangle(ins,(0,0),(287,161),(240,240,240),1)
        big[10:172,W-298:W-10]=ins
        ff.stdin.write(big.tobytes())
    ff.stdin.close(); ff.wait()
    with open(f'track_height{i}_{c["h"]}mm.csv','w') as f:
        f.write(f'# Height {i}: magnet {c["h"]} mm below the robot. x (along the board), z (up in the camera view): robot centroid from its first tracked position, in mm, view locked to the sensor board; axis: principal-axis angle of the silhouette; detected=0: last position held\ntime_s,x_mm,z_mm,axis_deg,area_px,detected\n')
        for r_ in rows: f.write(','.join(map(str,r_))+'\n')
    a=np.array(rows); print(i,'frames',len(As),'detected',int(a[:,5].sum()),'x pct',np.percentile(a[:,1],[2,50,98]).round(2),'z pct',np.percentile(a[:,2],[2,50,98]).round(2))
if __name__=='__main__': run(int(sys.argv[1]),sys.argv[2])
