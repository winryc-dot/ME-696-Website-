# Render the tracked video (ruler-locked crop, outline, path, readouts, inset) and write the position CSV.
import cv2,numpy as np,sys,json,subprocess
from config import CFG, path
i=int(sys.argv[1]); c=CFG[i]; H=c['h']; PERIOD=c['period']; PEAK=str(c['peak']) if c['peak'] else 'none'
d=json.load(open(f'trk{i}.json')); R=d['rows']; fps=d['fps']; px=d['pxmm']; SURF=d['surf']
f=path(c['robot']); W=np.load(f'W{i}.npy')
ok=[r for r in R if r['det']]; xs=np.array([r['c'][0] for r in ok])
CW,CH,S=720,404,1.5; cx=(xs.min()+xs.max())/2; cy=SURF-40
x0=int(np.clip(cx-CW/2,0,1920-CW)); y0=int(np.clip(cy-CH/2,0,1080-CH))
def box(img,lines,x,y,font=0.55):
    for j,(txt,col) in enumerate(lines):
        (w,h),_=cv2.getTextSize(txt,cv2.FONT_HERSHEY_SIMPLEX,font,1)
        cv2.rectangle(img,(x,y+j*24-17),(x+w+10,y+j*24+7),(20,20,24),-1); cv2.putText(img,txt,(x+5,y+j*24),cv2.FONT_HERSHEY_SIMPLEX,font,col,1,cv2.LINE_AA)
Wd,Hd=int(CW*S),int(CH*S)
out=f'robot_height{i}_{H}mm.mp4'
ff=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s',f'{Wd}x{Hd}','-r',str(fps),'-i','-','-vf','format=yuv420p','-c:v','libx264','-preset','veryfast','-crf','24','-movflags','+faststart',out],stdin=subprocess.PIPE)
cap=cv2.VideoCapture(f); last=None; origin=None; rows=[]; trail=[]; poster=None
for k,r in enumerate(R):
    okk,fr=cap.read()
    if not okk: break
    st=cv2.warpAffine(fr,W[k],(1920,1080),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP,borderMode=cv2.BORDER_REPLICATE)
    big=cv2.resize(st[y0:y0+CH,x0:x0+CW],(Wd,Hd),interpolation=cv2.INTER_CUBIC); t=k/fps
    if r['det']: last=r
    info=[(f'HEIGHT {i}: magnet {H} mm below the robot',(240,240,240)),(f't = {t:5.1f} s    magnet turns {t/PERIOD:4.2f}',(240,240,240))]
    if last is not None:
        c=np.array(last['c'])
        if origin is None: origin=c.copy()
        xmm=-(c[0]-origin[0])/px; zmm=-(c[1]-origin[1])/px
        rows.append([round(t,3),round(xmm,3),round(zmm,3),round(last['ang'],1),last['area'],int(r['det'])])
        p=((c-[x0,y0])*S).astype(int); trail.append(tuple(p)); trail=trail[-400:]
        for a,b in zip(trail[:-1],trail[1:]):
            if abs(a[0]-b[0])+abs(a[1]-b[1])<90: cv2.line(big,a,b,(0,220,255),2,cv2.LINE_AA)
        col=(0,220,255) if r['det'] else (120,120,120)
        hull=((np.array(last['hull'])-[x0,y0])*S).astype(np.int32)
        cv2.polylines(big,[hull],True,col,2,cv2.LINE_AA)
        lx,ly=p[0]+30,p[1]-70
        box(big,[(f'({xmm:+.1f}, {zmm:+.1f}) mm',col)],int(np.clip(lx,10,Wd-170)),int(max(ly,150)),0.55)
        info.append((f'x {xmm:+.2f} mm   z {zmm:+.2f} mm   axis {last["ang"]:+4.0f} deg',(0,220,255)))
    info.append(((f'peak field from the sensor at this height: {PEAK} mT') if PEAK[0].isdigit() else 'peak field: no sensor recording for this height',(140,200,255)))
    box(big,info,12,30)
    L=int(px*S*5); cv2.line(big,(20,Hd-34),(20+L,Hd-34),(240,240,240),3); cv2.putText(big,'5 mm',(28+L,Hd-28),cv2.FONT_HERSHEY_SIMPLEX,0.5,(240,240,240),1,cv2.LINE_AA)
    txt='EXPERIMENT | robot tracked automatically | view locked to the ruler'
    (tw,_),_=cv2.getTextSize(txt,cv2.FONT_HERSHEY_SIMPLEX,0.45,1); cv2.rectangle(big,(Wd-tw-22,Hd-24),(Wd-6,Hd-4),(20,20,24),-1); cv2.putText(big,txt,(Wd-tw-16,Hd-9),cv2.FONT_HERSHEY_SIMPLEX,0.45,(230,230,230),1,cv2.LINE_AA)
    ins=cv2.resize(fr,(288,162)); A=np.vstack([W[k],[0,0,1]])
    q=np.array([[x0,y0,1],[x0+CW,y0,1],[x0+CW,y0+CH,1],[x0,y0+CH,1]],float)@A.T
    cv2.polylines(ins,[(q[:,:2]*288/1920).astype(np.int32)],True,(0,220,255),1); cv2.rectangle(ins,(0,0),(287,161),(240,240,240),1)
    big[10:172,Wd-298:Wd-10]=ins
    if k==int(len(R)*0.6): poster=big.copy()
    ff.stdin.write(big.tobytes())
ff.stdin.close(); ff.wait()
cv2.imwrite(f'robot_height{i}_{H}mm.jpg',poster,[cv2.IMWRITE_JPEG_QUALITY,82])
with open(f'track_height{i}_{H}mm.csv','w') as fo:
    fo.write(f'# Height {i}: magnet {H} mm below the robot. x (along the ruler, toward larger numbers), z (up in the camera view): robot centroid from its first tracked position, in mm, view locked to the ruler ({px:.2f} px/mm from its 1 mm ticks); axis: principal-axis angle of the silhouette; detected=0: last position held\ntime_s,x_mm,z_mm,axis_deg,area_px,detected\n')
    for q in rows: fo.write(','.join(map(str,q))+'\n')
print(i,'done',len(rows))
