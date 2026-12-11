# Read Bx, By, Bz off the TLx493D GUI screen recording 10 times a second (tesseract OCR on the value labels).
import cv2,numpy as np,subprocess,sys,re,os,tempfile
from config import CFG, path
i=int(sys.argv[1]); c=CFG[i]; f=path(c['sensor']); out=f"trial{i}_height{c['h']}mm_field.csv"; step=0.1
cap=cv2.VideoCapture(f); fps=cap.get(cv2.CAP_PROP_FPS); n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
rows_y=[(280,310),(539,569),(797,827)]
def ocr(img):
    g=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY); g=cv2.resize(g,None,fx=3,fy=3,interpolation=cv2.INTER_CUBIC)
    _,b=cv2.threshold(g,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
    p=tempfile.mktemp(suffix='.png'); cv2.imwrite(p,b)
    r=subprocess.run(['tesseract',p,'-','--psm','7','-c','tessedit_char_whitelist=-0123456789.mT'],capture_output=True,text=True).stdout
    os.remove(p); m=re.search(r'-?\d+\.\d\d',r.replace(' ',''))
    return float(m.group()) if m else None
res=[]; k=0; t=0
while True:
    fi=int(round(t*fps))
    if fi>=n: break
    cap.set(cv2.CAP_PROP_POS_FRAMES,fi); ok,fr=cap.read()
    if not ok: break
    vals=[ocr(fr[a:b,823:960]) for a,b in rows_y]
    res.append((round(fi/fps,3),*vals)); t+=step
with open(out,'w') as fo:
    fo.write('time_s,Bx_mT,By_mT,Bz_mT\n')
    for r in res: fo.write(','.join('' if v is None else str(v) for v in r)+'\n')
print(out,len(res),sum(any(v is None for v in r[1:]) for r in res),'missing')
