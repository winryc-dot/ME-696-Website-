import numpy as np, math, os, pickle, struct
import make_stage as M, make_stage_v2 as V
P = pickle.load(open("stl_v2/_parts.pkl","rb"))
OUT="stl_positioned"; os.makedirs(OUT,exist_ok=True); M.OUT=OUT
def load(p):
    d=open(p,'rb').read(); n=struct.unpack('<I',d[80:84])[0]
    dt=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
    return np.frombuffer(d,dtype=dt,count=n,offset=84)['v'].astype(float)*1000
S=load("/home/claude/servo_in/servo.stl"); S-=S.reshape(-1,3).min(0); S-=np.array([30.1,10.2,0.11])   # shaft axis at origin, bottom z=0, body toward +x
H=load("/home/claude/servo_in/horn.stl");  H-=H.reshape(-1,3).min(0); H-=np.array([7.39,7.4,0.0])     # hub centre at origin, servo side z=0, arm +x
def xf(T,R,t): return T@np.asarray(R,float).T+np.asarray(t,float)
def flip(T): return T[:,[0,2,1]]   # fix winding after improper maps (not used for proper rotations)
def rotz(T,deg): return M.rotz(T,deg)
yawx,yawy=V.YAW; bz=V.BRK_Z
face=V.WALL_Y0+V.WALL_T+(V.SH-V.EAR_BOT)      # continuous servo shaft face, head frame
def head(T): return T+np.array([yawx,yawy,bz])
parts={}
parts["A01_track"]=P["01_track_rail_rack.stl"]
parts["A02_cart"]=P["02_cart.stl"]
g=P["03_gear_m1_z64.stl"].copy(); g+=np.array([V.GEAR_X,V.XS[1],V.GEAR_BOTZ]); parts["A03_gear"]=g
parts["A04_head_bracket"]=head(P["04_head_bracket.stl"])
hd=P["05_magnet_holder.stl"]
parts["A05_magnet_holder"]=head(xf(hd,[[0,1,0],[0,0,1],[1,0,0]],[0,face+V.HORN_FACE-V.POCKET,V.SPIN_Z]))
# reference hardware
parts["R01_drive_servo"]=xf(S,[[-1,0,0],[0,1,0],[0,0,-1]],[V.GEAR_X,V.XS[1],V.X_SERVO_TOP])
parts["R02_steering_servo"]=xf(S,np.eye(3),[yawx,yawy,V.PED_TOP-V.EAR_BOT])
parts["R03_continuous_servo"]=head(xf(S,[[-1,0,0],[0,0,1],[0,1,0]],[0,face-V.SH,V.SPIN_Z]))
parts["R04_drive_horn"]=xf(H,[[1,0,0],[0,-1,0],[0,0,-1]],[V.GEAR_X,V.XS[1],V.X_FACE-1.4])
parts["R05_steering_horn"]=xf(H,[[0,1,0],[-1,0,0],[0,0,1]],[yawx,yawy,V.Y_CASE_TOP+1.4])
parts["R06_continuous_horn"]=head(xf(H,[[0,1,0],[0,0,1],[1,0,0]],[0,face+1.4,V.SPIN_Z]))
m=V.MAG/2; parts["R07_magnet"]=head(M.prism(M.rect(-m,-m,m,m),(),'z',V.SPIN_Z-m,V.SPIN_Z+m))
sx0,sx1,sy0,sy1=V.SHEET_X0,V.SHEET_X1,V.SHEET_Y0,V.SHEET_Y1; top=V.MAG_Z+40
parts["A07_platform_sheet"]=P["08_platform_sheet.stl"]+np.array([0,0,top-V.SHEET_T])
L=P["06_leg_40mm_x4.stl"]
for i,(cx,cy,ang) in enumerate(((sx0+7,sy0+7,0),(sx1-7,sy0+7,90),(sx1-7,sy1-7,180),(sx0+7,sy1-7,270))):
    parts[f"A06_leg_40mm_{i+1}"]=rotz(L.copy(),ang)+np.array([cx,cy,0])
for k,T in parts.items(): M.write_stl(k+".stl",T)
M.write_stl("ALL_assembly_combined.stl",np.concatenate(list(parts.values())))
# sanity: does the real servo body intersect printed parts? check magnet centre / horn alignment
print("magnet centre", parts["R07_magnet"].reshape(-1,3).mean(0).round(1))
for k in ("R01_drive_servo","R02_steering_servo","R03_continuous_servo"):
    p=parts[k].reshape(-1,3); print(k,p.min(0).round(1),p.max(0).round(1))
pickle.dump(parts,open(OUT+"/_pos.pkl","wb"))
