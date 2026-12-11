# Lock each frame to the ruler: ECC affine fit on a half-size grey frame, using only the ruler and card
# above the platform, against the middle frame. Saves W{i}.npy (2x3 per frame, full-resolution px).
import cv2, numpy as np, sys
from config import CFG, path

i = int(sys.argv[1]); c = CFG[i]
cap = cv2.VideoCapture(path(c['robot'])); fr = []
while True:
    ok, x = cap.read()
    if not ok: break
    fr.append(cv2.GaussianBlur(cv2.resize(cv2.cvtColor(x, cv2.COLOR_BGR2GRAY), (960, 540)), (3, 3), 0).astype(np.float32))
n = len(fr); ref = n // 2
W = np.zeros((n, 2, 3), np.float32); W[:] = np.eye(2, 3)
mask = np.zeros((540, 960), np.uint8); mask[max(0, c['surf'] // 2 - 200):c['surf'] // 2 - 4, 20:940] = 1
crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 100, 1e-6)
for d in (1, -1):                      # walk out from the reference frame, starting each fit from the last one
    prev = np.eye(2, 3, dtype=np.float32)
    for k in range(ref + d, n if d > 0 else -1, d):
        w = prev.copy()
        try: _, w = cv2.findTransformECC(fr[ref], fr[k], w, cv2.MOTION_AFFINE, crit, mask, 5)
        except cv2.error: print('ECC failed on frame', k)
        W[k] = w; prev = w
W[:, :, 2] *= 2
np.save(f'W{i}.npy', W)
print(i, n, 'frames; shift x', W[:, 0, 2].min().round(1), W[:, 0, 2].max().round(1), 'scale', W[:, 0, 0].min().round(4), W[:, 0, 0].max().round(4))
