# Robot tracking for the ME 696 rolling tests (v.2 videos, robot in front of a cm ruler).
# Put the phone videos and the sensor screen recordings in VIDEO_DIR, then run, for each height i:
#   python stabilize.py i      -> W{i}.npy   (lock every frame to the ruler)
#   python track_robot.py i    -> trk{i}.json (robot outline and centroid in every frame)
#   python render_video.py i   -> robot_height{i}_{h}mm.mp4/.jpg and track_height{i}_{h}mm.csv
#   python read_sensor.py i    -> trial{i}_height{h}mm_field.csv (field values read off the GUI recording)
VIDEO_DIR = '.'
CFG = {
    1: dict(robot='Height_1v.2.mov',  sensor='ME696_Trial_1.2.mp4', h=45, surf=496, period=5.39, peak=12.7),
    2: dict(robot='Height_2v.2.mov',  sensor='ME696_Trial_2.2.mp4', h=49, surf=617, period=5.11, peak=8.1),
    3: dict(robot='Height_3v.2.mov',  sensor=None,                  h=53, surf=604, period=5.22, peak=None),  # Trial 3 file was a copy of Trial 1
    4: dict(robot='Height_4_v.2.mov', sensor='ME696_Trial_4.2.mp4', h=57, surf=696, period=5.09, peak=3.4),
    5: dict(robot='Height_5.v2.mov',  sensor='ME696_Trial_5.2.mp4', h=61, surf=666, period=5.31, peak=3.1),
}
# surf: image row of the ruler's bottom edge in the reference (middle) frame, px.
# period: seconds per magnet turn, from the phase of Bx and Bz in the sensor recording (Height 3: average).


def path(name):
    import os
    return os.path.join(VIDEO_DIR, name)


def px_per_mm(frame_gray, row):
    """Ruler scale from the 1 mm ticks: peak of the spectrum of a strip through the tick band."""
    import numpy as np
    p = frame_gray[row:row + 8].mean(0)
    p = p - p.mean()
    N = 8192
    F = np.abs(np.fft.rfft(p * np.hanning(len(p)), N))
    fq = np.fft.rfftfreq(N)
    sel = (fq > 1 / 40) & (fq < 1 / 12)
    k = np.argmax(F * sel)
    a, b, c = np.log(F[k - 1:k + 2])
    d = 0.5 * (a - c) / (a - 2 * b + c)
    return 1 / ((k + d) / N)


def find_tick_row(frame_gray):
    """Row where the column profile is most periodic at 12-40 px (the ruler's 1 mm ticks)."""
    import numpy as np
    best = None
    for y in range(150, 900, 4):
        p = frame_gray[y:y + 8].mean(0)
        p = p - p.mean()
        F = np.abs(np.fft.rfft(p * np.hanning(len(p))))
        fq = np.fft.rfftfreq(len(p))
        sel = (fq > 1 / 40) & (fq < 1 / 12)
        k = np.argmax(F * sel)
        s = F[k] / (F[1:].sum() + 1e-9)
        if best is None or s > best[0]:
            best = (s, y)
    return best[1]
