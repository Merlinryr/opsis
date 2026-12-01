# Estimates the sensor file of a video shot without Opsis, for `start({ replay })`.
# Gyro: rotation between frames. Gravity: the vertical vanishing point (needs walls, window frames or furniture in view).
# No `motion`: a video has no metric scale.
# python node_modules/opsis/tools/video-sensors.py <video> [--fov 69] [--out <video>.json]   (pip install opencv-python numpy)
import argparse, json, sys
import cv2
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("video")
p.add_argument("--fov", type=float, default=69, help="degrees across the long image side (same as the Opsis option)")
p.add_argument("--out")
p.add_argument("--gain", type=float, default=0.2, help="share of the gravity correction per reading")
a = p.parse_args()

cap = cv2.VideoCapture(a.video)
fps = cap.get(cv2.CAP_PROP_FPS)
frames, times = [], []
while True:
    ok, img = cap.read()
    if not ok: break
    frames.append(img)
    times.append(cap.get(cv2.CAP_PROP_POS_MSEC))  # After read(): this frame's time.
assert frames, "no frames decoded"
H0, W0 = frames[0].shape[:2]
k = 960 / max(W0, H0)  # 960 px is enough to track.
gray = [cv2.cvtColor(cv2.resize(f, None, fx=k, fy=k, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY) for f in frames]
h, w = gray[0].shape
f = max(w, h) / 2 / np.tan(np.radians(a.fov) / 2)
K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
print(f"{len(frames)} frames {W0}x{H0} @ {fps:.2f} fps, f {f / k:.0f} px", file=sys.stderr)

Kinv = np.linalg.inv(K)
LK = dict(winSize=(31, 31), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

def step(i, j, pts):
    """Tracks pts from frame i to j; returns the kept (pts, next) with a forward-backward check."""
    nxt, st, _ = cv2.calcOpticalFlowPyrLK(gray[i], gray[j], pts, None, **LK)
    back, st2, _ = cv2.calcOpticalFlowPyrLK(gray[j], gray[i], nxt, None, **LK)
    ok = (st[:, 0] == 1) & (st2[:, 0] == 1) & (np.linalg.norm(back - pts, axis=2)[:, 0] < 0.7)
    return ok, nxt

def corners(i):
    # Low quality level: fast pans blur the image.
    return cv2.goodFeaturesToTrack(gray[i], 2000, 0.003, 6, blockSize=5)

def bearings(px):
    b = np.c_[px, np.ones(len(px))] @ Kinv.T
    return b / np.linalg.norm(b, axis=1, keepdims=True)

def kabsch(u, v):
    """R minimising |v - R u| over unit rows u, v."""
    U, _, Vt = np.linalg.svd(v.T @ u)
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt

rng = np.random.default_rng(0)

def rotation(i, j):
    """R with X_j = R X_i (x right, y down, z forward), or None. Rotation-only RANSAC: near points with parallax are outliers."""
    pts = corners(i)
    if pts is None: return None
    ok, nxt = step(i, j, pts)
    if ok.sum() < 15: return None
    u, v = bearings(pts[ok, 0]), bearings(nxt[ok, 0])
    thr, best = np.radians(0.15), None
    for _ in range(200):
        s = rng.choice(len(u), 3, replace=False)
        R = kabsch(u[s], v[s])
        inl = np.linalg.norm(v - u @ R.T, axis=1) < thr
        if best is None or inl.sum() > best.sum(): best = inl
    if best.sum() < 12: return None
    return kabsch(u[best], v[best])

lsd = cv2.createLineSegmentDetector()

def down(i):
    """Gravity in camera i: the direction where vertical lines meet. None if too few agree."""
    segs = lsd.detect(gray[i])[0]
    if segs is None: return None
    s = segs[:, 0]
    L = np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1])
    tilt = np.degrees(np.arctan2(np.abs(s[:, 2] - s[:, 0]), np.abs(s[:, 3] - s[:, 1])))  # 0: image vertical.
    keep = (L > 40) & (tilt < 30)
    s, L = s[keep], L[keep]
    if len(s) < 4: return None
    # Each segment and the camera centre span a plane; the vanishing direction lies in all of them.
    n = np.cross(np.c_[s[:, :2], np.ones(len(s))] @ Kinv.T, np.c_[s[:, 2:], np.ones(len(s))] @ Kinv.T)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    best, score = None, 0
    for _ in range(300):
        p, q = rng.choice(len(n), 2, replace=False)
        v = np.cross(n[p], n[q])
        if np.linalg.norm(v) < 1e-6: continue
        inl = np.abs(n @ (v / np.linalg.norm(v))) < np.sin(np.radians(0.7))
        if L[inl].sum() > score: best, score = inl, L[inl].sum()
    if best is None or best.sum() < 4: return None
    v = np.linalg.svd(n[best] * np.sqrt(L[best])[:, None])[2][-1]
    return v if v[1] > 0 else -v  # Down the image.

def rot_between(u, v):
    """Smallest rotation taking unit u to unit v."""
    c, ax = np.dot(u, v), np.cross(u, v)
    s = np.linalg.norm(ax)
    if s < 1e-9: return np.eye(3)
    return cv2.Rodrigues(ax / s * np.arctan2(s, c))[0]

# An untracked pair (blur) keeps the previous rotation.
rel, gaps = [], 0
for i in range(len(gray) - 1):
    R = rotation(i, i + 1)
    if R is None: R, gaps = (rel[-1] if rel else np.eye(3)), gaps + 1
    rel.append(R)

def chain(i, j):
    """X_j = chain X_i."""
    C = np.eye(3)
    for r in rel[i:j]: C = r @ C
    return C

downs = {i: d for i in range(len(gray)) if (d := down(i)) is not None}
assert downs, "no vertical lines found: this video needs walls, frames or other verticals in view"

# World z up, R_wc camera to world, heading 0 at the start.
early = np.array([chain(0, i).T @ d for i, d in list(downs.items())[:9]])
g0 = np.median(early, axis=0)
R = rot_between(g0 / np.linalg.norm(g0), np.array([0, 0, -1.0]))  # R_wc g0 = world down.
Rwc, used, skipped = [R], 0, 0
for i in range(len(gray) - 1):
    R = R @ rel[i].T  # X_w = R_wc_i X_i, X_i = rel^T X_{i+1}.
    d = downs.get(i + 1)
    if d is not None:
        meas, pred = R @ d, np.array([0, 0, -1.0])
        if np.degrees(np.arccos(np.clip(np.dot(meas, pred), -1, 1))) < 10:  # Gate outliers (shadows, tilted objects).
            R = cv2.Rodrigues(cv2.Rodrigues(rot_between(meas, pred))[0] * a.gain)[0] @ R
            used += 1
        else:
            skipped += 1
    Rwc.append(R)

DEV = np.diag([1.0, -1, -1])  # camera_in_device(0), its own inverse.

def angles(Rc):
    """W3C alpha, beta, gamma with Rz(a) Rx(b) Ry(g) = R_wc diag(1,-1,-1) (crates/core geom::camera_from_orientation)."""
    D = Rc @ DEV
    b = np.arcsin(np.clip(D[2, 1], -1, 1))
    al, g = np.arctan2(-D[0, 1], D[1, 1]), np.arctan2(-D[2, 0], D[2, 2])
    return np.degrees([al % (2 * np.pi), b, g])

def compose(al, b, g):
    al, b, g = np.radians([al, b, g])
    rz = np.array([[np.cos(al), -np.sin(al), 0], [np.sin(al), np.cos(al), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    ry = np.array([[np.cos(g), 0, np.sin(g)], [0, 1, 0], [-np.sin(g), 0, np.cos(g)]])
    return rz @ rx @ ry @ DEV

orient = []
for t, Rc in zip(times, Rwc):
    al, b, g = angles(Rc)
    assert np.allclose(compose(al, b, g), Rc, atol=1e-6), "angle round trip"
    orient.append({"t": round(t, 3), "alpha": round(float(al), 4), "beta": round(float(b), 4), "gamma": round(float(g), 4)})

out = a.out or a.video.rsplit(".", 1)[0] + ".json"
json.dump({"angle": 0, "width": W0, "height": H0, "orient": orient, "motion": []}, open(out, "w"))
betas = [o["beta"] for o in orient]
print(f"wrote {out}: untracked pairs {gaps}, gravity readings {len(downs)}, used {used}, gated {skipped}; beta {min(betas):.1f}..{max(betas):.1f}, heading turned {np.degrees(np.arccos(np.clip((np.trace(Rwc[0].T @ Rwc[-1]) - 1) / 2, -1, 1))):.1f} deg", file=sys.stderr)
