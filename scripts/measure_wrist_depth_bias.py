#!/usr/bin/env python3
"""Wrist Orbbec depth error against the shelf ChArUco board, from measure_product_profile.py snapshots.

For each snapshot: the board pose is solved from the colour image alone (ArUco marker corners), each
marker corner's true range along its camera ray comes from that pose, and the cloud's range at the
same pixel is the median of the registered cloud points that project within 2.5 px of it. Fitting the
error against range over all snapshots separates a scale error from a constant offset; its residual
against the image column shows whether off-centre points err more. As a second check, the
colour-solved board centre is taken to world through each snapshot's world <- camera transform and
compared with the saved board poses (wrist camera mount and arm kinematics included).
See design_docs/orbbec_wrist_camera.md (depth bias).

Offline, in the runtime container (numpy, cv2 with aruco, PyYAML):
  python3 -I scripts/measure_wrist_depth_bias.py profiles/depth_bias_* \
      --calibration src/picknik_009_ur5e_config/objectives/calibration/cell_calibration.yaml
"""
import argparse, json, os
import numpy as np, cv2, yaml

SQ, MK = 0.035, 0.026  # the shelf board: 7 x 5 squares, DICT_4X4_50 (calibrate_cameras.xml)


def quat_R(q):
    x, y, z, w = q["x"], q["y"], q["z"], q["w"]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("snapshots", nargs="+")
    ap.add_argument("--calibration")
    a = ap.parse_args()
    dic = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard_create(7, 5, SQ, MK, dic)
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    centre_b = np.array([3.5 * SQ, 2.5 * SQ, 0.0])
    refs = {}
    if a.calibration:
        cal = yaml.safe_load(open(a.calibration))
        for key in ("shelf_board_candidate", "wall_board"):
            if key in cal:
                p = cal[key]["pose"]
                refs[key] = quat_R(p["orientation"]) @ centre_b + np.array([p["position"][k] for k in "xyz"])
    rows = []
    for d in a.snapshots:
        name = os.path.basename(d.rstrip("/"))
        meta = json.load(open(os.path.join(d, "meta.json")))
        K = np.array(meta["K"]).reshape(3, 3); D = np.array(meta["D"])
        gray = cv2.cvtColor(cv2.imread(os.path.join(d, "color.png")), cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dic, parameters=params)
        if ids is None or len(ids) < 3:
            print(f"{name}: too few markers"); continue
        _, rvec, tvec = cv2.aruco.estimatePoseBoard(corners, ids, board, K, D, None, None)
        R, _ = cv2.Rodrigues(rvec); t = tvec.reshape(3)
        bid = list(board.ids.reshape(-1))
        obj = np.concatenate([np.array(board.objPoints[bid.index(i)]).reshape(-1, 3) for i in ids.reshape(-1)])
        pix = np.concatenate([c.reshape(-1, 2) for c in corners])
        z = np.load(os.path.join(d, "clouds.npz"))
        pts = np.concatenate([z[k] for k in z.files if k.startswith("points_")])
        pts = pts[np.isfinite(pts).all(1) & (pts[:, 2] > 0.05)]
        uv, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), K, D); uv = uv.reshape(-1, 2)
        mine = []
        for o, (u, v) in zip(obj, pix):
            sel = np.hypot(uv[:, 0] - u, uv[:, 1] - v) < 2.5
            if sel.sum() < 5:
                continue
            P = R @ o + t; M = np.median(pts[sel], axis=0)
            mine.append((u, np.linalg.norm(P), np.linalg.norm(M) - np.linalg.norm(P)))
        m = np.array(mine); rows.append(m)
        line = (f"{name:18s} {len(m):3d} corners  board {np.linalg.norm(t):.3f} m  u {m[:,0].min():4.0f}-{m[:,0].max():4.0f}"
                f"  range error {np.median(m[:,2])*1000:+5.1f} mm ({np.median(m[:,2]/m[:,1])*100:+.2f}%)")
        W = z["world_from_cam"][0] if "world_from_cam" in z.files else None
        if W is not None:
            c_w = W[:3, :3] @ (R @ centre_b + t) + W[:3, 3]
            for key, ref in refs.items():
                dd = (c_w - ref) * 1000
                line += f"  | vs {key} {dd[0]:+5.1f} {dd[1]:+5.1f} {dd[2]:+5.1f} mm"
        print(line)
    A = np.concatenate(rows); u, rt, e = A[:, 0], A[:, 1], A[:, 2]
    s, b = np.polyfit(rt, e, 1)
    res = e - (s * rt + b)
    print(f"\n{len(A)} corners, ranges {rt.min():.2f}-{rt.max():.2f} m: error = {s*100:+.2f}% of range {b*1000:+.1f} mm,"
          f" residual rms {np.sqrt((res**2).mean())*1000:.1f} mm")
    print(f"  scale only {np.sum(rt*e)/np.sum(rt*rt)*100:+.2f}%: rms {np.sqrt(((e-np.sum(rt*e)/np.sum(rt*rt)*rt)**2).mean())*1000:.1f} mm;"
          f" offset only {e.mean()*1000:+.1f} mm: rms {np.sqrt(((e-e.mean())**2).mean())*1000:.1f} mm")
    if u.max() - u.min() > 300:
        su = np.polyfit(u, res, 1)[0]
        print(f"  residual against image column: {su*100*1000:+.2f} mm per 100 px")
    else:
        print(f"  image columns only {u.min():.0f}-{u.max():.0f}: no off-centre data")


if __name__ == "__main__":
    main()
