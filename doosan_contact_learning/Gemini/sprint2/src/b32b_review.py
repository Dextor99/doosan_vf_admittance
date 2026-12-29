"""B3.2b offline evaluation. Export only metric summaries and cropped review overlays."""
import csv
import json
import numpy as np

from b32b_session import verify, SLOTS
from b32b_diagnostics import PUBLIC, LOCAL, CAD, K, D, read, history, regions, require, v1
import b32b_v2 as v2


def overlay(img, pose):
    import cv2
    canvas = img.copy()
    if pose is not None:
        for loop, color in zip((CAD.outer_vertices_mm, CAD.inner_loops_mm[0]),
                               ((0,210,255), (255,240,55))):
            pts = v1.project_loop(loop, np.array(pose), K, D)
            cv2.polylines(canvas, [pts], True, color, 1, cv2.LINE_AA)
    return canvas


def crop(img, poses):
    import cv2
    projected = [v1.project_loop(CAD.outer_vertices_mm, np.array(p), K, D) for p in poses if p is not None]
    if not projected:
        return img[180:540,460:820].copy()
    x,y,w,h = cv2.boundingRect(np.vstack(projected))
    return img[max(0,y-32):y+h+32, max(0,x-32):x+w+32].copy()


def export_csv(path, datasets):
    with path.open("w", newline="", encoding="utf8") as f:
        writer = csv.writer(f, lineterminator="\n")
        fields = ["n","r050","r075","r100","median","p95","maximum","signed_median","signed_mean"]
        writer.writerow(["version","sample","region",*fields])
        for version, rows in datasets.items():
            for name, result in rows.items():
                for part, values in result.get("regions", {}).items():
                    writer.writerow([version,name,part,*[values[k] for k in fields]])


def trim(result):
    return {k:v for k,v in result.items() if k not in ("pose","diagnostic_pose")}


def historic():
    import cv2
    a = json.loads((LOCAL/"v1.json").read_text())
    b = {}
    require(len(a)==12, "Incomplete history")
    for key, folder, old in history():
        a[key].update(median_px=old["median_edge_dist_px"], p95_px=old["p95_edge_dist_px"],
                      height_error_nominal=old["height_error_mm"], top_pixels=old["top_pixel_count"],
                      top_z=old["top_z_cam_mm"])
        img, depth = read(folder)
        b[key] = v2.register(img, depth)
        if key=="B01":
            poses = [a[key]["pose"], b[key]["diagnostic_pose"]]
            views = [crop(overlay(img,p), poses) for p in poses]
            require(cv2.imwrite(str(PUBLIC/"B01_before_after.png"), np.hstack(views)), "Write failed")
        b[key]["failed"] = v2.acceptance(b[key])
        b[key]["old_gate"] = bool(b[key]["px2"]>=.80 and abs(b[key]["height"]-40)<=3 and b[key]["sd"]<=2)
    export_csv(PUBLIC/"history_regions.csv", {"v1":a, "v2":b})
    return {name:{k:trim(v) for k,v in rows.items()} for name,rows in [("v1",a),("v2",b)]}


def independent():
    import cv2
    from b3_capture_win import transform, difference
    rows = {}
    start = None
    for key in SLOTS:
        folder = LOCAL/"independent"/key
        meta = json.loads((folder/"metadata.json").read_text())
        robot = meta["robot"]
        flange = transform(robot["flange"])
        if start is None:
            start = flange
        mm, deg = difference(np.linalg.inv(start) @ flange)
        skew = abs(meta["color"]["timestamp_ms"]-meta["depth"]["timestamp_ms"])
        require(meta["color"]["domain"] == meta["depth"]["domain"] and skew <= 1000/60,
                "Timestamp mismatch")
        require(mm <= .25 and deg <= .05 and abs(robot["posx"][2]-380)<=1, "Wrong pose")
        img, z = read(folder)
        r = v2.register(img,z)
        r.update(failed=v2.acceptance(r), skew_ms=skew, tcp_zero_verified=robot["tcp_zero_verified"])
        pose = r["diagnostic_pose"]
        view = crop(overlay(img,pose), [pose])
        require(cv2.imwrite(str(PUBLIC/(key+".png")), view), "Write failed")
        rows[key] = trim(r)
        print(key, r["failed"], r.get("yaw"))
    export_csv(PUBLIC/"independent_regions.csv", {"v2":rows})
    return rows


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--history-only", action="store_true")
    args = parser.parse_args()
    verify()
    result = historic()
    if args.history_only:
        v1.save(LOCAL/"historical_replay.json", result)
    else:
        result["independent"] = independent()
        v1.save(LOCAL/"independent_replay.json", result)
