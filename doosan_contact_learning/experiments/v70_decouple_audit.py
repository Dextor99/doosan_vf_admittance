"""Read-only replay of A2 branch identity, timing and both endpoints."""
from collections import Counter
from .v70_decouple import (OUT,CASES,GROUPS,sha256,inputs,disturbance,choices,limit,
                           np,evaluate,table,polygon,Rotation,ConvexHull)
from .v70_confusion import read
from .v70_capture_audit import check


def verify(raw,r,noise):
    fork = int(r["fork"])
    release = int(r["release"])
    np.testing.assert_allclose(raw[:,0],np.arange(len(raw))*.0005,atol=1e-9)
    check(len(raw)==int(r["steps"])+1 and sha256(raw.tobytes()).hexdigest()==r["digest"],"trace")
    force = np.linalg.norm(raw[:,8:11],axis=1)
    torque = np.linalg.norm(raw[:,11:14],axis=1)
    over = np.flatnonzero((force>12)|(torque>.5))
    np.testing.assert_allclose([force.max(),torque.max()],[float(r["peak_N"]),float(r["peak_Nm"])])
    if len(over):
        check(r["result"]=="load" and over[0]==len(raw)-1,"stop")
    elif r["common"]:
        check(r["common"]==r["result"]=="no_trigger" and fork==2700,"probe")
    elif not release:
        check(r["result"]=="timeout" and len(raw)==fork+5001,"timeout")
    else:
        stats = evaluate(raw,release,r["kind"])
        check(r["result"]==stats["result"],"outcome")
        for k in ("depth","slip","floor","margin"):
            np.testing.assert_allclose(stats[k],float(r[k]))
        if r["kind"]!="post":
            # Independent half-plane normals from the polygon's convex hull.
            hull = ConvexHull(polygon(r["kind"])).equations
            q = raw[release-299:,1:8]
            rot = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
            n = hull[:,:2]
            planar = (q[:,:2]@n.T+hull[:,2])
            vectors = (n@rot[:,:2,:])
            worst = (planar+(vectors[:,:,:2]@polygon(r["kind"]).T).max(axis=2)+20*abs(vectors[:,:,2])).max()
            np.testing.assert_allclose(GROUPS[r["kind"]]-worst,stats["margin"],atol=1e-8)
    if not r["common"]:
        ticks = np.arange(fork+20,len(raw),20)
        idx = ticks[:,None]-2-np.arange(0,20,2)
        force = raw[idx,8:11]+noise[idx,:3]
        residual = np.median(np.linalg.norm(force[:,:,:2],axis=2)-.18*force[:,:,2],axis=1)
        ready = ((raw[ticks-2,0]>=raw[fork,0]+2.05)&(abs(raw[ticks-2,3]-20)<1)&
                 (force[:,:,2].min(axis=1)>.1)&(residual<=.2))
        if len(over) and len(ticks) and ticks[-1]==over[0]:
            ready[-1] = False
        held = np.flatnonzero(np.convolve(ready,np.ones(16))==16) if len(ticks) else []
        check(release==(ticks[held[0]] if len(held) else 0),"release")
    check((r["seated"]=="True")== (r["result"] in ("gap","ok")) and
          (r["precise"]=="True")== (r["result"]=="ok"),"dual score")


def main():
    rows = read(OUT/"results.csv")
    check(len(rows)==320,"row count")
    pairs = []
    for i,kind in CASES:
        sub = [r for r in rows if int(r["parent"])==i and r["kind"]==kind]
        check([r["method"] for r in sub]==["vision","force","mix","oracle"],"methods")
        noise = disturbance(2*i+1)
        xy,camera,err,_ = inputs(i)
        with np.load(OUT/f"p{i}_{kind}.npz") as f:
            p = f["prefix"]
            np.testing.assert_allclose(p[0,1:3],xy,atol=1e-8)
            fork = len(p)-1
            w = p[fork-102,8:14]+noise[fork-102]
            actions = choices(camera,w,kind)
            actions["oracle"] = limit(np.r_[-xy,-camera[2]-err])
            for r in sub:
                check(fork==int(r["fork"]) and r["prefix"]==sha256(p.tobytes()).hexdigest(),"prefix")
                name = r["method"]
                if r["common"]:
                    check(name not in f and not r["dx"],"extra movement")
                    raw = p
                else:
                    check(w[2]>.35,"trigger")
                    np.testing.assert_allclose(actions[name],[float(r[k]) for k in ("dx","dy","turn")])
                    raw = np.vstack((p,f[name]))
                verify(raw,r,noise)
        for metric in ("seated","precise"):
            g = {r["method"]:int(r[metric]=="True") for r in sub}
            pairs.append(dict(parent=i,kind=kind,metric=metric,**g,
                              mix_only=g["mix"] and not (g["vision"] or g["force"]),
                              lost=g["vision"] and not g["mix"]))
    table(OUT/"pairs.csv",pairs)
    summary = []
    for kind in GROUPS:
        for metric in ("seated","precise"):
            sub = [r for r in pairs if r["kind"]==kind and r["metric"]==metric]
            summary.append(dict(kind=kind,metric=metric,**{m:sum(r[m] for r in sub)
                           for m in ("vision","force","mix","oracle","mix_only","lost")}))
    table(OUT/"summary.csv",summary)
    print("branches",len(rows),"shared failures",Counter(r["common"] for r in rows[::4]))


if __name__=="__main__":
    main()
