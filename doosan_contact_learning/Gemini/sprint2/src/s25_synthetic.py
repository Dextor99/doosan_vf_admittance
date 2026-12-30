"""Synthetic R84 only, in the calibrated distorted color pixel frame."""
import numpy as np
import s25_vision_generic as g
from s25_vision_generic import cv2

R84=g.build_polygon_cad_model([[-42,-25.2],[42,-25.2],[42,11.2],[28,25.2],[-42,25.2]],40.)
ANGLES=(0.,1.,34.,68.,90.,134.,178.,179.8,181.,214.,269.,314.)


def contour(t):
    p=R84.outer_vertices_mm
    # Sample each straight in object space before applying distortion.
    s=np.linspace(0,1,32,endpoint=False)[:,None,None]
    poly=((1-s)*p+s*np.roll(p,-1,axis=0)).transpose(1,0,2).reshape(-1,2)
    return g.project_points_pinhole(poly@t[:3,:2].T+t[:3,3],g.K,g.D)


def scene(i):
    rng=np.random.default_rng(2503+i)
    angle=np.deg2rad(ANGLES[i])
    c,s=np.cos(angle),np.sin(angle)
    t=np.eye(4)
    t[:3,:3]=[[c,-s,0],[-s,-c,0],[0,0,-1]]
    t[:3,3]=[*rng.uniform(-30,30,2),282.]
    uv=contour(t)
    mask=np.zeros((720,1280),np.uint8)
    cv2.fillPoly(mask,[np.rint(uv*16).astype(np.int32)],255,lineType=cv2.LINE_AA,shift=4)
    alpha=cv2.GaussianBlur(mask.astype('f')/255,(0,0),.85)
    shadow=cv2.GaussianBlur(np.roll(alpha,(5,8),(0,1)),(0,0),4)
    floor=(1-.32*shadow+.03*np.sin(np.arange(1280)/17))[...,None]*[144,183,211]
    image=floor*(1-alpha[...,None])+alpha[...,None]*[165,76,30]
    image=np.clip(image+rng.normal(0,4,image.shape),0,255).astype('uint8')
    top=mask>=128
    z=np.where(top,282.,322.)+rng.normal(0,.55,top.shape)
    holes=rng.choice(np.flatnonzero(top),int(round(top.sum()*.10)),replace=False)
    z.flat[holes]=0.
    return image,z,t


def evaluate(i,v):
    img,z,t=scene(i)
    r=g.register(img,z,R84,v)
    fit=r["diagnostic_pose"]
    rot=t[:3,:3].T@fit[:3,:3]
    err=float(np.degrees(np.arctan2(rot[1,0],rot[0,0])))
    row=dict(angle=ANGLES[i],xy=float(np.linalg.norm(t[:2,3]-fit[:2,3])),yaw=err,
             gap=r["gap"],reasons=r["reasons"],confidence_ok=r["confidence_ok"],
             support=r["depth_support"],regions=r["regions"])
    for pose,color in ((t,(20,230,255)),(fit,(70,255,60))):
        cv2.polylines(img,[np.rint(contour(pose)*16).astype('i')],True,color,2,cv2.LINE_AA,4)
    x,y=np.rint(contour(t).mean(axis=0)).astype(int)
    return row,img[y-200:y+200,x-200:x+200]
