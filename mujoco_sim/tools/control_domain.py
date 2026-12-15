"""Independent CAD inverse enumeration for validation only. Contract r1-branch-v1."""
import numpy as np
ALPHA=np.arctan2(.009576564051,-.02631139337)
def allowed(q,lo,hi,margin):
    return bool(np.all(q>=lo-1e-7) and np.all(q<=hi+1e-7) and ALPHA-np.pi+margin<q[2]-q[1]<ALPHA-margin)
def alternatives(x,leg,lo,hi,margin):
    # Solve planar two-link triangle after eliminating roll using fixed lateral.
    origin=np.array([[.2113,-.0675,0],[-.2113,-.0675,0],[-.2113,.0675,0],[.2113,.0675,0]])[leg]
    X,Y,Z=x-origin;y=(-1 if leg<2 else 1)*.10305
    depth=Y*Y+Z*Z-y*y; L=.23; B=np.hypot(.2308670771,-.09330882611)
    if depth < -1e-8:return []
    solutions=[]
    for z in [-np.sqrt(max(0,depth)),np.sqrt(max(0,depth))]:
        cs=(X*X+z*z-L*L-B*B)/(2*L*B)
        if abs(cs)>1+1e-6:continue
        for d in [-np.arccos(np.clip(cs,-1,1)),np.arccos(np.clip(cs,-1,1))]:
            a=np.arctan2(z,X)-np.arctan2(B*np.sin(d),L+B*np.cos(d))
            q=np.array([np.arctan2(Z,Y)-np.arctan2(z,y),np.pi-a,np.arctan2(-.09330882611,.2308670771)-a-d])
            q=(q+np.pi)%(2*np.pi)-np.pi
            if allowed(q,lo,hi,margin):solutions.append(q)
    return solutions
