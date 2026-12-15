"""Optional offscreen visual check of logged poses, independent of control."""
import os
os.environ.setdefault('MUJOCO_GL','egl')
import csv
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image
from derive import target

out=Path(sys.argv[1])
m=mj.MjModel.from_xml_path(str(target))
d=mj.MjData(m)
cam=mj.MjvCamera()
mj.mjv_defaultCamera(cam)
cam.distance,cam.azimuth,cam.elevation=1.5,125,-22
opt=mj.MjvOption()
mj.mjv_defaultOption(opt)
opt.geomgroup[3]=0
opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT]=1
with (out/'ticks0.csv').open() as f:
    rows=list(csv.DictReader(f))
images=[]
with mj.Renderer(m,height=420,width=640) as renderer:
    for row in [rows[0],rows[len(rows)//2],rows[-1]]:
        d.joint('floating_base').qpos[:]=[row['pos_'+a] for a in 'xyz']+[row['quat'+a] for a in '0123']
        for j in range(m.njnt):
            name=m.joint(j).name
            if name!='floating_base':
                d.joint(name).qpos[0]=float(row[name+'_true'])
        mj.mj_forward(m,d)
        cam.lookat[:]=d.body('base_link').xpos
        renderer.update_scene(d,camera=cam,scene_option=opt)
        images.append(renderer.render().copy())
assert np.std(images)>5 and not np.array_equal(images[0],images[-1])
Image.fromarray(np.hstack(images)).save(out/'egl.png')
