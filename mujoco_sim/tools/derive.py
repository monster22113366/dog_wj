from pathlib import Path
import xml.etree.ElementTree as ET
import sys

root = Path(__file__).resolve().parents[1]
source = root/'docs/rc_map_robot_20261104_144216/robots/v2dgg_description'
target = root/'models/flat.xml'

def derive():
    tree = ET.parse(source/'mjcf/v2dgg_floating.xml')
    tree.find('option').set('timestep', '.0005')
    for mesh in tree.findall('asset/mesh'):
        file = (source/'mjcf'/mesh.get('file')).resolve()
        assert file.is_file()
        mesh.set('file', '../'+str(file.relative_to(root)))
    base = tree.find('worldbody/body')
    ET.SubElement(base,'site',name='imu',size='.002')
    for leg in ('fr','rr','rl','fl'):
        foot = base.find(f".//body[@name='{leg}_foot']")
        ET.SubElement(foot,'site',name=leg+'_tip',size='.005',rgba='1 .5 0 1')
    sensors = ET.SubElement(tree.getroot(),'sensor')
    for kind in ('gyro','accelerometer'):
        ET.SubElement(sensors, kind, name=kind, site='imu')
    ET.indent(tree)
    return ET.tostring(tree.getroot(),encoding='unicode')+'\n'

if __name__=='__main__':
    if '--check' in sys.argv:
        if derive()!=target.read_text():
            sys.exit('flat.xml differs from derived source')
    else:
        target.write_text(derive())
