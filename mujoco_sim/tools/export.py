"""Collect a compact evidence bundle. Full CSV remains in its experiment."""
from pathlib import Path
import json
import hashlib
import shutil
import subprocess
import sys
import csv
import gzip
from derive import root

results=root/'results'
target=root/'docs/CLASS_CTRL/evidence'
target.mkdir(parents=True,exist_ok=True)
for file in ('audit.json','scan.json','suite.json','tests.log'):
    shutil.copyfile(results/file,target/file)
suite=json.loads((results/'suite.json').read_text())
for name in ('stand','forward','trot','rise'):
    run=results/suite[name]['run']
    shutil.copyfile(run/'manifest.json',target/(name+'.json'))
    if name in ('stand','forward'):
        subprocess.run([sys.executable,root/'tools/report.py',run],check=True)
        shutil.copyfile(run/'analysis.pdf',target/(name+'.pdf'))
        if name=='stand':
            subprocess.run([sys.executable,root/'tools/render.py',run],check=True)
            shutil.copyfile(run/'egl.png',target/'egl.png')
            shutil.copyfile(run/'core_params.txt',target/'core_params.txt')
    with (run/'ticks0.csv').open() as f,gzip.open(target/(name+'.csv.gz'),'wt') as g:
        reader=csv.DictReader(f)
        keys=['tick','t','mode','stage','reason','health','torque_valid','pos_x','pos_y','pos_z','height_ref','height_est','qp','sweeps','residual','gap','violation']
        keys.extend(k for k in reader.fieldnames if k.endswith(('_branch','_phase','_contact','_grf_z','_q','_sent')))
        writer=csv.DictWriter(g,fieldnames=keys,extrasaction='ignore')
        writer.writeheader()
        writer.writerows(reader)
with (target/'SHA256SUMS').open('w') as f:
    for p in sorted(target.iterdir()):
        if p.name!='SHA256SUMS':
            f.write(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n')
