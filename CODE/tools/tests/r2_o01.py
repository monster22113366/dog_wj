"""Generate real O01 C frames from normal, ESTOP and repeated OFF snapshots."""
from pathlib import Path
import subprocess as S,sys,json,collections
root=Path(__file__).resolve().parents[2];out=root/'docs/CLASS_CTRL/G01_A_R2/evidence';b=root/'build/r2-o01';b.mkdir(parents=True,exist_ok=True)
u=root/'USER'
S.run([sys.executable,'-B',root/'tools/telemetry/generate.py','--out',b],check=True)
incs=[b,root/'tools/tests/g3_stubs',*[u/p for p in ['APP/observer','APP/control','APP/motor','APP/attitude','APP/remote','Component/telemetry','Component/control_core/include','Component/im6014','Component/transport','Component/sbus','Component/eskf','BSP/bmi088','BSP/sbus_uart','BSP/dwt']]]
cmd=['cc','-std=c11','-O2','-Wall','-Wextra','-Werror','-D_sdata=dw_data_start','-D_edata=dw_data_end','-ffunction-sections','-Wl,--gc-sections',*[f'-I{p}'for p in incs],str(out/'o01_wire_control_corrected.c'),str(u/'APP/control/app_control.c'),*[str(p)for p in (u/'Component/control_core/src').rglob('*.c')],str(b/'telemetry_generated.c'),'-lm','-o',str(b/'wire')]
S.run(cmd,check=True)
raw=S.check_output([b/'wire']);(out/'o01-wire.bin').write_bytes(raw)
sys.path.insert(0,str(root/'tools/telemetry'));from protocol import SchemaDecoder
schema=json.loads((b/'schema.json').read_text());decoder=SchemaDecoder(schema);frames=list(decoder.feed(raw,final=True));assert not any(decoder.errors.values())
identities=[]
for f in frames:
 if 'tick' not in f.fields:continue
 row={k:f.fields[k] for k in ['tick','now_us','epoch','valid_stages'] if k in f.fields};row['group_id']=f.group_id;row['frame_us']=f.timestamp_us
 assert row['tick']>0 and row['epoch']==7
 if 'now_us' in row:assert row['now_us']==row['tick']*2000
 identities.append(row)
assert any(r.get('valid_stages')==126 for r in identities)
assert any(r.get('valid_stages')==0 and r['frame_us']>=200000 for r in identities)
for group in (8,13,14,15):
 assert any(r['group_id']==group and r.get('valid_stages')==0 for r in identities)
(out/'o01-identities.json').write_text(json.dumps(dict(frames=len(frames),errors=dict(decoder.errors),schema_fingerprint=schema['fingerprint'],snapshots=identities),indent=2)+'\n')
print('PASS',len(frames),'O01 frames, normal/ESTOP/OFF real snapshots and source identity')
