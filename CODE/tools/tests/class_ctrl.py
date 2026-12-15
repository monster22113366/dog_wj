"""Offline class_ctrl gate. Run from CODE. Does not access any debug probe."""
from pathlib import Path
import hashlib
import json
import os
import re
import subprocess as sp
import sys

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
PREFIX=os.environ.get('DW_BUILD_PREFIX','class')
OUT = Path('build/'+PREFIX+'-check')
DOC = Path(os.environ.get('DW_EVIDENCE','docs/CLASS_CTRL'))
CORE = Path('USER/Component/control_core')
OUT.mkdir(exist_ok=True, parents=True)
REF = Path(os.environ['DW_REFERENCE_PARENT']) / 'MATLAB_SIM/dog_sim/rl/A_classical_control/A_classical_control_mujoco'
os.environ['DOG_WJ_TEST_ARM_PREFIX']=PREFIX
os.environ.update(PYTHONDONTWRITEBYTECODE='1', MPLCONFIGDIR=str((OUT/'mpl').resolve()))
results = {'builds': {}, 'tests': [], 'hardware': 'not run'}
python = sys.executable

def run(name, *args):
    print(name, flush=True)
    path = OUT/(name+'.log')
    with path.open('w') as log:
        proc = sp.run(args, stdout=log, stderr=sp.STDOUT)
    if proc.returncode:
        raise RuntimeError(f'{path}\n{path.read_text()[-2000:]}')
    results['tests'].append(name)
    return path.read_text()

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def audit(build):
    elf = build/'dog_wj.elf'
    symbols = sp.check_output(['arm-none-eabi-nm','-S','-P',elf],text=True)
    schema = build/'telemetry/schema.json'
    code = (build/'compile_commands.json').read_text()
    sources = (build/'dog_wj.map').read_text()
    for name in ['app_network','mcu_udp','tud_ecm','usb_ecm','lwip_init','network_transport',
                 'G4_NETWORK','TinyUSB','ecm_stack','pd_torque']:
        assert name not in symbols+sources+code+schema.read_text(),name
    for name in ['ctrl_step','dw_fk','contact_qp','app_control_register','app_motor_bus_thread','_SEGGER_RTT']:
        assert name in sources and name in symbols,name
    assert not re.search(r'OTG_HS_IRQHandler [Tt] ',symbols)
    assert (build/'.cmake/api/v1/reply').is_dir()
    secs = {}
    for line in sp.check_output(['arm-none-eabi-size','-A',elf],text=True).splitlines():
        if line.startswith('.'):
            key,size,address = line.split()[:3]
            if not key.startswith('.debug'):
                secs[key] = [int(size),hex(int(address))]
    headers = sp.check_output(['arm-none-eabi-readelf','-lW',elf],text=True)
    flash = 0
    for line in headers.splitlines():
        if line.strip().startswith('LOAD'):
            addr,size = [int(x,16) for x in line.split()[3:5]]
            if 0x08000000<=addr<0x08100000:
                flash=max(flash,addr+size-0x08000000)
    frames={}
    for su in build.rglob('*.su'):
        for row in su.read_text().splitlines():
            label,n,*_=row.split('\t')
            frames[label.split(':')[-1]]=int(n)
    assert flash and frames
    return dict(elf_sha256=digest(elf),schema_sha256=digest(schema),flash_span=flash,
                sections=secs,largest_frames=dict(sorted(frames.items(),key=lambda kv:-kv[1])[:15]))

removed=(Path('docs/CLASS_CTRL')/'removed.txt').read_text().splitlines()
assert all(not Path(p).exists() for p in removed)
assert 'USBFreq_Value' not in Path('dog_wj.ioc').read_text()
results['removed']=len(removed)
for src in [Path('USER/APP'),CORE]:
    for p in src.rglob('*'):
        if p.suffix in ['.c','.h','.def']:
            assert not re.search(r'G4_NETWORK|app_network|usb_ecm|lwip|mcu_udp|MOTOR_NET_',p.read_text(),re.I)
host=OUT/'host'
run('host_config','cmake','-S',CORE,'-B',host,'-DCMAKE_C_STANDARD=11',
    '-DCMAKE_C_EXTENSIONS=OFF','-DCMAKE_C_FLAGS=-Wall -Wextra -Werror -pedantic -O2 -fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all')
run('host_build','cmake','--build',host,'-j6')
run('host_ctest','ctest','--test-dir',host,'-V')
# Build from a C++ parent just as a downstream simulator would.
consumer=OUT/'consumer'
consumer.mkdir(exist_ok=True)
(consumer/'CMakeLists.txt').write_text(f'''cmake_minimum_required(VERSION 3.16)
project(dw_consumer LANGUAGES CXX)
add_subdirectory("{CORE.resolve()}" dw_build)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE dw_control_core)
''')
(consumer/'main.cpp').write_text('''#include "dw_ctrl.h"
int main(){
 static dw_context ctx;
 dw_input in{}; dw_output out{};
 if(!ctrl_init(&ctx,&dw_default_params))return 1;
 ctrl_step(&ctx,&in,&out);
 return out.torque_valid || !out.request_stop;
}
''')
run('consumer_config','cmake','-S',consumer,'-B',consumer/'build')
run('consumer_build','cmake','--build',consumer/'build','-j6')
run('consumer_link_run',consumer/'build/consumer')
for name in ['model','reference']:
    data=json.loads(run(name,python,CORE/'tests'/(name+'.py'),REF))
    (DOC/(name+'.json')).write_text(json.dumps(data,indent=2)+'\n')
if PREFIX.startswith(('r1','r2')):
    if PREFIX.startswith('r2'):
        os.environ['DW_DIRECTED_EVIDENCE']=str(DOC/'r1-directed')
        os.environ['DW_DIRECTED_BUILD']=str(OUT/'r1-directed')
    run('directed','bash','tools/tests/r1_directed.sh')
    text=run('explore_reference',python,CORE/'tests/explore_reference.py',REF)
    (DOC/'explore-reference.json').write_text(text)
    text=run('branch',python,CORE/'tests/branch.py')
    (DOC/'branch.json').write_text(text)
for name in ('Debug','Release','SelfTest','SelfTest-Release'):
    build=Path('build/'+PREFIX+'-'+name)
    query=build/'.cmake/api/v1/query/codemodel-v2'
    query.parent.mkdir(exist_ok=True,parents=True)
    query.touch()
    extra=[]
    if name.startswith('SelfTest'):
        extra=['-D'+item+'_SELF_TEST=ON' for item in ('S01','G1','G2','G3')]
    run(name+'_configure','cmake','--preset','Release' if 'Release' in name else 'Debug',
        '-B',build,'-DCMAKE_C_FLAGS=-fstack-usage',*extra)
    run(name+'_build','cmake','--build',build,'-j8')
    run(name+'_verify',python,'tools/tests/verify_g1_elf.py',build)
    results['builds'][name]=audit(build)
for name in ('test_g1','test_g2','test_g3','g3_1_o01_time'):
    run(name,python,'tools/tests/'+name+'.py')
run('eskf',python,'tools/tests/test_eskf.py','--out',OUT/'eskf')
results['compiler']=sp.check_output(['arm-none-eabi-gcc','--version'],text=True).splitlines()[0]
results['base']='See evidence/A and evidence/B'
(DOC/'offline.json').write_text(json.dumps(results,indent=2)+'\n')
print('PASS',len(results['tests']),'offline checks')
