"""Build from a verified private source snapshot, never from changing CODE files."""
import hashlib,json,os,shutil,subprocess,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def inputs():
    files=[ROOT/'CMakeLists.txt',ROOT/'tools/build_identity.py']
    for d in [ROOT/'src',ROOT/'include',ROOT/'tests',ROOT.parent/'CODE/USER/Component/control_core',ROOT.parent/'CODE/USER/Component/eskf']:
        files.extend(p for p in d.rglob('*') if p.is_file() and p.suffix in ('.c','.cpp','.h','.hpp','.inc','.txt','.in'))
    return {str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else os.path.relpath(p,ROOT):sha(p) for p in sorted(files)}
def require(binary,frozen=False):
    binary=Path(binary).resolve(); record=binary.parent/'build_identity.json'
    if not record.exists():raise RuntimeError('unbound binary; run ./run.sh or tools/build_identity.py')
    info=json.loads(record.read_text())
    if not frozen and inputs()!=info['inputs']:raise RuntimeError('source/build identity mismatch; rebuild with ./run.sh')
    if sha(binary)!=info['binaries'].get(binary.name):raise RuntimeError('binary identity mismatch')
    for name,h in info.get('dependencies',{}).items():
        if sha(name)!=h:raise RuntimeError('toolchain or dependency changed')
    for name,h in info['snapshot'].items():
        if sha(binary.parent.parent/'source'/name)!=h:raise RuntimeError('build snapshot changed')
    actual=json.loads(subprocess.check_output([binary,'--runtime-identity'],text=True)) if binary.name in ('dw_sim','dw_fixture') else info.get('runtime')
    if actual!=info.get('runtime'):raise RuntimeError('loaded runtime identity changed')
    return info

def build(viewer='ON',core='ON'):
    before=inputs()
    base=Path(tempfile.mkdtemp(prefix='bound-',dir=ROOT/'build-identities'))
    source=base/'source'; sim=source/'mujoco_sim'
    for name,h in before.items():
        p=(sim/name).resolve();p.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/name,p)
        if sha(p)!=h:raise RuntimeError('source changed while copying')
    if inputs()!=before:raise RuntimeError('source changed during snapshot')
    b=base/'bin'
    args=['cmake','-S',str(sim),'-B',str(b),'-G','Ninja','-DCMAKE_BUILD_TYPE=Release',f'-DVIEWER={viewer}',f'-DWITH_CORE={core}',f'-DSIM_WORKDIR={ROOT}',f'-DPython3_EXECUTABLE={sys.executable}']
    with (base/'build.log').open('w') as log:
        subprocess.run(args,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(['cmake','--build',str(b),'--parallel','4'],stdout=log,stderr=subprocess.STDOUT,check=True)
    if inputs()!=before:raise RuntimeError('source changed during build; result quarantined, start new batch')
    snapshot={str(p.relative_to(source)):sha(p) for p in source.rglob('*') if p.is_file()}
    info=dict(inputs=before,snapshot=snapshot,configure=args,toolchain={x:subprocess.check_output([x,'--version'],text=True).splitlines()[0] for x in ('cmake','c++','cc','ninja')},compile_commands=json.loads((b/'compile_commands.json').read_text()),cache=(b/'CMakeCache.txt').read_text(),binaries={p.name:sha(p) for p in b.iterdir() if p.name in ('dw_sim','dw_fixture','core_probe','bridge_test','domain_test')})
    deps=subprocess.check_output(['ninja','-C',str(b),'-t','deps'],text=True)
    depfiles={line.strip() for line in deps.splitlines() if line.startswith('    ') and Path(line.strip()).is_file()}
    for p in Path(str(b)).glob('build.ninja'):depfiles.add(str(p))
    import glob
    depfiles.update(glob.glob(str(Path(sys.executable).parents[1]/'lib/python*/site-packages/mujoco/libmujoco.so.*')))
    info['dependencies']={p:sha(p) for p in sorted(depfiles)}
    info['runtime']=json.loads(subprocess.check_output([b/'dw_fixture','--runtime-identity'],text=True))
    (b/'build_identity.json').write_text(json.dumps(info,indent=2))
    return b
if __name__=='__main__':
    (ROOT/'build-identities').mkdir(exist_ok=True)
    b=build(*(sys.argv[1:]));(ROOT/'build-current.txt').write_text(str(b));print(b)
