"""Build only identified A snapshots. No modification of CODE or build-current."""
import subprocess, tempfile, tarfile
from closed import *

def build(tag,folder):
    src=ROOT.parent/'CODE/build/g02'/tag/'CODE/USER/Component'
    evidence=ROOT.parent/'CODE/docs/CLASS_CTRL/G02_BATCH01_A/evidence'/tag/'identity.json'
    raw=evidence.read_bytes()
    inputs=json.loads(raw)['inputs']
    assert inputs=={str(p.relative_to(src)):sha(p) for p in src.rglob('*') if p.suffix in ('.c','.h')}
    work=Path(tempfile.mkdtemp(dir=ROOT/'build-identities',prefix='g02-'+tag+'-'))
    sim=work/'mujoco_sim'
    (sim/'tools').mkdir(parents=True)
    for k in ['src','include','tests']: shutil.copytree(ROOT/k,sim/k)
    for k in ['tools/build_identity.py','CMakeLists.txt']:shutil.copyfile(ROOT/k,sim/k)
    # The isolated pre-release factors have different diagnostic layouts.
    # Reconstruct their audited G01 consumer even on a revision-3 worktree.
    original=DELIVERY/'evidence/release/G01_files/mujoco_sim'
    for sub in ('src','include'):
        for item in (original/sub).glob('*'):
            shutil.copyfile(item,sim/sub/item.name)
    mod=work/'CODE/USER/Component'
    for k in ['control_core','eskf']:shutil.copytree(src/k,mod/k)
    for k,h in inputs.items(): assert sha(mod/k)==h
    assert evidence.read_bytes()==raw
    subprocess.run([sys.executable,sim/'tools/build_identity.py','OFF','ON'],cwd=sim,check=True)
    binary=Path((sim/'build-current.txt').read_text())/'dw_sim'
    i=require(binary,True)
    a={k:h for k,h in i['snapshot'].items() if k.startswith('CODE/')}
    ledger={s[66:]:s[:64] for s in (DELIVERY/'evidence/G01.sha256').read_text().splitlines()}
    for k,h in a.items():
        assert h==inputs.get(k.split('Component/')[1],ledger.get(k))
    assert len(a)==len([k for k in json.loads((folder.parent.parent/'binding.json').read_text())['identity']['snapshot'] if k.startswith('CODE/')])
    aid=hashlib.sha256(json.dumps(a,sort_keys=True).encode()).hexdigest()
    binding=verify(binary,aid)
    folder.mkdir()
    save(folder/'binding.json',binding)
    (folder/'A_identity.json').write_bytes(raw)
    shutil.copyfile(binary,folder/'dw_sim')
    with tarfile.open(folder/'build_snapshot.tar.gz','w:gz') as tar:
        tar.add(binary.parents[1]/'source',arcname='source')
    return binary,aid

if __name__=='__main__':
    out=Path(sys.argv[1]).resolve()
    assert out.is_relative_to(ROOT/'results')
    parent=out/'candidates'
    parent.mkdir(exist_ok=True)
    for tag in sys.argv[2:]:
        if tag=='--restore':continue
        assert tag in ['A01','A02','A03','A04','all']
        if '--restore' in sys.argv:
            from restore import restore
            binary,aid=restore(tag)
            folder=parent/tag
            shutil.copytree(DELIVERY/'evidence/batch/candidates'/tag,folder,
                ignore=lambda p,n:[k for k in n if k not in ('A_identity.json','build_snapshot.tar.gz')])
            save(folder/'binding.json',verify(binary,aid))
            shutil.copyfile(binary,folder/'dw_sim')
        else:
            binary,aid=build(tag,parent/tag)
        for profile in PROFILES:
            for case in ['attitude','low','mid','near','rr','push']:
                for dt in (STEPS if case=='attitude' else [500]):
                    f=closed(binary,parent/tag,case,profile,dt)
        verify(binary,aid)

# Extend the short, identical low/mid probe when a candidate reaches its end.
def extend(out):
    for b in [out]+sorted((out/'candidates').glob('*/')):
        rec=json.loads((b/'binding.json').read_text())
        binary=Path(rec['identity']['configure'][4])/'dw_sim'
        verify(binary,rec['version'])
        for p in PROFILES:
            for name in ['low','mid']:
                f=closed(binary,b,name+'Long',p,500)
                short=read(b/(name+'_'+p+'_500')/'ticks0.csv.gz')
                long=read(f/'ticks0.csv.gz')
                for key in ('pos_z','fr_knee_motor_sent','health','valid_stages'):
                    np.testing.assert_array_equal(short[key],long[key][:len(short[key])])
