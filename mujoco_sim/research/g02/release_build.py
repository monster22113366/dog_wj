"""Fresh release builds. No reused G01 objects, archives or contexts."""
from common import *
from build_identity import build
import shutil,tarfile,subprocess

def compile_all(root):
    published=DELIVERY/'evidence/release/A.sha256'
    assert sha(published)=='13deae120d980d064f510e97f3506549fb9a6f914b0dca7c1ccaf76031c292a1'
    items=published.read_text().splitlines()
    assert len(items)==682
    for k in items:assert sha(ROOT.parent/'CODE'/k[66:])==k[:64],k
    expected=json.loads((DELIVERY/'evidence/batch/candidates/all/binding.json').read_text())
    for name,v,c in [('viewer','ON','ON'),('headless','OFF','ON'),('fixture','OFF','OFF')]:
        folder=root/name
        folder.mkdir()
        b=build(v,c)
        i=require(b/'dw_fixture')
        assert i['runtime']==expected['identity']['runtime']
        assert {k:h for k,h in i['snapshot'].items() if k.startswith('CODE/')}=={
            k:h for k,h in expected['identity']['snapshot'].items() if k.startswith('CODE/')}
        shutil.copyfile(b/'build_identity.json',folder/'build_identity.json')
        for exe in i['binaries']:shutil.copyfile(b/exe,folder/exe)
        with tarfile.open(folder/'build_snapshot.tar.gz','w:gz') as tar:
            tar.add(b.parent/'source',arcname='source')
        shutil.copyfile(b.parent/'build.log',folder/'build.log')
        print(name,b,flush=True)

def regress(root):
    for name in ('viewer','headless','fixture'):
        d=root/name
        b=Path(json.loads((d/'build_identity.json').read_text())['configure'][4])
        with (d/'ctest.log').open('w') as log:
            subprocess.run(['ctest','--test-dir',b,'--output-on-failure'],stdout=log,stderr=subprocess.STDOUT,check=True)
        print(name,'passed',flush=True)

if __name__=='__main__':
    root=Path(sys.argv[2]).resolve()
    assert root.is_relative_to(ROOT/'results') and __debug__
    {'build':compile_all,'ctest':regress}[sys.argv[1]](root)
