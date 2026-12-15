"""Two separately rebuilt versions. No reuse of a candidate executable."""
from closed import *
from restore import restore
from replay import replay
import subprocess,tarfile

def collect(root):
    old,oldtag=restore('G01')
    new_meta=json.loads((root/'viewer/build_identity.json').read_text())
    new=Path(new_meta['configure'][4])/'dw_sim'
    newtag=json.loads((DELIVERY/'evidence/batch/candidates/all/binding.json').read_text())['A_sha256']
    for label,binary,tag in [('Batch01',new,newtag),('G01',old,oldtag)]:
        dest=root/label
        dest.mkdir()
        binding=verify(binary,tag)
        save(dest/'binding.json',binding)
        shutil.copy2(binary,dest/'dw_sim')
        with tarfile.open(dest/'build_snapshot.tar.gz','w:gz') as tar:
            tar.add(binary.parents[1]/'source',arcname='source')
        for profile in PROFILES:
            for case in ['lowLong','rr','near','push','attitude','midLong']:
                for dt in (STEPS if case in ('attitude','lowLong') else [500]):
                    f=closed(binary,dest,case,profile,dt)
                    freeze(f,f/'sent.csv')
                    if label=='Batch01' and dt==500 and profile=='BASELINE' and case in ('lowLong','rr'):
                        prep=dest/('chart_'+case)
                        prep.mkdir()
                        for k in ['manifest.json','ticks0.csv']:
                            (prep/k).write_bytes(gzip.open(f/(k+'.gz')).read())
                        subprocess.run([sys.executable,ROOT/'tools/report.py',prep],check=True)
        for case,window in [('lowLong',[0,1700000]),('rr',[3000000,3800000])]:
            for profile in PROFILES:
                replay(dest,dest/(case+'_'+profile+'_500/sent.csv'),profile,500,window)
        assert verify(binary,tag)==binding
    # A second full production run, with an independently compiled viewer-off build.
    head=Path(json.loads((root/'headless/build_identity.json').read_text())['configure'][4])/'dw_sim'
    verify(head,newtag)
    closed(head,root/'headless','near','BASELINE',500)
if __name__=='__main__':
    root=Path(sys.argv[1]).resolve()
    assert root.is_relative_to(ROOT/'results') and __debug__
    collect(root)
