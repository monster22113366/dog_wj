"""Verify a completed batch and append the independent release records."""
import shutil,tarfile
from common import *

def package(root):
    e=DELIVERY/'evidence/release'
    final=e/'raw'
    final.mkdir()
    # Preserve the original byte streams. PDFs and plots are optional products.
    for src in root.rglob('*'):
        if not src.is_file():continue
        relative=src.relative_to(root)
        if src.name=='runs.log' or ('chart_' in str(relative) and src.suffix not in ['.pdf','.png']):continue
        dest=final/relative
        dest.parent.mkdir(exist_ok=True,parents=True)
        shutil.copy2(src,dest)
    verified=[];versions=[]
    for label in ('G01','Batch01','viewer','headless','fixture'):
        base=final/label
        i=(json.loads((base/'binding.json').read_text())['identity'] if (base/'binding.json').exists()
            else json.loads((base/'build_identity.json').read_text()))
        exe='dw_fixture' if label=='fixture' else 'dw_sim'
        assert sha(base/exe)==i['binaries'][exe]
        with tarfile.open(base/'build_snapshot.tar.gz') as t:
            assert {str(Path(p.name).relative_to('source')):hashlib.sha256(t.extractfile(p).read()).hexdigest()
                    for p in t if p.isfile()}==i['snapshot']
        versions.append(dict(label=label,binary=sha(base/exe),snapshot=sha(base/'build_snapshot.tar.gz'),
                             library=i['runtime']['sha256'],model=sha(ROOT/'models/flat.xml')))
    for f in final.rglob('manifest.json.gz'):
        m=json.loads(gzip.open(f).read())
        assert m['exit_code']==0
        assert json.loads(gzip.open(f.parent/'runtime.json.gz').read())==m['build_identity']['runtime']
        assert m['build_identity']['runtime']['sha256']==LIB
        for k,v in m['outputs_sha256'].items():
            path=f.parent/k
            assert (sha(path) if path.exists() else hashlib.sha256(gzip.open(str(path)+'.gz').read()).hexdigest())==v,path
        verified.append(str(f.relative_to(final)))
    table(e/'versions.csv',versions)
    save(e/'verified.json',dict(manifests=verified,snapshots=5,output_hashes=True))
    with (DELIVERY/'EXPERIMENT_MATRIX.csv').open('a') as fp:
        w=csv.writer(fp)
        for p in sorted(final.rglob('*')):
            if p.name not in ('manifest.json.gz','trace.npz','events.json','counts.csv','captured.csv','frozen_phase.csv','checks.json','rr_rate.json'):continue
            w.writerow(['release',p.relative_to(final).parts[0],str(p.parent.relative_to(final)),
                        str(p.relative_to(DELIVERY)),sha(p),'paired revalidation'])
    print('verified',len(verified))

if __name__=='__main__':package(Path(sys.argv[1]).resolve())
