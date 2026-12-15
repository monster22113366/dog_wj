"""Rebuild archived sources in a new, private, content-checked CMake input tree."""
from common import *
import tarfile,tempfile,subprocess

def restore(tag):
    batch=DELIVERY/'evidence/batch'
    path=batch if tag=='G01' else batch/'candidates'/tag
    expected=json.loads((path/'binding.json').read_text())
    src=Path(tempfile.mkdtemp(dir=ROOT/'build-identities',prefix='g02-restore-'))
    ledger=expected['identity']['snapshot'].copy()
    with tarfile.open(path/'build_snapshot.tar.gz') as tar:
        for member in tar:
            if member.isdir():continue
            k=Path(member.name).relative_to('source')
            if not member.isfile() or '..' in k.parts:raise ValueError(member.name)
            data=tar.extractfile(member).read()
            if hashlib.sha256(data).hexdigest()!=ledger.pop(str(k)):raise ValueError(k)
            (src/k).parent.mkdir(parents=True,exist_ok=True)
            (src/k).write_bytes(data)
    assert not ledger
    sim=src/'mujoco_sim'
    subprocess.run([sys.executable,sim/'tools/build_identity.py','ON' if tag=='G01' else 'OFF','ON'],check=True)
    b=Path((sim/'build-current.txt').read_text())
    rec=verify(b/'dw_sim',expected['version'])
    assert rec['identity']['snapshot']==expected['identity']['snapshot']
    return b/'dw_sim',rec['version']

if __name__=='__main__':
    if not __debug__ or sys.argv[1] not in ('G01','A01','A02','A03','A04','all'):raise ValueError()
    (ROOT/'build-identities').mkdir(exist_ok=True)
    binary,version=restore(sys.argv[1])
    print('--bin',binary.parent,'--version',version)
