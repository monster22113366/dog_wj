"""Frozen G02 experiments. Run with the project venv, from mujoco_sim."""
import argparse
from closed import *

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['closed','local','extend','compare','support','repeat','dataset','probes','replay','phase','analyse','test'])
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--bin',type=Path,default=Path(json.loads((DELIVERY/'evidence/regression/viewer.json').read_text())['configure'][4]))
    parser.add_argument('--version',default='G01')
    parser.add_argument('--profile',nargs='+',choices=list(PROFILES),default=list(PROFILES))
    parser.add_argument('--step',type=int,nargs='+',choices=STEPS,default=STEPS)
    parser.add_argument('--case',choices=['low','off','mid','near','rr','attitude','push'])
    parser.add_argument('--window',type=int,nargs=2,metavar=('START_US','END_US'))
    parser.add_argument('--torque',type=Path)
    parser.add_argument('--phases',type=int,nargs='+',default=list(range(0,1000,125)))
    args=parser.parse_args()
    if not __debug__: raise RuntimeError('assertions required')
    binary=args.bin.resolve()/'dw_sim'
    out=args.out.resolve()
    identity=verify(binary,args.version)
    if args.version!='G01' and args.action not in ('closed','replay'):
        raise ValueError('use G01 as batch root and candidates.py for paired studies')
    if not out.is_relative_to(ROOT/'results') or out==ROOT/'results': raise ValueError('use a dedicated output under mujoco_sim/results')
    out.mkdir(exist_ok=True,parents=True)
    key=out/'binding.json'
    if key.exists():
        assert json.loads(key.read_text())==identity,'create another output batch for a different build'
    else:
        save(key,identity)
    if args.action=='closed':
        for p in args.profile:
            for case in ([args.case] if args.case else ['attitude','low','off','mid','rr','near','push']):
                for dt in args.step if args.case or case=='attitude' else [500]:
                    folder=closed(binary,out,case,p,dt)
                    freeze(folder,folder/'sent.csv')
    elif args.action=='local':
        from local import identify
        identify(out,args.profile,args.step)
    elif args.action=='extend':
        from candidates import extend
        extend(out)
    elif args.action=='compare':
        from matched import compare
        compare(out)
        from sliding import slip
        slip(out)
    elif args.action=='support':
        from support import audit
        audit(out)
    elif args.action=='repeat':
        from checks import repeat
        repeat(out,binary)
    elif args.action=='dataset':
        from contact import classify
        classify(out)
    elif args.action=='probes':
        from replay import probes
        probes(out)
    elif args.action=='replay':
        from replay import replay
        if args.torque and not args.torque.resolve().is_relative_to(out):
            raise ValueError('select the frozen torque file within this build batch')
        for p in args.profile:
            for step in args.step:
                replay(out,args.torque or out/'attitude_BASELINE_500/sent.csv',p,step,args.window)
    elif args.action=='phase':
        from phase import phase
        phase(out,binary,args.profile,args.phases)
    elif args.action=='analyse':
        from analysis import analyse
        analyse(out,args.window)
    elif args.action=='test':
        from checks import test
        test(out,binary)
    assert identity==verify(binary,args.version)

if __name__=='__main__':
    main()
