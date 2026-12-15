"""Exact comparison of physical and control channels; omit host timing."""
from pathlib import Path
import csv
import itertools
import sys


def compare(a,b):
    with (Path(a)/'ticks0.csv').open() as left,(Path(b)/'ticks0.csv').open() as right:
        n=0
        for x,y in itertools.zip_longest(csv.DictReader(left),csv.DictReader(right)):
            if x is None or y is None or x.keys()!=y.keys():
                raise ValueError(f'length/schema mismatch at tick {n}')
            for k in x:
                if k in ('wall_s','control_us','sample_us','physics_us') or k.startswith('profile_'):
                    continue
                if x[k]!=y[k]:
                    raise ValueError(f"tick {n}, {k}: {x[k]} != {y[k]}")
            n+=1
        if not n:
            raise ValueError('empty experiment')
        print(f'{n} ticks identical outside host timing')


if __name__=='__main__':
    compare(*sys.argv[1:])
