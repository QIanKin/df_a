import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from real12 import ground

rng=np.random.default_rng(12)
def cloud():
    xy=rng.uniform(-3,3,(1200,2))
    z=-.8+xy[:,0]*.012-xy[:,1]*.016+rng.normal(0,.003,len(xy))
    z[:250]=rng.uniform(-.7,.5,250)
    return np.c_[xy,z]
a=dict(pose=np.tile([0.,0.,.2],(8,1)),reg=[cloud() for i in range(8)])
g=ground(a,1.)
assert abs(g['height_m']-1)<.005 and abs(g['floor_bound_m']+.72)<.005
for h in (.2,1.5):
    try:ground(a,h)
    except ValueError:pass
    else:raise AssertionError('invalid floor estimate')
print('REAL12_GROUND_OK')
