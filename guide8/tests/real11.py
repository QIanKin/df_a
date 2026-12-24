"""Synthetic tests for static diagnostics, no ROS or telemetry."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from real11 import R,T,deskew,blocked,fit_floor,match

def test():
    assert blocked(np.array([[.294,0,0],[.296,0,0],[0,0,.108],[0,0,.110]])).tolist()==[True,False,True,False]
    point=np.array([[.22,-.02,0]])
    reference=np.repeat(point,6,axis=0)
    assert not match(point,reference,np.zeros(6))[0]
    assert match(np.vstack([point,[.22,-.1,0]]),reference,np.arange(6)).tolist()==[True,False]
    assert not match(point,reference[:0],np.arange(0))[0]
    rng=np.random.default_rng(3)
    xy=rng.uniform(-2,2,(2000,2))
    plane=np.array([-.02,.023,-.11])
    z=xy@plane[:2]+plane[2]+rng.normal(0,.002,len(xy))
    z[:600]=-.25
    assert np.max(abs(fit_floor(np.c_[xy,z])-plane))<.001
    try:fit_floor(np.zeros((600,3)))
    except ValueError:pass
    else:raise AssertionError('missing floor')
    a=dict(stamps=np.array([0,100000000]),ends=[0,1],ticks=np.array([50000000]),
           pose=np.array([[0,0,0],[.01,0,0]]),rot=Rotation.from_euler('z',[0,90],degrees=True).as_matrix(),
           xyz=np.array([[1.,0,0]]))
    expected=Rotation.from_euler('z',45,degrees=True).apply(R[:,0]+T)+[.005,0,0]
    np.testing.assert_allclose(deskew(a)[0],expected,atol=1e-10)
    print('REAL11_OK')
if __name__=='__main__':test()
