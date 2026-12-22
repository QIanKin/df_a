"""Regenerate the synthetic reference with Python ONNX Runtime; not needed on Jetson."""
import json
import math
from pathlib import Path
import numpy as np
import onnxruntime as ort

def fixture():
    bins=[[] for _ in range(8)]
    for i in range(640):
        y=(i%32-16)/16
        angle=math.atan2(y,2)
        bins[math.floor(angle*4/math.pi+.5)%8].append([2,y,(i//32-10)/16])
    sizes=[0]*8
    for _ in range(512):
        k=max((k for k in range(8) if sizes[k]<len(bins[k])),
              key=lambda k: [4,2,1,1,1,1,1,2][k]/(1+sizes[k]))
        sizes[k]+=1
    pts=sorted(sorted(b)[(2*i+1)*len(b)//(2*n)] for b,n in zip(bins,sizes) for i in range(n))
    traj=np.zeros((1,64,10),np.float32)
    traj[0,:33,0]=np.arange(33)/8
    traj[0,:33,3]=1
    traj[0,:33,9]=np.arange(33)/32
    return dict(trajectory=traj,trajectory_mask=np.arange(64)[None,:]<33,
                points=np.tile(np.array(pts,np.float32),(1,5,1,1)),point_mask=np.ones((1,5,512),bool),
                history_mask=np.ones((1,5),bool),history_age=np.array([[0,.1,.2,.3,.4]],np.float32))

def main():
    root=Path(__file__).resolve().parents[1]
    outputs=[]
    for name in ('direct','memory'):
        opts=ort.SessionOptions()
        opts.intra_op_num_threads=1
        sess=ort.InferenceSession(str(root/'models'/(name+'.onnx')),opts,providers=['CPUExecutionProvider'])
        x=fixture()
        if name=='memory':
            x.update(prior=np.zeros((1,8,3),np.float32),transform=np.zeros((1,6),np.float32))
        for i in range(2):
            y=sess.run(None,x)
            assert y[1].item()
            outputs.append(y[0].reshape(-1).tolist())
            if name=='memory':
                print('gate',y[3].max())
                x.update(prior=y[2],transform=np.array([[.1,0,0,0,1,0]],np.float32))
    (root/'tests'/'expected.json').write_text(json.dumps(outputs,allow_nan=False)+'\n')
if __name__=='__main__':main()
