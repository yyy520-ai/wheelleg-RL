import numpy as np
from npolicy import NumpyPPO
from freqresp import at_freq
G=['gravity','gyro','hip_pos','hip_vel','wheel_vel','prev_torque','heading','travel']
idx=[range(0,3),range(3,6),range(6,10),range(10,14),range(14,16),range(16,18),range(18,19),range(19,21)]
def attrib(m, O, t, f0):
    """8 Hz forward-torque contribution of each input group, linearized per sample."""
    s=np.array([1,-1])/2*2.8
    base=np.array([m.predict(o)[0] for o in O])@s
    xm=O.mean(0); out={}
    eps=1e-3
    J=np.zeros_like(O)
    for i in range(O.shape[1]):
        Oi=O.copy(); Oi[:,i]+=eps
        J[:,i]=(np.array([m.predict(o)[0] for o in Oi])@s-base)/eps
    tot=at_freq(base,t,f0)
    for g,ii in zip(G,idx):
        ii=list(ii); c=at_freq(np.sum(J[:,ii]*(O[:,ii]-xm[ii]),1),t,f0); out[g]=c
    return tot,out,np.median(np.abs(J),0)
