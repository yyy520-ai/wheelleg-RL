import numpy as np
from freqresp import at_freq
from lagfit import series_1ms
def loop(Tf, prev, age, w, pitch_deg, Tc, raw, f0):
    """At f0: C = raw policy fwd torque / pitch rate (at the source frame); D = applied / raw; P = pitchrate / applied."""
    s=np.array([1,-1]); Tf=np.asarray(Tf,int)
    tau,t0=series_1ms(Tf,prev,age); ta=np.arange(len(tau))/1000
    Ua=at_freq(tau@s/2, ta, f0)
    tt=(Tf-t0)/1000; th=np.deg2rad(pitch_deg); Y=at_freq(np.gradient(th,tt), tt, f0)
    tc=(np.asarray(Tc,int)-t0)/1000; Ur=at_freq(raw@s/2, tc, f0)   # raw command stamped at its source sample time
    return dict(C=Ur/Y, D=Ua/Ur, P=Y/Ua)
def fmt(d): return "  ".join("%s %.2f@%+.0f°"%(k,abs(v),np.rad2deg(np.angle(v))) for k,v in d.items())+"  | CDP %.2f@%+.0f°"%(abs(d['C']*d['D']*d['P']),np.rad2deg(np.angle(d['C']*d['D']*d['P'])))
