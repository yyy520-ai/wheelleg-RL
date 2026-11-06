import numpy as np
from lagfit import series_1ms
def at_freq(x, t, f0):
    x=x-x.mean(); return 2*np.mean(x*np.exp(-2j*np.pi*f0*t))
def response(T, prev, age, w, pitch_deg, f0):
    """Plant response at f0: pitch rate and wheel speed (forward mode) per N*m of applied forward torque."""
    T=np.asarray(T,int); tau,t0=series_1ms(T,prev,age); s=np.array([1,-1])
    tf_ms=tau@s/2; t_ms=np.arange(len(tf_ms))/1000
    U=at_freq(tf_ms, t_ms, f0)
    tt=(T-t0)/1000; th=np.deg2rad(pitch_deg); thd=np.gradient(th, tt)
    return {"tau_amp":abs(U), "pitchrate/tau":at_freq(thd,tt,f0)/U, "wheel/tau":at_freq(w@s/2,tt,f0)/U}
def fmt(r): return "tau %.2f | pitchrate/tau %.2f @%+.0fdeg | wheel/tau %.1f @%+.0fdeg"%(r['tau_amp'],abs(r['pitchrate/tau']),np.rad2deg(np.angle(r['pitchrate/tau'])),abs(r['wheel/tau']),np.rad2deg(np.angle(r['wheel/tau'])))
