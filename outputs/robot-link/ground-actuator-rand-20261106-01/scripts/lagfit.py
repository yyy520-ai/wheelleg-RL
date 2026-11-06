import numpy as np
def series_1ms(T, prev, age):
    """T: frame times ms (int), prev: torque in effect at T, age: ms since it was applied."""
    T=np.asarray(T,int); t0=T[0]; n=T[-1]-t0+1
    out=np.full((n,2),np.nan); change=[]
    for k in range(len(T)):
        change.append((T[k]-age[k]-t0, prev[k]))
    change.sort(key=lambda x:x[0])
    cur=prev[0]; j=0
    for t in range(n):
        while j<len(change) and change[j][0]<=t: cur=change[j][1]; j+=1
        out[t]=cur
    return out, t0
def fit(T, prev, age, w, pitch, gy, lags=range(0,41,2), mode='fwd'):
    T=np.asarray(T,int); tau, t0=series_1ms(T, prev, age)
    s=np.array([1,-1]) if mode=='fwd' else np.array([1,1])
    wf=w@s/2; tf=tau@s/2
    res=[]
    for L in lags:
        X=[];Y=[]
        for k in range(len(T)-1):
            a,b=T[k]-t0-L, T[k+1]-t0-L
            if a<0 or b>len(tf) or T[k+1]-T[k]!=10: continue
            X.append([tf[a:b].mean(), pitch[k], gy[k], wf[k], 1.0]); Y.append((wf[k+1]-wf[k])/0.01)
        X=np.array(X);Y=np.array(Y); c,*_=np.linalg.lstsq(X,Y,rcond=None)
        r2=1-np.var(Y-X@c)/np.var(Y); res.append((L,r2,c[0]))
    return res
