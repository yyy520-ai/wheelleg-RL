import sys; sys.path.insert(0,'/tmp/work'); from load import load; import numpy as np, collections
r,f=load(sys.argv[1]); mcu=f['mcu']; prev=f['prev']; age=f['cmdage']
D=[]
for i in range(1,len(r['t'])):
    tq=r['tau'][i]
    if np.abs(tq-r['tau'][i-1]).max()<5e-3: continue
    j=np.searchsorted(mcu,r['ref'][i],side='right')
    for k in range(j,min(j+6,len(mcu))):
        if np.abs(prev[k]-tq).max()<1e-3 and np.abs(prev[k-1]-tq).max()>=1e-3:
            D.append((mcu[k]-age[k].max()*1000-r['ref'][i])/1000); break
D=np.array(D); print("delay matched",len(D),"of",len(r['t']),"median %.1f mean %.1f"%(np.median(D),D.mean()), sorted(collections.Counter(np.round(D).astype(int)).items()))
