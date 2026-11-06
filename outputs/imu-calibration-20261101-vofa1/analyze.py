from pathlib import Path
import json
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
SOURCE=Path(r'E:\RL\vofa+.csv')
d=np.loadtxt(SOURCE,delimiter=',',skiprows=1)
assert d.ndim==2 and d.shape[1]==24
t=d[:,0]; valid=(d[:,15]==2)&(d[:,16]==1)&np.isfinite(d).all(axis=1)
rpy=d[:,2:5];q=d[:,5:9];gyro=d[:,9:12];acc=d[:,12:15]
def spans(mask):
    edges=np.diff(np.r_[False,mask,False].astype(int))
    return list(zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)))
def stat(start,end):
    mask=valid&(t>=start)&(t<end)
    return dict(time=[start,end],n=int(mask.sum()),
        rpy_deg_mean=np.rad2deg(rpy[mask]).mean(axis=0).tolist(),
        rpy_deg_std=np.rad2deg(rpy[mask]).std(axis=0).tolist(),
        gyro_mean=gyro[mask].mean(axis=0).tolist(),gyro_std=gyro[mask].std(axis=0).tolist(),
        acc_mean=acc[mask].mean(axis=0).tolist(),acc_std=acc[mask].std(axis=0).tolist(),
        acc_norm_mean=float(np.linalg.norm(acc[mask],axis=1).mean()),
        temp_mean=float(d[mask,17].mean()))
speed=np.linalg.norm(gyro,axis=1)
smooth=np.convolve(speed,np.ones(11)/11,mode='same')
moving=(smooth>.04)&valid
intervals=spans(moving)
merged=[]
for a,b in intervals:
    if merged and t[a]-t[merged[-1][1]-1]<.5:merged[-1][1]=b
    else:merged.append([int(a),int(b)])
motions=[]
for a,b in merged:
    if t[b-1]-t[a]<.3:continue
    g=gyro[a:b];integral=np.trapezoid(g,t[a:b],axis=0)
    motions.append(dict(start=float(t[a]),end=float(t[b-1]),
        gyro_integral_deg=np.rad2deg(integral).tolist(),
        gyro_peak=np.max(np.abs(g),axis=0).tolist(),
        rpy_start_deg=np.rad2deg(rpy[a]).tolist(),rpy_end_deg=np.rad2deg(rpy[b-1]).tolist()))
summary=dict(source=str(SOURCE),sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
    rows=len(d),columns=24,time=[float(t[0]),float(t[-1])],
    dt_min=float(np.diff(t).min()),dt_max=float(np.diff(t).max()),
    gaps_over_30ms=int((np.diff(t)>.03).sum()),nonfinite=int((~np.isfinite(d)).sum()),
    states={str(int(s)):int((d[:,15]==s).sum()) for s in np.unique(d[:,15])},
    valid_rows=int(valid.sum()),valid_spans=[[float(t[a]),float(t[b-1])] for a,b in spans(valid)],
    error_values=np.unique(d[:,22]).tolist(),
    age_ms_percentiles=np.percentile(d[valid,21],[0,50,95,100]).tolist(),
    quaternion_norm_range=[float(np.linalg.norm(q[valid],axis=1).min()),float(np.linalg.norm(q[valid],axis=1).max())],
    bias_values=np.unique(d[valid,18:21],axis=0).tolist(),motions=motions,
    coarse_windows=[stat(a,min(a+5,t[-1]+.001)) for a in range(5,110,5)])
(OUT/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
fig,axes=plt.subplots(4,1,figsize=(14,10),sharex=True,layout='constrained')
colors=['#2563eb','#d97706','#16a34a']
for j in range(3):
    axes[0].plot(t,np.where(valid,np.rad2deg(rpy[:,j]),np.nan),color=colors[j],label=f'rpy[{j}]',lw=1)
    axes[1].plot(t,np.where(valid,gyro[:,j],np.nan),color=colors[j],label=f'gyro[{j}]',lw=.8)
    axes[2].plot(t,np.where(valid,acc[:,j],np.nan),color=colors[j],label=f'accel[{j}]',lw=.8)
axes[3].plot(t,d[:,15],label='state',color='#2563eb')
axes[3].plot(t,d[:,16],label='valid',color='#16a34a')
for ax,ylabel in zip(axes,['Euler angle (deg)','Angular velocity (rad/s)','Specific force (m/s²)','IMU status']):
    ax.set_ylabel(ylabel);ax.grid(alpha=.2);ax.legend(loc='upper right',ncol=3)
axes[-1].set_xlabel('MCU uptime (s)');axes[-1].set_xlim(0,t[-1])
fig.suptitle('VOFA IMU log — sensor axes, no mounting correction')
fig.savefig(OUT/'imu-traces.png',dpi=160);plt.close(fig)
print(json.dumps({k:v for k,v in summary.items() if k!='coarse_windows'},indent=2))
print('COARSE WINDOWS: time, rpy mean(deg), gyro mean(rad/s), accel mean(m/s2)')
for s in summary['coarse_windows']:
    print(s['time'],np.round(s['rpy_deg_mean'],2),np.round(s['gyro_mean'],4),np.round(s['acc_mean'],3))
