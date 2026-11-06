from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out=Path(__file__).resolve().parent
d=np.loadtxt(r'E:\RL\vofa+.csv',delimiter=',',skiprows=1)
t=d[:,0]; valid=(d[:,15]==2)&(d[:,16]==1)
rpy=np.rad2deg(d[:,2:5]); gyro=d[:,9:12]; acc=d[:,12:15]
R=np.array([[0,1,0],[-1,0,0],[0,0,1]])
def stats(a,b):
    m=valid&(t>=a)&(t<b)
    return dict(time=[a,b],n=int(m.sum()),rpy_mean_deg=rpy[m].mean(0).tolist(),
        rpy_std_deg=rpy[m].std(0).tolist(),gyro_mean_rad_s=gyro[m].mean(0).tolist(),
        gyro_std_rad_s=gyro[m].std(0).tolist(),acc_mean_m_s2=acc[m].mean(0).tolist(),
        acc_std_m_s2=acc[m].std(0).tolist(),acc_norm_mean=float(np.linalg.norm(acc[m],axis=1).mean()),
        temp_range=[float(d[m,17].min()),float(d[m,17].max())],
        yaw_slope_deg_s=float(np.polyfit(t[m]-t[m][0],rpy[m,2],1)[0]))
windows=[('initial',6,20),('pitch_up',24,28),('pitch_down',38,40.5),
    ('roll_right',54.5,56.5),('roll_left',66,67.5),('yaw_left',83,86),
    ('yaw_right',97,101),('final',106,111.86)]
details={name:stats(a,b) for name,a,b in windows}
q=d[valid,5:9]; w,x,y,z=q.T
calc=np.column_stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),
    np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))])
details['consistency']={'max_euler_quaternion_difference_deg':np.max(np.abs(np.rad2deg(calc)-rpy[valid]),axis=0).tolist(),
    'sequence_increment_range': [float(np.diff(d[valid,1]).min()),float(np.diff(d[valid,1]).max())],
    'valid_temperature_range':[float(d[valid,17].min()),float(d[valid,17].max())],
    'body_from_sensor_matrix':R.tolist()}
for name,a,b in windows:
    m=valid&(t>=a)&(t<b)
    qq=d[m,5:9];ww,xx,yy,zz=qq.T
    pred=np.column_stack([2*(xx*zz-ww*yy),2*(yy*zz+ww*xx),1-2*(xx*xx+yy*yy)])
    mean_a=acc[m].mean(0);mean_a/=np.linalg.norm(mean_a)
    mean_p=pred.mean(0);mean_p/=np.linalg.norm(mean_p)
    details[name]['acc_attitude_direction_error_deg']=float(np.rad2deg(np.arccos(np.clip(mean_a@mean_p,-1,1))))
(out/'details.json').write_text(json.dumps(details,indent=2),encoding='utf-8')
print(json.dumps(details,indent=2))

fig,axes=plt.subplots(3,1,figsize=(13,8),sharex=True,layout='constrained')
labels=['Sensor rpy[0]: nose up +','Sensor rpy[1]: right tilt +','Sensor rpy[2]: left yaw +']
colors=['#2563eb','#d97706','#16a34a']
for j,ax in enumerate(axes):
    ax.plot(t,np.where(valid,rpy[:,j],np.nan),lw=1,color=colors[j])
    ax.set_ylabel('Angle (deg)');ax.set_title(labels[j],loc='left',fontsize=11);ax.grid(alpha=.2)
    ax.axvspan(0,4.12,color='#777777',alpha=.15)
for j,a,b,label in [(0,21.1,30.52,'Nose up / return'),(0,35.4,42.64,'Nose down / return'),
    (1,51.28,58.2,'Right tilt / return'),(1,63.06,69.1,'Left tilt / return'),
    (2,79.7,88.46,'Left yaw / return'),(2,93.76,104.38,'Right yaw / return')]:
    axes[j].axvspan(a,b,color=colors[j],alpha=.1)
    axes[j].text((a+b)/2,.94,label,ha='center',va='top',transform=axes[j].get_xaxis_transform(),fontsize=9)
axes[-1].set_xlim(0,112);axes[-1].set_xlabel('MCU uptime (s); movements aligned from recorded waveform')
fig.suptitle('Six movements captured — raw sensor Euler angles')
fig.savefig(out/'movement-review.png',dpi=160)
