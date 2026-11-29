#!/usr/bin/env python3
"""Plot retained offline evidence only. Does not import a robot SDK."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
with (OUT/'takeover-error-window.csv').open() as f:
    records=list(csv.DictReader(f))
r=[x for x in records if x['joint']=='right_ankle_pitch_joint']
t=np.array([float(x['sim_time']) for x in r]);q=np.array([float(x['actual']) for x in r]);target=np.array([float(x['target']) for x in r]);tau=np.array([float(x['actual_first_substep']) for x in r]);prev=np.array([float(x['previous_actual_last_substep']) for x in r]);pending=np.array([x['takeover_pending']=='True' for x in r]);raw=np.array([float(x['raw_action']) for x in r])
fig,ax=plt.subplots(3,1,sharex=True,figsize=(9,6.6),layout='constrained')
ax[0].plot(t,target,label='New target');ax[0].plot(t,q,label='Actual angle');ax[0].plot(t,target-q,'--',alpha=.8,label='Error (target - actual)');ax[0].set(ylabel='Angle / error [rad]');ax[0].legend(loc='upper right',ncol=3,fontsize=8)
ax[1].plot(t,tau,label='Next first 5 ms substep (recomputed)');ax[1].plot(t,prev,'--',label='Previous final 5 ms substep (logged)');ax[1].axhline(50,color='gray',linestyle=':',alpha=.5);ax[1].axhline(-50,color='gray',linestyle=':',alpha=.5);ax[1].set(ylabel='Applied PD torque [Nm]');ax[1].legend(loc='upper right',fontsize=8)
ax[2].plot(t,raw,label='Original ONNX action');ax[2].fill_between(t,0,1,where=pending,transform=ax[2].get_xaxis_transform(),alpha=.1,color='tab:orange',label='Takeover pending');ax[2].set(xlabel='Simulation time [s]',ylabel='Raw action');ax[2].legend(loc='upper right',fontsize=8)
for a in ax:
    a.axvline(10.34,color='red',linestyle=':',alpha=.7);a.grid(alpha=.2)
fig.suptitle('Retained M600 memory-physics trace: right ankle pitch takeover transient\nNot a C++ DDS physical closed loop; original model and normal PD')
fig.savefig(OUT/'old-M600-takeover-window.png',dpi=160);plt.close(fig)
fig,ax=plt.subplots(2,1,sharex=True,figsize=(9,5.6),layout='constrained')
for v,col in zip('AEM',['tab:blue','tab:red','tab:green']):
    z=np.load(ROOT/f'evidence/linux-x86_64/closedloop-frozen/closed-loop-{v}.npz');targets=z['targets'];q=z['qpos'][:,7:];tt=np.arange(len(q))*.02;ix=(tt>=10.8)&(tt<=12.2)
    err=np.max(abs(targets-q),axis=1);delta=np.r_[0,np.max(abs(np.diff(targets,axis=0)),axis=1)]
    ax[0].plot(tt[ix],err[ix],label=v,color=col);ax[1].plot(tt[ix],delta[ix],label=v,color=col)
ax[0].set(ylabel='Max |target - actual| [rad]');ax[1].set(ylabel='Max |target step| [rad]',xlabel='Simulation time [s]')
for a in ax:a.grid(alpha=.2);a.axvline(11,color='gray',linestyle=':');a.legend()
fig.suptitle('Retained frozen A/E/M memory-physics takeover comparison\nSame 32 s scenario within this figure; differs from M600 scenario')
fig.savefig(OUT/'old-AEM-takeover-comparison.png',dpi=160);plt.close(fig)
