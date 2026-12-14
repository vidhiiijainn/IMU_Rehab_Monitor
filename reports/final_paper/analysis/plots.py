import json, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'serif','font.size':8,'axes.spines.top':False,'axes.spines.right':False,
  'axes.edgecolor':'#888','axes.grid':True,'grid.color':'#e6e6e6','grid.linewidth':0.5,'legend.frameon':False})
BLUE,ORANGE,AQUA='#257de0','#f47230','#00b894'
d=np.load('/tmp/work/test2.npz'); S=json.load(open('/tmp/work/stats.json'))
fig,ax=plt.subplots(figsize=(3.5,2.1))
ax.plot(d['twin_t'],d['twin'],color=BLUE,lw=1.2,label='Two-IMU elbow angle (twin)')
ax.plot(d['tA'],d['fA'],color=ORANGE,lw=0.9,label='Forearm tilt, one IMU (A)')
ax.plot(d['tB'],d['fB'],color=AQUA,lw=0.9,label='Upper-arm tilt (B)')
for y in (120,20): ax.axhline(y,color='#777',ls='--',lw=0.6)
bb=dict(facecolor='white',edgecolor='none',pad=0.5)
ax.set_xlabel('Time (s)'); ax.set_ylabel('Angle (°)'); ax.set_ylim(-5,150); ax.set_xlim(0,33)
ax.legend(loc='upper center',ncol=2,fontsize=6.5,bbox_to_anchor=(0.5,1.2),handlelength=1.5,columnspacing=1)
fig.tight_layout(pad=0.3); fig.savefig('/tmp/paper/figures/fig_test2_angle.pdf'); fig.savefig('/tmp/work/fig_test2.png',dpi=200)
# per-rep peaks, both trials
fig,ax=plt.subplots(figsize=(3.5,2.1))
for k,(name,mk) in enumerate([('test1','o'),('test2','s')]):
    tw=S[name]['twin_peaks']; tl=S[name]['tilt_peaks']; x=np.arange(1,len(tw)+1)
    ax.plot(x,tw,mk+'-',color=BLUE,ms=4,lw=0.8,mfc='white' if k==0 else BLUE,label=f'Twin, trial {k+1}')
    ax.plot(x,tl,mk+'-',color=ORANGE,ms=4,lw=0.8,mfc='white' if k==0 else ORANGE,label=f'Forearm tilt, trial {k+1}')
ax.set_xlabel('Repetition'); ax.set_ylabel('Peak angle (°)'); ax.set_xticks(range(1,12)); ax.set_ylim(112,142)
ax.legend(ncol=2,fontsize=6.5,loc='upper center',bbox_to_anchor=(0.5,1.28))
fig.tight_layout(pad=0.3); fig.savefig('/tmp/paper/figures/fig_peaks.pdf'); fig.savefig('/tmp/work/fig_peaks.png',dpi=200)
