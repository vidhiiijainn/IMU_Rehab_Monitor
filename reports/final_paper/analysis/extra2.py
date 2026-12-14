import json, statistics as st, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
txt=open('/mnt/project-files/rehab_monitor/milestone4/offline_results.txt').read()
E=json.load(open('/tmp/work/extra.json'))
speeds={}; fat={}
for i,name in enumerate(['normal','slow','fast','partial']):
    blk=txt.split(f'curl_{name}: 10 reps')[1].split('mean ROM')[0]
    rows=[l.split() for l in blk.strip().splitlines()[1:]]
    rom=[float(r[3]) for r in rows]; up=[float(r[4]) for r in rows]; sp=[float(r[7]) for r in rows]
    speeds[f'{i+1} {name.capitalize()}']=sp
    fat[name]=(100*(st.mean(rom[-3:])-st.mean(rom[:3]))/st.mean(rom[:3]), 100*(st.mean(up[-3:])-st.mean(up[:3]))/st.mean(up[:3]))
speeds['5 Twin']=E['test1']['speeds']; speeds['6 Twin']=E['test2']['speeds']
print(fat)
plt.rcParams.update({'font.family':'serif','font.size':8,'axes.spines.top':False,'axes.spines.right':False,
  'axes.edgecolor':'#888','axes.grid':True,'grid.color':'#e6e6e6','grid.linewidth':0.5})
fig,ax=plt.subplots(figsize=(3.5,1.9)); rng=np.random.default_rng(0)
for k,(lab,v) in enumerate(speeds.items()):
    v=np.array(v); x=k+rng.uniform(-0.15,0.15,len(v))
    r=v>115
    ax.scatter(x[~r],v[~r],s=12,color='#257de0',zorder=3,edgecolor='white',linewidth=0.4)
    ax.scatter(x[r],v[r],s=12,color='#f47230',zorder=3,edgecolor='white',linewidth=0.4)
    ax.plot([k-0.28,k+0.28],[v.mean()]*2,color='#333',lw=1.2,zorder=4)
ax.axhline(115,color='#777',ls='--',lw=0.7)
ax.set_xticks(range(len(speeds))); ax.set_xticklabels([k.replace(' ','\n',1) for k in speeds],fontsize=7)
ax.set_ylabel('Mean rep speed (°/s)'); ax.set_ylim(40,150)
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([],[],marker='o',ls='',color='#257de0',label='not rushed'),Line2D([],[],marker='o',ls='',color='#f47230',label='flagged rushed'),
  Line2D([],[],color='#333',lw=1.2,label='trial mean'),Line2D([],[],color='#777',ls='--',lw=0.7,label='115 °/s threshold')],
  ncol=4,fontsize=6.3,loc='upper center',bbox_to_anchor=(0.5,1.2),frameon=False,handletextpad=0.3,columnspacing=0.8)
fig.tight_layout(pad=0.3); fig.savefig('/tmp/paper/figures/fig_speed.pdf'); fig.savefig('/tmp/work/fig_speed.png',dpi=200)
