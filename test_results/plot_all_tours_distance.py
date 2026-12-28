import csv,sys,numpy as np
sys.path.insert(0,'/home/anknmondal/capstone_ws/src/hospital_swarm_navigation/tools')
from plot_paths import *
R=Path('/home/anknmondal/capstone_ws/test_results'); O=R/'data/all_tours'; OWN='#00b894'
P={};A={};G={}
for r in csv.DictReader(open(O/'planned.csv')): P.setdefault(int(r['plan']),[]).append((float(r['x']),float(r['y'])))
for r in csv.DictReader(open(O/'driven.csv')):
    k=int(r['plan']); G[k]=r['goal']; A.setdefault(k,[]).append([float(r[c]) for c in('time','true_x','true_y','est_x','est_y')])
P={k:np.array(v) for k,v in P.items()}; A={k:np.array(v) for k,v in A.items()}
dev={k:(deviation(A[k][:,1:3],P[k]),deviation(A[k][:,3:5],P[k])) for k in P}
t,e=(np.concatenate([dev[k][i] for k in dev]) for i in(0,1)); top=31
print('max',t.max(),e.max(),'avg',t.mean(),e.mean())
rowsets=[('Tour 1',range(1,11)),('Tour 2',range(11,21)),('Tour 3 and the manual test (31)',range(21,32))]
span_of=lambda ks:sum(A[k][-1,0] for k in ks)
fig,axes=plt.subplots(3,1,figsize=(19,13.5),facecolor='white'); fig.subplots_adjust(left=.045,right=.985,top=.885,bottom=.045,hspace=.42)
for ax,(name,ks) in zip(axes,rowsets):
    x=0; ax.set_axisbelow(True); ax.grid(axis='y',color=GRID,lw=1)
    for n,k in enumerate(ks):
        d=A[k][:,0]; w=d[-1]
        if k in dev:
            ax.plot(x+d,dev[k][0],color=ACTUAL,lw=2,label='Actual position (Gazebo)' if n==0 else None); ax.plot(x+d,dev[k][1],color=OWN,lw=1.6,label="Robot's own estimate, used by the LQR" if n==0 else None)
        else: ax.text(x+w/2,top/2.4,'no planned\npath',ha='center',va='center',color=MUTED,fontsize=10)
        ax.axvline(x+w,color='#c8c8c8',lw=1)
        lab=f'{k}\n'+G[k].replace(' ','\n')
        ax.text(x+span_of(ks)*.004,top-.6,lab,ha='left',va='top',color=INK,fontsize=9,linespacing=1.15); x+=w
    s=np.concatenate([dev[k][0] for k in ks if k in dev]); q=np.concatenate([dev[k][1] for k in ks if k in dev])
    ax.set_title(f'{name}   (actual: average {s.mean():.1f} cm, largest {s.max():.1f} cm;  own estimate: average {q.mean():.1f} cm)',loc='left',color=INK,fontsize=12.5)
    ax.set_xlim(0,x); ax.set_ylim(0,top); ax.set_yticks(range(0,26,5)); style(ax,'driving time [s]','distance [cm]')
fig.text(.045,.967,'robot_1: distance from the planned path over time, all drives',fontsize=19,color=INK)
fig.text(.045,.943,f'Actual position: {t.mean():.1f} cm on average, {t.max():.1f} cm at most. Own estimate: {e.mean():.1f} cm on average, {e.max():.1f} cm at most.',fontsize=12.5,color=INK)
fig.text(.045,.922,'Each block is one drive, labelled with its goal. Plans of drives 1-23 were recomputed afterwards.',fontsize=11,color=MUTED)
h,l=axes[0].get_legend_handles_labels(); fig.legend(h,l,loc='upper right',bbox_to_anchor=(.99,.945),ncols=2,frameon=False,labelcolor=INK,fontsize=12)
fig.savefig(R/'graphs/all_tours_distance_vs_time.png',dpi=110)
