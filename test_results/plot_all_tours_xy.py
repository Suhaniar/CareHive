import csv,sys,numpy as np
sys.path.insert(0,'/home/anknmondal/capstone_ws/src/hospital_swarm_navigation/tools')
from plot_paths import *
from hospital_swarm_navigation.places import load_places
O=Path('/home/anknmondal/capstone_ws/test_results/data/all_tours')
P={};A={}
for r in csv.DictReader(open(O/'planned.csv')): P.setdefault(int(r['plan']),[]).append((float(r['x']),float(r['y'])))
for r in csv.DictReader(open(O/'driven.csv')): A.setdefault(int(r['plan']),[]).append([float(r[c]) for c in('true_x','true_y','est_x','est_y')])
P={k:np.array(v) for k,v in P.items()}; A={k:np.array(v) for k,v in A.items()}
t=np.concatenate([deviation(A[k][:,:2],P[k]) for k in P]); e=np.concatenate([deviation(A[k][:,2:],P[k]) for k in P])
dist=sum(np.hypot(*np.diff(a[:,:2],axis=0).T).sum() for a in A.values())
print(len(A),len(P),'dist %.0f avg %.1f p95 %.1f max %.1f own avg %.1f max %.1f'%(dist,t.mean(),np.percentile(t,95),t.max(),e.mean(),e.max()))
fig,ax=plt.subplots(figsize=(17,12),facecolor='white'); draw_map(ax,DEFAULT_MAP)
for i,k in enumerate(P): ax.plot(*P[k].T,color=PLANNED,lw=4.5,zorder=3,solid_capstyle='round',label='Planned path' if not i else None)
for i,k in enumerate(A): ax.plot(*A[k][:,:2].T,color=ACTUAL,lw=1.3,zorder=4,solid_capstyle='round',label='Actual path (Gazebo)' if not i else None)
off={'PHARMACY':(0,13),'WARD A':(0,13),'MAIN CORRIDOR':(0,-24),'LIFT':(0,-24),'LAB':(0,-24),'NURSE STATION':(0,-24),'CHARGING BAY':(0,-24)}
for i,p in enumerate(load_places().values()):
    ax.plot(p.x,p.y,'s',ms=10,color=INK,mec='white',mew=2,zorder=6,label='Goal' if not i else None)
    ax.annotate(p.name,(p.x,p.y),xytext=off.get(p.name,(0,13)),textcoords='offset points',ha='center',color=INK,fontsize=11,zorder=7,bbox=dict(fc='white',ec='none',alpha=.85,pad=1.5))
style(ax,'x [m]','y [m]'); ax.set_aspect('equal'); ax.set_xlim(-15.1,15.1); ax.set_ylim(-10.2,10.1)
fig.subplots_adjust(left=.05,right=.985,top=.88,bottom=.06)
fig.text(.05,.965,'robot_1: planned and actual paths, all tours combined',fontsize=19,color=INK)
fig.text(.05,.935,f'{len(A)} drives, {dist:.0f} m. Actual path is {t.mean():.1f} cm from the plan on average, and within {np.percentile(t,95):.0f} cm for 95 % of the time ({len(P)} drives with a plan).',fontsize=12.5,color=INK)
fig.text(.05,.91,'Plans of drives 1-23 were recomputed afterwards. Drives 11, 13, 14, 15: actual path only.',fontsize=11,color=MUTED)
ax.legend(loc='lower right',bbox_to_anchor=(1,1.0),ncols=3,frameon=False,labelcolor=INK,fontsize=12)
fig.savefig(O.parents[1]/'graphs/all_tours_xy.png',dpi=120)
