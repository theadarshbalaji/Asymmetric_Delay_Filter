# Replays the Asymmetric Delay Filter logic (ArduCopter/surface_tracking.cpp) on a synthetic
# flight over a canopy gap and a real terrain drop, and plots docs/filter_simulation.svg.
# Usage: pip install numpy matplotlib && python3 tools/simulate_filter.py
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
SURF="#191919"; TXT="#efefef"; TXT2="#9c9c9c"; GRID="#2e2e2e"
C1="#338ced"; C2="#e76624"; C3="#00a888"
plt.rcParams.update({"font.family":"DejaVu Sans","svg.fonttype":"path","font.size":11})
dt=0.05; t=np.arange(0,16,dt); v=3.0
x=v*t
# canopy 3.0 m below; well gap 18-21 m (1 s at 3 m/s); real terrain step down 1.5 m from x=30
raw=np.full_like(t,3.0)
raw[(x>=18)&(x<21)]=6.5
raw[x>=30]=4.5
raw += np.random.default_rng(1).normal(0,0.03,len(t))
GAP=0.5; HOLD=2.5
last=0.0; gs=None; filt=[]
for ti,r in zip(t,raw):
    f=r
    if last<=0.05: last=r
    if r>last+GAP:
        if gs is None: gs=ti
        if ti-gs<HOLD: f=last
        else: last=r
    else:
        gs=None; last=r
    filt.append(f)
filt=np.array(filt)
fig,ax=plt.subplots(figsize=(10,4.6),dpi=100)
fig.patch.set_facecolor(SURF); ax.set_facecolor(SURF)
ax.plot(t,raw,color=C2,lw=2,label="Raw radar distance (stock tracker follows this)")
ax.plot(t,filt,color=C1,lw=2.4,label="Asymmetric Delay Filter output")
ax.axvspan(18/v,21/v,color=C2,alpha=0.10,lw=0)
ax.axvspan(30/v,30/v+HOLD,color=C1,alpha=0.10,lw=0)
ax.annotate("1 s canopy gap (well)\nignored - no dive",xy=(6.5,3.0),xytext=(4.2,5.6),color=TXT,fontsize=10,
            arrowprops=dict(arrowstyle="-",color=TXT2,lw=1))
ax.annotate("Real terrain drop\naccepted after 2.5 s",xy=(10+HOLD,4.5),xytext=(10.6,2.2),color=TXT,fontsize=10,
            arrowprops=dict(arrowstyle="-",color=TXT2,lw=1))
ax.invert_yaxis()
ax.set_ylim(7.2,1.6)
ax.set_xlabel("Time (s)  -  drone flying at 3 m/s",color=TXT2); ax.set_ylabel("Distance below drone (m)",color=TXT2)
for s in ax.spines.values(): s.set_visible(False)
ax.tick_params(colors=TXT2,length=0); ax.grid(True,color=GRID,lw=0.8); ax.set_axisbelow(True)
leg=ax.legend(loc="lower right",frameon=False,labelcolor=TXT,fontsize=10)
fig.text(0.012,0.955,"Gap rejection vs. real terrain change",color=TXT,fontsize=14,weight="bold")
fig.text(0.012,0.905,"Simulated flight: filter logic replayed from surface_tracking.cpp (0.5 m threshold, 2.5 s hold)",color=TXT2,fontsize=9.5)
fig.subplots_adjust(left=0.08,right=0.98,top=0.85,bottom=0.13)
fig.savefig("docs/filter_simulation.svg",facecolor=SURF)
