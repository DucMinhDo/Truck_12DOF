"""Render vector paper figures from paperExport.m. Run after all batches."""
import csv
from pathlib import Path
import argparse
import numpy as np
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from matplotlib.lines import Line2D

data = Path(__file__).resolve().parents[1] / 'results' / 'paper'
parser = argparse.ArgumentParser()
parser.add_argument("output", type=Path)
parser.add_argument("figures", nargs="*", default=["planning","sweep","paths","tracking","mismatch","lanechange","reverse"])
args=parser.parse_args()
args.output.mkdir(parents=True,exist_ok=True)
mpl.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','DejaVu Serif'],
    'mathtext.fontset':'stix','font.size':9,'axes.labelsize':9,'xtick.labelsize':8,
    'ytick.labelsize':8,'legend.fontsize':8.5,'axes.spines.top':False,
    'axes.spines.right':False,'axes.linewidth':.6,'axes.edgecolor':'#485765',
    'lines.linewidth':1.25,'axes.grid':True,'axes.axisbelow':True,'grid.linewidth':.4,
    'grid.color':'#d8dfe5','pdf.fonttype':42,'axes.formatter.useoffset':False,
    'legend.frameon':False,'xtick.major.size':2.5,'ytick.major.size':2.5})
blue,red,green,gray='#165786','#c34c18','#007664','#586471'
colors=[blue,red,green]
styles=['-','--','-.']
markers=['o','s','^']

def summary(tag):
    with (data/f'{tag}.csv').open(encoding='utf-8-sig') as f:
        return {k:float(v) for k,v in next(csv.DictReader(f)).items() if k!='Case'}

def load(tag):
    return np.genfromtxt(data/f'{tag}_series.csv',delimiter=',',names=True,case_sensitive=True)

def panels(rows,cols,height):
    fig,axes=plt.subplots(rows,cols,figsize=(6.25,height),squeeze=False)
    for ax in axes.flat:
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.margins(x=.02,y=.1)
    return fig,axes.ravel()

def label(ax,x,y):
    ax.set_xlabel(x,labelpad=1);ax.set_ylabel(y,labelpad=2)

def save(fig,name,labels=None,mark=False):
    if labels:
        lines=[Line2D([0],[0],color=colors[i],ls=styles[i],marker=markers[i] if mark else None,
            markersize=4,markerfacecolor="white") for i in range(len(labels))]
        fig.legend(lines,labels,loc="upper center",bbox_to_anchor=(.5,1.01),ncol=len(labels),handlelength=3)
    fig.tight_layout(pad=.4,w_pad=1.15,h_pad=1.2,rect=(0,0,1,1-.24/fig.get_figheight() if labels else 1))
    fig.savefig(args.output/f'{name}.pdf',bbox_inches='tight',pad_inches=.035,metadata={'CreationDate':None})
    plt.close(fig)

def hy(ax,d,**style):
    t=d['t']
    ax.plot(np.column_stack((t,(t+np.r_[t[1:],t[-1]])/2)).ravel()[:-1],
            np.column_stack((d['hy'],d['mid'])).ravel()[:-1],**style)

def lines(i):
    return dict(color=colors[i],ls=styles[i],lw=1.45-.16*i)

def planning():
    fig,a=panels(2,2,3.48)
    for i,b in enumerate([0,3,2]):
        d=load(f'plan{b}_300_0')
        a[0].plot(d['t'],d['v'],**lines(i))
        hy(a[1],d,**lines(i))
        a[2].plot(d['s'],d['rear'],**lines(i))
        a[3].plot(d['s'],d['semi'],**lines(i))
    for i,y in enumerate([r'$v_x$ (m/s)',r'$H_y$ (kN)','Rear offset (m)','Trailer offset (m)']):
        label(a[i],"Time (s)" if i<2 else "Rear station (m)",y)
    save(fig,"planning",["A, unbounded","B, 3 kN","B, 2 kN"])

def sweep():
    fig,a=panels(2,3,3.36)
    xs=[2,3,4,5]
    m=[summary(f'plan{b}_300_0') for b in xs]
    for ax,key,y in zip(a,['Duration','Vmin','Peak','Gamma','Iterations','Seconds'],
            ['Duration (s)',r'Min. $v_x$ (m/s)',r'Peak $|H_y|$ (kN)',r'Peak $|\gamma|$ (deg)','IPOPT iterations','Solve time (s)']):
        ax.plot(xs,[r[key] for r in m],'o-',color=blue,ms=4,mfc='white')
        if key=='Vmin': ax.set_yticks([3.91954,3.91958,3.91962])
        if key=='Duration': ax.set_yticks([25.433,25.434,25.435])
        ax.set_xticks(xs);ax.set_xlim(1.8,5.2)
        label(ax,'Force bound (kN)',y)
    save(fig,'sweep')

def paths():
    d=load("nominal_B")
    road=np.loadtxt(data/'plan3_300_0_edges.csv',delimiter=',')
    # The reference exporter translates G_t(0) to (0,0).
    road[:,[0,2]]+=d["xr0"][0]-road[0,0]
    fig,axes=panels(1,2,2.9)
    for ax,k,title in zip(axes,"rs",["Tractor rear axle","Semitrailer axle"]):
        ax.fill(np.r_[road[:,0],road[::-1,2]],np.r_[road[:,1],road[::-1,3]],color='#e1e8ec')
        for j in [0,2]: ax.plot(road[:,j],road[:,j+1],color=gray,lw=.6)
        for i,suffix in enumerate(["0",""]):
            ax.plot(d["x"+k+suffix],d["y"+k+suffix],**lines(i))
        ax.set_aspect("equal",adjustable="box")
        ax.set_xlim(-13,55);ax.set_ylim(-5,70)
        label(ax,"X (m)","Y (m)")
        ax.set_title(title,fontsize=9)
    save(fig,"paths",["Reference","Case B"])

def tracking():
    fig,a=panels(3,2,4.95)
    for i,c in enumerate("BCD"):
        d=load("nominal_"+c)
        for ax,y in zip(a,[d['rear'],d['semi'],d['hy'],d['v']-d['vref'],d['rollt'],d['ls']]):
            ax.plot(d['t'],y,**lines(i))
    for ax,y in zip(a,['Rear error (m)','Trailer error (m)',r'$H_y$ (kN)',r'$v_x-v_{x,\rm ref}$ (m/s)',
                       r'$\phi_t$ (deg)',r'$\mathrm{LTR}_s$']):
        label(ax,"Time (s)",y)
    for v in [-3,3]: a[2].axhline(v,color=gray,lw=.9,ls=':')
    save(fig,'tracking',['B, passive','C, no disturbance feedback','D, active roll control'])

def mismatch():
    fig,axes=panels(2,2,3.55)
    scenarios=['nominal','wet','payload','noise']
    labels=['Nominal','Friction','Payload','Sensors']
    for ax,key,y in zip(axes,['RMS_Rear_m','PeakHy_kN','Exceedance_s','TrailerEnd_m'],
           ['Rear RMS error (m)',r'Peak $|H_y|$ (kN)',r'$T_{\rm exc}$ (s)','Exit error (m)']):
        for i,c in enumerate("BC"):
            vals=[summary(s+'_'+c)[key] for s in scenarios]
            ax.bar(np.arange(4)+.18*(2*i-1),vals,width=.35,color=colors[i],label='Case '+c)
        ax.set_xticks(range(4),labels)
        ax.grid(False,axis='x')
        if key=='PeakHy_kN': ax.axhline(3,color=gray,ls=':',lw=.9)
        ax.set_ylabel(y)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,bbox_to_anchor=(.5,1))
    fig.tight_layout(rect=(0,0,1,.92),pad=.4)
    fig.savefig(args.output/'mismatch.pdf',bbox_inches='tight',pad_inches=.035,metadata={'CreationDate':None})
    plt.close(fig)

def lanechange():
    fig,a=panels(2,3,3.52)
    for i,c in enumerate("BD"):
        m=[summary(f'dlc{j}_{c}') for j in range(1,5)]
        xs=[r['Speed_mps'] for r in m]
        assert np.allclose(xs,[13,14.5,16,17.5])
        for ax,key,y in zip(a,['RollT_deg','RollS_deg','PeakHy_kN','LTRf','LTRr','LTRs'],
             [r'Peak $|\phi_t|$ (deg)',r'Peak $|\phi_s|$ (deg)',r'Peak $|H_y|$ (kN)']+
             [r'Peak $|\mathrm{LTR}_'+k+'|$' for k in 'frs']):
            ax.plot(xs,[r[key] for r in m],marker=markers[i],ms=4.6-i,mfc='white',**lines(i))
            ax.set_xticks(xs,['13','14.5','16','17.5'])
            ax.set_xlim(12.75,17.75)
            label(ax,'Speed (m/s)',y)
    save(fig,'lanechange',['B, passive','D, active roll control'],True)

def reverse():
    fig,a=panels(1,2,2.15)
    l=np.loadtxt(data/'plan3_300_1_edges.csv',delimiter=',')
    a[0].fill(np.r_[l[:,0],l[::-1,2]],np.r_[l[:,1],l[::-1,3]],color='#e6edf1')
    for i in [0,2]: a[0].plot(l[:,i],l[:,i+1],color=gray,lw=.65)
    d=load("plan3_300_1")
    for i,k in enumerate(['r','s']):
        a[0].plot(d['x'+k],d['y'+k],label=['Rear','Trailer'][i],**lines(i))
    a[0].axis('equal')
    a[0].legend(loc='upper left',borderaxespad=0)
    label(a[0],'X (m)','Y (m)')
    for i,b in enumerate([0,3]):
        hy(a[1],load(f'plan{b}_300_1'),label=['A','B'][i],**lines(i))
    for v in [-3,3]: a[1].axhline(v,color=gray,lw=.85,ls=':')
    a[1].legend(loc='upper right',ncol=2,borderaxespad=0)
    label(a[1],'Time (s)',r'$H_y$ (kN)')
    save(fig,'reverse')

for name in args.figures:
    dict(paths=paths,planning=planning,sweep=sweep,tracking=tracking,mismatch=mismatch,lanechange=lanechange,reverse=reverse)[name]()

