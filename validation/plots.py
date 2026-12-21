"""Render camera, scan and odometry evidence from the measured course data."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle
from report import OUT, messages, stamp_ns

plt.rcParams.update({'font.size':10, 'text.color':'#142943', 'axes.labelcolor':'#142943',
                     'axes.spines.top':False, 'axes.spines.right':False, 'axes.edgecolor':'#9daeba',
                     'xtick.color':'#405367','ytick.color':'#405367','axes.titleweight':'bold'})
blue, orange = '#006B89', '#c35015'
for course in ('task1','task2'):
    fig, axes = plt.subplots(2,1,figsize=(11,5.7),sharex=True, layout='constrained')
    fig.suptitle(f'Task {course[-1]}    /    Lateral trajectory', ha='left',x=.065,weight='bold',size=16)
    for ax,profile in zip(axes, ('baseline','nominal')):
        data = np.loadtxt(OUT/f'{course}-{profile}.csv',delimiter=',',skiprows=1)
        t,x,y,_,ex,ey = data[:,:6].T
        ax.set_title(profile.capitalize(),loc='left',fontsize=11)
        ax.set_xlim(0,10.1)
        ax.grid(True,alpha=.15)
        if course=='task2':
            for lane in (-.2,.2):
                ax.axhline(lane,color='#738699',ls=':',lw=1)
            for px,py in ((4,-.2),(8,.2)):
                ax.add_patch(Rectangle((px-.1,py-.1),.2,.2,fc='#815038',alpha=.8))
            ax.set_ylim(-.5,.5)
            ax.set_ylabel('Lateral position (m)')
            scale = 1
        else:
            ax.axhline(0,color='#738699',ls=':',lw=1)
            ax.set_ylabel('Lateral position (mm)')
            scale=1000
        ax.plot(x,scale*y,c=blue,label='Gazebo model',lw=2)
        ax.plot(ex,scale*ey,c=orange,ls='--',label='M2 estimate',lw=1.7)
        if profile=='baseline':
            ax.legend(ncol=2,loc='upper left',frameon=False)
        ax.set_xticks(range(11))
    axes[1].set_xlabel('Forward position from start (m)')
    fig.savefig(OUT/f'{course}-trajectory.png',dpi=160)
    plt.close(fig)

dst = OUT/'raw/task2-baseline'
best = {}
for topic,arrival,msg in messages(dst):
    if topic not in ['/camera/image_raw','/scan']:
        continue
    time = stamp_ns(msg.header.stamp)/1e9
    target = 14. if topic=='/camera/image_raw' else best.get('/camera/image_raw',(14.,))[0]
    if topic not in best or abs(time-target)<abs(best[topic][0]-target):
        best[topic]=(time,msg)
ti,cam = best['/camera/image_raw']
ts,scan = best['/scan']
fig,(a,b) = plt.subplots(1,2,figsize=(10,4.6),layout='constrained')
a.imshow(np.frombuffer(cam.data,dtype=np.uint8).reshape(cam.height,cam.step)[:,:cam.width],
         cmap='gray',vmin=0,vmax=255)
a.axis('off')
a.set_title(f'Mono camera    /    {ti:.3f} s',loc='left',pad=12)
r = np.array(scan.ranges)
theta = scan.angle_min+np.arange(len(r))*scan.angle_increment
valid = np.isfinite(r)&(r>=scan.range_min)&(r<scan.range_max)
b.scatter(r[valid]*np.cos(theta[valid]),r[valid]*np.sin(theta[valid]),color=orange,s=20,label='LiDAR hits')
b.scatter([0],[0],marker='>',color=blue,s=75,label='Sensor')
b.set(xlim=(-.3,2.7),ylim=(-1.1,1.1),xlabel='Forward (m)',ylabel='Left (m)')
b.set_aspect('equal')
b.set_title(f'Forward scan detail    /    {ts:.3f} s',loc='left',pad=12)
b.legend(frameon=False,ncol=2)
b.grid(True,alpha=.20)
fig.savefig(OUT/'sensors.png',dpi=160)
