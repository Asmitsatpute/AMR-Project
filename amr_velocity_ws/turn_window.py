"""Offline only: summarize GROUND2 balanced turn logs, never send commands."""
import sys
import numpy as np


def measure(rows, reason, scan):
    t,l,r,g,lp,rp = np.asarray(rows,dtype=float).T
    t /= 1000
    dt = np.diff(t)
    sign = np.sign(rp[0])
    dx,dy,angle,err,fit = scan
    gyro = np.sum(g[1:]*dt)/1000
    if (reason not in ('TIME','TRAVEL','YAW') or not np.isfinite(scan).all()
            or t[0]!=0 or lp[-1]!=0 or rp[-1]!=0 or np.any(dt<0) or np.max(dt)>.055
            or np.any(sign*rp[:-1]<35) or np.any(-sign*lp[:-1]<35)
            or np.max(np.abs(rows[:,4:]))>40 or np.max(np.abs(g))>850
            or fit<.80 or err>.025 or sign*angle<=0 or abs(np.degrees(gyro)-angle)>2):
        return []
    # Discard first second of each start, partial windows, and slow or changing rates.
    blocks=[]
    for start in np.arange(1.,t[-1]-.499,.5):
        times=np.linspace(start,start+.5,26)
        rates=sign*np.interp(times,t,g)/1000
        mean=np.mean(rates)
        if mean<.04 or min(rates)<=0 or np.std(rates)>.20*mean:
            continue
        ticks=[np.diff(np.interp(times[[0,-1]],t,x))[0] for x in (l,r)]
        if -sign*ticks[0]<1 or sign*ticks[1]<1:
            continue
        blocks.append([sign*mean,*[v*np.pi*.1/96/.5 for v in ticks]])
    return blocks


if __name__=='__main__':
    groups={'CW':[], 'CCW':[]}
    for path in dict.fromkeys(sys.argv[1:]):
        with np.load(path) as data:
            rows=data['rows'];reason=str(data['status'][2]);scan=data['scan']
            blocks=measure(rows,reason,scan)
            direction='CCW' if rows[0,5]>0 else 'CW'
            print(path,direction,reason,'eligible seconds',len(blocks)*.5)
            groups[direction].extend(blocks)
    for name,blocks in groups.items():
        if blocks:
            print(name,len(blocks)*.5,'s, gyro rad/s and L/R wheel m/s means',np.mean(blocks,axis=0),
                  'gyro std',np.std(np.array(blocks)[:,0]))
