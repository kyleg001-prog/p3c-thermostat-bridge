"""Offline P3c power screening. Python 3, standard library. No hardware I/O."""
import math, csv
from pathlib import Path
from itertools import product
def run(vac,load,cap,r9,source,steps=4000):
    # 60 Hz sine. Assume 1.2 ohms cold fuse, 0.8 V D1 and 0.6 V D5.
    # Start precharged, check settled cycles only. Flag collapse below VIN=4 V.
    dt=1/(60*steps)
    v=vac*math.sqrt(2)-0.8
    power=3.305*(load if load else .2)/0.75
    wave=[vac*math.sqrt(2)*math.cos(2*math.pi*j/steps)-0.8 for j in range(steps)]
    for k in range(12):
        ss=peak=0.0
        low=100
        for j,vs in enumerate(wave):
            if v<4.6:return [vac,load,cap,r9,source,'UVLO','','','','','']
            i=max(0,(vs-v)/(r9+1.2+source))
            p=3.305*.5/.75 if not load and .75<=j/steps<.87 else power
            v+=dt*(i-p/(v-0.6))/(cap*1e-6)
            low=min(v-0.6,low)
            peak=max(i,peak)
            ss+=i*i
    rms=(ss/steps)**.5
    return [vac,load,cap,r9,source,'OK',round(rms,5),round(peak,4),round(rms*rms*r9,4),round(low,3),round(rms*vac,3)]
if __name__=='__main__':
    rows=[run(v,i,c,r,z) for v,i,c,r,z in product([20,24,30],[.1,.2,.3,.5,.6,0],[144,180,216],[9.5,10,10.5],[0,2,5])]
    with Path(__file__).with_name('power-corners.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['VAC','Iout_A_0_means_200mA_plus_2ms_500mA','C5_uF','R9_ohm','source_ohm','screen','F1_RMS_A','peak_A','R9_W','VIN_min_V','input_VA']);w.writerows(rows)
    for i in [.1,.2,.3,.5,.6,0]:
        good=[r for r in rows if r[1]==i and r[5]=='OK']
        print(i,len(good),'of 81 settled, max RMS / peak / W, min VIN, max VA', [op(r[j] for r in good) for j,op in [(6,max),(7,max),(8,max),(9,min),(10,max)]])
        print('  nominal',run(24,i,180,10,2))
    vmax=30*math.sqrt(2)
    print('Empty cap step, 221 uF total, no load, ideal diodes, 9.5 ohm only')
    print('A, A^2s, J',vmax/9.5,vmax**2*221e-6/(2*9.5),vmax**2*221e-6/2)
    for t in [20,100,500,1000]:
        print('69.4 V rectangular pulse, duration us / VRAW', t,69.4-(69.4-vmax)*math.exp(-t/(9.5*144)))
