import numpy as np, sys
from model import HandSim
from scenarios import throw
from params import Params
def kmap(p, label, brakes=(12,15,20,30,40,50,65,80,100,147), jerks=(1500,3000,6000,12000,25000)):
    s=HandSim(p)
    print(label)
    print('brake\\jerk '+' '.join(f'{j:7d}' for j in jerks))
    M=[]
    for ab in brakes:
        row=[]
        for J in jerks:
            r=throw(s,a_brake=ab,jerk=J)
            row.append(np.nan if r.get('stuck') else (r['dvz']*1e3))
        M.append(row)
        print(f'{ab:9d}  '+' '.join(f'{v:7.1f}' for v in row))
    return np.array(M)
if __name__=='__main__':
    kmap(Params(),'baseline (dvz mm/s)')
    kmap(Params(band_F_open=1.0,band_k=0.35),'weak band')
    kmap(Params(paddle_gap=2.5,past_dc_deg=8.0),'nub gap 2.5, dc 8')
