import sys, time
from multiprocessing import Pool
import catch_mc as C
if __name__ == '__main__':
    import mujoco; print('mujoco', mujoco.__version__)
    t=time.time()
    jobs=[(nm,0.5,float(r0),7919*int(r0)+k) for nm in ('bare cup','3 petals rigid') for r0 in (25,30,50) for k in range(24)]
    with Pool(6) as p: res=p.map(C.run, jobs, chunksize=4)
    for nm in ('bare cup','3 petals rigid'):
        for r0 in (25,30,50):
            a=[x for x in res if x['name']==nm and x['r0']==r0]
            print(nm, r0, round(sum(x['result']=='caught' for x in a)/len(a),2))
    print('s', round(time.time()-t))
