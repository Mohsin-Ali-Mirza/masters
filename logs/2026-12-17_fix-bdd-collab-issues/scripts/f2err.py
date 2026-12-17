import pickle,glob,bisect,numpy as np,sys
sys.argv=[sys.argv[0],sys.argv[1]]
exec(open(sys.argv[1]+'/scripts/followup_experiments.py').read().split("runs = [pickle.load")[0].replace("LOG = sys.argv[1]","LOG=None"))
L=sys.argv[1]
runs=[pickle.load(open(f,'rb')) for f in sorted(glob.glob(L+'/results/cache/sim__*.pkl'))]
rows=[]
for r in runs:
    pe,pls=r['events']['E_PICK_END'],r['events']['E_PLACE_START']
    gts=np.array([t for t,_ in r['gt']]); ghx=np.array([(m@H_IN_ROOT)[:3,3] for _,m in r['gt']])
    def gt_at(t):
        i=np.searchsorted(gts,t)
        if i<=0 or i>=len(gts): return None
        w=(t-gts[i-1])/(gts[i]-gts[i-1]); return ghx[i-1]+w*(ghx[i]-ghx[i-1])
    for k in ('marker_1','marker_2'):
        for t,m in r['markers'][k]:
            if not pe<=t<=pls: continue
            h=(m@OFFS['sim']['handle'][k])[:3,3]
            errs=[]
            for lag in np.arange(0,1.01,0.05):
                g=gt_at(t-lag); errs.append(np.inf if g is None else np.linalg.norm(h-g))
            e0=errs[0]; best=int(np.argmin(errs))
            # marker normal tilt from horizontal (z axis of marker should be horizontal for wall-mounted markers)
            tilt=np.degrees(np.arcsin(abs(m[2,2])))
            rows.append((k,e0,best*0.05,errs[best],tilt))
a=np.array([(x[1],x[2],x[3],x[4]) for x in rows]); ks=np.array([x[0] for x in rows])
big=a[:,0]>0.06
print('n',len(a),'big',big.sum())
for k in ('marker_1','marker_2'):
    s=(ks==k); b=s&big
    print(k,'n',s.sum(),'big',b.sum(),'median err',np.median(a[s,0]).round(3),
      'big: median best lag',np.median(a[b,1]) if b.any() else None,'median err at best lag',np.median(a[b,2]).round(3) if b.any() else None,
      'share of big fixed by lag<=0.5s (err<0.06)', (a[b,2]<0.06)[a[b,1]<=0.5].sum(),'/',b.sum(),
      'tilt big median',np.median(a[b,3]).round(1) if b.any() else None,'tilt ok median',np.median(a[s&~big,3]).round(1))
# overall lag that minimises median error
