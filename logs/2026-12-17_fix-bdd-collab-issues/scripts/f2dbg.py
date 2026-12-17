import pickle,glob,bisect,numpy as np,sys
L=sys.argv[1]
exec(open(L+'/scripts/followup_experiments.py').read().split("runs = [pickle.load")[0].replace("LOG = sys.argv[1]","LOG=None"))
runs=[pickle.load(open(f,'rb')) for f in sorted(glob.glob(L+'/results/cache/*.pkl')) if 'wrist' not in f]
for st in ('sim','real'):
    disp85=[]; lags=[]
    for r in [x for x in runs if x['setting']==st]:
        pe,pls=r['events']['E_PICK_END'],r['events']['E_PLACE_START']
        gts=[t for t,_ in r['grip']]; G=lambda t: r['grip'][min(len(gts)-1,bisect.bisect_left(gts,t))][1]
        td=pe+0.85*(pls-pe); disp85.append(np.linalg.norm(G(pls)[:3,3]-G(td)[:3,3]))
        # lag sweep: spread of handle-in-gripper position (marker_2 only)
        h=compose(r['markers'],OFFS[st]['handle'],('marker_2',))
        h=[(t,m) for t,m in h if pe+2<=t<=pls]
        if len(h)<20: continue
        best=None
        for d in np.arange(0,0.61,0.02):
            loc=np.array([(np.linalg.inv(G(t-d))@m)[:3,3] for t,m in h])
            med=np.median(loc,axis=0); sp=np.median(np.linalg.norm(loc-med,axis=1))
            if best is None or sp<best[1]: best=(d,sp, np.linalg.norm(med))
        lags.append(best)
    lags=np.array(lags)
    print(st,'gripper travel after 85%% drop: median %.3f min %.3f max %.3f'%(np.median(disp85),np.min(disp85),np.max(disp85)))
    print(st,'best lag per run: median %.2f s, p10 %.2f p90 %.2f; spread at best lag median %.3f m; |handle in gripper| median %.3f'%(np.median(lags[:,0]),np.percentile(lags[:,0],10),np.percentile(lags[:,0],90),np.median(lags[:,1]),np.median(lags[:,2])))
