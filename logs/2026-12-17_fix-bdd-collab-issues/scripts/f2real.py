import pickle,glob,bisect,numpy as np,sys
L=sys.argv[1]
exec(open(L+'/scripts/followup_experiments.py').read().split("runs = [pickle.load")[0].replace("LOG = sys.argv[1]","LOG=None"))
for f in sorted(glob.glob(L+'/results/cache/real__*.pkl')):
    if 'wrist' in f: continue
    r=pickle.load(open(f,'rb')); pe,pls=r['events']['E_PICK_END'],r['events']['E_PLACE_START']
    mk={k:[(t-0.24,m) for t,m in v] for k,v in r['markers'].items()}
    h=compose(mk,OFFS['real']['handle'],('marker_2',))
    tl=f2_ticks(h,r['grip'],pe+2,pls)
    fr=[x for x in tl if x[1] in (0,1)]
    d=np.array([x[2] for x in fr]) if fr else np.array([np.nan])
    # longest false stretch
    best=0;start=None;dur=[]
    for t,v,_ in fr:
        if v==0:
            start=t if start is None else start; best=max(best,t-start)
        else: start=None
    # handle-in-gripper (local) median vector
    gts=[t for t,_ in r['grip']]
    loc=[(np.linalg.inv(r['grip'][min(len(gts)-1,bisect.bisect_left(gts,t))][1])@m)[:3,3] for t,m in h if pe+2<=t<=pls]
    lm=np.median(loc,axis=0) if loc else [np.nan]*3
    print(f[-40:-4], 'fresh',len(fr),'false %.0f%%'%(100*np.mean(d>=0.12)) ,'d med %.3f p90 %.3f'%(np.nanmedian(d),np.nanpercentile(d,90)),'longest F %.1fs'%best, 'handle-in-gripper', np.round(lm,3), absorb(tl))
