# Ocena rysunku / planu wzgledem wzorca pomieszczen z projektu CAD (wzorzec.json: {pietro: [{nazwa, pow, obrys}]}) - narzedzie robocze 7.12.2026
import json, sys, math, numpy as np
from shapely.geometry import Polygon
from shapely import affinity
from shapely.ops import unary_union
from scipy.optimize import linear_sum_assignment
WZ=json.load(open('' + __import__('os').environ.get('L2_WZORZEC', 'wzorzec.json') + ''))
def kat_plan(pl_k):
    S=[np.asarray(q,float) for q in pl_k.get('sciany') or [] if len(q)>=2]
    d=np.array([q[-1]-q[0] for q in S]); L=np.hypot(d[:,0],d[:,1]); kk=np.arctan2(d[:,1],d[:,0])
    return math.degrees(math.atan2((L*np.sin(4*kk)).sum(),(L*np.cos(4*kk)).sum())/4)
def dopasuj(R,T):
    """R: pokoje (shapely) w ukladzie osi, T: wzorzec -> najlepsza transformacja (obrot 90k, odbicie, przesuniecie)"""
    best=None; UT=unary_union(T); ct=UT.envelope.centroid
    for fl in (1,-1):
        for r in (0,90,180,270):
            Q=[affinity.rotate(affinity.scale(g,xfact=fl,origin=(0,0)),r,origin=(0,0)) for g in R]
            c=unary_union(Q).envelope.centroid; dx,dy=ct.x-c.x,ct.y-c.y
            for it,(zak,kr) in enumerate(((1.0,0.25),(0.25,0.05),(0.05,0.01))):
                bb=None
                for ax in np.arange(-zak,zak+1e-9,kr):
                    for ay in np.arange(-zak,zak+1e-9,kr):
                        Q2=[affinity.translate(g,dx+ax,dy+ay) for g in Q]
                        s=sum(max(q.intersection(t).area for q in Q2) for t in T)
                        if bb is None or s>bb[0]: bb=(s,ax,ay)
                dx+=bb[1]; dy+=bb[2]
            if best is None or bb[0]>best[0]: best=(bb[0],[affinity.translate(g,dx,dy) for g in Q])
    return best[1]
def ocen(pokoje,kat,pietro,opis,szcz=True):
    R=[affinity.rotate(Polygon(o).buffer(0),-kat,origin=(0,0)) for o in pokoje]
    T=[Polygon(w['obrys']) for w in WZ[pietro]]; N=[w['nazwa'] for w in WZ[pietro]]
    Q=dopasuj(R,T)
    I=np.array([[t.intersection(q).area/t.union(q).area for q in Q] for t in T])
    r,c=linear_sum_assignment(-I); ea=[];ed=[];io=[]
    for i,j in zip(r,c):
        t,q=T[i],Q[j]; bt,bq=t.bounds,q.bounds
        dd=[(bq[2]-bq[0])-(bt[2]-bt[0]),(bq[3]-bq[1])-(bt[3]-bt[1])]
        kr=[bq[k]-bt[k] for k in range(4)]
        if szcz: print(f'   {N[i]:18s} wz {t.area:6.2f} auto {q.area:6.2f} ({(q.area/t.area-1)*100:+5.1f} %) IoU {I[i,j]:.2f} wymiary {dd[0]*100:+5.0f} {dd[1]*100:+5.0f} cm  krawedzie x0 {kr[0]*100:+4.0f} y0 {kr[1]*100:+4.0f} x1 {kr[2]*100:+4.0f} y1 {kr[3]*100:+4.0f}')
        if I[i,j]>0.5: ea.append(abs(q.area/t.area-1)*100); ed+= [abs(x)*100 for x in kr]; io.append(I[i,j])
    print(f'{opis} [{pietro}]: pokoi {len(Q)}/{len(T)}, dopasowanych {len(io)}, IoU sr. {np.mean(io):.3f}, blad pow. sr. {np.mean(ea):.1f} %, krawedzie: sr. {np.mean(ed):.1f} cm, mediana {np.median(ed):.1f}, p90 {np.percentile(ed,90):.1f} cm; suma {sum(q.area for q in Q):.1f} / {sum(t.area for t in T):.1f} m2')
    return np.mean(ed)
if __name__=='__main__':
    d=sys.argv[1]; pietra=sys.argv[2].split(','); szcz=len(sys.argv)>3
    PL=json.load(open(d+'/plan.json')); RY=json.load(open(d+'/rysunek.json'))
    for k,pi in zip(sorted(PL['kondygnacje'],key=lambda k:k['podl']),pietra):
        kat=kat_plan(k)
        ocen([p['obrys'] for p in k['pomieszczenia']],kat,pi,d+' plan   ',szcz)
        rk=[x for x in RY['kondygnacje'] if x['nr']==k['nr']][0]
        ocen([p['obrys'] for p in rk['pomieszczenia']],kat,pi,d+' rysunek',szcz)
