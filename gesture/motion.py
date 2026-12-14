"""One decision per hand entry. x,y are image fractions, y positive up."""
from pathlib import Path
from functools import lru_cache
import numpy as np

ROOT = Path(__file__).resolve().parent
LABELS = 'idle come away up sit ascend descend pick place left right'.split()
T = np.linspace(0,1,32)


def measure(hand, width, height):
    xyz = np.array([(p.x*width,p.y*height,p.z*width) for p in hand])
    palm = xyz[[0,5,9,13,17]].mean(0)
    fingers = xyz[1:].reshape(5,4,3)[1:]
    length = np.linalg.norm(np.diff(fingers,axis=1),axis=2).sum(1)
    span = np.linalg.norm(fingers[:,3]-fingers[:,0],axis=1)
    openness = np.clip((np.median(span/(length+1e-6))-.46)/.49,0,1)
    return [palm[0]/width,1-palm[1]/height,openness]


def features(a):
    a = (a[:,2:]+2*a[:,1:-1]+a[:,:-2])/4
    d = a[:,-3:].mean(1)-a[:,:3].mean(1)
    r = np.ptp(a,axis=1)
    travel = np.abs(np.diff(a[:,::2],axis=1)).sum(1)
    return np.column_stack([d,np.abs(d),r,travel,travel-r,
                            a[:,:3,2].mean(1),a[:,-3:,2].mean(1),
                            a[:,:,2].mean(1),a[:,:,2].min(1),a[:,:,2].max(1)])


def generate(rng,n,noise=1):
    clips=[]
    for label in LABELS:
        def u(a,b):
            return rng.uniform(a,b,(n,1))
        t = np.clip((T-u(0,.23))/u(.53,.81),0,1)
        s = .5-.5*np.cos(np.pi*t)
        x,y,o = u(-.055,.055)*s,u(-.06,.06)*s,u(.78,1)+s*u(-.09,.09)
        sign = rng.choice([-1,1],(n,1))
        if label in ('up','sit','ascend','descend'):
            y = (1 if label in ('up','ascend') else -1)*u(.24,.51)*s
            if label in ('ascend','descend'):
                x = sign*u(.23,.49)*s
        elif label in ('left','right'):
            x = (1 if label=='right' else -1)*u(.27,.55)*s
        elif label=='away':
            x = sign*u(.105,.225)*np.sin(2*np.pi*u(1.2,2.3)*t)
        elif label=='come':
            o = o-u(.57,.96)*np.sin(2*np.pi*t)**2
        elif label in ('pick','place'):
            o = u(.01,.20)+u(.67,.87)*(s if label=='place' else 1-s)
        else:
            x,y,o = u(-.16,.16)*s,u(-.16,.16)*s,u(.05,.95)+u(-.24,.24)*s
            x[:n//4] *= 1.25
            o[n//4:n//2] = .95-.8*np.sin(np.pi*t[n//4:n//2])**2
        a=np.stack([x,y,o],axis=2)
        a+=rng.normal(size=a.shape)*[.009,.011,.048]*noise
        a[:,:,2]=a[:,:,2].clip(0,1)
        clips.append(a)
    return features(np.concatenate(clips)),np.repeat(np.arange(len(LABELS)),n)


def softmax(z):
    e=np.exp(z-z.max(1,keepdims=True))
    return e/e.sum(1,keepdims=True)


def train():
    rng=np.random.default_rng(332)
    x,y=generate(rng,1600)
    mean,std=x.mean(0),x.std(0)
    x=(x-mean)/std
    w=rng.normal(0,.19,(x.shape[1],40))
    b=np.zeros(40)
    v=rng.normal(0,.15,(40,len(LABELS)))
    c=np.zeros(len(LABELS))
    def step(rl):
        i=rng.integers(len(y),size=192)
        if rl:
            i[:96]=rng.choice(hard,96)
        h=np.tanh(x[i]@w+b)
        p=softmax(h@v+c)
        target=y[i]
        if rl:
            # Contextual bandit, sampled action and asymmetric error cost.
            a=(p.cumsum(1)<rng.random((len(i),1))).sum(1).clip(0,len(c)-1)
            reward=np.where(a==target,1.,np.where(a==0,-.35,np.where(target==0,-4.,-2.)))
            g=(np.eye(len(c))[a]-p)*reward[:,None]
        else:
            g=np.eye(len(c))[target]-p
        g*=(.018 if rl else .08)/len(i)
        dh=(g@v.T)*(1-h*h)
        v[:]+=h.T@g
        c[:]+=g.sum(0)
        w[:]+=x[i].T@dh
        b[:]+=dh.sum(0)
    val,truth=generate(np.random.default_rng(728),500,1.5)
    best=-1
    for epoch in range(7):
        if epoch:
            confidence=softmax(np.tanh(x@w+b)@v+c)[np.arange(len(y)),y]
            hard=np.argsort(confidence)[:len(y)//10]
        for _ in range(1100 if epoch==0 else 100):
            step(epoch>0)
        pred=decide(val,mean,std,w,b,v,c)[0]
        score=np.mean(pred==truth)-3*np.mean((truth==0)&(pred!=0))
        print('validation',epoch,'score',score)
        if score>=best:
            best=score
            chosen=epoch
            weights=dict(mean=mean,std=std,w=w.copy(),b=b.copy(),v=v.copy(),c=c.copy())
    np.savez(ROOT/'policy.npz',**weights)
    np.savez(ROOT/'reinforced.npz',mean=mean,std=std,w=w,b=b,v=v,c=c)
    test,y=generate(np.random.default_rng(8531),500,1.7)
    pred=decide(test,**weights)[0]
    print('selected bandit updates',chosen*100)
    print('synthetic test accuracy',np.mean(pred==y),'idle false triggers',np.sum(pred[:500]!=0))
    print('rows true, columns predicted',LABELS)
    k=len(LABELS)
    print(np.eye(k,dtype=int)[pred].reshape(k,500,k).sum(1))


def decide(f,mean,std,w,b,v,c):
    p=softmax(np.tanh((f-mean)/std@w+b)@v+c)
    dx,dy,op=f[:,:3].T
    rx,ry,ro=f[:,6:9].T
    sweep=(ry<.13)&(f[:,9]<1.35*abs(dx))&(f[:,17]>.62)
    valid=np.column_stack([np.zeros(len(p),bool),
        (ro>.48)&(abs(op)<.35)&(f[:,11]>1.45),
        (rx>.18)&(ry<.16)&(f[:,9]>1.65*rx),
        (dy>.19)&(rx<.15),(dy<-.19)&(rx<.15),
        (dy>.19)&(abs(dx)>.18),(dy<-.19)&(abs(dx)>.18),
        op<-.5,op>.5,(dx<-.23)&sweep,(dx>.23)&sweep])
    a=p.argmax(1)
    return np.where(valid[np.arange(len(a)),a] & (p.max(1)>=.90),a,0),p.max(1)


@lru_cache(maxsize=1)
def policy():
    with np.load(ROOT/'policy.npz') as model:
        return dict(model)


def classify(samples):
    if len(samples)<10:
        return 'idle',0.
    data=np.array(samples)
    t=data[:,0]-data[0,0]
    if len(t)<10 or np.diff(t).max()>.23 or t[-1]<.70:
        return 'idle',0.
    clip=np.stack([np.interp(T*t[-1],t,col) for col in data[:,1:].T],1)
    pred,score=decide(features(clip[None]),**policy())
    return LABELS[pred[0]],float(score[0])


def recognize(samples):
    """Finish early only after a stable endpoint or a completed repetitive gesture."""
    elapsed=samples[-1][0]-samples[0][0]
    if elapsed>=1.20:
        return classify(samples)
    if elapsed<.70 or len(samples)<10:
        return None
    tail=np.array([row[1:] for row in samples if row[0]>=samples[-1][0]-.17])
    action,score=classify(samples)
    if action=='idle' or score<(.90 if action in ('left','right') else .96):
        return None
    if action in ('come','away'):
        return (action,score) if elapsed>=.85 else None
    if len(tail)>=3 and np.all(np.ptp(tail,axis=0)<[.045,.055,.22]):
        return action,score
    return None


if __name__=='__main__':
    train()
