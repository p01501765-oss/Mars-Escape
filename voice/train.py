"""Offline character + pinyin policy. Reproducible training; no microphone samples."""
import json, random, re, sys
from pathlib import Path
from functools import lru_cache
import numpy as np
from pypinyin import lazy_pinyin

ROOT=Path(sys.executable if getattr(sys,'frozen',False) else __file__).resolve().parent
SEEDS={
'reject':'天气真好 今天星期几 小狗你好 没事了 你叫什么名字 这是什么 看看左边 看看右边 你在哪里 左边有球 这个球是红色的 我去上楼 你喜欢走路吗 左右都可以 我先走了 先不走了 你会干什么 谢谢 你真棒 向左走两米 什么颜色 我来了 他来了 大家好 上下楼很累 拐弯处有车 狗狗真聪明 开始上课了 我站起来了 同学们坐下了 刚刚在干嘛 不要转 不许动 别走了 不要蹲下 不许后退 不能拿球 打开灯 前面的路好走吗 这是我的小狗',
'come':'过来 靠近一点 走近点 到这来 来我这里 来这边 到我身边来 走到我跟前 向我靠近 往我这走 往前走 向前走一步 前进 前进一点 往前挪 往前迈一步 往前来 朝前走 向前移动 前面走两步 走过来 过来找我 跟上来 到这里来 靠我近一点',
'away':'后退 往后退点 退一步 退后 向后退一小步 往后走 倒退 离远点 离我远些 往后挪 走开 退回去 向后移动 朝后走 退开一点 往后倒 往后撤 退到后面去 倒回来 退后一点 走远点 离我远一些',
'up':'站起来 起立 站好 站直 起身 起来 快起来 站起来活动活动 起身站好 站稳 起立站好 从地上起来 重新站起来 起来吧 站起来等我 起立一下 直起身子 站起身来 站起来了',
'sit':'蹲下来 蹲下 坐下 趴下 先坐好 趴下来 休息一下 坐着等我 蹲好 蹲一会 坐下来休息 原地坐下 趴好 坐好别跑 低下身子 蹲着 坐下等我 在这里坐下 原地休息一下 蹲低一点',
'left':'左转 向左转 往左转个弯 转向左边 左拐 往左拐 向左拐一下 朝左边转 转到左边 往左转九十度 向左转90度 左转弯 朝左转个身 往左扭头 向左转身 面向左边 转个左弯 往左边拐个弯 左边转一下',
'right':'右转 向右转 往右转个弯 转向右边 右拐 往右拐 向右拐一下 朝右边转 转到右边 往右转九十度 向右转90度 右转弯 朝右转个身 往右扭头 向右转身 面向右边 转个右弯 往右边拐个弯 右边转一下',
'ascend':'上楼 上楼梯 爬楼梯 上台阶 爬上去 往楼上走 走上去 顺着台阶上去 爬上楼去 上到平台 去楼上 登上台阶 登上楼梯 向上爬 上楼去 上去吧 爬上前面的楼梯 走到楼上去',
'descend':'下楼 下楼梯 下台阶 走下去 往楼下走 从楼上下来 爬下去 顺着楼梯下去 下来 下到楼下 下去吧 从平台下来 从台阶上走下来 走到楼下 去楼下 从楼梯走下来 往下走 下楼去',
'place':'放下 松开 把它放下 放到地上 放下来 放开 把球放在地面 把小球放下 把手里的东西放下 松爪 放开爪子 把球放好 将它放在这里 放这儿吧 轻轻放下 放掉小球 释放小球',
'goal':'去终点 走到终点 前往终点 去终点等我 抵达终点 到终点去 自己走到终点 出发去终点 直接去终点 前进到终点 跑到终点 去终点那里等着'
}
LABELS=tuple(SEEDS)
@lru_cache(maxsize=8192)
def tokens(text):
    result=set()
    for prefix,parts in [('c',list(text)),('p',lazy_pinyin(text))]:
        for k in (1,2,3):
            for i in range(len(parts)-k+1):
                result.add(prefix+'/'.join(parts[i:i+k]))
    return result

def encode(texts,vocab):
    x=np.zeros((len(texts),len(vocab)+1),np.float32)
    for j,s in enumerate(texts):
        for t in tokens(s):
            if t in vocab:
                x[j,vocab[t]]=1
    x/=np.maximum(np.linalg.norm(x,axis=1,keepdims=True),1)
    x[:,-1]=.25
    return x

def softmax(x):
    z=np.exp(x-x.max(axis=1,keepdims=True))
    return z/z.sum(axis=1,keepdims=True)

def corpus():
    rng=random.Random(332)
    train=[]; val=[]
    for label,phrases in SEEDS.items():
        for s in phrases.split():
            train.append((s,label))
            for _ in range(12):
                train.append((rng.choice(['','请','小狗','请你','麻烦','帮我','狗狗','能不能','现在','快','可以'])+s+
                              rng.choice(['','吧','一下','好吗','可以吗','啊','行吗','好不好']),label))
            val.append(('劳驾你'+s+'行不行',label))
    return train,val

def learn():
    rng=np.random.default_rng(332)
    train,val=corpus()
    vocab={t:i for i,t in enumerate(sorted(set().union(*(tokens(s) for s,_ in train))))}
    def batch(data):
        return encode([s for s,_ in data],vocab),np.array([LABELS.index(y) for _,y in data])
    x,y=batch(train)
    xt,yt=batch(val)
    w=np.zeros((x.shape[1],len(LABELS)),np.float32)
    eye=np.eye(len(LABELS),dtype=np.float32)
    def report(name):
        p=softmax(xt@w)
        print(name,'validation',len(yt),'top1',round(float(np.mean(p.argmax(1)==yt)),4),
              'correct and confident',round(float(np.mean((p.argmax(1)==yt)&(p.max(1)>.70))),4))
    print('seed=332, train',len(x),'features',len(vocab))
    for _ in range(550):
        idx=rng.integers(len(x),size=96)
        z=x[idx]
        w+=4.0*z.T@(eye[y[idx]]-softmax(z@w))/len(z)
    report('supervised')
    np.savez_compressed(ROOT/'supervised.npz',weights=w)
    rewards=[]
    for step in range(900):
        if step%100==0:
            hard=np.argsort(softmax(x@w)[np.arange(len(x)),y])[:len(y)//5]
        idx=np.r_[rng.choice(hard,48),rng.integers(len(x),size=48)]
        z=x[idx]; p=softmax(z@w)
        a=np.minimum((p.cumsum(1)<rng.random((len(idx),1))).sum(1),len(LABELS)-1)
        reward=np.where(a==y[idx],1.,np.where(a==0,-.2,np.where(y[idx]==0,-5.,-2.)))
        rewards.append(reward.mean())
        # REINFORCE with a constant baseline, using sampled actions.
        w+=1.8*z.T@((eye[a]-p)*(reward[:,None]-.5))/len(z)
        if step%300==299:
            report('bandit '+str(step+1))
            print('mean reward',round(float(np.mean(rewards[-300:])),4))
    (ROOT/'vocab.json').write_text(json.dumps(vocab,ensure_ascii=False),encoding='utf8')
    np.savez_compressed(ROOT/'policy.npz',weights=w)

@lru_cache(maxsize=2)
def model(name):
    vocab=json.loads((ROOT/'vocab.json').read_text(encoding='utf8'))
    with np.load(ROOT/(name+'.npz')) as data:
        return vocab,data['weights']

def predict(text,name='policy'):
    vocab,w=model(name)
    p=softmax(encode([text],vocab)@w)[0]
    return LABELS[p.argmax()],float(p.max())

if __name__=='__main__':
    learn()
