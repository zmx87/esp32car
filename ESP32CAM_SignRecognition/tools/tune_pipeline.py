#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线调参：在固件路径上试不同降采样步长/红框阈值/采样方式，找最优组合。"""
import os, random
import numpy as np
from PIL import Image, ImageFilter

SRC = r"C:\Users\test\WorkBuddy\spaces\2026_11_24_12-11-27\ref\rules\signs"
SZ, SCALE = 32, 40
W, H = 320, 240
SEED = 20261124

def load_sign(c):
    img = Image.open(os.path.join(SRC, "sign_%d.png" % c)).convert("RGB")
    a = np.array(img)
    m = (a[:,:,0]>140)&(a[:,:,1]<110)&(a[:,:,2]<110)
    ys,xs=np.where(m)
    if len(xs)>10: img=img.crop((xs.min(),ys.min(),xs.max()+1,ys.max()+1))
    return img

def make_image(base, rng, nrng):
    gv=rng.randint(200,255); bg=(gv,gv,gv)
    canvas=Image.new("RGB",(W,H),bg)
    sc=rng.uniform(0.50,0.98)
    im=base.resize((max(10,int(base.width*sc)),max(10,int(base.height*sc))),Image.BILINEAR)
    im=im.rotate(rng.uniform(-14,14),resample=Image.BILINEAR,expand=True,fillcolor=bg)
    canvas.paste(im,((W-im.width)//2+rng.randint(-8,8),(H-im.height)//2+rng.randint(-8,8)))
    a=np.array(canvas).astype(np.float32)
    a*=rng.uniform(0.45,1.70); a=(a-128.0)*rng.uniform(0.70,1.40)+128.0
    for c in range(3): a[:,:,c]*=rng.uniform(0.85,1.15)
    ns=rng.uniform(0,13)
    if ns>0: a+=nrng.normal(0,ns,a.shape)
    a=np.clip(a,0,255).astype(np.uint8)
    im2=Image.fromarray(a)
    if rng.random()<0.35: im2=im2.filter(ImageFilter.GaussianBlur(rng.uniform(0.2,1.2)))
    return np.array(im2)

def feat_fw(arr, step, red_mode, resample):
    """resample: 'box' 区域平均 / 'bilinear' 双线性插值"""
    dh, dw = H//step, W//step
    sm = arr[0:dh*step:step, 0:dw*step:step, :]
    r=sm[:,:,0].astype(np.int16); g=sm[:,:,1].astype(np.int16); b=sm[:,:,2].astype(np.int16)
    gray=((r*77+g*150+b*29)>>8).astype(np.float32)
    if red_mode=='abs':
        red=(r>120)&(g<110)&(b<110)&(r>g*13//10)&(r>b*13//10)
        minpix=55
    else:  # rel: 与训练 red_bbox 一致
        red=(r>50)&(r>g*112//100+6)&(r>b*112//100+6)
        minpix=max(8, dh*dw//200)
    ys,xs=np.where(red); nred=len(xs)
    if nred<minpix: return None,'no_red'
    x0,x1=int(xs.min()),int(xs.max())+1; y0,y1=int(ys.min()),int(ys.max())+1
    bw,bh=x1-x0,y1-y0
    if bw<8 or bh<8: return None,'bad_box'
    if nred*100<bw*bh*4: return None,'sparse'
    x0=max(0,x0-1); y0=max(0,y0-1); x1=min(dw,x1+1); y1=min(dh,y1+1)
    bw,bh=x1-x0,y1-y0
    if resample=='box':
        out=np.zeros((SZ,SZ),dtype=np.float32)
        for sy in range(SZ):
            ya=y0+sy*bh//SZ; yb=y0+(sy+1)*bh//SZ
            if yb<=ya: yb=ya+1
            for sx in range(SZ):
                xa=x0+sx*bw//SZ; xb=x0+(sx+1)*bw//SZ
                if xb<=xa: xb=xa+1
                out[sy,sx]=gray[ya:yb,xa:xb].mean()
    else:
        crop=Image.fromarray(gray.astype(np.uint8)).crop((x0,y0,x1,y1)).resize((SZ,SZ),Image.BILINEAR)
        out=np.array(crop,dtype=np.float32)
    v=out.reshape(-1); mean=v.mean(); sd=((v-mean)**2).mean()**0.5
    if sd<1: sd=1
    q=np.clip(((v-mean)/sd*SCALE).astype(np.int8),-127,127).astype(np.int8)
    return q.reshape(SZ,SZ),'ok'

def ncc(a,b):
    return int((a.astype(np.int32)*b.astype(np.int32)).sum())/float(SZ*SZ*SCALE*SCALE)

def main():
    bases=[load_sign(i) for i in range(1,9)]
    rng=random.Random(SEED); nrng=np.random.default_rng(SEED)
    imgs=[[] for _ in range(8)]
    for c in range(8):
        tries=0
        while len(imgs[c])<40 and tries<800:
            tries+=1; imgs[c].append(make_image(bases[c],rng,nrng))
    idx=[list(range(40)) for _ in range(8)]
    for c in range(8): random.Random(SEED+c).shuffle(idx[c])

    configs=[(4,'abs','box'),(4,'rel','box'),(2,'abs','box'),(2,'rel','box'),(2,'rel','bilinear'),(4,'rel','bilinear')]
    for step,red,res in configs:
        tr=[]; te=[]; stats={}
        for c in range(8):
            tr.append([]); te.append([])
            for k in idx[c]:
                q,tag=feat_fw(imgs[c][k],step,red,res)
                stats[tag]=stats.get(tag,0)+1
                if k in idx[c][:32]: tr[-1].append(q)
                else: te[-1].append(q)
        correct=0; total=0
        for c in range(8):
            for q in te[c]:
                if q is None: continue
                sc=[max((ncc(q,t) for t in tr[cc] if t is not None),default=-2) for cc in range(8)]
                correct+=(int(np.argmax(sc))==c); total+=1
        print("step=%d red=%-3s res=%-8s  %2d/%2d = %5.1f%%  %s" %
              (step,red,res,correct,total,100.0*correct/max(1,total),stats))

if __name__=='__main__': main()
