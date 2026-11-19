"""Minimal raster-to-strokes: centerline for logos, outline for silhouettes.
No other legacy tracing modules, installers, or patch dependencies.
"""
from __future__ import annotations
import io, math
import cv2
import numpy as np
from PIL import Image,ImageOps


def binary_image(filename, max_side=650):
    im=Image.open(filename)
    im=ImageOps.exif_transpose(im)
    if im.mode in ('RGBA','LA') or 'transparency' in im.info:
        bg=Image.new('RGBA',im.size,'white')
        bg.alpha_composite(im.convert('RGBA'))
        im=bg.convert('RGB')
    im=im.convert('L');im.thumbnail((max_side,max_side),Image.Resampling.LANCZOS)
    gray=np.array(im)
    blur=cv2.GaussianBlur(gray,(3,3),0)
    _,thresh=cv2.threshold(blur,0,255,cv2.THRESH_BINARY_INV+cv2.THRESH_OTSU)
    # Keep narrow ink strokes, remove only small isolated components.
    n,labels,stats,_=cv2.connectedComponentsWithStats(thresh,8)
    keep=np.zeros(n,dtype=np.uint8)
    keep[1:]=((stats[1:,cv2.CC_STAT_AREA]>=5)).astype(np.uint8)
    return keep[labels]*255


def skeleton(binary):
    """Zhang-Suen thinning; pure numpy/OpenCV for ordinary installations."""
    im=np.pad((binary>0).astype(np.uint8),1)
    for _ in range(130):
        count=int(im.sum())
        for phase in (0,1):
            p2=im[:-2,1:-1];p3=im[:-2,2:];p4=im[1:-1,2:]
            p5=im[2:,2:];p6=im[2:,1:-1];p7=im[2:,:-2]
            p8=im[1:-1,:-2];p9=im[:-2,:-2]
            mid=im[1:-1,1:-1]
            n=p2+p3+p4+p5+p6+p7+p8+p9
            neighbours=(p2,p3,p4,p5,p6,p7,p8,p9,p2)
            transitions=sum(((a==0)&(b==1)).astype(np.uint8)
                            for a,b in zip(neighbours,neighbours[1:]))
            if phase==0:
                constraint=((p2*p4*p6)==0)&((p4*p6*p8)==0)
            else:
                constraint=((p2*p4*p8)==0)&((p2*p6*p8)==0)
            mask=(mid>0)&(n>=2)&(n<=6)&(transitions==1)&constraint
            mid[mask]=0
        if im.sum()==count:break
    return im[1:-1,1:-1]*255


def centerline_strokes(binary):
    sk=skeleton(binary)
    ys,xs=np.nonzero(sk)
    pts={(int(x),int(y)) for x,y in zip(xs,ys)}
    steps=((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1))
    graph={}
    for x,y in pts:
        adj=[]
        for dx,dy in steps:
            p=(x+dx,y+dy)
            if p not in pts:continue
            if dx and dy and ((x+dx,y) in pts or (x,y+dy) in pts):continue
            adj.append(p)
        graph[(x,y)]=adj
    visited=set();paths=[]
    def edge(a,b):return (a,b) if a<b else (b,a)
    def trace(p,next_p):
        line=[p];cur=next_p;previous=p
        visited.add(edge(p,cur))
        while True:
            line.append(cur)
            if cur==p or len(graph[cur])!=2:break
            remain=[x for x in graph[cur] if x!=previous]
            if not remain:break
            following=remain[0]
            if edge(cur,following) in visited:break
            visited.add(edge(cur,following))
            previous,cur=cur,following
        if len(line)>=3 and sum(math.dist(a,b) for a,b in zip(line,line[1:]))>=8:
            contours=np.array(line,dtype=np.float32).reshape(-1,1,2)
            path=cv2.approxPolyDP(contours,.8,False).reshape(-1,2).tolist()
            if len(path)>1:paths.append(path)
    # Trace branches first, then isolated closed loops.
    for p,nn in graph.items():
        if len(nn)!=2:
            for nxt in nn:
                if edge(p,nxt) not in visited:trace(p,nxt)
    for p,nn in graph.items():
        for nxt in nn:
            if edge(p,nxt) not in visited:trace(p,nxt)
    return paths


def image_to_strokes(filename,mode='centerline'):
    binary=binary_image(filename)
    if mode=='centerline':
        return centerline_strokes(binary)
    contours,_=cv2.findContours(binary,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
    out=[]
    for c in contours:
        if cv2.arcLength(c,True)<20:continue
        p=cv2.approxPolyDP(c,.9,True).reshape(-1,2).astype(float).tolist()
        if len(p)>=3:
            p.append(p[0]);out.append(p)
    return out
