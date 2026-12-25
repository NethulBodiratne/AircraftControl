import onnxruntime as ort,cv2,numpy as np,glob,os,time,sys
H,W=288,512
G=['sky','ground','building','tree','pole','vehicle','person','fence']  # groups
CV={0:0,1:2,2:4,3:1,4:1,5:3,6:4,7:7,8:5,9:6,10:6}
def lut(n,m,d=1):
    a=np.full(n,d,np.uint8)
    for g,l in m.items():
        for i in l:a[i]=G.index(g)
    return a
ADE=lut(150,dict(sky=[2],building=[0,1,8,14,25,48,51,61,79,84,86,88,106,114],tree=[4,17,72],pole=[42,43,87,93,136,82,36,149,123,100],vehicle=[20,80,83,102,76,103,90],person=[12,116,127,126],fence=[32,38,95]))
s=lambda *ids:[COCO.index(i) for i in ids]
miss=[11,25,28,29,44,65,67,68,70,82,90];COCO=[i for i in range(182) if i not in miss]
COCOL=lut(171,dict(sky=s(105,119,156),building=s(95,94,127,150,157,170,171,172,173,174,175,176,179,180,163,111),tree=s(168,96,128,93,141),pole=s(9,12,13,131,91,129),vehicle=s(2,4,5,6,7,8),person=s(0,1,3,15,16,17,18,19,20,37),fence=s(112,145,137)))
CITY=np.array([1,1,2,2,7,4,4,4,3,1,0,6,6,5,5,5,5,6,6],np.uint8)
M={'bism_ade':(ADE,[.45]*3,[.24]*3),'bism_coco':(COCOL,[.45]*3,[.24]*3),'bis2_ade':(ADE,[.4934,.4682,.4311],[.2568,.2551,.2742]),'bis2_coco':(COCOL,[.4696,.4464,.4072],[.2747,.2701,.2852]),'bis1_coco':(COCOL,[.4696,.4464,.4072],[.2747,.2701,.2852]),'yolo26n-sem-ade20k':(ADE,[0]*3,[1]*3),'yolo26s-sem-ade20k':(ADE,[0]*3,[1]*3),'fastscnn':(CITY,[.485,.456,.406],[.229,.224,.225])}
fs=sorted(glob.glob('cam/CamVid/test/*.png'))
def load(f):
    im=cv2.imread(f)[60:330];lb=cv2.imread(f.replace('/test/','/testannot/'),0)[60:330]
    im=cv2.resize(im,(W,H))[:,:,::-1].astype(np.float32)/255
    g=np.full(256,255,np.uint8)
    for k,v in CV.items():g[k]=v
    return im,cv2.resize(g[lb],(W,H),interpolation=cv2.INTER_NEAREST)
if __name__=='__main__':
    D=[load(f) for f in fs]
    for n in (sys.argv[1:] or M):
        lt,mu,sd=M[n];o=ort.SessionOptions();o.intra_op_num_threads=1
        S=ort.InferenceSession(n+'.onnx',o);inp=S.get_inputs()[0].name
        C=np.zeros((8,8));T=[]
        for im,g in D:
            x=((im-np.array(mu,np.float32))/np.array(sd,np.float32)).transpose(2,0,1)[None]
            t=time.perf_counter();y=S.run(None,{inp:x})[0];T.append(time.perf_counter()-t)
            y=y[0]
            if y.ndim==3:
                y=y.argmax(0)
            p=lt[y.astype(int)]
            if p.shape!=(H,W):p=cv2.resize(p,(W,H),interpolation=cv2.INTER_NEAREST)
            v=g<8;C+=np.bincount(g[v].astype(int)*8+p[v],minlength=64).reshape(8,8)
        iou=[C[i,i]/(C[i].sum()+C[:,i].sum()-C[i,i]) for i in range(8)]
        ob=C[2:,2:].sum();miss=C[2:,:2].sum();fa=C[:2,2:].sum()
        rec=[C[i,2:].sum()/C[i].sum() for i in range(2,8)]
        print(f"{n:20s} {os.path.getsize(n+'.onnx')/1e6:5.1f}MB {1000*np.median(T):5.0f}ms | obst IoU {100*ob/(ob+miss+fa):4.1f} recall {100*ob/(ob+miss):4.1f} prec {100*ob/(ob+fa):4.1f} | IoU "+' '.join(f'{G[i][:5]} {100*iou[i]:.0f}' for i in range(8))+' | found '+' '.join(f'{G[i+2][:5]} {100*r:.0f}' for i,r in enumerate(rec)),flush=True)
