import sys;from compare import *
import json
def rot(im,deg,interp,fill):
    M_=cv2.getRotationMatrix2D((W/2-.5,H/2-.5),deg,1);return cv2.warpAffine(im,M_,(W,H),flags=interp,borderMode=cv2.BORDER_CONSTANT,borderValue=fill)
def score(n,D,th=1):
    lt,mu,sd=M[n];o=ort.SessionOptions();o.intra_op_num_threads=2;S=ort.InferenceSession(n+'.onnx',o);inp=S.get_inputs()[0].name
    C=np.zeros((8,8))
    for im,g,lev in D:
        x=im if lev is None else rot(im,lev,cv2.INTER_LINEAR,(.45,.45,.45))
        y=S.run(None,{inp:((x-np.array(mu,np.float32))/np.array(sd,np.float32)).transpose(2,0,1)[None].astype(np.float32)})[0][0]
        y=y.argmax(0) if y.ndim==3 else y
        p=lt[y.astype(int)]
        if lev is not None:p=rot(p,-lev,cv2.INTER_NEAREST,1)
        v=g<8;C+=np.bincount(g[v].astype(int)*8+p[v],minlength=64).reshape(8,8)
    ob=C[2:,2:].sum();ms=C[2:,:2].sum();fa=C[:2,2:].sum()
    return f"obst IoU {100*ob/(ob+ms+fa):4.1f} rec {100*ob/(ob+ms):4.1f} prec {100*ob/(ob+fa):4.1f} | "+' '.join(f'{G[i][:5]} {100*C[i,2:].sum()/max(C[i].sum(),1):.0f}' for i in range(2,8))
if __name__=='__main__':
    R=[load(f) for f in fs[::4]];sim=[]
    for i in range(200):
        im=cv2.imread(f'sim_test/{i:04d}.png')[:,:,::-1].astype(np.float32)/255;l=((cv2.imread(f'sim_test/{i:04d}_l.png',0).astype(int)+16)//32);l[l>7]=1
        sim.append((im,l.astype(np.uint8),np.degrees(json.load(open(f'sim_test/{i:04d}.json'))['roll'])))
    for n in sys.argv[1:]:
        print(n)
        for d in (0,15,30):
            Q=[(rot(im,-d,cv2.INTER_LINEAR,(.45,.45,.45)),rot(g,-d,cv2.INTER_NEAREST,255),None) for im,g in R]
            print(f'  photos banked {d:2d}:          ',score(n,Q),flush=True)
            if d:print(f'  photos banked {d:2d}, levelled:',score(n,[(a,b,d) for a,b,_ in Q]),flush=True)
        print('  sim as seen:               ',score(n,[(a,b,None) for a,b,_ in sim]),flush=True)
        print('  sim levelled +:            ',score(n,sim),flush=True)
        print('  sim levelled -:            ',score(n,[(a,b,-r) for a,b,r in sim]),flush=True)
