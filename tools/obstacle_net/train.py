import sys,torch,numpy as np,cv2,glob,json,random,time
sys.path.insert(0,'bis');sys.argv=[sys.argv[0]]+sys.argv[1:]
import importlib;from compare import ADE,CV,G
import torch.nn.functional as F
torch.set_num_threads(2);H,W=288,512;random.seed(1);np.random.seed(1);torch.manual_seed(1)
B=importlib.import_module('lib.models.bisenetm')
import lib.models.bisenetm as bm
bm.modelzoo.load_url=lambda *a,**k:{}
m=bm.BiSeNetM(150,aux_mode='eval');m.load_state_dict(torch.load('model_final_m_ade20k.pth',map_location='cpu',weights_only=True));m.eval()
grp=torch.zeros(8,150);grp[torch.tensor(ADE.astype(int)),torch.arange(150)]=1
def group(l):  # b,150,h,w -> log-prob of 8 groups
    p=l.softmax(1);return torch.einsum('gc,bchw->bghw',grp,p).clamp_min(1e-6).log()
def logits(x):  # before the 4x upsample
    f4=m.stage4(m.enter4(x));f8=m.stage8(m.enter8(f4));f16=m.mix_stage(m.enter16(f8),m.star16,m.uib16);f32=m.mix_stage(m.enter32(f16),m.star32,m.uib32);f32=m.transformer(f32)
    return m.head[:-1](m.gather_feats([f4,f8,f16,f32]))
g=np.full(256,255,np.uint8)
for k,v in CV.items():g[k]=v
real=[(cv2.imread(f)[:,:,::-1],g[cv2.imread(f.replace(s,s+'annot'),0)],0.) for s in('train','val') for f in sorted(glob.glob(f'cam/CamVid/{s}/*.png'))]
sim=[]
for f in sorted(glob.glob('sim_train/*.json')):
    l=((cv2.imread(f[:-5]+'_l.png',0).astype(int)+16)//32);l[l>7]=1
    sim.append((cv2.imread(f[:-5]+'.png')[:,:,::-1],l.astype(np.uint8),np.degrees(json.load(open(f))['roll'])))
print(len(real),len(sim),flush=True)
def aug(s,is_sim):
    im,lb,roll=s;h,w=lb.shape;k=(W/w)*random.uniform(.85,1.7 if is_sim else 2.0);a=-roll+random.gauss(0,5)
    cx=w/2+random.uniform(-1,1)*max(0,w/2-W/2/k);cy=h/2+random.uniform(-1,1)*max(0,h/2-H/2/k)
    M=cv2.getRotationMatrix2D((cx,cy),a,k);M[0,2]+=W/2-cx;M[1,2]+=H/2-cy
    if random.random()<.5:M[0]=-M[0];M[0,2]+=W-1
    im=cv2.warpAffine(im,M,(W,H),flags=cv2.INTER_LINEAR if k<1.3 else cv2.INTER_CUBIC,borderValue=(115,115,115)).astype(np.float32)/255
    lb=cv2.warpAffine(lb,M,(W,H),flags=cv2.INTER_NEAREST,borderValue=255)
    im=im*random.uniform(.7,1.3)+random.uniform(-.1,.1)
    im=(im-im.mean((0,1),keepdims=True)*0)*np.array([random.uniform(.88,1.12) for _ in range(3)],np.float32)
    if random.random()<.15:im=np.repeat(im.mean(2,keepdims=True),3,2)
    if random.random()<.3:im=cv2.GaussianBlur(im,(0,0),random.uniform(.4,1.5))
    im=im+np.random.randn(*im.shape).astype(np.float32)*random.uniform(0,.04)
    return ((im.clip(0,1)-.45)/.24).transpose(2,0,1),lb.astype(np.int64)
head=[p for n,p in m.named_parameters() if n.startswith(('head','gather'))];body=[p for n,p in m.named_parameters() if not n.startswith(('head','gather'))]
N=int(sys.argv[1]);opt=torch.optim.AdamW([{'params':head,'lr':3e-4},{'params':body,'lr':6e-5}],weight_decay=1e-2);sch=torch.optim.lr_scheduler.OneCycleLR(opt,[3e-4,6e-5],total_steps=N,pct_start=.15)
cw=torch.tensor([1.,1,1.5,1.5,3,1.5,2,2]);t0=time.time()
for it in range(N):
    b=[aug(random.choice(sim),1) for _ in range(3)]+[aug(random.choice(real),0) for _ in range(3)]
    x=torch.from_numpy(np.stack([q[0] for q in b])).float();y=torch.from_numpy(np.stack([q[1] for q in b]))
    lp=F.interpolate(group(logits(x)),size=(H,W),mode='bilinear',align_corners=False)
    l=F.nll_loss(lp,y,weight=cw,ignore_index=255,reduction='none')
    # thin and small things: the worst fifth of the pixels counts again
    v=l.flatten(1);loss=v.mean()+v.topk(v.shape[1]//5).values.mean()
    opt.zero_grad();loss.backward();torch.nn.utils.clip_grad_norm_(m.parameters(),5);opt.step();sch.step()
    if it%25==0:print(it,round(loss.item(),3),round(time.time()-t0),'s',flush=True)
    if it%200==199 or it==N-1:torch.save(m.state_dict(),'ft.pt')
m.deploy()
class O(torch.nn.Module):
    def __init__(s):super().__init__();s.m=m
    def forward(s,x):return group(logits(x))
o=O().eval();torch.onnx.export(o,torch.zeros(1,3,H,W),'obst.onnx',input_names=['x'],output_names=['y'],opset_version=17,dynamo=False);print('done',flush=True)
