from banked import *
S=ort.InferenceSession(sys.argv[1] if len(sys.argv)>1 else 'obst.onnx');out=[]
for i in range(200):
    im=cv2.imread(f'sim_test/{i:04d}.png')[:,:,::-1].astype(np.float32)/255;r=np.degrees(json.load(open(f'sim_test/{i:04d}.json'))['roll'])
    im=rot(im,-r,cv2.INTER_LINEAR,(.45,.45,.45));h,w=S.get_inputs()[0].shape[2:];y=S.run(None,{'x':((cv2.resize(im,(w,h),interpolation=cv2.INTER_AREA)-.45)/.24).transpose(2,0,1)[None].astype(np.float32)})[0][0];out.append(np.stack([cv2.resize(k,(128,72)) for k in y]))
np.stack(out).astype(np.float32).tofile('sim_y.bin')
