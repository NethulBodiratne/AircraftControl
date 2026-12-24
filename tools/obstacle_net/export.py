import sys,torch,numpy as np,cv2,glob,json
sys.argv=['q','0']
src=open("train.py").read().split("head=[p for")[0]
exec(src)
m.load_state_dict(torch.load('ft.pt',map_location='cpu',weights_only=True));m.deploy()
class O(torch.nn.Module):
    def __init__(s):super().__init__();s.m=m
    def forward(s,x):return group(logits(x))
o=O().eval()
for w,h in((512,288),(384,224)):
    torch.onnx.export(o,torch.zeros(1,3,h,w),f'obst_{w}.onnx',input_names=['x'],output_names=['y'],opset_version=17,dynamo=False)
from onnxruntime.quantization import quantize_static,CalibrationDataReader,QuantFormat,QuantType,CalibrationMethod
from onnxruntime.quantization.shape_inference import quant_pre_process
for w,h in((512,288),(384,224)):
    quant_pre_process(f'obst_{w}.onnx','p.onnx')
    class R(CalibrationDataReader):
        def __init__(s):
            H0,W0=globals()['H'],globals()['W'];s.l=iter([{'x':cv2.resize(aug(random.choice(sim if i%2 else real),i%2)[0].transpose(1,2,0),(w,h)).transpose(2,0,1)[None].astype(np.float32)} for i in range(60)])
        def get_next(s):return next(s.l,None)
    import onnx
    g_=onnx.load('p.onnx');soft=[n.name for n in g_.graph.node if n.op_type not in('Conv',)]
    quantize_static('p.onnx',f'obst_{w}_q.onnx',R(),quant_format=QuantFormat.QDQ,per_channel=True,activation_type=QuantType.QUInt8,weight_type=QuantType.QInt8,op_types_to_quantize=['Conv'])
