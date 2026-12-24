# Training and testing the obstacle network

Working scripts, kept so that the network can be trained again with pictures
from the plane's own camera. Results: `docs/obstacle-detection.md`.

Put into this folder first (none of it is in the repository):

* `bis/`: github.com/CoinCheung/BiSeNet (MIT) and its `model_final_m_ade20k.pth`
  from release 0.2.0
* `cam/`: github.com/alexgkendall/SegNet-Tutorial (the CamVid photos with labels)

`pip install torch onnx onnxruntime opencv-python-headless`; Node with
`playwright-core` for the two scripts that drive the page (served with
`python3 -m http.server 8123` in `ground/web`).

| Script | Does |
|---|---|
| `sim_pictures.js N folder seed` | pictures and labels from the simulator (640 in `sim_train`, 200 in `sim_test`, other fields) |
| `train.py 1000` | fine-tunes on photos and simulator pictures, writes `ft.pt` (25 min on two cores) |
| `export.py` | ONNX, full and 8-bit: `obst_512.onnx` -> `nn/obstacles.onnx`, `obst_512_q.onnx` -> `nn/obstacles_cpu.onnx` |
| `compare.py names` | networks against the CamVid test photos |
| `banked.py names` | the same, photos turned by 15 and 30 degrees, with and without levelling |
| `sim_answers.py net.onnx`, `distances.js` | which obstacles are found and how far off the distance is |
| `fly_at_trees.js network\|ideal\|off a b` | flies fields a..b with a tree in the way |

**With real footage:** label 200 pictures or more from the plane (sky, ground,
building, tree, pole, vehicle, person, fence), add them to `real` in `train.py`,
keep some fields apart for testing.
