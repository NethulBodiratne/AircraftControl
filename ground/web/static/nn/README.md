Files the obstacle detector loads (kept here because the ground station has no
internet in the field).

* `ort.js`, `ort-wasm.js`, `ort.wasm`: ONNX Runtime Web 1.31.1 (Microsoft, MIT
  licence), files `ort.all.min.js` and `ort-wasm-simd-threaded.jsep.*`.
* `obstacles.onnx` (GPU, NPU) and `obstacles_cpu.onnx` (the same, 8-bit): BiSeNet-M
  by CoinCheung (MIT licence), trained by him on ADE20K, fine-tuned here on CamVid
  photos and simulator pictures (`tools/obstacle_net`). ADE20K and CamVid were made
  for research and teaching: check their terms before selling anything with these.
