# Bundled MediaPipe assets

These files are served locally so hand detection also works on a robot Wi-Fi
network without internet access.

- `wasm/` contains the SIMD and non-SIMD WebAssembly loaders from the exact
  `@mediapipe/tasks-vision` 1.0.1 package in `package-lock.json`. The package is
  published by MediaPipe under Apache-2.0: <https://www.npmjs.com/package/@mediapipe/tasks-vision>.
  A copy of the Apache-2.0 license is in `LICENSE-MediaPipe.txt`; the upstream
  license is at <https://github.com/google-ai-edge/mediapipe/blob/master/LICENSE>.
- `hand_landmarker.task` is the MediaPipe Hand Landmarker float16 model, version
  1: <https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task>.
  SHA-256: `fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1`.

The camera preview and landmark inference run in the browser. No video frames
are sent to the robot; only a finger-count digit is sent while the explicit
gesture lease is armed.
