# Third-party notices

The code and data in this repository are released under the MIT License (see
`LICENSE`), except for the third-party material listed below. That material
comes from, or was produced with, other projects and stays under the terms
stated here.

This file covers what is stored in this repository. Software and models that
are fetched at install or run time (the `extern/` checkouts, PyPI and npm
packages, model weights) are not redistributed here and remain under their own
licenses.

## NVIDIA

### GR00T-WholeBodyControl — source code, Apache License 2.0

- Upstream: <https://github.com/NVlabs/GR00T-WholeBodyControl>
- Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
- License: Apache License 2.0, full text in `LICENSES/Apache-2.0.txt`.
- File in this repository: `src/mjlab_ctrl/mujoco_base_sim.py`. It is a modified
  version of the upstream file `gear_sonic/utils/mujoco_sim/base_sim.py`. The
  header of the file states what was changed.

Upstream licenses its source code under Apache-2.0 and its model weights under
the NVIDIA Open Model License. No GR00T or GEAR-SONIC model weights are
included in this repository.

### Kimodo — source code, Apache License 2.0

- Upstream: <https://github.com/nv-tlabs/kimodo>, commit
  `301d3a1d0d2db1f49e0bbb5ae72b168afe6ca68f`
- Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
- License: Apache License 2.0, full text in `LICENSES/Apache-2.0.txt`.
- Files in this repository, where present: everything under `patches/kimodo/`.
  Each file is a modified copy of the upstream file at the same relative path
  and is laid over a checkout of the upstream commit above. They are not the
  original NVIDIA files.

### Kimodo-G1-RP — model, NVIDIA Open Model License

- Model: <https://huggingface.co/nvidia/Kimodo-G1-RP-v1>
- License: NVIDIA Open Model License Agreement,
  <https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-open-model-license/>
- Use in this repository: the motion clips in `data/motions/` are outputs of
  this model. They were generated from the text prompts recorded in
  `configs/motions.json` with this project's generation script
  (`generate_motions.py`, model name `kimodo-g1-rp`), which also resamples them
  to 50 Hz, reorders the joints and blends the start and end into a standing
  pose.
- The model weights are not included in this repository. Anyone who generates
  new motions downloads the model from NVIDIA and has to accept its license.

## Unitree Robotics

### unitree_rl_mjlab — source code, Apache License 2.0

- Upstream: <https://github.com/unitreerobotics/unitree_rl_mjlab>, commit
  `1425b15f73bd4095f0df53709d7c389c3eb9e790`
- License: Apache License 2.0, full text in `LICENSES/Apache-2.0.txt`. Copyright
  notices are in the upstream `LICENCE` file and in the file headers.
- Files in this repository: the source files under `patches/mjlab/`. They are
  modified copies of upstream files, or new files written for this project that
  build on the upstream code, and are laid over a checkout of the upstream
  repository.
- The policy files under
  `patches/mjlab/deploy/robots/g1/config/policy/velocity/v1_armsdk/`
  (`model_700.pt`, `exported/policy.onnx`) were trained by this project with
  the upstream training code.
