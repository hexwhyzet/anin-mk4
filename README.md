<div align="center">

# AR4 robot arm: end-to-end imitation learning with ACT

**Move an iPhone, and the arm follows. After 62 demonstrations an [Action Chunking Transformer](https://arxiv.org/abs/2304.13705)<br>takes over: click a cube, and the arm puts it in the box.**

![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-EE4C2C?logo=pytorch&logoColor=white)
![LeRobot](https://img.shields.io/badge/LeRobot-FFD21E?logo=huggingface&logoColor=black)
![Core ML](https://img.shields.io/badge/Core_ML-000000?logo=apple&logoColor=white)
![Swift](https://img.shields.io/badge/Swift_·_ARKit-F05138?logo=swift&logoColor=white)
![React](https://img.shields.io/badge/React-20232A?logo=react&logoColor=61DAFB)

<br>

<picture>
<source media="(max-width: 600px)" srcset="media/stats-mobile.webp">
<img src="media/stats.webp" width="67%" alt="62 demonstrations, 22 minutes of training data, a real 6-DoF AR4 arm, 18 ms per plan on a Mac">
</picture>

</div>

## 1. Data collection

<img align="right" src="media/phone-holder.webp" width="34%" alt="A phone slides into a yellow pistol-grip holder, an orange shutter drops in and locks it, and the holder makes a full turn">

The arm copies the motion of an iPhone, tracked with ARKit. A [1€ filter](https://gery.casiez.net/1euro/) removes hand tremor.

The phone sits in a [3D-printed](hardware) pistol grip and locks with a shutter.

The training set is 62 demonstrations like this one:

<br clear="right"><br>

<img src="media/data-collection.webp" width="100%" alt="An operator moves an iPhone and the arm follows: it picks up a yellow cube and drops it in a box">

<div align="center"><sub>Left: the operator and the arm. Right: the camera on the gripper.</sub></div>

## 2. Training

[ACT](https://arxiv.org/abs/2304.13705), Action Chunking with Transformers, learns to imitate the demonstrations. It predicts a whole **chunk** at once: the next 100 actions.

<picture>
<source media="(max-width: 600px)" srcset="media/policy-mobile.webp">
<img src="media/policy.webp" width="100%" alt="The model takes the live wrist camera, a goal photo with the cube to take outlined, and the state of the arm. ResNet-18 and a transformer turn them into the next 3.3 seconds of motion for six joints. The plan closely follows the recorded demonstration, and training shrinks the gap between them.">
</picture>

- **Wrist camera only.** A camera above the table kept shifting, and the arm hid the cube from it.
- **Goal photo instead of coordinates.** The arm photographs the table, and the cube to take gets an outline.

## 3. Inference

Click a cube in the console, and the arm does the rest. Four autonomous runs:

<img src="media/inference.webp" width="100%" alt="Four runs at once, nobody steering: in each the arm picks up a yellow cube, drops it in the box and returns Home">

<picture>
<source media="(max-width: 600px)" srcset="media/runtime-mobile.webp">
<img src="media/runtime.webp" width="100%" alt="1. Temporal ensembling: overlapping plans are averaged at each moment. 2. Goal photo masking: the photo goes black while the gripper is lower than 5 cm above the table. 3. Apple Neural Engine: a plan takes 62 ms in PyTorch on the GPU, 27 ms in Core ML on the GPU and 18 ms in Core ML on the Neural Engine.">
</picture>

<div align="center"><sub>Temporal ensembling is from the <a href="https://arxiv.org/abs/2304.13705">ACT paper</a>.</sub></div>

## Code

| Folder | What it does |
| --- | --- |
| [`ios/`](ios) | iPhone remote: Swift, ARKit |
| [`backend/`](backend) | Robot control, inverse kinematics, safety limits, recording: Python, aiohttp |
| [`frontend/`](frontend) | Operator console: React, TypeScript, on its own [`design-system/`](design-system) |
| [`train/`](train) | Dataset conversion, ACT training, Core ML export, inference |
| [`hardware/`](hardware) | 3D-printed parts: phone holder, camera box and holder, cube, drop bin |
| [`programs/`](programs) | The same task without learning: scripted pick and place with classical vision |

<details>
<summary><b>Run it yourself</b></summary>

<br>

You need an AR4 arm and the AR4 HMI 8.0 software from [Annin Robotics](https://www.anninrobotics.com), which is not included here. Put its folder next to this one as `AR4 HMI 8.0 source`, or set `AR4_HMI_DIR` to its path.

```sh
cd backend && uv venv -p 3.12 venv && VIRTUAL_ENV=venv uv pip install -r requirements.txt && cd ..
cd frontend && npm install && npm run build && cd ..
backend/venv/bin/python backend/server.py   # http://127.0.0.1:8770
```

> [!WARNING]
> The console's STOP does not interrupt a normal move already under way. Only the hardware E-stop does.

</details>

<sub>[MIT](LICENSE) for the code in this repository. The AR4 arm, its software and its designs belong to Annin Robotics and have their own non-commercial license.</sub>
