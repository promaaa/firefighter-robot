<div align="center">

<a href="https://www.snu.ac.kr"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/snu-dark.svg">
  <img src="docs/img/snu.svg" alt="Seoul National University emblem" height="72">
</picture></a>

# Sobang-I

**Our course prototype: a small humanoid that finds a candle fire, walks to it and sprays water on it.**

Team SOBANG · Seoul National University · ASMR 2026 · final demo on 18 December 2026: candle out

[![YouTube](https://img.shields.io/badge/YouTube-10%20weeks%20build-FF0000?style=flat-square&logo=youtube&logoColor=white)](https://www.youtube.com/watch?v=slZy8jG0mVs)
[![Board](https://img.shields.io/badge/ROCK%203C-RK3566%20NPU-2f6690?style=flat-square)](docs/board_setup.md)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)](pyproject.toml)
[![License MIT](https://img.shields.io/badge/code-MIT-6e7781?style=flat-square)](LICENSE)

**[▶ Watch the video](https://www.youtube.com/watch?v=slZy8jG0mVs)** (1 min 06 s) &nbsp;·&nbsp; [Design](docs/design.md) &nbsp;·&nbsp; [Run it on the robot](docs/board_setup.md)

<img src="docs/img/hero.webp" alt="Animation: a red humanoid robot walks up to burning steel letters that spell 소방, firefighting, stops, and sprays water until the last flame goes out." width="100%">

<sub><i>Sobang</i> (소방) means firefighting in Korean. Animation of the full CAD. A trained policy (<a href="policies/s2r_dr050">s2r_dr050</a>) walks the robot in MuJoCo. The fire and the water are illustrations.</sub>

<table>
  <tr>
    <td width="33%"><img src="docs/img/render-front.jpg" alt="Render of Sobang-I from the front left: red printed legs with black actuators, black feet, an aluminium torso frame with two clear shelves, and a black camera on a tilt mount on top." width="100%"></td>
    <td width="33%"><img src="docs/img/render-side.jpg" alt="Render of Sobang-I from the right side: the leg chain from the hip actuators to the foot under the torso, with the camera at the front of the top frame." width="100%"></td>
    <td width="33%"><img src="docs/img/render-rear.jpg" alt="Render of Sobang-I from the rear right: the back of the torso with the battery holders and the computer, above the two legs." width="100%"></td>
  </tr>
  <tr>
    <td align="center"><sub>Front</sub></td>
    <td align="center"><sub>Side</sub></td>
    <td align="center"><sub>Rear</sub></td>
  </tr>
</table>

<sub>Blender renders of the full CAD, <a href="cad/SOBANG-I_Full_Assembly.step">cad/SOBANG-I_Full_Assembly.step</a>. We placed the camera module by hand, because its STL files have no position.</sub>

</div>

## About

This repository holds the code, models and documents of our ASMR 2026 course project. We built a prototype and showed it at the final demo. It is not a product.

The robot uses our own legs, inspired by the Berkeley Humanoid Lite, a small open-source biped. On top, we add a torso with the computer and the batteries. The camera and the water nozzle are fixed on the robot at a set angle, so the robot turns its whole body to aim. The robot carries no water: the water and the 24 V pump stay beside it, on the floor and on its safety harness. A thin hose goes from the pump to the nozzle. The software switches the pump on and off, and a potentiometer sets the pump speed by hand.

At the final demo on 18 December 2026, the robot walked in its safety harness to a real candle, stopped and sprayed it until the flame went out. It did this in automatic mode and in manual mode.

## Demo

<a href="https://www.youtube.com/watch?v=slZy8jG0mVs"><img src="https://img.youtube.com/vi/slZy8jG0mVs/maxresdefault.jpg" alt="YouTube video thumbnail: Building a Firefighting Humanoid Robot in 10 Weeks, SOBANG-I. Click to watch on YouTube." width="100%"></a>

<sub><b><a href="https://www.youtube.com/watch?v=slZy8jG0mVs">▶ Building a Firefighting Humanoid Robot in 10 Weeks | SOBANG-I</a></b> (1 min 06 s, YouTube). Full 10-week build and final candle demo.</sub>

<img src="docs/img/demo-extinguish.webp" alt="The real robot stands in its wheeled harness on the right. Water drops land on a black cloth around a burning candle on the left, until the flame goes out. An inset shows the candle larger." width="100%">

<sub><b>Final demo, 18 December 2026.</b> The robot sprays the candle until the flame goes out. The inset is a zoom of the same video.</sub>

<table>
  <tr>
    <td width="50%"><img src="docs/img/demo-walk.webp" alt="The robot walks straight toward the camera on a lab floor, inside its wheeled harness, then stops and stands still." width="100%"></td>
    <td width="50%"><img src="docs/img/demo-turn.webp" alt="The robot turns with small steps, from a front view to a full side view, inside its wheeled harness." width="100%"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>Walk and stop</b>, lab test</sub></td>
    <td align="center"><sub><b>Turn</b>, lab test</sub></td>
  </tr>
</table>

<sub>All clips run at real speed. The robot wears its safety harness.</sub>

## Current state

| Part | Status | Numbers |
|---|---|---|
| Fire detector | measured on board | YOLO11n in INT8 on the RK3566 NPU: 21 fps. Flame found in 267 of 267 frames of a candle video on a screen (11 Nov). mAP50 0.809 on 13 919 test images (laptop). |
| Leg drives over CAN | measured on laptop | All 12 drives answer. Direction and zero are set for 12 joints, and 11 joints move on command (13 Nov). |
| Walking | measured on board | `real_clamp12` (also `real_clamp9`, `real_clamp6`) walked on the real robot in a harness (25 Nov), with the 50 Hz Radxa loop and a torque clamp. Training environment and results: [sim/locomotion/results/real_walk.md](sim/locomotion/results/real_walk.md). |
| Aiming and full missions | tested in simulation | All fires out in 8 of 50 random missions, 37 of 102 fires out. |
| Water jet | tested in simulation | The model gives 9.6 m/s at the 1.0 mm nozzle, a reach of 2.7 to 5.1 m and 4.8 min of spray from a 2 L bag. |
| Water system | measured on board | DWP-4265 24 V pump beside the robot, a hose to the fixed nozzle, on/off control from the software. It put out the candle at the final demo. The [trolley design](docs/hardware/trolley.md) is planned. |
| Torso CAD for the trolley design | planned | The full robot CAD is in [`cad/`](cad/). The camera module is in pull request 7 and has no position in the assembly yet. |
| Real fire test | measured on board | The robot put out one real candle in automatic mode and in manual mode (18 Dec), in its harness and in a dark room. We did not measure a success rate over many runs. |

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/pipeline-dark.svg">
  <img src="docs/img/pipeline.svg" alt="Block diagram. Camera sends the image I to the fire detector, which sends the fire boxes b to aiming. These three run at 15 Hz and 10 Hz. Aiming sends a walk speed v and turn rate omega z to the walking policy. The IMU sends the angular rate omega and gravity g to the policy. The policy and the IMU run at 25 Hz. The policy sends the joint targets q star to the legs." width="100%"/>
</picture>

1. **See.** [`robot/camera_node.py`](robot/camera_node.py) reads the Arducam B0201 at 640 × 480 and 15 fps. The lens is calibrated: f = 476 px, 80° horizontal view.
2. **Detect.** [`vision/detector.py`](vision/detector.py) runs YOLO11n at 416 × 320. On the board it uses the INT8 model on the NPU. On a laptop it uses the ONNX model on the CPU.
3. **Aim.** [`aim/run.py`](aim/run.py) puts the bottom of each box on the floor and follows the fire over time. It needs 3 detections in 0.6 s before it treats a box as a fire. At 10 Hz, it sends a walk speed and a turn rate that bring the robot to the fire and turn it to face the fire.
4. **Walk.** [`legs/run_policy.py`](legs/run_policy.py) runs the walking network at 25 Hz. It reads the IMU and the 12 joint angles, and it sends 12 joint targets over 2 CAN buses.
5. **Spray.** The nozzle points where the robot faces. [`robot/pump.py`](robot/pump.py) switches the pump on and off. A potentiometer sets its speed by hand, and it stays fixed during a mission.
6. **Check.** The robot watches the fire for 5 s. If a box does not get smaller after 15 s, the robot ignores it, because it is probably a lamp.

[`robot/launch.py`](robot/launch.py) starts all programs and stops all of them when one fails. The robot e-stop cuts the leg drives.

<details>
<summary><b>Test results</b></summary>

<br/>

The detector on real fire clips. Each line is the best confidence in one frame, and the red line is the threshold. The LED candles stay below it. The tea light drops below it when it goes out.

<img src="vision/results/video_timeline.png" alt="Six plots of detector confidence against time: a close candle, a tea light blown out at 12 s, a burning bottle and a far campfire stay mostly above the threshold. Two LED candles stay below it." width="80%"/>

Sixteen random missions in the MuJoCo simulation. Grey is search and blue is approach. Green dots are fires that went out, red dots are fires still burning, and a black cross is a fall.

<img src="archive/mission_campaign/fig_paths.png" alt="Sixteen top-down room maps with the robot path in each. Three missions end with all fires out. Others end with a fall, an empty tank or no fire found." width="100%"/>

These missions used the old design with water tanks on the torso ([sim/mission](sim/mission/README.md)).

</details>

## Quick start

You need `git` and [uv](https://docs.astral.sh/uv/). These commands run on a laptop, without the robot.

```bash
git clone https://github.com/promaaa/firefighter-robot.git && cd firefighter-robot
uv sync --extra sim --extra dev                                    # Python 3.12 environment with MuJoCo
uv run --extra sim --extra dev pytest                              # robot software tests: aim, actuators, robot
uv run --extra sim --extra dev python sim/sim2sim/run.py --check   # the robot stands 5 s in MuJoCo
```

To run the real robot, follow [docs/board_setup.md](docs/board_setup.md): SSH, install, CAN and camera checks, leg calibration, then the walking policy on the gantry.

## Repository

| Path | Role |
|---|---|
| [docs](docs/README.md) | Design, wiring drawings, trolley |
| [docs/board_setup.md](docs/board_setup.md) | Step-by-step setup of the ROCK 3C and the first hardware tests |
| [robot](robot/README.md) | Launcher, camera node, pump, bench tests, board installer |
| [legs](legs/README.md) | CAN driver, calibration, IMU, walking policy loop, joint identification |
| [RobotAPI](RobotAPI/README.md) | Python API for vision programs (`move("forward", 2)`, then look again), with a walking simulation. An alternative to `aim/run.py` + `legs/run_policy.py`; run only one of them at a time |
| [aim](aim/README.md) | Fire position, jet arc, mission states |
| [actuators](actuators/README.md) | Pan-tilt and pump node, walk command bridge |
| [vision](vision/README.md) | Fire detector: data, training, export, board models, camera tests |
| [sim](sim/README.md) | Robot models, missions, walking, water jet |
| [sim/locomotion](sim/locomotion/README.md), [policies](policies/README.md) | Walking policy training in Isaac Lab, and the trained policies |
| [ASMR_Actuator_Test](ASMR_Actuator_Test/README.md) | Leg actuator bench tests, drive setup records, sim-versus-real GUI |
| [cad](cad/README.md) | CAD files of the hardware team |
| [tools/readme](tools/readme) | Scripts that rebuild the images and videos of this page |

[CONTRIBUTING.md](CONTRIBUTING.md) says where to put new code and results.

## Team

- **Marc Duboc** ([@promaaa](https://github.com/promaaa)): software, vision.
- **오상준**: hardware.
- **Merwan Picout**: hardware.
- **권오성**: software.
- **김태환** ([@kth02](https://github.com/kth02)): hardware.
- **유동주**: hardware.
- **이철희** ([@poiuy45987](https://github.com/poiuy45987)): software.
- **이해우**: hardware.
- **이호영**: hardware, circuit engineering.
- **하홍준**: hardware.
- **허근영** ([@GeunYoung-Heo](https://github.com/GeunYoung-Heo)): software, control engineering, simulation.

Team SOBANG builds Sobang-I at Seoul National University for the ASMR 2026 course. *Sobang* (소방) means firefighting in Korean.

## License

Code: [MIT](LICENSE). CAD files and documents: [CC BY-SA 4.0](LICENSES/CC-BY-SA-4.0.txt). [vision/](vision/LICENSE): AGPL-3.0, because it uses Ultralytics YOLO. The Berkeley Humanoid Lite model and meshes are CC BY-SA 4.0. Please cite the Berkeley Humanoid Lite paper: Y. Chi et al., RSS 2025, [arXiv:2504.17249](https://arxiv.org/abs/2504.17249). The SNU emblem belongs to Seoul National University.
