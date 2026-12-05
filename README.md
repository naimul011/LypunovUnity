# LypunovUnity

EE 7500 (Nonlinear, Adaptive, and Learning-Based Control of Robots), Assignment 4 mini project, by Naimul Haque.

This is an interactive Unity 6 demo of **Lyapunov-based adaptive control**. It has two projects, and you choose one from the start menu:

| Project | System | Unknown | Method |
|---|---|---|---|
| **Drone** | Quadrotor translational dynamics (Lee, Leok & McClamroch, CDC 2010, m = 4.34 kg) | total mass (vehicle + payload) | Lyapunov gradient law + integral concurrent learning (ICL), with optional history-stack purge |
| **Robot arm** | SO-101 arm doing pick-and-place (decoupled joint model) | load mass, joint inertia and damping | per-joint Lyapunov adaptive law (Slotine–Li style) |

In the drone project the robot arm hands the drone a payload in flight. The "constant" mass then jumps, which is the robustness test in Part 4 of the report.

## Run the Windows build

**[Download LyapunovAdaptiveDemo_Windows.zip (48 MB)](https://github.com/naimul011/LypunovUnity/raw/main/Builds/LyapunovAdaptiveDemo_Windows.zip)**, unzip it and run `LyapunovAdaptiveDemo.exe` (Windows 10/11, 64-bit).
The same build is unzipped in [`Builds/Windows/`](Builds/Windows).

For headless screenshots used in the report: `LyapunovAdaptiveDemo.exe -batchmode -autoshots <folder>`.

## Links

* Unity code: [`Assets/Assignment4/Scripts`](Assets/Assignment4/Scripts) (controllers, arm IK, HUD, menu, cameras) and [`Assets/Assignment4/Editor`](Assets/Assignment4/Editor) (scene builder and build menu)
* Simulation for the report figures: [`Assignment4_Report/sim/quad_icl_sim.py`](Assignment4_Report/sim/quad_icl_sim.py)
* Report (LaTeX source and figures): [`Assignment4_Report/latex/main.tex`](Assignment4_Report/latex/main.tex); upload [`Assignment4_Report_latex.zip`](Assignment4_Report/Assignment4_Report_latex.zip) to Overleaf to compile

## Controls

* **Menu:** `D` drone project · `A` robot-arm project · `Esc` back to menu · `Tab` switch project. The Options tab sets masses, gains, trajectory, wind, display and quality.
* **Camera:** `4` orbit · `5` chase · `6` top-down · `7` side · `8` onboard / wrist camera · `9` cinematic · `0` front (or `F1`–`F7`). `C` cycles views, arrow keys orbit, `PgUp`/`PgDn` or `Z`/`X` zoom, `O` toggles orthographic, `Home` resets, `F` follows the target. You can also drag the mouse to orbit and use the wheel to zoom.
* **Drone:** `1` baseline PD · `2` gradient · `3` gradient + ICL · `L` arm loads payload · `U` drop payload · `W` wind gust · `P` ICL purge · `E` reset estimate · `R` reset · `+`/`-` speed.
* **Arm:** `1` baseline · `2` adaptive · `[` / `]` box mass · `T` joint disturbance · `E` / `R` reset.

## Open the project in Unity

1. Unity **6000.4.0f1** (URP).
2. Import these two free Asset Store packages (they are not in this repo because their licence forbids redistribution):
   * *ArmLink: Sim2Real Robo Arm Control* (AiKodex) → `Assets/ArmLink`
   * *Low poly combat drone* (VoodooPlay) → `Assets/VoodooPlay`
3. Open `Assets/Scenes/SampleScene.unity`. If the scene is empty, run **Assignment 4 → Build Demo Scene**.
4. Optional: **Assignment 4 → Build Windows EXE** or **Build WebGL (browser demo)**.

Notes: `Assets/Assignment4/Compat/SerialPortStub.cs` lets ArmLink compile under the .NET Standard profile and on WebGL. If Unity tries to start OpenXR on Play, turn off *Initialize XR on Startup* (ArmLink ships OpenXR settings for Meta Quest teleoperation).

## Repository layout

* `Assets/Assignment4/Scripts`: controllers (`AdaptiveQuadController`, `ArmAdaptiveController`), IK rig (`SO101Rig`), hand-off (`ArmPayloadLoader`), HUDs, `CameraRig`, `DemoMenu`
* `Assets/Assignment4/Editor/Assignment4SceneBuilder.cs`: builds the scene and the WebGL/Windows players
* `Assignment4_Report/`: report (`.docx`), figures, and the Python simulation (`sim/quad_icl_sim.py`, `sim/make_report.py`)
* `Builds/Windows/`: the built `.exe`
