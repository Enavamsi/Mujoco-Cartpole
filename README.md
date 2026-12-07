# MuJoCo Cart-Pole Swing-Up and Balance

A motorized cart swings a freely hinged pole from hanging to upright, keeps it balanced, and recovers after a sideways push. The control loop runs at **100 Hz** and uses simulated encoder and current readings. The plant includes a **12 V DC motor**, electrical lag, joint friction, and a finite rail.

![Four MuJoCo frames showing the pole hanging, swinging upward, balancing upright, and tilting after a push](cartpole/assets/cartpole-sequence.png)

## Run the project

The documented setting is Python **3.12**, MuJoCo **4.1.0**, and NumPy **2.5.5**. The viewer was verified on Linux x86-64. The commands below use Bash and assume the current directory contains `run.py` and `cartpole.xml`.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install mujoco==4.1.0 numpy==2.5.5
python run.py
```

The simulation opens in the classic MuJoCo desktop viewer. The window is titled **MuJoCo : Cart-Pole Swing-Up**. The demo starts with the pole hanging, applies a **12 N** push to the right at **7 s** for **0.15 s**, and replays after **12 s** of simulation time.

| Key | Action |
| --- | --- |
| **A** | Apply a 12 N push to the left for 0.15 s |
| **D** | Apply a 12 N push to the right for 0.15 s |
| **R** | Reset the cart and pole to their starting pose and replay |
| **Tab** | Toggle the viewer's left panel |
| **Shift+Tab** | Toggle the viewer's right panel |

Run one verification cycle without opening a window.

```bash
python run.py --headless
```

## Project layout

```text
cartpole/
├── README.md
├── cartpole.xml
├── run.py
└── assets/
    ├── cartpole-sequence.png
    └── cartpole-response.png
```

| File | Responsibility |
| --- | --- |
| [cartpole.xml](cartpole.xml) | MuJoCo model in MJCF format. Defines the rail, cart, pole, joint limits and friction, motor, encoder channels, visual scene, and hanging keyframe. |
| [run.py](run.py) | Loads the model, builds the controller, estimates state, switches between swing-up and balance, limits rail travel, and runs the viewer or headless check. |
| [assets/](assets/) | Rendered simulation frames and measured plots from the default run. |

## Architecture

```mermaid
flowchart TB
    input["Viewer keys or scheduled push"] --> plant
    plant["MuJoCo plant at 500 Hz"] --> feedback["Cart and pole position channels and motor current"]
    feedback --> estimate["100 Hz state estimate<br/>Encoder noise, quantization, delay, and velocity filtering"]
    estimate --> choose{"Swing up or balance?"}
    choose --> swing["Energy-based swing-up<br/>Requested cart force to voltage"]
    choose --> balance["Discrete LQR<br/>Estimated state to voltage"]
    nominal["Nominal model<br/>Smooth dynamics and motor model"] --> swing
    nominal --> balance
    swing --> limits["Rail braking and ±12 V clamp"]
    balance --> limits
    estimate --> limits
    limits --> hold["Hold voltage for 10 ms"]
    hold --> plant
    plant --> output["Desktop viewer or headless measurements"]
```

The cart-pole has **two degrees of freedom and one actuator**. The motor moves the cart along the rail, while the pole rotates freely about its hinge. The controller swings and balances the pole through the motion of the cart. This is an example of an underactuated system. [MIT Underactuated Robotics](https://underactuated.csail.mit.edu/acrobot.html#cart-pole)

At startup, `CartPole` loads two instances of the MJCF model. The **plant** includes dry friction and supplies the simulated measurements. A **nominal model** uses the same geometry, inertia, damping, and motor parameters with dry friction set to zero so the controller can linearize the dynamics at rest. Swing-up also uses the nominal model for its force calculation. The simulated plant's exact pose is used to render and score the demo.

Every **2 ms**, MuJoCo begins a split Euler step. Every fifth step, Python reads feedback and updates the motor voltage. Between controller updates, the last voltage is held. The external push is applied to the cart's slide coordinate on each physics step during the push interval. The viewer draws the same simulation data in a separate window, aiming for 60 Hz refresh.

## Model parameters

| Part | Implemented model |
| --- | --- |
| Coordinates | Cart position along world X in meters. Pole rotation about Y in radians. The pole is upright at `0 rad` and hangs at `π rad` in the initial keyframe. |
| Rail | Cart joint range from **−1.65 m to +1.65 m**. The belt, rail supports, center mark, and red end stops are visual geometry. The slide joint enforces travel. |
| Cart | **0.90 kg** body mass, **0.24 N·s/m** viscous damping, and **0.15 N** dry-friction setting. |
| Pole | **0.14 kg** capsule rod and **0.06 kg** tip mass, with **0.61 m** from hinge to tip center. The hinge has **0.003 N·m·s/rad** viscous damping and **0.00045 N·m** dry-friction setting. |
| Motor and drive | MuJoCo `dcmotor` with **±12 V** terminal commands, **1.6 Ω** winding resistance, **6 ms** electrical time constant, and **0.025 N·m/A** torque constant. Back-EMF uses **0.025 V·s/rad**. |
| Transmission | **110 rad/m** motor-to-cart transmission ratio, with **6 × 10⁻⁶ kg·m²** actuator armature. The torque limit corresponds to **6 A**, or **16.5 N** of cart motor force. |
| Physics | MuJoCo Euler integration at **500 Hz** with standard downward gravity. A checkerboard floor, directional light, and fixed initial viewing angle make the motion easier to see. |

Back-EMF is the voltage generated by the spinning motor. At a fixed terminal voltage, it reduces the drive available as the motor speeds up. The winding's electrical time constant makes current, and therefore torque, build over time. [MuJoCo DC motor technical note](https://mujoco.readthedocs.io/en/4.1.0/_static/dcmotor.pdf)

## Feedback and control

### State estimation

The controller state is **cart position, pole angle, cart speed, pole angular speed, and motor current**.

1. Read the two MuJoCo `jointpos` channels and add seeded Gaussian noise. The standard deviations are **0.08 mm** for cart position and **0.025°** for pole angle.
2. Quantize the readings to **0.2 mm** per cart count and **4,096 counts per revolution** for the pole.
3. Use the position sample from the previous controller update, introducing **10 ms** of encoder delay. Compute speed from the difference between the two most recent available samples. The filter blends **45%** of the new speed estimate with **55%** of the previous estimate.
4. Project the delayed position one control period forward using the filtered speed, then wrap the pole angle around upright. Read motor current from the simulated motor activation and quantize it to **0.02 A**.

### Swing-up

A **6 N target force** for the first **0.12 s** starts the swing from the stationary hanging pose. The energy controller then combines the pole's estimated kinetic and gravitational energy. With upright energy normalized to **1.0**, it targets **1.15** to compensate for friction and response lag before the balance controller takes over.

The energy correction produces a desired cart acceleration. A cart position and speed feedback term pulls the cart toward the rail center, and the desired acceleration is capped at **±11 m/s²**. The controller uses the nominal mass matrix and passive hinge equation to calculate the force that would produce that acceleration. The force is converted to motor voltage with back-EMF compensation.

### Upright balance

At startup, `balance_gain()` uses finite differences to linearize the nominal model about the centered, upright equilibrium. It combines five physics steps to get the dynamics seen by a **10 ms held voltage**. A discrete Riccati iteration computes a linear quadratic regulator (LQR) gain with state cost diagonal `[8, 65, 3, 2, 0.025]` and voltage cost `0.16`.

The controller enters balance when the estimated pole angle is within **20°** of upright, pole speed is below **2 rad/s**, the cart is within **1 m** of center, and cart speed is below **2 m/s**. LQR uses the five estimated state values to command voltage and bring the cart and pole back to center and upright. It returns to swing-up when the estimated angle reaches **30°** from upright. The two thresholds reduce rapid switching around the handoff point. [MIT cart-pole swing-up lecture](https://ocw.mit.edu/courses/6-832-underactuated-robotics-spring-2009/resources/lecture-7-swing-up-control-of-acrobot-and-cart-pole-systems/)

### Rail braking and disturbances

A stopping-position estimate combines current estimated position with speed and an assumed **5 m/s²** braking deceleration. If an outward-moving cart is projected within **12 cm** of either rail limit, or beyond it, the guard can request at least the voltage equivalent of a **12 N** inward braking force. The final command is clamped to the motor's allowed voltage range.

The built-in push or a key press applies an external force to the cart. The balance loop receives position and motor-current feedback during the push, so recovery comes from the controller reacting to the resulting motion.

## Simulation results

![Measured angle, cart position, commanded voltage, and post-push recovery from the default simulation](cartpole/assets/cartpole-response.png)

The default headless run starts centered with the pole hanging. The results below refer to this single 12-second run.

| Metric | Result |
| --- | ---: |
| First handoff to upright balance | **2.68 s** |
| External push | **12 N for 0.15 s** at **7.00 s** |
| Peak absolute pole tilt after the push began | **7.3°** |
| Recovery after the push ended | **1.83 s** |
| Maximum cart travel from center | **1.16 m** |

Recovery means the pole is within **2°** of upright and the cart is within **5 cm** of center for the rest of the run. The headless check also requires at least **0.5 s** continuously inside that band and checks that the cart stays inside the joint limits.

A **54-case simulation sweep** combined three cart positions (**−0.10, 0, +0.10 m**), three hanging-angle offsets (**−5°, 0°, +5°**), both push directions (**−12 N and +12 N**), and three paired model variations. The variations scaled cart and pole mass and inertia by **0.90, 1.00, or 1.10**, with dry friction scaled by **0.80, 1.00, or 1.20**, respectively. Each case used its own encoder-noise seed. The controller retained its nominal parameters.

All **54 of 54** cases were inside the recovery band before the push, returned to it by the end, stayed within the motor command and force bounds, and avoided the rail stops. Maximum travel across the sweep was **1.226 m**. In two separate rail-approach checks from **±1.52 m** at **0.8 m/s** outward, the braking guard engaged and peak travel was **1.552 m** and **1.568 m**.

<details>
<summary>Reproduce the 54-case sweep</summary>

Run this from the project folder with the virtual environment active.

```bash
python - <<'PY'
from itertools import product
import math

import mujoco

from run import CartPole, DEMO_DURATION, PUSH_DURATION, PUSH_START

sim = CartPole()
model = sim.model
body_ids = [model.body("cart").id, model.body("pole").id]
mass = model.body_mass.copy()
inertia = model.body_inertia.copy()
friction = model.dof_frictionloss.copy()
cases = list(product(
    (-0.10, 0.0, 0.10),
    (-5.0, 0.0, 5.0),
    (-12.0, 12.0),
    (0.90, 1.00, 1.10),
))
passed = 0
maximum_travel = 0.0
push_end = PUSH_START + PUSH_DURATION

for seed, (start_x, start_deg, push_force, scale) in enumerate(cases):
    model.body_mass[body_ids] = mass[body_ids] * scale
    model.body_inertia[body_ids] = inertia[body_ids] * scale
    model.dof_frictionloss[:] = friction * (1 + 2 * (scale - 1))
    mujoco.mj_setConst(model, sim.data)
    sim.reset(cart_position=start_x, pole_offset=math.radians(start_deg), seed=seed)

    held_time = 0.0
    upright_before_push = False
    travel = peak_voltage = peak_motor_force = 0.0
    while sim.data.time < DEMO_DURATION:
        before = sim.data.time
        sim.step(push_force if PUSH_START <= before < push_end else 0.0)
        position = abs(sim.data.qpos[0])
        in_band = position < 0.05 and abs(math.degrees(sim.angle)) < 2.0
        if before < PUSH_START <= sim.data.time:
            upright_before_push = in_band
        if sim.data.time >= push_end:
            held_time = held_time + model.opt.timestep if in_band else 0.0
        travel = max(travel, position)
        peak_voltage = max(peak_voltage, abs(sim.data.ctrl[0]))
        peak_motor_force = max(peak_motor_force, abs(sim.data.qfrc_actuator[0]))

    maximum_travel = max(maximum_travel, travel)
    passed += int(
        upright_before_push and held_time >= 0.5 and travel < sim.rail_limit
        and peak_voltage <= 12.0 + 1e-9 and peak_motor_force <= 16.5 + 1e-8
    )

print(f"{passed}/{len(cases)} passed, maximum travel {maximum_travel:.3f} m.")
raise SystemExit(passed != len(cases))
PY
```

</details>

## Scope

This project is a simulation study using representative parameters for a belt-driven cart-pole. The results apply to the tested scenarios. A physical implementation would need measured motor and drive constants, joint friction and inertia, encoder calibration, and verified loop timing and end-stop behavior.
