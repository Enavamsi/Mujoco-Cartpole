"""Swing up and balance a cart-pole with a voltage-controlled DC motor."""

import argparse
import math
from pathlib import Path
from queue import SimpleQueue
import time

import mujoco
import mujoco.viewer
import numpy as np


DEMO_DURATION = 12.0
PUSH_START = 7.0
PUSH_DURATION = 0.15
PUSH_FORCE = 12.0
CONTROL_PERIOD = 0.010
ENCODER_RESOLUTION = np.array([0.0002, math.tau / 4096])
ENCODER_NOISE = np.array([0.00008, math.radians(0.025)])
CURRENT_RESOLUTION = 0.02
SWING_ENERGY_TARGET = 1.15


def balance_gain(model, control_steps):
    """Linearize near upright, then design LQR for a held voltage command."""
    upright = mujoco.MjData(model)
    mujoco.mj_forward(model, upright)
    step_transition = np.empty((5, 5))
    step_control = np.empty((5, 1))
    mujoco.mjd_transitionFD(
        model, upright, 1e-6, True, step_transition, step_control, None, None
    )
    transition = np.linalg.matrix_power(step_transition, control_steps)
    control = np.zeros_like(step_control)
    for _ in range(control_steps):
        control = step_transition @ control + step_control

    # State order is cart position, angle, their velocities, and motor current.
    state_cost = np.diag([8.0, 65.0, 3.0, 2.0, 0.025])
    voltage_cost = 0.16
    cost_to_go = state_cost.copy()
    for _ in range(5000):
        gain = (control.T @ cost_to_go @ transition) / (
            voltage_cost + (control.T @ cost_to_go @ control).item()
        )
        next_cost = state_cost + transition.T @ cost_to_go @ (transition - control @ gain)
        if np.max(np.abs(next_cost - cost_to_go)) < 1e-8:
            return gain
        cost_to_go = next_cost
    raise RuntimeError("The upright balance gains did not converge.")


class CartPole:
    def __init__(self):
        model_path = Path(__file__).with_name("cartpole.xml")
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.control_steps = round(CONTROL_PERIOD / self.model.opt.timestep)
        if not math.isclose(self.control_steps * self.model.opt.timestep, CONTROL_PERIOD):
            raise ValueError("The physics timestep must divide the control period.")

        # Use a separate nominal model for control. Dry friction is nonlinear
        # at zero speed, so keep only the smooth dynamics in the LQR design.
        self.nominal_model = mujoco.MjModel.from_xml_path(str(model_path))
        self.nominal_model.dof_frictionloss[:] = 0.0
        self.nominal_data = mujoco.MjData(self.nominal_model)
        self.gain = balance_gain(self.nominal_model, self.control_steps)
        self.mass_matrix = np.empty((2, 2))
        self.hanging_key = self.model.key("hanging").id
        self.rail_limit = self.model.joint("slide").range[1]
        # Motor calibration corresponds to the motorconst and resistance in MJCF.
        self.force_per_amp = 0.025 * self.model.actuator("cart_motor").gear[0]
        self.motor_resistance = 1.6

        # The hinge's diagonal term is the pole's inertia when the cart is fixed.
        mujoco.mj_forward(self.nominal_model, self.nominal_data)
        mujoco.mj_fullM(self.nominal_model, self.nominal_data, self.mass_matrix)
        self.pole_inertia = self.mass_matrix[1, 1]
        pole = self.nominal_model.body("pole")
        self.upright_energy = pole.mass[0] * -self.nominal_model.opt.gravity[2] * pole.ipos[2]
        self.reset()

    @property
    def angle(self):
        """Pole angle in radians, wrapped so zero always means upright."""
        return math.remainder(self.data.qpos[1], math.tau)

    def reset(self, *, cart_position=0.0, pole_offset=0.0, seed=0):
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.hanging_key)
        self.data.qpos[0] = cart_position
        self.data.qpos[1] += pole_offset
        mujoco.mj_forward(self.model, self.data)
        self.balancing = False
        self.rail_braking = False
        self.step_count = 0
        self.random = np.random.default_rng(seed)
        self.delayed_encoder = self.data.sensordata.copy()
        self.previous_encoder = self.delayed_encoder.copy()
        self.velocity = np.zeros(2)

    def read_state(self):
        """Estimate velocity from noisy, quantized position encoder readings."""
        noisy_position = self.data.sensordata + self.random.normal(scale=ENCODER_NOISE)
        encoder = np.round(noisy_position / ENCODER_RESOLUTION) * ENCODER_RESOLUTION
        measured_velocity = (self.delayed_encoder - self.previous_encoder) / CONTROL_PERIOD
        self.velocity += 0.45 * (measured_velocity - self.velocity)
        position = self.delayed_encoder + CONTROL_PERIOD * self.velocity
        self.previous_encoder = self.delayed_encoder
        self.delayed_encoder = encoder
        position[1] = math.remainder(position[1], math.tau)
        current = round(self.data.act[0] / CURRENT_RESOLUTION) * CURRENT_RESOLUTION
        return np.array([*position, *self.velocity, current])

    def force_to_voltage(self, force, cart_speed):
        # Convert force to voltage and compensate for back-EMF from cart motion.
        return self.motor_resistance * force / self.force_per_amp + self.force_per_amp * cart_speed

    def swing_up_force(self, cart_position, angle, cart_speed, pole_speed):
        # A brief push starts the swing from the perfectly still hanging pose.
        if self.data.time < 0.12:
            return 6.0

        energy_error = (
            0.5 * self.pole_inertia * pole_speed**2 / self.upright_energy
            + math.cos(angle) - SWING_ENERGY_TARGET
        )
        # Aim slightly above the upright energy to account for friction and lag.
        # Pump the swing while pulling the cart back toward the center of its rail.
        target_acceleration = 5.0 * energy_error * math.cos(angle) * pole_speed
        target_acceleration -= 3.5 * cart_position + 3.5 * cart_speed
        target_acceleration = np.clip(target_acceleration, -11.0, 11.0)

        # Solve the passive hinge equation, then find the force needed at the cart.
        self.nominal_data.qpos[:] = (cart_position, angle)
        self.nominal_data.qvel[:] = (cart_speed, pole_speed)
        mujoco.mj_forward(self.nominal_model, self.nominal_data)
        mujoco.mj_fullM(self.nominal_model, self.nominal_data, self.mass_matrix)
        bias = self.nominal_data.qfrc_bias - self.nominal_data.qfrc_passive
        hinge_acceleration = -(
            self.mass_matrix[1, 0] * target_acceleration + bias[1]
        ) / self.mass_matrix[1, 1]
        return (
            self.mass_matrix[0, 0] * target_acceleration
            + self.mass_matrix[0, 1] * hinge_acceleration
            + bias[0]
        )

    def control_voltage(self):
        state = self.read_state()
        cart_position, angle, cart_speed, pole_speed, _ = state
        if self.balancing:
            self.balancing = abs(angle) < math.radians(30)
        else:
            self.balancing = (
                abs(angle) < math.radians(20)
                and abs(pole_speed) < 2.0
                and abs(cart_position) < 1.0
                and abs(cart_speed) < 2.0
            )

        if self.balancing:
            voltage = -(self.gain @ state).item()
        else:
            force = self.swing_up_force(cart_position, angle, cart_speed, pole_speed)
            voltage = self.force_to_voltage(force, cart_speed)

        # Start braking before the rail limit if the cart is moving outward.
        braking_distance = cart_speed * abs(cart_speed) / (2.0 * 5.0)
        stopping_position = cart_position + braking_distance
        self.rail_braking = (
            abs(stopping_position) > self.rail_limit - 0.12
            and cart_speed * stopping_position > 0.0
        )
        if self.rail_braking:
            braking_force = -math.copysign(12.0, stopping_position)
            braking_voltage = self.force_to_voltage(braking_force, cart_speed)
            if stopping_position > 0.0:
                voltage = min(voltage, braking_voltage)
            else:
                voltage = max(voltage, braking_voltage)
        return np.clip(voltage, *self.model.actuator_ctrlrange[0])

    def step(self, push_force=0.0):
        mujoco.mj_step1(self.model, self.data)
        if self.step_count % self.control_steps == 0:
            self.data.ctrl[0] = self.control_voltage()
        self.data.qfrc_applied[0] = push_force
        mujoco.mj_step2(self.model, self.data)
        self.step_count += 1

    def demo_step(self, manual_push=0.0):
        if not manual_push and PUSH_START <= self.data.time < PUSH_START + PUSH_DURATION:
            manual_push = PUSH_FORCE
        self.step(manual_push)


def run_headless(simulation):
    swing_up_time = None
    settled_since = None
    maximum_travel = 0.0
    peak_push_angle = 0.0
    while simulation.data.time < DEMO_DURATION:
        simulation.demo_step()
        elapsed = simulation.data.time
        angle = abs(math.degrees(simulation.angle))
        position = abs(simulation.data.qpos[0])
        if swing_up_time is None and simulation.balancing:
            swing_up_time = elapsed
        maximum_travel = max(maximum_travel, position)
        if elapsed >= PUSH_START:
            peak_push_angle = max(peak_push_angle, angle)
        if elapsed >= PUSH_START + PUSH_DURATION and angle < 2.0 and position < 0.05:
            if settled_since is None:
                settled_since = elapsed
        else:
            settled_since = None

    if swing_up_time is None or swing_up_time >= PUSH_START:
        raise SystemExit("The cart-pole did not reach balance before the push.")
    if settled_since is None or elapsed - settled_since < 0.5:
        raise SystemExit("The cart-pole did not return to upright at the center.")
    if maximum_travel >= simulation.rail_limit:
        raise SystemExit("The cart reached a rail stop.")

    recovery_time = settled_since - (PUSH_START + PUSH_DURATION)
    print(f"Started balancing at {swing_up_time:.2f} s.")
    print(f"A {PUSH_FORCE:.0f} N push at {PUSH_START:.0f} s caused a {peak_push_angle:.1f}° peak tilt.")
    print(f"Recovered to within 2° of upright and 5 cm of center in {recovery_time:.2f} s.")
    print(f"Farthest cart travel from center was {maximum_travel:.2f} m.")


def run_viewer(simulation):
    commands = SimpleQueue()

    def on_key(key):
        if key in (ord("R"), ord("A"), ord("D")):
            commands.put(key)

    print("Cart-pole demo. Press R to replay, A to push left, or D to push right.", flush=True)
    with mujoco.viewer.launch_passive(
        simulation.model, simulation.data, key_callback=on_key,
    ) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = (0.0, 0.0, 0.75)
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -14
            viewer.cam.distance = 4.5
        next_frame = 0.0
        manual_force = 0.0
        manual_push_until = 0.0
        while viewer.is_running():
            step_started = time.monotonic()
            with viewer.lock():
                if simulation.data.time >= DEMO_DURATION:
                    simulation.reset()
                    next_frame = 0.0
                    manual_push_until = 0.0
                while not commands.empty():
                    key = commands.get_nowait()
                    if key == ord("R"):
                        simulation.reset()
                        next_frame = 0.0
                        manual_push_until = 0.0
                    else:
                        manual_force = -PUSH_FORCE if key == ord("A") else PUSH_FORCE
                        manual_push_until = simulation.data.time + PUSH_DURATION
                if simulation.data.time >= manual_push_until:
                    manual_force = 0.0
                simulation.demo_step(manual_force)
            if simulation.data.time >= next_frame:
                viewer.sync()
                next_frame += 1.0 / 60.0
            time.sleep(max(0.0, simulation.model.opt.timestep - (time.monotonic() - step_started)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run once and print results.")
    args = parser.parse_args()
    cartpole = CartPole()
    if args.headless:
        run_headless(cartpole)
    else:
        run_viewer(cartpole)
