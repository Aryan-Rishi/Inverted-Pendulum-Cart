from typing import Literal

sim_time = 10
real_time : bool = False

voltage_limit : float = 12 # Volts
current_limit : float = 1.7  # Amps
motor_deadband_voltage : float = 1.5  # Volts - true motor deadband (freewheeling threshold)
cart_coulomb_friction : float = 4.8  # N - estimated from (4.5V - 1.5V) on-ground vs freewheel threshold

input_disturbance_torque = 3 # Nm - applied to pendulum
input_disturbance_force = 10 # N  - applied to cart

class Mission:
  def __init__(self, starting_angle : float, disturbances : list[dict] | None, target_position):
    self.starting_angle = starting_angle
    self.disturbances = disturbances
    self.target_position = target_position

missions : dict[str, Mission] = {
  'A': Mission(0, target_position=0, disturbances=[
      {"t":0.5, "torque": 0, "force": 20},
      {"t":2, "torque": -4, "force": 0},
    ]),
  'B': Mission(12.5, target_position=0, disturbances=None),
  'C': Mission(0, target_position=2, disturbances=None)
}

CONTROLLER_TYPE = Literal['LQR','LQI','PID','MPC','pole_placement']
default_controller : CONTROLLER_TYPE = 'LQI'

# LQI integration gate: when True, integrals only accumulate when |u| < motor_deadband_voltage
lqi_integrate_below_deadband_only : bool = False
# LQI angle gate: ∫x only accumulates when |theta| < this (rad). None = always integrate.
# Decouples position correction from angle correction — allows higher ∫x weight without
# limit cycling during pendulum transients. ~0.05 rad (3°) is a reasonable starting point.
lqi_angle_gate_rad : float | None = 0.05
# LQI integral anti-windup limits [∫x (m·s), ∫theta (rad·s)].
# K_∫x × lqi_integral_limit[0] sets the max voltage contribution from the position integral.
# Keep this small — the integral should provide a gentle nudge past friction, not dominate.
lqi_integral_limit : list[float] = [0.2, 0.5]

# Don't change these unless you really need to
# for some reason
sim_timestep = 0.002
render_timestep = 0.04