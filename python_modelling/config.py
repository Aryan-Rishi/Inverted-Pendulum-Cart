from typing import Literal

sim_time = 20
real_time : bool = False

voltage_limit : float = 12 # Volts
current_limit : float = 1.7  # Amps
motor_deadband_voltage : float = 0.25  # Volts - minimum voltage to overcome static friction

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
  'B': Mission(22.5, target_position=0, disturbances=None),
  'C': Mission(0, target_position=2, disturbances=None)
}

CONTROLLER_TYPE = Literal['LQR','LQI','PID','MPC','pole_placement']
default_controller : CONTROLLER_TYPE = 'LQI'

# LQI integration gate: when True, integrals only accumulate when |u| < motor_deadband_voltage
lqi_integrate_below_deadband_only : bool = True

# Don't change these unless you really need to
# for some reason
sim_timestep = 0.002
render_timestep = 0.04