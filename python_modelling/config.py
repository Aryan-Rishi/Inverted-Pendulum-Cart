from typing import Literal

sim_time = 100
real_time : bool = True

input_disturbance_torque = 3 # Nm - applied to pendulum
input_disturbance_force = 10 # N  - applied to cart

class Mission:
  def __init__(self, starting_angle : float, disturbances : list[dict] | None, target_position):
    self.starting_angle = starting_angle
    self.disturbances = disturbances
    self.target_position = target_position

missions : dict[str, Mission] = {
  'A': Mission(0, target_position=0, disturbances=[
      {"t":0.01, "torque": 0, "force": 100},
      {"t":5, "torque": -1, "force": 0},
    ]),
  'B': Mission(10, target_position=0, disturbances=None),
  'C': Mission(0, target_position=2, disturbances=None)
}

CONTROLLER_TYPE = Literal['LQR','PID','MPC','pole_placement']
default_controller : CONTROLLER_TYPE = 'LQR'

# Don't change these unless you really need to
# for some reason
sim_timestep = 0.002
render_timestep = 0.04