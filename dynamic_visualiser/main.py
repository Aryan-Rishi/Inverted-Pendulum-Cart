import sys
import os
from typing import Literal

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..','python_modelling')))
from python_modelling.main import step_sys_and_render
from python_modelling.src.pend_system import CartPendulumSystem
from python_modelling.src.mock_sensor import MockSensor
from python_modelling.src.disturbance_model import PendulumDisturbanceModel

from system_controller.lqr_controller import LQRController
from system_controller.pid_controller import PIDController
from system_controller.mpc_controller import MPCController
from system_controller.pole_placement_controller import PolePlacementController
from system_controller.state_estimator import ExtendedKalmanObserver as Observer

sim_timestep = 0.002
render_timestep = 0.04

if __name__ == "__main__":
  # ----------------------------------
  # Configuration options which chould be in the UI
  # ----------------------------------
  controllers = {
    'LQR': LQRController(),
    'PID': PIDController(),
    'MPC': MPCController(),
    'pole_placement': PolePlacementController()
  }

  angle_sensors : dict[Literal['active','inactive'],MockSensor] = {
    'active': MockSensor(noise = False, magnitude=0.001, resolution = 2*np.pi/2000), # Mimic stepped encoder readings
    'inactive': MockSensor(noise = False, resolution=0) # No resolution constraint
  }
  current_angle_sensor : Literal['active','inactive'] = 'inactive'

  target_position = 0

  # Kalman Filter - maybe shouldn't be adjustible, just toggle?
  Q = np.array([[9.48764727e-06, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.67835076e-10, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 6.76380213e-08, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 5.95601388e-06]])
  R = np.array([[1.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.28986813e-06]])
  observer_active : bool = False

  input_disturbance_torque = 3
  input_disturbance_force = 10


  # ----------------------------------
  # Render update
  # ----------------------------------
  system = CartPendulumSystem(ts = sim_timestep, pend_damp=0.01, angle_sensor = angle_sensors[current_angle_sensor])
  system.init([0,0,0,0])
  estimator = Observer(system, sim_timestep, Q, R)

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,2.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(input_disturbance_torque, input_disturbance_force, 
                                               real_time=True, disturbances=None)

  frames = int(10/render_timestep)
  animation = anim.FuncAnimation(
    fig, lambda x : step_sys_and_render(
      system, 
      estimator if observer_active else None, 
      render, 
      disturbance_model), 
    interval = render_timestep*1000, frames=frames, repeat=True, blit=True)
  
  plt.show()