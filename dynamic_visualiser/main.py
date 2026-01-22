import sys
import os
from typing import Literal

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..','python_modelling')))
from python_modelling.main import step_sys_and_render, time_history, state_history, true_state_history, sensor_state_history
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
  CONTROLLER__ID_T = Literal['LQR','PID','MPC','pole_placement']
  CONTROLLER_T = LQRController | PIDController | MPCController | PolePlacementController
  controllers : dict[CONTROLLER__ID_T,CONTROLLER_T] = {
    'LQR': LQRController(),
    'PID': PIDController(),
    'MPC': MPCController(),
    'pole_placement': PolePlacementController()
  }
  current_controller : CONTROLLER__ID_T = 'LQR'

  SENSOR_T = Literal['active','inactive']
  angle_sensors : dict[SENSOR_T,MockSensor] = {
    'active': MockSensor(noise = False, magnitude=0.001, resolution = 2*np.pi/2000), # Mimic stepped encoder readings
    'inactive': MockSensor(noise = False, resolution=0) # No resolution constraint
  }
  current_angle_sensor : SENSOR_T = 'inactive'

  cart_target_position : float = 2

  # Kalman Filter - maybe shouldn't be adjustible, just toggle?
  Q = np.array([[9.48764727e-06, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.67835076e-10, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 6.76380213e-08, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 5.95601388e-06]])
  R = np.array([[1.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.28986813e-06]])
  observer_active : bool = False # The observer should be reset via estimator.reset() when this becomes true 

  input_disturbance_torque = 3
  input_disturbance_force = 10

  # ----------------------------------
  # Render update
  # ----------------------------------
  last_angle_sensor = current_angle_sensor
  def update_sys():
    # Allow runtime switching of pendulum sensor
    global last_angle_sensor
    if last_angle_sensor != current_angle_sensor:
      last_angle_sensor = current_angle_sensor
      system.angle_sensor = angle_sensors[current_angle_sensor]

    # Update
    return step_sys_and_render(
      system, 
      controllers[current_controller],
      estimator if observer_active else None, 
      render, 
      disturbance_model,
      cart_target_position)

  system = CartPendulumSystem(ts = sim_timestep, pend_damp=0.01, angle_sensor = angle_sensors[current_angle_sensor])
  system.init([0,0,0,0]) # This can be called again to reset the system. The observer should also be reset via estimator.reset() after this
  estimator = Observer(system, sim_timestep, Q, R)

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,2.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(input_disturbance_torque, input_disturbance_force, 
                                               real_time=True, disturbances=None)

  frames = int(10/render_timestep)
  animation = anim.FuncAnimation(
    fig, lambda x : update_sys(), 
    interval = render_timestep*1000, frames=frames, repeat=True, blit=True)
  
  plt.show()

  
  np_state_history = np.array(state_history)
  np_true_state_history = np.array(true_state_history)
  np_true_sens_history = np.array(sensor_state_history)

  plt.subplot(2,1,1)
  plt.plot(time_history, np_state_history[:,0], label='x (est)')
  plt.plot(time_history, np_state_history[:,1], label='x_dot (est)')
  plt.plot(time_history, np_true_state_history[:,0], '--', label='x')
  plt.plot(time_history, np_true_state_history[:,1], '--', label='x_dot')
  plt.plot(time_history, np_true_sens_history[:,0], ':')
  plt.xlabel("Time (s)")
  plt.title("X")
  plt.grid(True); plt.legend()

  plt.subplot(2,1,2)
  plt.plot(time_history, np_state_history[:,2], label='theta (est)')
  plt.plot(time_history, np_state_history[:,3], label='theta_dot (est)')
  plt.plot(time_history, np_true_state_history[:,2], '--', label='theta')
  plt.plot(time_history, np_true_state_history[:,3], '--', label='theta_dot')
  plt.plot(time_history, np_true_sens_history[:,1], ':')
  plt.xlabel("Time (s)")
  plt.title("Theta")
  plt.grid(True); plt.legend()

  plt.show()