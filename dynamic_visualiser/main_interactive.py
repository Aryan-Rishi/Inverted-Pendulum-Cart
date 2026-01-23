import sys
import os
from typing import Literal

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.widgets import RadioButtons, Slider, CheckButtons, Button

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
  # Configuration options which should be in the UI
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

  # Kalman Filter
  Q = np.array([[9.48764727e-06, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.67835076e-10, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 6.76380213e-08, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 5.95601388e-06]])
  R = np.array([[1.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.28986813e-06]])
  observer_active : bool = False

  input_disturbance_torque = 3.0
  input_disturbance_force = 10.0

  # ----------------------------------
  # Initialize system
  # ----------------------------------
  system = CartPendulumSystem(ts = sim_timestep, pend_damp=0.01, angle_sensor = angle_sensors[current_angle_sensor])
  system.init([0,0,0,0])
  estimator = Observer(system, sim_timestep, Q, R)

  # ----------------------------------
  # Create figure with layout for animation and controls
  # ----------------------------------
  fig = plt.figure(figsize=(14, 8))

  # Create disturbance model with figure reference for click handling
  disturbance_model = PendulumDisturbanceModel(input_disturbance_torque, input_disturbance_force,
                                               fig=fig, real_time=True, disturbances=None)

  # Main animation axes
  ax_main = plt.subplot2grid((4, 3), (0, 0), rowspan=4, colspan=2)
  ax_main.set_aspect("equal")
  ax_main.set_xlim(-0.5, 2.5)
  ax_main.set_ylim(-0.1, 1)
  ax_main.set_title("Cart-Pendulum System")

  # Control panel axes
  ax_controller = plt.subplot2grid((4, 3), (0, 2))
  ax_controller.set_title("Controller")

  ax_sensor = plt.subplot2grid((4, 3), (1, 2))
  ax_sensor.set_title("Angle Sensor")

  ax_observer = plt.subplot2grid((4, 3), (2, 2))

  ax_reset = plt.subplot2grid((4, 3), (3, 2))

  # Slider axes - positioned below control panel
  fig.subplots_adjust(right=0.95, left=0.05, bottom=0.25)
  ax_target = plt.axes([0.68, 0.18, 0.25, 0.03])
  ax_torque = plt.axes([0.68, 0.13, 0.25, 0.03])
  ax_force = plt.axes([0.68, 0.08, 0.25, 0.03])

  # Set ax_main as current axes before initializing render
  plt.sca(ax_main)
  render = system.render()

  # ----------------------------------
  # Create widgets
  # ----------------------------------

  # Controller selection
  radio_controller = RadioButtons(ax_controller, ('LQR', 'PID', 'MPC', 'Pole Placement'), active=0)

  # Sensor selection
  radio_sensor = RadioButtons(ax_sensor, ('Inactive', 'Active'), active=0)

  # Observer checkbox
  check_observer = CheckButtons(ax_observer, ['Observer Active'], [observer_active])

  # Reset button
  btn_reset = Button(ax_reset, 'Reset System')

  # Sliders
  slider_target = Slider(ax_target, 'Target Position', -1.0, 3.0, valinit=cart_target_position, valstep=0.1)
  slider_torque = Slider(ax_torque, 'Disturbance Torque', 0.0, 10.0, valinit=input_disturbance_torque, valstep=0.5)
  slider_force = Slider(ax_force, 'Disturbance Force', 0.0, 20.0, valinit=input_disturbance_force, valstep=0.5)

  # ----------------------------------
  # Widget callbacks
  # ----------------------------------
  last_angle_sensor = current_angle_sensor
  last_observer_active = observer_active

  def on_controller_changed(label):
    global current_controller
    controller_map = {
      'LQR': 'LQR',
      'PID': 'PID',
      'MPC': 'MPC',
      'Pole Placement': 'pole_placement'
    }
    current_controller = controller_map[label]
    print(f"Controller changed to: {current_controller}")

  def on_sensor_changed(label):
    global current_angle_sensor
    sensor_map = {
      'Inactive': 'inactive',
      'Active': 'active'
    }
    current_angle_sensor = sensor_map[label]
    print(f"Angle sensor changed to: {current_angle_sensor}")

  def on_observer_changed(label):
    global observer_active, last_observer_active
    observer_active = not observer_active
    # Reset estimator when observer becomes active
    if observer_active and not last_observer_active:
      estimator.reset()
      print("Observer activated and reset")
    last_observer_active = observer_active
    print(f"Observer active: {observer_active}")

  def on_target_changed(val):
    global cart_target_position
    cart_target_position = val

  def on_torque_changed(val):
    global input_disturbance_torque
    input_disturbance_torque = val
    disturbance_model.disturbance_torque = val

  def on_force_changed(val):
    global input_disturbance_force
    input_disturbance_force = val
    disturbance_model.disturbance_force = val

  def on_reset_clicked(event):
    global last_angle_sensor, last_observer_active
    system.init([0, 0, 0, 0])
    estimator.reset()
    time_history.clear()
    state_history.clear()
    true_state_history.clear()
    sensor_state_history.clear()
    last_angle_sensor = current_angle_sensor
    last_observer_active = observer_active
    print("System reset")

  # Connect callbacks
  radio_controller.on_clicked(on_controller_changed)
  radio_sensor.on_clicked(on_sensor_changed)
  check_observer.on_clicked(on_observer_changed)
  slider_target.on_changed(on_target_changed)
  slider_torque.on_changed(on_torque_changed)
  slider_force.on_changed(on_force_changed)
  btn_reset.on_clicked(on_reset_clicked)

  # ----------------------------------
  # Render update
  # ----------------------------------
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

  frames = int(10/render_timestep)
  animation = anim.FuncAnimation(
    fig, lambda x : update_sys(),
    interval = render_timestep*1000, frames=frames, repeat=True, blit=True)

  plt.show()

  # ----------------------------------
  # Post-simulation plots
  # ----------------------------------
  if len(time_history) > 0:
    np_state_history = np.array(state_history)
    np_true_state_history = np.array(true_state_history)
    np_true_sens_history = np.array(sensor_state_history)

    fig2, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))

    ax1.plot(time_history, np_state_history[:,0], label='x (est)')
    ax1.plot(time_history, np_state_history[:,1], label='x_dot (est)')
    ax1.plot(time_history, np_true_state_history[:,0], '--', label='x')
    ax1.plot(time_history, np_true_state_history[:,1], '--', label='x_dot')
    ax1.plot(time_history, np_true_sens_history[:,0], ':')
    ax1.set_xlabel("Time (s)")
    ax1.set_title("X")
    ax1.grid(True)
    ax1.legend()

    ax2.plot(time_history, np_state_history[:,2], label='theta (est)')
    ax2.plot(time_history, np_state_history[:,3], label='theta_dot (est)')
    ax2.plot(time_history, np_true_state_history[:,2], '--', label='theta')
    ax2.plot(time_history, np_true_state_history[:,3], '--', label='theta_dot')
    ax2.plot(time_history, np_true_sens_history[:,1], ':')
    ax2.set_xlabel("Time (s)")
    ax2.set_title("Theta")
    ax2.grid(True)
    ax2.legend()

    plt.tight_layout()
    plt.show()
