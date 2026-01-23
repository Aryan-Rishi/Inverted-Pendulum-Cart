import sys
import os
from typing import Literal

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.widgets import RadioButtons, Slider, CheckButtons, Button
import scipy.linalg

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

  cart_target_position : float = 0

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
  fig = plt.figure(figsize=(16, 9))

  # Main animation axes
  ax_main = plt.subplot2grid((5, 4), (0, 0), rowspan=5, colspan=3)
  ax_main.set_aspect("equal")
  ax_main.set_xlim(-1.5, 1.5)
  ax_main.set_ylim(-0.1, 1)
  ax_main.set_title("Cart-Pendulum System")

  # Create disturbance model with figure reference for click handling
  disturbance_model = PendulumDisturbanceModel(input_disturbance_torque, input_disturbance_force,
                                               fig=fig,ax=ax_main, real_time=True, disturbances=None)


  # Control panel axes - right side
  ax_controller = plt.subplot2grid((5, 4), (0, 3))
  ax_controller.set_title("Controller")

  ax_sensor = plt.subplot2grid((5, 4), (1, 3))
  ax_sensor.set_title("Angle Sensor")

  ax_observer = plt.subplot2grid((5, 4), (2, 3))

  ax_reset = plt.subplot2grid((5, 4), (3, 3))
  ax_reset_ctrl = plt.subplot2grid((5, 4), (4, 3))

  # Adjust layout for sliders at bottom
  fig.subplots_adjust(right=0.97, left=0.05, bottom=0.35, top=0.95)

  # System parameter sliders
  slider_y = 0.28
  slider_spacing = 0.03
  ax_target = plt.axes([0.15, slider_y, 0.3, 0.02])
  ax_torque = plt.axes([0.15, slider_y - slider_spacing, 0.3, 0.02])
  ax_force = plt.axes([0.15, slider_y - 2*slider_spacing, 0.3, 0.02])

  # Controller parameter sliders - fixed set of 7 (max needed for MPC)
  ctrl_slider_y = 0.28
  ctrl_slider_x = 0.60
  ctrl_slider_width = 0.35

  ctrl_slider_axes = []
  for i in range(7):
    ax = plt.axes([ctrl_slider_x, ctrl_slider_y - i*slider_spacing, ctrl_slider_width, 0.02])
    ctrl_slider_axes.append(ax)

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

  # Reset buttons
  btn_reset = Button(ax_reset, 'Reset System')
  btn_reset_ctrl = Button(ax_reset_ctrl, 'Reset Controller')

  # System parameter sliders
  slider_target = Slider(ax_target, 'Target Position', -1.0, 1.0, valinit=cart_target_position, valstep=0.1)
  slider_torque = Slider(ax_torque, 'Disturbance Torque', 0.0, 10.0, valinit=input_disturbance_torque, valstep=0.5)
  slider_force = Slider(ax_force, 'Disturbance Force', 0.0, 20.0, valinit=input_disturbance_force, valstep=0.5)

  # Create controller parameter sliders (will be configured on first call to configure_sliders_for_controller)
  ctrl_sliders = [None] * 7

  # ----------------------------------
  # Controller reinitialization functions
  # ----------------------------------
  def reinit_lqr():
    ctrl = controllers['LQR']
    ctrl.Q = np.diag([ctrl_sliders[0].val, ctrl_sliders[1].val, ctrl_sliders[2].val, ctrl_sliders[3].val])
    ctrl.R = np.array([[ctrl_sliders[4].val]])
    # Recalculate K gain
    A = np.array([[0, 1, 0, 0], [0, 0, -0.4905, 0], [0, 0, 0, 1], [0, 0, 14.715, 0]])
    B = np.array([[0], [1], [0], [-1.4286]])
    try:
      ctrl.K = scipy.linalg.solve_continuous_are(A, B, ctrl.Q, ctrl.R)
      ctrl.K = np.linalg.inv(ctrl.R) @ B.T @ ctrl.K
      print(f"LQR K updated: {ctrl.K}")
    except Exception as e:
      print(f"Failed to compute LQR gain: {e}")

  def reinit_pid():
    ctrl = controllers['PID']
    ctrl.kp = ctrl_sliders[0].val
    ctrl.ki = ctrl_sliders[1].val
    ctrl.kd = ctrl_sliders[2].val
    ctrl.integral_error = 0.0
    ctrl.previous_error = 0.0
    print(f"PID updated: Kp={ctrl.kp}, Ki={ctrl.ki}, Kd={ctrl.kd}")

  def reinit_mpc():
    ctrl = controllers['MPC']
    ctrl.horizon = int(ctrl_sliders[0].val)
    ctrl.max_force = ctrl_sliders[1].val
    ctrl.Q = np.diag([ctrl_sliders[2].val, ctrl_sliders[3].val, ctrl_sliders[4].val, ctrl_sliders[5].val])
    ctrl.R = np.eye(1) * ctrl_sliders[6].val
    try:
      ctrl.P = scipy.linalg.solve_continuous_are(ctrl.A, ctrl.B, ctrl.Q, ctrl.R)
      ctrl.u_guess = np.zeros(ctrl.horizon)
      print(f"MPC updated: horizon={ctrl.horizon}, max_force={ctrl.max_force}")
    except Exception as e:
      print(f"Failed to update MPC: {e}")

  def reinit_pole_placement():
    ctrl = controllers['pole_placement']
    ctrl.poles = [ctrl_sliders[0].val, ctrl_sliders[1].val, ctrl_sliders[2].val, ctrl_sliders[3].val]
    # Recalculate K gain
    A = np.array([[0, 1, 0, 0], [0, 0, -0.4905, 0], [0, 0, 0, 1], [0, 0, 14.715, 0]])
    B = np.array([[0], [1], [0], [-1.4286]])
    try:
      import scipy.signal
      ctrl.K = scipy.signal.place_poles(A, B, ctrl.poles).gain_matrix
      print(f"Pole Placement K updated: {ctrl.K}, poles={ctrl.poles}")
    except Exception as e:
      print(f"Failed to compute pole placement gain: {e}")

  # Controller slider configurations
  controller_configs = {
    'LQR': {
      'count': 5,
      'params': [
        ('LQR Q[pos]', 0.1, 10.0, 1.0, 0.1),
        ('LQR Q[vel]', 0.1, 10.0, 1.0, 0.1),
        ('LQR Q[ang]', 0.1, 50.0, 1.0, 0.1),
        ('LQR Q[ang_vel]', 0.1, 10.0, 1.0, 0.1),
        ('LQR R', 0.01, 5.0, 1.0, 0.01),
      ],
      'reinit': reinit_lqr
    },
    'PID': {
      'count': 3,
      'params': [
        ('PID Kp', -200.0, 0.0, -103.0779, 1.0),
        ('PID Ki', -1000.0, 0.0, -484.4390, 5.0),
        ('PID Kd', -20.0, 0.0, -5.4832, 0.1),
      ],
      'reinit': reinit_pid
    },
    'MPC': {
      'count': 7,
      'params': [
        ('MPC Horizon', 5, 50, 20, 1),
        ('MPC Max Force', 5.0, 50.0, 10.0, 1.0),
        ('MPC Q[pos]', 0.1, 10.0, 1.0, 0.1),
        ('MPC Q[vel]', 0.01, 1.0, 0.1, 0.01),
        ('MPC Q[ang]', 1.0, 50.0, 10.0, 0.5),
        ('MPC Q[ang_vel]', 0.01, 1.0, 0.1, 0.01),
        ('MPC R', 0.01, 1.0, 0.1, 0.01),
      ],
      'reinit': reinit_mpc
    },
    'pole_placement': {
      'count': 4,
      'params': [
        ('Pole 0', -10.0, -0.1, -1.0, 0.1),
        ('Pole 1', -10.0, -0.1, -1.0, 0.1),
        ('Pole 2', -10.0, -0.1, -1.0, 0.1),
        ('Pole 3', -10.0, -0.1, -1.0, 0.1),
      ],
      'reinit': reinit_pole_placement
    }
  }

  def configure_sliders_for_controller(controller_key):
    """Reconfigure sliders for the selected controller"""
    config = controller_configs[controller_key]
    count = config['count']
    params = config['params']

    # Recreate active sliders with new parameters
    for i in range(count):
      label, vmin, vmax, vinit, vstep = params[i]

      # Remove old slider
      if ctrl_sliders[i] is not None:
        ctrl_sliders[i].disconnect_events()
        ctrl_sliders[i].ax.clear()

      # Create new slider with correct parameters
      ctrl_sliders[i] = Slider(
        ctrl_slider_axes[i],
        label,
        vmin,
        vmax,
        valinit=vinit,
        valstep=vstep
      )

      # Connect callback
      ctrl_sliders[i].on_changed(lambda val, ctrl=controller_key: mark_controller_update(ctrl))
      ctrl_slider_axes[i].set_visible(True)

    # Hide unused sliders
    for i in range(count, len(ctrl_sliders)):
      if ctrl_sliders[i] is not None:
        ctrl_sliders[i].disconnect_events()
      ctrl_slider_axes[i].set_visible(False)

    fig.canvas.draw_idle()

  # ----------------------------------
  # Widget callbacks
  # ----------------------------------
  last_angle_sensor = current_angle_sensor
  last_observer_active = observer_active

  # Track which controller needs updating
  controller_update_pending = None

  def mark_controller_update(controller_key):
    """Mark that a controller needs updating (called during slider drag)"""
    global controller_update_pending
    controller_update_pending = controller_key

  def on_mouse_release(event):
    """Handle mouse release to update controllers after slider drag ends"""
    global controller_update_pending
    if controller_update_pending:
      config = controller_configs[controller_update_pending]
      config['reinit']()
      controller_update_pending = None

  def on_controller_changed(label):
    global current_controller
    controller_map = {
      'LQR': 'LQR',
      'PID': 'PID',
      'MPC': 'MPC',
      'Pole Placement': 'pole_placement'
    }
    current_controller = controller_map[label]
    configure_sliders_for_controller(current_controller)
    # Reset system and controller when switching
    on_reset_clicked(None)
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

  def on_reset_controller_clicked(event):
    # Reinitialize the current controller with current slider values
    config = controller_configs[current_controller]
    config['reinit']()
    print("Controller reset with current parameters")

  # Connect callbacks
  radio_controller.on_clicked(on_controller_changed)
  radio_sensor.on_clicked(on_sensor_changed)
  check_observer.on_clicked(on_observer_changed)
  slider_target.on_changed(on_target_changed)
  slider_torque.on_changed(on_torque_changed)
  slider_force.on_changed(on_force_changed)
  btn_reset.on_clicked(on_reset_clicked)
  btn_reset_ctrl.on_clicked(on_reset_controller_clicked)

  # Connect mouse release event for deferred slider updates
  fig.canvas.mpl_connect('button_release_event', on_mouse_release)

  # Configure sliders for initial controller (LQR)
  configure_sliders_for_controller('LQR')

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
