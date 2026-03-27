import sys
import os
import argparse
from copy import copy
from typing import get_args
import time

import matplotlib.pyplot as plt

from matplotlib.patches import FancyArrow, Circle
import matplotlib.animation as anim
from matplotlib.lines import Line2D

import numpy as np

from src.pend_system import CartPendulumSystem
from src.mock_sensor import MockSensor
from src.disturbance_model import PendulumDisturbanceModel

import config

# Add system_controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

# from state_estimator import BasicObserver as Observer
from system_controller.lqr_controller import calc_lqr
from system_controller.state_estimator import ExtendedKalmanObserver as Observer
from system_controller.state_estimator import BasicObserver as BasicObserver

# Global storage for control history
control_history = []
state_history = []
true_state_history = []
sensor_state_history = []
time_history = []
current_sim_time = 0.0

controller_update_times = []

plot_outputs = False

impulse_step_persistence = 100
last_impulse = 0

def clamp(n, smallest, largest):
  return max(smallest, min(n, largest))

def step_sys_and_render(system : CartPendulumSystem, controller, estimator : Observer | BasicObserver | None, render : list[Line2D | FancyArrow | Circle],
                        disturbance_model : PendulumDisturbanceModel | None, target_postion : float,
                        plot_lines : dict | None = None):
  global current_sim_time, control_history, time_history, last_impulse
      
  n_controller_steps = int(config.render_timestep / config.sim_timestep)
  for _ in range(n_controller_steps):
    if estimator is None:
      state = copy(system.state)
    else:
      estimator.update(np.array(system.get_sensor_state()).T)
      state = estimator.state
      
    state[0] -= target_postion
    # Store state history
    state_history.append(state)
    true_state_history.append(system.state)
    sensor_state_history.append([*system.get_sensor_state()])

    start_time = time.time_ns()
    control_signal = controller.update(state, config.sim_timestep)
    if hasattr(control_signal, "__iter__"):
      control_signal = np.array([clamp(s, -config.voltage_limit, config.voltage_limit) for s in control_signal])
      control_signal = np.where(np.abs(control_signal) < config.motor_deadband_voltage, 0.0, control_signal)
    else:
      control_signal = clamp(control_signal, -config.voltage_limit, config.voltage_limit)
      if abs(control_signal) < config.motor_deadband_voltage:
        control_signal = 0.0
      
    controller_update_times.append(time.time_ns() - start_time) # Controller timing
    if estimator is not None:
      if hasattr(control_signal, "__iter__"):
        estimator.predict(np.array([*control_signal,0])) # type: ignore
      else:
        estimator.predict(np.array([control_signal,0])) # type: ignore

    # Disturbance impulse at pole
    if disturbance_model:
      applied_torque,applied_force = disturbance_model.get_disturbances(config.sim_timestep)
      system.step(config.sim_timestep, V = control_signal + applied_force, T = applied_torque)
      
      x_start = -100; x_diff = -100; y_start = -100
      no_update = False
      if applied_force != 0:
        x_start = system.state[0] - 0.25*np.sign(applied_force)
        x_diff = 0.1*np.sign(applied_force)
        y_start = -0.025
        last_impulse = impulse_step_persistence
      elif applied_torque != 0:
        x_start = system.state[0] - 0.15*np.sign(applied_torque)
        x_diff = 0.1*np.sign(applied_torque)
        y_start = system.L
        last_impulse = impulse_step_persistence

      if x_start == x_diff == y_start == -100:
        if last_impulse > 0:
          last_impulse -= 1
          no_update = True

      if not no_update and not isinstance(render[-1], FancyArrow):
        render.append(plt.arrow(x_start,y_start,x_diff,0,head_width=0.02))
      elif not no_update and isinstance(render[-1],FancyArrow):
        render[-1].set_data(x = x_start,y = y_start,dx = x_diff,dy = 0)
    else:
      system.step(config.sim_timestep, V = control_signal)
    
    # Store history
    control_history.append(control_signal)
    time_history.append(current_sim_time)
    current_sim_time += config.sim_timestep

  artists = system.render(render) if render else []

  # Update evolving plots
  if plot_lines is not None:
    t = time_history
    plot_lines['x_est'].set_data(t, [s[0] for s in state_history])
    plot_lines['x_true'].set_data(t, [s[0] for s in true_state_history])
    plot_lines['theta_est'].set_data(t, [s[2] for s in state_history])
    plot_lines['theta_true'].set_data(t, [s[2] for s in true_state_history])
    if hasattr(control_history[0], "__iter__"):
      plot_lines['control'].set_data(t, [c[0] for c in control_history])
    else:
      plot_lines['control'].set_data(t, control_history)
    artists.extend([plot_lines['x_est'], plot_lines['x_true'],
                    plot_lines['theta_est'], plot_lines['theta_true'],
                    plot_lines['control']])

  return artists


if __name__ == "__main__":
  # Parse CLI args
  parser = argparse.ArgumentParser()
  parser.add_argument(
    "-m", "--mission",
    choices=list(config.missions.keys()),
    default=None,
    help="Mission ID, missions defined in config.py"
  )
  parser.add_argument(
    "-c", "--controller",
    choices=get_args(config.CONTROLLER_TYPE),
    default=config.default_controller,
    help=f"Controller ID. Defaults to {config.default_controller} as in config.py"
  )

  args = parser.parse_args()
  if args.mission == None:
    default = list(config.missions.keys())[0]
    args.mission = default
    print(f"No mission specified - defaulting to {default}")
  mission = config.missions[args.mission]
  
  # Only import the controller we actually need
  if args.controller == 'LQR':
    from system_controller.lqr_controller import LQRController as Controller
  elif args.controller == 'LQI':
    from system_controller.lqi_controller import LQIController as Controller
  elif args.controller == 'PID':
    from system_controller.pid_controller import PIDController as Controller
  elif args.controller == 'MPC':
    from system_controller.mpc_controller import MPCController as Controller
  elif args.controller == 'pole_placement':
    from system_controller.pole_placement_controller import PolePlacementController as Controller
  else:
    raise Exception("Invalid controller specified")

  system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01, pend_len=0.6,
                              cart_mass=1.497 - 0.055, cart_coulomb_friction=config.cart_coulomb_friction, cart_damping=1.5,
                              position_sensor = MockSensor(noise=False, magnitude=0.02, resolution = 5.3899874e-4),
                              angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2.0*np.pi/(1000*4)),
                              motor_current_limit=config.current_limit,
                              motor_k_emf=[0.497, 0.497],
                              motor_k_torque=[0.258, 0.258],
                              motor_inductance=[5e-3, 5e-3],
                              motor_resistance=[6.5, 6.5],
                              wheel_radius=0.05
                              )
  system.init([0,0,mission.starting_angle / 180 * np.pi,0] + [0]*system.motor_count)
  system.calculate_jacobian(config.sim_timestep, generate_c=False)

  Q = np.array([[9.48764727e-00, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00] + [0.00000000e+00] * system.motor_count,
                [0.00000000e+00, 3.67835076e-04, 0.00000000e+00, 0.00000000e+00] + [0.00000000e+00] * system.motor_count,
                [0.00000000e+00, 0.00000000e+00, 6.76380213e-02, 0.00000000e+00] + [0.00000000e+00] * system.motor_count,
                [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 5.95601388e-00] + [0.00000000e+00] * system.motor_count] + 
               [[0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00] + [1 if i == j else 0 for j in range(system.motor_count)] for i in range(system.motor_count)])
  # Quantization variance * 10 to account for real-world noise (vibration, EMI, encoder bounce)
  R = np.array([[(5.3899874e-4)**2 / 12 * 10,              0.0],
                [0.0,              (2.0*np.pi/(1000*4))**2 / 12 * 10]])
  estimator = Observer(system, config.sim_timestep, Q, R)
  # estimator = None
  if args.controller == 'LQI':
    controller = Controller(integrate_below_deadband_only=config.lqi_integrate_below_deadband_only, # type: ignore
                            deadband_voltage=config.motor_deadband_voltage, # type: ignore
                            angle_gate_rad=config.lqi_angle_gate_rad, # type: ignore
                            integral_limit=config.lqi_integral_limit) # type: ignore
  else:
    controller = Controller()
  
  if args.controller == 'LQR':
    from system_controller.lqr_controller import calc_lqr
    lqr_Q = np.diag([100.0, 0.5, 1.0, 1.0, 0.001, 0.001])
    # controller.K = calc_lqr(*system.get_linearised_matrices_single_input(), Q=lqr_Q) # type: ignore
    controller.K = np.array([[-5.1091632295717435,-83.43485038850116,-243.85401921965985,-61.60612911720564,0.018181170116937387,0.01810424749516778],
                             [-5.109163229567495,-83.43503033895973,-243.85407056745274,-61.606255082525195,0.01810424749516778,0.018181170116924078]])
    print("Updated LQR controller K-matrix to ", controller.K) # type: ignore
  elif args.controller == 'LQI':
    from system_controller.lqi_controller import calc_lqi
    # physical states: [x, x_dot, theta, theta_dot, i1..in, ∫x, ∫theta]
    # Integral weights (last 2): small = slow integrator, reduces limit cycling with deadband
    # High x penalisation improves mission C performance, could cause issues with mission A?
    lqi_Q = np.diag([10.0, 10, 80.0, 40.0, 0.001, 0.001, 0.5, 0.05])
    controller.K = calc_lqi(*system.get_linearised_matrices_single_input(), Q=lqi_Q) # type: ignore
    print("Updated LQI controller K-matrix to ", controller.K) # type: ignore
  elif args.controller == 'pole_placement':
    from system_controller.pole_placement_controller import calc_pole_placement
    controller.K = calc_pole_placement(*system.get_linearised_matrices_single_input()) # type: ignore

  fig = plt.figure(figsize=(16 + 8*abs(mission.target_position), 14))
  gs = fig.add_gridspec(2, 3, height_ratios=[3, 2], hspace=0.35, wspace=0.3)

  # Simulation axes (top row, spanning all columns)
  ax_sim = fig.add_subplot(gs[0, :])
  ax_sim.set_aspect("equal")
  ax_sim.set_xlim(-1.5, mission.target_position + 1.5); ax_sim.set_ylim(-0.09, 1)
  ax_sim.set_title(f"{Controller.__name__}")

  # Evolving plot axes (bottom row)
  ax_x = fig.add_subplot(gs[1, 0])
  ax_x.set_xlim(0, config.sim_time); ax_x.set_ylim(-1, 1)
  ax_x.set_xlabel("Time (s)"); ax_x.set_ylabel("Position (m)")
  ax_x.set_title("Cart Position"); ax_x.grid(True)

  ax_theta = fig.add_subplot(gs[1, 1])
  ax_theta.set_xlim(0, config.sim_time); ax_theta.set_ylim(-0.5, 0.5)
  ax_theta.set_xlabel("Time (s)"); ax_theta.set_ylabel("Angle (rad)")
  ax_theta.set_title("Pendulum Angle"); ax_theta.grid(True)

  ax_ctrl = fig.add_subplot(gs[1, 2])
  ax_ctrl.set_xlim(0, config.sim_time); ax_ctrl.set_ylim(-config.voltage_limit - 1, config.voltage_limit + 1)
  ax_ctrl.set_xlabel("Time (s)"); ax_ctrl.set_ylabel("Voltage (V)")
  ax_ctrl.set_title("Control Signal"); ax_ctrl.grid(True)

  # Create plot line objects
  plot_lines = {}
  plot_lines['x_est'], = ax_x.plot([], [], 'b-', label='x (est)', linewidth=0.8)
  plot_lines['x_true'], = ax_x.plot([], [], 'r--', label='x (true)', linewidth=0.8)
  ax_x.legend(loc='upper right', fontsize=7)

  plot_lines['theta_est'], = ax_theta.plot([], [], 'b-', label='θ (est)', linewidth=0.8)
  plot_lines['theta_true'], = ax_theta.plot([], [], 'r--', label='θ (true)', linewidth=0.8)
  ax_theta.legend(loc='upper right', fontsize=7)

  plot_lines['control'], = ax_ctrl.plot([], [], 'g-', linewidth=0.8)

  # Initialise render on the simulation axes
  plt.sca(ax_sim)
  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(config.input_disturbance_torque, config.input_disturbance_force,
                                               real_time=mission.disturbances is None,
                                               disturbances=mission.disturbances)

  frames = int(config.sim_time/config.render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, controller, estimator, render, disturbance_model, mission.target_position, plot_lines),
                                 interval = config.render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  # Determine controller name for file saving
  controller_name = Controller.__name__
  print(f"Running simulation with: {controller_name}")
  
  if config.real_time:
    plt.show()
  else:
    print(f"Saving animation to simulation_{controller_name}.gif (this may take a moment)...")
    try:
      # Not sure why the extra factor of 1.5 is needed, but the animation is too fast otherwise
      animation.save(f'outputs/simulation_{controller_name}.gif', writer=anim.PillowWriter(fps=int(1.0/1.5/config.render_timestep))) 
      print(f"✅ Animation saved to simulation_{controller_name}.gif")
    except Exception as e:
      print(f"❌ Failed to save animation: {e}")
   
  # Plot Control Signal
  plt.figure(figsize=(10, 5))
  plt.plot(time_history, control_history, label='Control Signal (u)')
  plt.title(f"Control Signal over Time ({controller_name})")
  plt.xlabel("Time (s)"); plt.ylabel("Voltage (V)")
  plt.grid(True); plt.legend()
  plt.savefig(f'outputs/control_signal_{controller_name}.png')
  print(f"✅ Control signal plot saved to control_signal_{controller_name}.png")

  plt.figure(figsize=(10, 10))
  np_state_history = np.array(state_history)
  np_true_state_history = np.array(true_state_history)
  plt.subplot(3,1,1)
  plt.plot(time_history, np_state_history[:,0], label='x' + (' (est)' if estimator is not None else ""))
  plt.plot(time_history, np_state_history[:,1], label='x_dot' + (' (est)' if estimator is not None else ""))
  if estimator is not None:
    plt.plot(time_history, np_true_state_history[:,0], '--', label='x')
    plt.plot(time_history, np_true_state_history[:,1], '--', label='x_dot')
  plt.xlabel("Time (s)"); plt.ylabel("(m)"); plt.grid(True); plt.legend()
  plt.title(f"Positional state estimation over time ({controller_name})")

  plt.subplot(3,1,2)
  plt.plot(time_history, np_state_history[:,2], label='theta' + (' (est)' if estimator is not None else ""))
  plt.plot(time_history, np_state_history[:,3], label='theta_dot' + (' (est)' if estimator is not None else ""))
  if estimator is not None:
    plt.plot(time_history, np_true_state_history[:,2], '--', label='theta')
    plt.plot(time_history, np_true_state_history[:,3], '--', label='theta_dot')
  plt.xlabel("Time (s)"); plt.ylabel("(rads)"); plt.grid(True); plt.legend()
  plt.title(f"Angle state estimation over time ({controller_name})")
  
  plt.subplot(3,1,3)
  plt.plot(time_history, np_state_history[:,4:], label='i' + (' (est)' if estimator is not None else ""))
  if estimator is not None:
    plt.plot(time_history, np_true_state_history[:,4:], '--', label='i')
  plt.xlabel("Time (s)"); plt.ylabel("Current (A)"); plt.grid(True); plt.legend()
  plt.title(f"Current state estimation over time ({controller_name})")

  plt.grid(True); plt.legend()
  plt.tight_layout()
  plt.savefig(f'outputs/behaviour_{controller_name}.png')
  print(f"✅ Behaviour plot saved to behaviour_{controller_name}.png")
  
  if estimator is not None:
    plt.figure(figsize=(10, 10))
    plt.subplot(2,1,1)
    plt.plot(time_history, np.array(sensor_state_history)[:,0])
    plt.xlabel("Time (s)"); plt.ylabel("(m)"); plt.grid(True); plt.title(f"Position encoder")
    plt.subplot(2,1,2)
    plt.plot(time_history, np.array(sensor_state_history)[:,1])
    plt.xlabel("Time (s)"); plt.ylabel("(rads)"); plt.grid(True); plt.title(f"Angle encoder")
    
    plt.grid(True); plt.tight_layout()
    plt.savefig(f'outputs/sensor_{controller_name}.png')
    print(f"✅ Sensor plot saved to sensor_{controller_name}.png")

  print(f"{controller_name}: Average controller timestep: {np.mean(controller_update_times)}ns")

  if plot_outputs:
    plt.close(fig)
    plt.show()