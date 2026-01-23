
import sys
import os
import argparse
from copy import copy
from typing import get_args
import time
import csv

from matplotlib.patches import FancyArrow
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np

# Adjust path to find src
sys.path.append(os.path.dirname(__file__))

from src.pend_system import CartPendulumSystem
from src.mock_sensor import MockSensor
from src.disturbance_model import PendulumDisturbanceModel

import config

# Add system_controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from system_controller.state_estimator import ExtendedKalmanObserver as Observer
from system_controller.state_estimator import BasicObserver as BasicObserver

save_to_file = True

# Global storage for control history
control_history = []
state_history = []
true_state_history = []
sensor_state_history = []
time_history = []
current_sim_time = 0.0

controller_update_times = []


impulse_step_persistence = 100
last_impulse = 0

def step_sys_and_render(system : CartPendulumSystem, controller, estimator : Observer | BasicObserver | None, render : list[Line2D | FancyArrow], 
                        disturbance_model : PendulumDisturbanceModel | None, target_postion : float):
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
    controller_update_times.append(time.time_ns() - start_time)
    if estimator is not None and isinstance(estimator, Observer):
      estimator.predict(np.array([control_signal,0])) # type: ignore

    # Disturbance impulse at pole
    if disturbance_model:
      applied_torque,applied_force = disturbance_model.get_disturbances(config.sim_timestep)
      system.step(config.sim_timestep, control_signal + applied_force, applied_torque)
      
      x_start = -100; x_diff = -100; y_start = -100
      no_update = False
      if applied_force != 0:
        x_start = system.state[0] - 0.2*np.sign(applied_force)
        x_diff = 0.1*np.sign(applied_force)
        y_start = -0.025
        last_impulse = impulse_step_persistence
      elif applied_torque != 0:
        x_start = system.state[0] - 0.2*np.sign(applied_torque)
        x_diff = 0.1*np.sign(applied_torque)
        y_start = system.L
        last_impulse = impulse_step_persistence

      if x_start == x_diff == y_start == -100:
        if last_impulse > 0:
          last_impulse -= 1
          no_update = True

      if not no_update and len(render) < 3:
        render.append(plt.arrow(x_start,y_start,x_diff,0,head_width=0.02))
      elif not no_update and isinstance(render[2],FancyArrow):
        render[2].set_data(x = x_start,y = y_start,dx = x_diff,dy = 0)
    else:
      system.step(config.sim_timestep, control_signal)
    
    # Store history
    control_history.append(control_signal)
    time_history.append(current_sim_time)
    current_sim_time += config.sim_timestep

  return system.render(render)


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
  
  # Only import the controller we actually need
  if args.controller == 'LQR':
    from system_controller.lqr_controller import LQRController as Controller
  elif args.controller == 'PID':
    from system_controller.pid_controller import PIDController as Controller
  elif args.controller == 'MPC':
    from system_controller.mpc_controller import MPCController as Controller
  elif args.controller == 'pole_placement':
    from system_controller.pole_placement_controller import PolePlacementController as Controller
  else:
    raise Exception("Invalid controller specified")


  mission = config.missions[args.mission]
  config.real_time = False # Force batch mode for logging script


  system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01, 
                              position_sensor = MockSensor(noise=True, magnitude=0.05),
                              angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2*np.pi/2000)) # 1000CPR sensor
  system.init([0,0,mission.starting_angle / 180 * np.pi,0])

  Q = np.array([[9.48764727e-06, 0.00000000e+00, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.67835076e-10, 0.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 6.76380213e-08, 0.00000000e+00],
                [0.00000000e+00, 0.00000000e+00, 0.00000000e+00, 5.95601388e-06]])
  R = np.array([[1.00000000e+00, 0.00000000e+00],
                [0.00000000e+00, 3.28986813e-06]])
  estimator = Observer(system, config.sim_timestep, Q, R)
  # estimator = BasicObserver([0, 5*np.pi/180])
  controller = Controller()

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,mission.target_position + 0.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(config.input_disturbance_torque, config.input_disturbance_force, 
                                               real_time=mission.disturbances is None, 
                                               disturbances=mission.disturbances)

  frames = int(config.sim_time/config.render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, controller, estimator, render, disturbance_model, mission.target_position), 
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
  
  # Log Data to CSV
  print("Logging metrics to CSV...")
  
  # Calculate derived metrics
  u = np.array(control_history)
  du = np.concatenate(([0], np.diff(u)))
  comp_time_s = np.array(controller_update_times) / 1e9
  
  # Extract states
  # true_state_history is list of arrays.
  true_states = np.array(true_state_history)
  # State: [x, x_dot, theta, theta_dot]
  # We map x -> theta (Metric model expects 'theta' as cart pos based on my analysis of swapping)
  # But better: I will modify metrics_model_analysis.m to use correct names. 
  # Here I will verify what writes what.
  # I'll write: t, x, theta, u, du, comp_time
  
  cart_pos = true_states[:, 0]
  pend_angle = true_states[:, 2] # radians
  # Convert radians to degrees for analysis if MATLAB expects degrees?
  # MATLAB script analysis:
  # line 39: threshold_deg = 0.5
  # line 40: is_settled = abs(alpha) < threshold_deg;
  # So Alpha should be DEGREES.
  # theta (Arm Angle) -> MATLAB plots it.
  
  pend_angle_deg = pend_angle * 180 / np.pi
  # cart_pos is meters.
  
  # Ensure lengths
  min_len = min(len(time_history), len(cart_pos), len(pend_angle_deg), len(u), len(du), len(comp_time_s))
  
  data = np.column_stack((
      np.array(time_history)[:min_len],
      cart_pos[:min_len],
      pend_angle_deg[:min_len],
      u[:min_len],
      du[:min_len],
      comp_time_s[:min_len]
  ))
  
  csv_filename = f"data_{args.mission}_{args.controller}.csv"
  # Save locally or in outputs? MATLAB looks in current dir.
  # I'll save in current dir.
  np.savetxt(csv_filename, data, delimiter=",", header="t,x,theta_deg,u,du,comp_time", comments="")
  print(f"✅ Metrics saved to {csv_filename}")

  # Plot Control Signal (original main.py logic)
  plt.figure(figsize=(10, 5))
  plt.plot(time_history, control_history, label='Control Signal (u)')
  plt.title(f"Control Signal over Time ({controller_name})")
  plt.xlabel("Time (s)"); plt.ylabel("Force (N)")
  plt.grid(True); plt.legend()
  plt.savefig(f'outputs/control_signal_{controller_name}.png')
  print(f"✅ Control signal plot saved to control_signal_{controller_name}.png")

  plt.figure(figsize=(10, 10))
  np_state_history = np.array(state_history)
  np_true_state_history = np.array(true_state_history)
  plt.subplot(2,1,1)
  plt.plot(time_history, np_state_history[:,0], label='x (est)')
  plt.plot(time_history, np_state_history[:,1], label='x_dot (est)')
  plt.plot(time_history, np_true_state_history[:,0], '--', label='x')
  plt.plot(time_history, np_true_state_history[:,1], '--', label='x_dot')
  plt.xlabel("Time (s)"); plt.ylabel("(m)"); plt.grid(True); plt.legend()
  plt.title(f"Positional state estimation over time ({controller_name}) (noised sensor)")

  plt.subplot(2,1,2)
  plt.plot(time_history, np_state_history[:,2], label='theta (est)')
  plt.plot(time_history, np_state_history[:,3], label='theta_dot (est)')
  plt.plot(time_history, np_true_state_history[:,2], '--', label='theta')
  plt.plot(time_history, np_true_state_history[:,3], '--', label='theta_dot')
  plt.xlabel("Time (s)"); plt.ylabel("(rads)"); plt.grid(True); plt.legend()

  plt.title(f"Angle state estimation over time ({controller_name}) (quantised sensor)")
  plt.grid(True); plt.legend()
  plt.tight_layout()
  plt.savefig(f'outputs/behaviour_{controller_name}.png')
  print(f"✅ Behaviour plot saved to behaviour_{controller_name}.png")

  print(f"{controller_name}: Average controller timestep: {np.mean(controller_update_times)}ns")

  # Don't call plt.show() again at end if already showed/saved.
