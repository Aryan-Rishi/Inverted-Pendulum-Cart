import sys
import os
import argparse
from copy import copy
from typing import get_args
import time

import matplotlib.pyplot as plt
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


def step_sys_and_render(system : CartPendulumSystem, controller, estimator : Observer | BasicObserver | None, render : list[Line2D], 
                        disturbance_model : PendulumDisturbanceModel | None, target_postion : float):
    # This function is kept for reference but wrapper below is used for metrics
    pass 


if __name__ == "__main__":
  # Parse CLI args
  parser = argparse.ArgumentParser()
  parser.add_argument("-m", "--mission", choices=list(config.missions.keys()), default=None, help="Mission ID")
  parser.add_argument("-c", "--controller", choices=get_args(config.CONTROLLER_TYPE), default=config.default_controller, help="Controller ID")
  args = parser.parse_args()
  
  if args.mission == None:
    default = list(config.missions.keys())[0]
    args.mission = default
    print(f"No mission specified - defaulting to {default}")

  # Import Controller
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

  # Initialize System with Noised Sensors
  system = CartPendulumSystem(
      ts = config.sim_timestep, 
      pend_damp=0.01, 
      position_sensor = MockSensor(noise=True, magnitude=0.05),
      angle_sensor = MockSensor(noise=False, magnitude=0.001, resolution = 2*np.pi/2000)
  )
  system.init([0,0,mission.starting_angle / 180 * np.pi,0])

  Q = np.diag([1e-5, 1e-9, 1e-7, 1e-5])
  R = np.diag([1.0, 1e-5])
  estimator = Observer(system, config.sim_timestep, Q, R)
  controller = Controller()

  # Visualization Setup
  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,2.5); ax.set_ylim(-0.1,1)

  render = system.render()
  disturbance_model = PendulumDisturbanceModel(config.input_disturbance_torque, config.input_disturbance_force, 
                                               real_time=config.real_time, disturbances=mission.disturbances)

  # Custom Step Wrapper to measure Compute Time
  compute_times = []
  
  def step_wrapper(frame):
      global current_sim_time, control_history, time_history
      n_steps = int(config.render_timestep / config.sim_timestep)
      
      for _ in range(n_steps):
          if estimator is None:
              state = copy(system.state)
          else:
              estimator.update(np.array(system.get_sensor_state()).T)
              state = estimator.state
              
          state[0] -= mission.target_position
          
          # History
          state_history.append(state)
          true_state_history.append(system.state)
          sensor_state_history.append([*system.get_sensor_state()])

          # --- MEASURE CONTROLLER UPDATE ---
          t0 = time.perf_counter()
          control_signal = controller.update(state, config.sim_timestep)
          t1 = time.perf_counter()
          compute_times.append((t1 - t0) * 1000.0) # ms
          # ---------------------------------

          if estimator:
              estimator.predict(np.array([control_signal,0]))

          # Disturbance
          if disturbance_model:
              T, F = disturbance_model.get_disturbances(config.sim_timestep)
              system.step(config.sim_timestep, control_signal + F, T)
          else:
              system.step(config.sim_timestep, control_signal)
              
          control_history.append(control_signal)
          time_history.append(current_sim_time)
          current_sim_time += config.sim_timestep

      return system.render(render)

  frames = int(config.sim_time/config.render_timestep)
  animation = anim.FuncAnimation(fig, step_wrapper, interval=config.render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  controller_name = Controller.__name__
  print(f"Running simulation with: {controller_name}")
  
  if config.real_time:
    plt.show()
  else:
    print(f"Saving animation to outputs/simulation_{controller_name}.gif...")
    try:
      animation.save(f'outputs/simulation_{controller_name}.gif', writer=anim.PillowWriter(fps=int(1.0/1.5/config.render_timestep))) 
      print(f"✅ Saved GIF.")
    except Exception as e:
      print(f"❌ Failed to save GIF: {e}")
  
  # --- METRICS ---
  avg_time = np.mean(compute_times)
  max_time = np.max(compute_times)
  
  # Peak Deviation
  np_state_history = np.array(state_history)
  angles = np_state_history[:, 2]
  peak_error = np.max(np.abs(angles))
  
  print(f"📊 Metrics - {controller_name}")
  print(f"   Avg Optimization Time: {avg_time:.3f} ms")
  print(f"   Max Optimization Time: {max_time:.3f} ms")
  print(f"   Peak Angle Deviation:  {np.degrees(peak_error):.2f} deg")

  # --- PLOT 1: State Estimation (Robustness) ---
  plt.figure(figsize=(10, 8))
  
  np_true_state_history = np.array(true_state_history)
  
  # Position Susbplot
  plt.subplot(2,1,1)
  plt.plot(time_history, np_state_history[:,0], label='x (est)')
  plt.plot(time_history, np_state_history[:,1], label='x_dot (est)')
  plt.plot(time_history, np_true_state_history[:,0], '--', label='x')
  plt.plot(time_history, np_true_state_history[:,1], '--', label='x_dot')
  plt.ylabel("Position (m) / Speed (m/s)")
  plt.title(f"Positional State Estimation ({controller_name})")
  plt.grid(True); plt.legend()

  # Angle Subplot
  plt.subplot(2,1,2)
  plt.plot(time_history, np_state_history[:,2], label='theta (est)')
  plt.plot(time_history, np_state_history[:,3], label='theta_dot (est)')
  plt.plot(time_history, np_true_state_history[:,2], '--', label='theta')
  plt.plot(time_history, np_true_state_history[:,3], '--', label='theta_dot')
  plt.ylabel("Angle (rad) / Rate (rad/s)")
  plt.title(f"Angle State Estimation ({controller_name})")
  plt.xlabel("Time (s)")
  plt.grid(True); plt.legend()
  
  plt.tight_layout()
  plt.savefig(f'outputs/behaviour_{controller_name}.png')
  print(f"✅ Saved Estimator Plot: behaviour_{controller_name}.png")

  # --- PLOT 2: Performance Metrics (Control + Time) ---
  plt.figure(figsize=(10, 8))
  
  plt.subplot(2,1,1)
  plt.plot(time_history, control_history)
  plt.title(f"Control Effort - {controller_name}\nPeak Dev: {np.degrees(peak_error):.2f}°")
  plt.ylabel("Force (N)"); plt.grid(True)
  
  plt.subplot(2,1,2)
  plt.plot(compute_times)
  plt.title(f"Computational Cost\nAvg: {avg_time:.3f}ms | Max: {max_time:.3f}ms")
  plt.ylabel("Time (ms)"); plt.xlabel("Step"); plt.grid(True)
  
  plt.tight_layout()
  plt.savefig(f'outputs/performance_{controller_name}.png')
  print(f"✅ Saved Performance Plot: performance_{controller_name}.png")
  
  if not config.real_time:
      plt.close('all') # AUTO-CLOSE WINDOWS