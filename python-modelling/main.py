import sys
import os
import argparse
from typing import get_args

import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np

from src.pend_system import CartPendulumSystem
from src.mock_sensor import MockSensor
from src.disturbance_model import PendulumDisturbanceModel

import config

# Add system-controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')))

# from state_estimator import BasicObserver as Observer
from state_estimator import ExtendedKalmanObserver as Observer

realtime_disturbances = False
save_to_file = True

# Global storage for control history
control_history = []
state_history = []
true_state_history = []
sensor_state_history = []
time_history = []
current_sim_time = 0.0


def step_sys_and_render(system : CartPendulumSystem, estimator : Observer | None, render : list[Line2D], disturbance_model : PendulumDisturbanceModel | None):
  global current_sim_time, control_history, time_history
  
  # Initialise controller (Singleton or member would be better, but quick injection here)
  if not hasattr(step_sys_and_render, "controller"):
      step_sys_and_render.controller = Controller() # type: ignore
      
  n_controller_steps = int(config.render_timestep / config.sim_timestep)
  for _ in range(n_controller_steps):
    if estimator is None:
      state = system.state
    else:
      estimator.update(np.array(system.get_sensor_state()).T)
      state = estimator.state
      
    # Store state history
    state_history.append(state)
    true_state_history.append(system.state)
    sensor_state_history.append([*system.get_sensor_state()])

    control_signal = step_sys_and_render.controller.update(state, config.sim_timestep) # type: ignore
    if estimator is not None:
      estimator.predict(np.array([control_signal,0])) # type: ignore

    # Disturbance impulse at pole
    if disturbance_model:
      applied_torque,applied_force = disturbance_model.get_disturbances(config.sim_timestep)
      system.step(config.sim_timestep, control_signal + applied_force, applied_torque)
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
    from lqr_controller import LQRController as Controller
  elif args.controller == 'PID':
    from pid_controller import PIDController as Controller
  elif args.controller == 'MPC':
    from mpc_controller import MPCController as Controller
  elif args.controller == 'pole_placement':
    from pole_placement_controller import PolePlacementController as Controller
  else:
    raise Exception("Invalid controller specified")

  mission = config.missions[args.mission]

  system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01, angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2*np.pi/1000)) # 1000CPR sensor
  system.init([0,0,mission.starting_angle / 180 * np.pi,0])

  # Q = np.array([
  #   [1, 0,   0,   0],
  #   [0, 0.4, 0,   0],
  #   [0, 0,   1e-6, 0],
  #   [0, 0,   0,   0.2]
  # ])
  # R = np.array([
  #   [0.1, 0],
  #   [0,   5e3]
  # ])
  Q = np.array([[ 1.00378166e+00,  1.04020123e-05,  1.44021270e-05, -9.57927693e-06],
                [ 1.85466546e-05,  4.01487710e-01, -6.19167671e-06, -2.28716107e-06],
                [-1.58700825e-05,  1.42158447e-04,  1.00374155e-06, -4.96452860e-06],
                [ 1.69067844e-05,  1.91210907e-05,  1.81072061e-05, 1.97816288e-01]])
  R = np.array([[ 1.00227585e-01, -1.73766802e-05],
                [ 1.85261875e-05,  5.01814795e+03]])
  estimator = Observer(system, config.sim_timestep, Q, R)

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(config.input_disturbance_torque, config.input_disturbance_force, 
                                               real_time=mission.disturbances == 'input', 
                                               disturbances=mission.disturbances if isinstance(mission.disturbances,list) else None)

  frames = int(config.sim_time/config.render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, estimator, render, disturbance_model), 
                                 interval = config.render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  # Determine controller name for file saving
  controller_name = Controller.__name__
  print(f"Running simulation with: {controller_name}")
  
  if realtime_disturbances or not save_to_file:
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
  plt.figure(figsize=(10, 10))
  plt.subplot(2,1,1)
  plt.plot(time_history, control_history, label='Control Signal (u)')
  plt.title(f"Control Signal over Time ({controller_name})")
  plt.xlabel("Time (s)"); plt.ylabel("Force (N)")
  plt.grid(True); plt.legend()

  np_state_history = np.array(state_history)
  plt.subplot(2,1,2)
  # plt.plot(time_history, np_state_history[:,0], label='x')
  # plt.plot(time_history, np_state_history[:,1], label='x_dot')
  plt.plot(time_history, np_state_history[:,2], label='theta (est)')
  plt.plot(time_history, np_state_history[:,3], label='theta_dot (est)')
  
  np_state_history = np.array(true_state_history)
  # plt.plot(time_history, np_state_history[:,0], '--')
  # plt.plot(time_history, np_state_history[:,1], '--')
  plt.plot(time_history, np_state_history[:,2], '--', label='theta')
  plt.plot(time_history, np_state_history[:,3], '--', label='theta_dot')

  np_state_history = np.array(sensor_state_history)
  plt.plot(time_history, np_state_history[:,1], ':', label='sensor')

  plt.title(f"State estimation over time ({controller_name})")
  plt.xlabel("Time (s)")
  plt.grid(True); plt.legend()

  plt.savefig(f'outputs/behaviour_{controller_name}.png')
  print(f"✅ Behaviour plot saved to behaviour_{controller_name}.png")

  plt.show()