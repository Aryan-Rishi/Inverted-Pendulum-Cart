import sys
import os

import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np

from src.pend_system import CartPendulumSystem
from src.mock_sensor import MockSensor
from src.disturbance_model import PendulumDisturbanceModel

# Add system-controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')))

# from lqr_controller import LQRController as Controller
# from pid_controller import PIDController as Controller
from mpc_controller import MPCController as Controller
# from pole_placement_controller import PolePlacementController as Controller

# from state_estimator import BasicObserver as Observer
from state_estimator import ExtendedKalmanObserver as Observer

sim_timestep = 0.002
render_timestep = 0.04
sim_time = 10

starting_angle = 5 # Degrees
realtime_disturbances = False
save_to_file = True

disturbance_torque = 1 # Nm - applied to pendulum
disturbance_force = 10 # N  - applied to cart
disturbance_config = [
  # {"t":0.01, "torque": 0, "force": 100},
  # {"t":5, "torque": -1, "force": 0},
]

# Global storage for control history
control_history = []
state_history = []
true_state_history = []
time_history = []
current_sim_time = 0.0


def step_sys_and_render(system : CartPendulumSystem, estimator : Observer | None, render : list[Line2D], disturbance_model : PendulumDisturbanceModel | None):
  global current_sim_time, control_history, time_history
  
  # Initialise controller (Singleton or member would be better, but quick injection here)
  if not hasattr(step_sys_and_render, "controller"):
      step_sys_and_render.controller = Controller() # type: ignore
      
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    if estimator is None:
      state = system.state
    else:
      estimator.update(np.array(system.get_sensor_state()).T)
      state = estimator.state
      
    # Store state history
    state_history.append(state)
    true_state_history.append(system.state)

    control_signal = step_sys_and_render.controller.update(state, sim_timestep) # type: ignore
    if estimator is not None:
      estimator.predict(np.array([control_signal,0])) # type: ignore

    # Disturbance impulse at pole
    if disturbance_model:
      applied_torque,applied_force = disturbance_model.get_disturbances(sim_timestep)
      system.step(sim_timestep, control_signal + applied_force, applied_torque)
    else:
      system.step(sim_timestep, control_signal)
    
    # Store history
    control_history.append(control_signal)
    time_history.append(current_sim_time)
    current_sim_time += sim_timestep

  return system.render(render)


if __name__ == "__main__":
  system = CartPendulumSystem(ts = sim_timestep, pend_damp=0.01, angle_sensor = MockSensor(noise = False, resolution = 2*np.pi/1000)) # 1000CPR sensor
  system.init([0,0,starting_angle / 180 * np.pi,0])

  Q = np.array([
    [1, 0, 0, 0],
    [0, 0.4, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 5, 2]
  ])
  R = np.array([
    [2, 0],
    [0, 0.1]
  ])
  estimator = Observer(system, sim_timestep, Q, R)

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(disturbance_torque, disturbance_force, real_time=realtime_disturbances, disturbances=disturbance_config,)

  frames = int(sim_time/render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, estimator, render, disturbance_model), 
                                 interval = render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  # Determine controller name for file saving
  controller_name = Controller.__name__
  print(f"Running simulation with: {controller_name}")
  
  if realtime_disturbances or not save_to_file:
    plt.show()
  else:
    print(f"Saving animation to simulation_{controller_name}.gif (this may take a moment)...")
    try:
      # Not sure why the extra factor of 1.5 is needed, but the animation is too fast otherwise
      animation.save(f'outputs/simulation_{controller_name}.gif', writer=anim.PillowWriter(fps=int(1.0/1.5/render_timestep))) 
      print(f"✅ Animation saved to simulation_{controller_name}.gif")
    except Exception as e:
      print(f"❌ Failed to save animation: {e}")
  
  # Plot Control Signal
  plt.figure(figsize=(10, 5))
  plt.plot(time_history, control_history, label='Control Signal (u)')
  plt.title(f"Control Signal over Time ({controller_name})")
  plt.xlabel("Time (s)")
  plt.ylabel("Force (N)")
  plt.grid(True)
  plt.legend()
  plt.savefig(f'outputs/control_signal_{controller_name}.png')
  print(f"✅ Control signal plot saved to control_signal_{controller_name}.png")

  np_state_history = np.array(state_history)
  plt.figure(figsize=(10, 5))
  n = 1000
  plt.plot(time_history, np_state_history[:,0], label='x')
  plt.plot(time_history, np_state_history[:,1], label='x_dot')
  plt.plot(time_history, np_state_history[:,2], label='theta')
  plt.plot(time_history, np_state_history[:,3], label='theta_dot')
  
  np_state_history = np.array(true_state_history)
  plt.plot(time_history, np_state_history[:,0], '--')
  plt.plot(time_history, np_state_history[:,1], '--')
  plt.plot(time_history, np_state_history[:,2], '--')
  plt.plot(time_history, np_state_history[:,3], '--')
  plt.title(f"State estimation over time ({controller_name})")
  plt.xlabel("Time (s)")
  plt.grid(True)
  plt.legend()
  plt.savefig(f'outputs/state_estimator_{controller_name}.png')
  print(f"✅ State estimation plot saved to state_estimator_{controller_name}.png")