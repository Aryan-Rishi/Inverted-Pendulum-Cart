import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np
import sys
import os
from src.pend_system import CartPendulumSystem
from src.disturbance_model import PendulumDisturbanceModel

# Add system-controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')))

from lqr_controller import LQRController as Controller
# from pid_controller import PIDController as Controller
# from mpc_controller import MPCController as Controller
# from pole_placement_controller import PolePlacementController as Controller

sim_timestep = 0.002
render_timestep = 0.04
sim_time = 10

starting_angle = 0 # Degrees
realtime_disturbances = False
save_to_file = True

disturbance_torque = 1 # Nm - applied to pendulum
disturbance_force = 10 # N  - applied to cart
disturbance_config = [
  {"t":0.01, "torque": 0, "force": 100},
  {"t":5, "torque": -5, "force": 0},
]

# Global storage for control history
control_history = []
time_history = []
current_sim_time = 0.0

def step_sys_and_render(system : CartPendulumSystem, render : list[Line2D], disturbance_model : PendulumDisturbanceModel | None):
  global current_sim_time, control_history, time_history
  
  # Initialise controller (Singleton or member would be better, but quick injection here)
  if not hasattr(step_sys_and_render, "controller"):
      step_sys_and_render.controller = Controller() # type: ignore
      
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    control_signal = step_sys_and_render.controller.update(system.state, sim_timestep) # type: ignore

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
  system = CartPendulumSystem(pend_damp=0.01)
  system.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  disturbance_model = PendulumDisturbanceModel(disturbance_torque, disturbance_force, real_time=realtime_disturbances, disturbances=disturbance_config)

  frames = int(sim_time/render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, render, disturbance_model), interval = render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  if realtime_disturbances or not save_to_file:
    plt.show()
  else:
    print("Saving animation to simulation.gif (this may take a moment)...")
    try:
      # Not sure why the extra factor of 1.5 is needed, but the animation is too fast otherwise
      animation.save('simulation.gif', writer=anim.PillowWriter(fps=int(1.0/1.5/render_timestep))) 
      print("✅ Animation saved to simulation.gif")
    except Exception as e:
      print(f"❌ Failed to save animation: {e}")
  
  # Plot Control Signal
  plt.figure(figsize=(10, 5))
  plt.plot(time_history, control_history, label='Control Signal (u)')
  plt.title("Control Signal over Time")
  plt.xlabel("Time (s)")
  plt.ylabel("Force (N)")
  plt.grid(True)
  plt.legend()
  plt.savefig('control_signal.png')
  print("✅ Control signal plot saved to control_signal.png")