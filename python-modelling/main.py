import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np
import sys
import os
from src.pend_system import CartPendulumSystem

# Add system-controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')))

from lqr_controller import LQRController as Controller
# from pid_controller import PIDController as Controller
# from mpc_controller import MPCController as Controller
# from pole_placement_controller import PolePlacementController as Controller

sim_timestep = 0.002
render_timestep = 0.01
starting_angle = 10 # Degrees


# Global storage for control history
control_history = []
time_history = []
current_sim_time = 0.0

def step_sys_and_render(sys : CartPendulumSystem, render : list[Line2D]):
  global current_sim_time, control_history, time_history
  
  # Initialise controller (Singleton or member would be better, but quick injection here)
  if not hasattr(step_sys_and_render, "controller"):
      step_sys_and_render.controller = Controller() # type: ignore
      
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    control_signal = step_sys_and_render.controller.update(sys.state, sim_timestep) # type: ignore
    sys.step(sim_timestep, control_signal)
    
    # Store history
    control_history.append(control_signal)
    time_history.append(current_sim_time)
    current_sim_time += sim_timestep

  return sys.render(render)

if __name__ == "__main__":
  system = CartPendulumSystem(pend_damp=0.01)
  system.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = system.render() # Initialise render object
  frames = int(10/render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(system, render), interval = render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  print("Saving animation to simulation.gif (this may take a moment)...")
  try:
      animation.save('simulation.gif', writer='pillow', fps=30)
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