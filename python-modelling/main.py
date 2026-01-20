import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
import numpy as np
import sys
import os
from src.pend_system import CartPendulumSystem

# Add system-controller to path
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')))

# from lqr_controller import LQRController
# from pid_controller import PIDController 
from mpc_controller import MPCController
# from pole_placement_controller import PolePlacementController

sim_timestep = 0.002
render_timestep = 0.01
starting_angle = 10 # Degrees

def step_sys_and_render(sys : CartPendulumSystem, render : list[Line2D]):
  # This technically can skip steps if these don't divide perfectly, but that only affects the rendering desyncing slightly from "true" time,
  # not the actual simulation
  
  # Initialise controller (Singleton or member would be better, but quick injection here)
  if not hasattr(step_sys_and_render, "controller"):
      step_sys_and_render.controller = MPCController()
      
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    # control_signal = 0 # Replace with logic to calculate control signal
    control_signal = step_sys_and_render.controller.update(sys.state, sim_timestep)
    sys.step(sim_timestep, control_signal)

  return sys.render(render)

if __name__ == "__main__":
  sys = CartPendulumSystem(pend_damp=0.01)
  sys.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = sys.render() # Initialise render object
  frames = int(10/render_timestep)
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(sys, render), interval = render_timestep*1000, frames=frames, repeat=False, blit=True)
  
  print("Saving animation to simulation.gif (this may take a moment)...")
  try:
      animation.save('simulation.gif', writer='pillow', fps=30)
      print("✅ Animation saved to simulation.gif")
  except Exception as e:
      print(f"❌ Failed to save animation: {e}")
  
  # plt.show()