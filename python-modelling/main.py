import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
from matplotlib.backend_bases import MouseButton
import numpy as np

from src.pend_system import CartPendulumSystem

sim_timestep = 0.002
render_timestep = 0.01

starting_angle = 0 # Degrees

disturbance_torque = 1 # Nm - applied to pendulum
disturbance_force = 10 # N  - applied to cart

impulse_data = None
def onclick(event):
  # print(event.xdata, event.ydata)
  global impulse_data
  # impulse_data = [-1 if event.xdata < 0 else 1, event.ydata > 0.1, event.button == MouseButton.RIGHT]
  impulse_data = {"side":-1 if event.xdata > 0 else 1, "torque":event.ydata > 0.1, "large_disturbance":event.button == MouseButton.RIGHT}

def step_sys_and_render(sys : CartPendulumSystem, render : list[Line2D]):
  # This technically can skip steps if these don't divide perfectly, but that only affects the rendering desyncing slightly from "true" time,
  # not the actual simulation
  n_controller_steps = int(render_timestep / sim_timestep)
  for _ in range(n_controller_steps):
    control_signal = 0 # Replace with logic to calculate control signal
    
    # Disturbance impulse at pole
    global impulse_data
    if impulse_data:
      applied_torque = disturbance_torque * impulse_data["side"] if impulse_data["torque"] else 0
      if impulse_data["large_disturbance"]: applied_torque *= 4
      
      sys.step(sim_timestep, control_signal + (disturbance_force * impulse_data["side"]) if not impulse_data["torque"] else 0, applied_torque)
      impulse_data = None
    
    else: sys.step(sim_timestep, control_signal)

  return sys.render(render)


if __name__ == "__main__":
  sys = CartPendulumSystem(pend_damp=0.01)
  sys.init([0,0,starting_angle / 180 * np.pi,0])

  fig, ax = plt.subplots(1,1)
  ax.set_aspect("equal")
  ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)

  render = sys.render() # Initialise render object
  animation = anim.FuncAnimation(fig, lambda x : step_sys_and_render(sys, render), interval = render_timestep*1000, frames=int(10/render_timestep), repeat=False, blit=True)
  cid = fig.canvas.mpl_connect('button_press_event', onclick)
  plt.show()
  
  # Finally
  fig.canvas.mpl_disconnect(cid)