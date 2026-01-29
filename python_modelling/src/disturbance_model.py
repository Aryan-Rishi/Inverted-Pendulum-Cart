from matplotlib.axes import Axes
from matplotlib.backend_bases import MouseButton
from matplotlib.figure import Figure
import matplotlib.pyplot as plt


class PendulumDisturbanceModel:
  def __init__(self, disturbance_torque : float, disturbance_force : float, fig : Figure | None = None, ax : Axes | None = None, real_time : bool = True, disturbances : list[dict] | None = None):    
    self.real_time = real_time
    self.impulse_data = None
    
    self.disturbance_torque = disturbance_torque
    self.disturbance_force = disturbance_force
    
    if self.real_time:
      self.fig = fig if fig else plt.gcf()
      self.ax = ax if ax else plt.gca()
      self.cid = self.fig.canvas.mpl_connect('button_press_event', self.__onclick)
    elif disturbances == None:
      raise ValueError("Missing disturbances list for non-real-time disturbance model")
    else:
      self.disturbances = disturbances
      self.t = 0
    
  def __del__(self):  
    if self.real_time:
      self.fig.canvas.mpl_disconnect(self.cid)
    
  def __onclick(self, event):
    if event.inaxes == self.ax:
      self.impulse_data = {"side":-1 if event.xdata > 0 else 1, "torque":event.ydata > 0.1, "large_disturbance":event.button == MouseButton.RIGHT}
    
  def get_disturbances(self, timestep : float = 0) -> tuple[float,float]: # torque, force
    if self.real_time and self.impulse_data:
      applied_torque = self.disturbance_torque * self.impulse_data["side"] if self.impulse_data["torque"] else 0
      if self.impulse_data["large_disturbance"]: applied_torque *= 4
      
      applied_force = (self.disturbance_force * self.impulse_data["side"]) if not self.impulse_data["torque"] else 0
      
      self.impulse_data = None
      return applied_torque,applied_force
    elif not self.real_time:      
      self.t += timestep
      if len(self.disturbances) > 0 and self.t > self.disturbances[0]["t"]:
        applied_torque = self.disturbances[0]["torque"]
        applied_force = self.disturbances[0]["force"]
        
        del self.disturbances[0]
        return applied_torque,applied_force
      else: return 0,0
    
    return 0,0