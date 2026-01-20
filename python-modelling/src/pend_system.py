import numpy as np
from scipy.integrate import odeint

from matplotlib.lines import Line2D
import matplotlib.pyplot as plt

from src.mock_sensor import MockSensor

class CartPendulumSystem:
  g = 9.81

  def __init__(self, 
               cart_mass : float = 1, 
               pend_mass : float = 0.05, 
               pend_len : float = 0.7, 
               pend_damp : float = 0.005, 
               angle_sensor : MockSensor | None = None,
               position_sensor : MockSensor | None = None):
    self.angle_sensor = angle_sensor if angle_sensor else MockSensor(False)
    self.position_sensor = position_sensor if position_sensor else MockSensor(False)

    self.M = cart_mass
    self.m = pend_mass
    self.L = pend_len
    self.c = pend_damp

  """
  State: 
  |     x     |
  |   x_dot   |
  |   theta   |
  | theta_dot |
  """
  def dxdt(self, t, x : np.ndarray, F : float = 0, T : float = 0):
    sth = np.sin(x[2])
    cth = np.cos(x[2])
    det = (self.M+self.m)*(self.m*self.L**2) - (self.m*self.L*cth)**2

    return np.array([
      x[1],
      (1/det) * (self.m*self.L**2*F + self.m**2*self.L**3*sth*x[3]**2 - self.m**2*self.L**2*self.g*cth*sth + self.m*self.L*self.c*cth*x[3] - self.m*self.L*cth*T),
      x[3],
      (1/det) * (-self.m*self.L*cth*F - self.m**2*self.L**2*cth*sth*x[3]**2 + (self.M+self.m)*self.m*self.g*self.L*sth - (self.M+self.m)*self.c*x[3] + (self.M+self.m)*T)
    ])
  
  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 4 else np.zeros((4,))
    self._t = 0

  def step(self, dt : float, F : float = 0, T : float = 0):
    self.state = odeint(self.dxdt,self.state, [self._t, self._t+dt], tfirst=True, args=(F,T,))[-1]
    self._t += dt

  def render(self, line_collection : list[Line2D] | None = None):
    x = self.state[0]
    thet = self.state[2]

    if line_collection:
      line_collection[0].set_data([x-0.05,x+0.05,x+0.05,x-0.05,x-0.05],[0,0,-0.05,-0.05,0])
      line_collection[1].set_data([x,x+np.sin(thet)*self.L],[0,np.cos(thet)*self.L])

      return line_collection

    else:
      line_collection = []

      line_collection.extend(plt.plot([x-0.05,x+0.05,x+0.05,x-0.05,x-0.05],[0,0,-0.05,-0.05,0],'k'))
      line_collection.extend(plt.plot([x,x+np.sin(thet)*self.L],[0,np.cos(thet)*self.L],'r'))
      return line_collection
  
  def get_sensor_state(self):
    return self.position_sensor.get_reading(self.state[0]), self.angle_sensor.get_reading(self.state[2])