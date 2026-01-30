import numpy as np
from scipy.integrate import odeint
import casadi as ca

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrow, Circle

import os,sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from python_modelling.src.mock_sensor import MockSensor

class CartPendulumSystem:
  g = 9.81

  def __init__(self, 
               cart_mass : float = 1, 
               pend_mass : float = 0.05, 
               pend_len : float = 0.7, 
               pend_damp : float = 0.005,
               pend_inertia : float = 0, # Ignored in simulation since we don't have physical characteristics yet
               angle_sensor : MockSensor | None = None,
               position_sensor : MockSensor | None = None,
               ts : float = -1):
    self.angle_sensor = angle_sensor if angle_sensor else MockSensor(False)
    self.position_sensor = position_sensor if position_sensor else MockSensor(False)

    self.M = cart_mass
    self.m = pend_mass
    self.L = pend_len
    self.c = pend_damp
    self.I = pend_inertia

    if ts > 0:
      self.J = self.calculate_jacobian(ts)
      self.H = np.array([[1,0,0,0],[0,0,1,0]])
    else:
      self.J = None
      self.H = None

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
    det = (self.M+self.m)*(self.m*self.L**2 + self.I) - (self.m*self.L*cth)**2

    return np.array([
      x[1],
      (1/det) * ((self.m*self.L**2 + self.I)*F - self.m*self.L*cth*T + self.m*self.L*self.I*sth*x[3]**2 + self.m**2*self.L**3*sth*x[3]**2 - self.m**2*self.L**2*self.g*cth*sth + self.m*self.L*self.c*cth*x[3]),
      x[3],
      (1/det) * (-self.m*self.L*cth*F + (self.M+self.m)*T - self.m**2*self.L**2*cth*sth*x[3]**2 + (self.M+self.m)*self.m*self.g*self.L*sth - (self.M+self.m)*self.c*x[3])
    ])
  
  
  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 4 else np.zeros((4,))
    self._t = 0

  def step(self, dt : float, F : float = 0, T : float = 0):
    self.state = odeint(self.dxdt,self.state, [self._t, self._t+dt], tfirst=True, args=(F,T,))[-1]
    self._t += dt

  def render(self, line_collection : list[Line2D | FancyArrow | Circle] | None = None):
    x = self.state[0]
    thet = self.state[2]

    if line_collection:
      if isinstance(line_collection[0], Line2D):
        line_collection[0].set_data([x-0.1,x+0.1,x+0.1,x-0.1,x-0.1],[-0.025,-0.025,-0.035,-0.035,-0.025])
      if isinstance(line_collection[1], Line2D):
        line_collection[1].set_data([x,x+np.sin(thet)*self.L],[0,np.cos(thet)*self.L])
      if isinstance(line_collection[2], Line2D):
        line_collection[2].set_data([x-0.025, x-0.015, x+0.015, x+0.025],[-0.025, 0.02, 0.02, -0.025])
      
        
      if isinstance(line_collection[3], Circle):
        line_collection[3].set_center((x+np.sin(thet)*self.L,np.cos(thet)*self.L))
      if isinstance(line_collection[4], Circle):
        line_collection[4].set_center((x, 0))
      if isinstance(line_collection[5], Circle):
        line_collection[5].set_center((x-0.085, -0.055))
      if isinstance(line_collection[6], Circle):
        line_collection[6].set_center((x+0.085, -0.055))

      return line_collection

    else:
      line_collection = []

      line_collection.extend(plt.plot([x-0.1,x+0.1,x+0.1,x-0.1,x-0.1],[-0.025,-0.025,-0.035,-0.035,-0.025],'k'))
      line_collection.extend(plt.plot([x,x+np.sin(thet)*self.L],[0,np.cos(thet)*self.L],'k'))
      line_collection.extend(plt.plot([x-0.025, x-0.015, x+0.015, x+0.025],[-0.025, 0.02, 0.02, -0.025],'k'))
      pend_mass = Circle((x+np.sin(thet)*self.L,np.cos(thet)*self.L), radius=0.015, edgecolor='k', facecolor = 'w', zorder=2)
      line_collection.append(pend_mass); plt.gca().add_patch(pend_mass)
      pend_pivot = Circle((x, 0), radius=0.0075, color='k')
      line_collection.append(pend_pivot); plt.gca().add_patch(pend_pivot)
      
      wheel1 = Circle((x-0.085, -0.055), radius=0.035, edgecolor='k', facecolor = 'w', linewidth = 1.5, zorder=2)
      line_collection.append(wheel1); plt.gca().add_patch(wheel1)
      wheel2 = Circle((x+0.085, -0.055), radius=0.035, edgecolor='k', facecolor = 'w', linewidth = 1.5, zorder=2)
      line_collection.append(wheel2); plt.gca().add_patch(wheel2)
      
      return line_collection
  
  def get_sensor_state(self):
    return self.position_sensor.get_reading(self.state[0]), self.angle_sensor.get_reading(self.state[2])
  
  def get_linearized_matrices(self, single_input=True):
      """
      Returns linearized A and B matrices for cart-pendulum system
      around upright equilibrium (theta=0)

      Args:
          single_input: If True, returns B with only force input (4x1).
                       If False, returns B with both force and torque inputs (4x2).
      """
      A = np.array([
          [0,    1,                    0,                  0],
          [0,    0,                -self.m*self.g/self.M,           self.c/(self.M*self.L)],
          [0,    0,                    0,                  1],
          [0,    0,  (self.M+self.m)*self.g/(self.M*self.L), -(self.M+self.m)*self.c/(self.m*self.M*self.L**2)]
      ])

      B_full = np.array([
          [0,          0],
          [1/self.M,    -1/(self.M*self.L)],
          [0,          0],
          [-1/(self.M*self.L), (self.M+self.m)/(self.m*self.M*self.L**2)]
      ])

      if single_input:
          # Return only force input column (for control)
          B = B_full[:, 0:1]
      else:
          # Return both force and torque inputs
          B = B_full

      return A, B

  ### Jacobian calculations for EKF

  # u = [F, T]^T
  def dynamics(self, x : np.ndarray, u : np.ndarray, Ts : float):
    x_dot = self.dxdt(0, x, F = u[0], T = u[1])
    # print("X:\n",x)
    # print("X_dot:\n",x_dot.squeeze())
    return x + x_dot.squeeze()*Ts
  
  def calculate_jacobian(self, Ts : float):
    print("Calculating system jacobian")
    X = ca.SX.sym('X',4) # type: ignore
    U = ca.SX.sym('U',2) # type: ignore

    Xnext = self.dynamics(X,U,Ts)
    J_sym = ca.jacobian(Xnext, X)

    fnc = ca.Function('J', [X,U], [J_sym])
    # fnc.generate('jacobian.c')

    return fnc