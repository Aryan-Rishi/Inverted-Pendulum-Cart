import numpy as np
from scipy.integrate import odeint
import casadi as ca

import sympy as sp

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
               cart_damping : float = 0,
               pend_mass : float = 0.05, 
               pend_len : float = 0.7, 
               pend_damp : float = 0.005,
               pend_inertia : float = 0, # Ignored in simulation since we don't have physical characteristics yet
               motor_k_emf : float | list[float] = 0.4,
               motor_k_torque : float | list[float] = 0.4,
               motor_inductance : float | list[float] = 100e-4,
               motor_resistance : float | list[float] = 4,
               motor_gearbox : float = 1,
               wheel_radius : float = 0.07,
               angle_sensor : MockSensor | None = None,
               position_sensor : MockSensor | None = None,
               ts : float = -1):
    self.angle_sensor = angle_sensor if angle_sensor else MockSensor(False)
    self.position_sensor = position_sensor if position_sensor else MockSensor(False)

    self.M = cart_mass
    self.b = cart_damping
    self.m = pend_mass
    self.L = pend_len
    self.c = pend_damp
    self.I = pend_inertia

    self.m_Ke = np.array(motor_k_emf) if isinstance(motor_k_emf, list) else np.array([motor_k_emf])
    self.m_Kt = np.array(motor_k_torque) if isinstance(motor_k_torque, list) else np.array([motor_k_torque])
    self.m_L = np.array(motor_inductance) if isinstance(motor_inductance, list) else np.array([motor_inductance])
    self.m_R = np.array(motor_resistance) if isinstance(motor_resistance, list) else np.array([motor_resistance])
    self.m_G = motor_gearbox
    self.r = wheel_radius

    self.motor_count = len(motor_k_torque) if isinstance(motor_k_torque, list) else 1

    if ts > 0:
      self.J = self.calculate_jacobian(ts)
      self.H = np.array([[1,0,0,0,0],[0,0,1,0,0]])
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
  def dxdt(self, t, x : np.ndarray, V : float = 0, T : float = 0):
    sth = np.sin(x[2])
    cth = np.cos(x[2])
    det = (self.M+self.m)*(self.m*self.L**2 + self.I) - (self.m*self.L*cth)**2

    motor_forces = (self.m_G/self.r * x[4:] * self.m_Kt) - self.b*x[1]
    F_motors = np.sum(motor_forces) if not isinstance(x[4],ca.SX) else ca.sum(motor_forces)
    main_state = np.array([
      x[1],
      (1/det) * ((self.m*self.L**2 + self.I)*F_motors - self.m*self.L*cth*T + self.m*self.L*self.I*sth*x[3]**2 + self.m**2*self.L**3*sth*x[3]**2 - self.m**2*self.L**2*self.g*cth*sth + self.m*self.L*self.c*cth*x[3]),
      x[3],
      (1/det) * (-self.m*self.L*cth*F_motors + (self.M+self.m)*T - self.m**2*self.L**2*cth*sth*x[3]**2 + (self.M+self.m)*self.m*self.g*self.L*sth - (self.M+self.m)*self.c*x[3])
    ])
    current_states = -self.m_R / self.m_L * x[4:] - (self.m_Ke*self.m_G) / (self.m_L * self.r) * x[1] + np.ones(np.size(self.m_L))/self.m_L * V
    if not isinstance(current_states, np.ndarray):
      current_states = np.array([current_states])

    return np.hstack([main_state, current_states])
  
  
  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 4 + self.motor_count else np.zeros((4 + self.motor_count,))
    self._t = 0

  def step(self, dt : float, V : float = 0, T : float = 0):
    self.state = odeint(self.dxdt,self.state, [self._t, self._t+dt],
                        # Dfun=None if self.J is None else lambda t,y : self.J(y, np.array([F,T])), 
                        tfirst=True, args=(V,T,))[-1]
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
  
  def get_linearised_matrices_single_input(self):
      """
      Returns linearized A and B matrices for cart-pendulum system
      around upright equilibrium (theta=0)

      Args:
          single_input: If True, returns B with only force input (4x1).
                       If False, returns B with both force and torque inputs (4x2).
      """
      # denom = self.I*self.M + self.I*self.m + self.L**2*self.M*self.m
      # A = np.array([
      #     [0, 1, 0, 0, 0],
      #     [0, (self.b*(-self.I-self.L**2*self.m)) / denom, (-self.L**2*self.g*self.m**2) / denom, (self.L*self.c*self.m) / denom, (self.m_G*self.m_Kt[0]*(self.I + self.L**2*self.m)) / (self.r*denom)],
      #     [0, 0, 0, 1, 0],
      #     [0, (self.L*self.b*self.m) / denom, (self.L*self.g*self.m*(self.M*self.m)) / denom, (self.c*(-self.M-self.m)) / denom, (self.L*self.m*self.m_G*self.m_Kt[0]) / (self.r*denom)],
      #     [0, (self.m_G*self.m_Ke[0]) / (self.m_L[0]*self.r), 0, 0, -self.m_R[0] / self.m_L[0]]
      # ])

      A = np.array([[0, 1, 0, 0, 0], 
                    [0, -self.b*(self.I + self.L**2*self.m)/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), -self.L**2*self.g*self.m**2/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), self.L*self.c*self.m/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), self.m_G*self.m_Kt[0]*(self.I + self.L**2*self.m)/(self.r*(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)))], 
                    [0, 0, 0, 1, 0], 
                    [0, self.L*self.b*self.m/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), self.L*self.g*self.m*(self.M + self.m)/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), -self.c*(self.M + self.m)/(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)), -self.L*self.m*self.m_G*self.m_Kt[0]/(self.r*(-self.L**2*self.m**2 + (self.I + self.L**2*self.m)*(self.M + self.m)))], 
                    [0, -self.m_G*self.m_Ke[0]/(self.m_L[0]*self.r), 0, 0, -self.m_R[0]/self.m_L[0]]])
      

      B = np.array([
          [0],
          [0],
          [0],
          [0],
          [1/self.m_L[0]]
      ])

      return A, B

  ### Jacobian calculations for EKF

  # u = [F, T]^T
  def dynamics(self, x : np.ndarray, u : np.ndarray, Ts : float):
    x_dot = self.dxdt(0, x, V = u[0], T = u[1])
    # print("X:\n",x)
    # print("X_dot:\n",x_dot.squeeze())
    return x + x_dot.squeeze()*Ts
  
  def calculate_jacobian(self, Ts : float):
    print("Calculating system jacobian")
    X = ca.SX.sym('X',4 + self.motor_count) # type: ignore
    U = ca.SX.sym('U',2) # type: ignore

    Xnext = self.dynamics(X,U,Ts)
    J_sym = ca.jacobian(Xnext, X)

    fnc = ca.Function('J', [X,U], [J_sym])
    # fnc.generate('jacobian.c')

    return fnc
  

def linearise():
  # Define symbols
  x1,x2,x3,x4,x5, u = sp.symbols('x1 x2 x3 x4 x5 u')  # states and input
  M,b,m,L,c,I,m_Ke,m_Kt,m_L,m_R,m_G,r,g = sp.symbols('self.M self.b self.m self.L self.c self.I self.m_Ke self.m_Kt self.m_L self.m_R self.m_G self.r self.g', positive=True, real=True)  # parameters

  sth = sp.sin(x3)
  cth = sp.cos(x3)
  det = (M+m)*(m*L**2 + I) - (m*L*cth)**2

  F_motors = -b*x2 + m_G/r * x5 * m_Kt # Needs scaling to multiple motors
  main_state = [
    x2,
    (1/det) * ((m*L**2 + I)*F_motors + m*L*I*sth*x4**2 + m**2*L**3*sth*x4**2 - m**2*L**2*g*cth*sth + m*L*c*cth*x4),
    x4,
    (1/det) * (-m*L*cth*F_motors - m**2*L**2*cth*sth*x4**2 + (M+m)*m*g*L*sth - (M+m)*c*x4)
  ]
  current_states = -m_R / m_L * x5 - (m_Ke*m_G) / (m_L * r) * x2 + 1/m_L * u # Needs scaling to multiple motors
  main_state.append(current_states)

  # State vector and input
  x = sp.Matrix([x1, x2, x3, x4, x5])
  f = sp.Matrix([main_state])

  # Linearization point (equilibrium)
  # Example: theta = 0 rad, omega = 0 rad/s, u = 0
  equilibrium = {x1:0, x2:0, x3:0, x4:0, x5:0, u:0}

  # Compute Jacobians for A and B matrices
  A = f.jacobian(x)  # df/dx
  B = f.jacobian(sp.Matrix([u]))  # df/du

  # Evaluate at equilibrium
  A_lin = A.subs(equilibrium)
  B_lin = B.subs(equilibrium)

  # Output matrices (identity for full state output)
  C_lin = sp.eye(2)
  D_lin = sp.zeros(2, 1)

  # Display results
  print("A matrix (linearized):")
  sp.pprint(A_lin)
  print(A_lin.tolist())
  print("\nB matrix (linearized):")
  sp.pprint(B_lin)
  print(B_lin.tolist())
  print("\nC matrix:")
  sp.pprint(C_lin)
  print("\nD matrix:")
  sp.pprint(D_lin)
