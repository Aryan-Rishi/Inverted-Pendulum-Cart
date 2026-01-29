from matplotlib.patches import FancyArrow
import numpy as np
from scipy.integrate import odeint
import casadi as ca

from matplotlib.lines import Line2D
import matplotlib.pyplot as plt

from src.mock_sensor import MockSensor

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
               motor_inductance : float | list[float] = 100e-6,
               motor_resistance : float | list[float] = 10,
               motor_gearbox : float = 1,
               wheel_radius : float = 1,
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

    F_motors = -self.b*x[1] + self.m_G/self.r * x[4] * sum(self.m_Kt) if isinstance(self.m_Kt, list) else self.m_Kt
    main_state = np.array([
      x[1],
      (1/det) * ((self.m*self.L**2 + self.I)*F_motors - self.m*self.L*cth*T + self.m*self.L*self.I*sth*x[3]**2 + self.m**2*self.L**3*sth*x[3]**2 - self.m**2*self.L**2*self.g*cth*sth + self.m*self.L*self.c*cth*x[3]),
      x[3],
      (1/det) * (-self.m*self.L*cth*F_motors + (self.M+self.m)*T - self.m**2*self.L**2*cth*sth*x[3]**2 + (self.M+self.m)*self.m*self.g*self.L*sth - (self.M+self.m)*self.c*x[3])
    ])
    current_states = self.m_R / self.m_L * x[4] - (self.m_Ke*self.m_G) / (self.m_L * self.r) * x[1] + np.ones(np.size(self.m_L))/self.m_L * V
    if not isinstance(current_states, np.ndarray):
      current_states = np.array([current_states])

    return np.hstack([main_state, current_states])
  
  
  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 4 + self.motor_count else np.zeros((4 + self.motor_count,))
    self._t = 0

  def step(self, dt : float, F : float = 0, T : float = 0):
    self.state = odeint(self.dxdt,self.state, [self._t, self._t+dt], tfirst=True, args=(F,T,))[-1]
    self._t += dt

  def render(self, line_collection : list[Line2D | FancyArrow] | None = None):
    x = self.state[0]
    thet = self.state[2]

    if line_collection and isinstance(line_collection[0], Line2D) and isinstance(line_collection[1], Line2D):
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