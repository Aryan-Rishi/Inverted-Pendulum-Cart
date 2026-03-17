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
               cart_coulomb_friction : float = 0,
               pend_mass : float = 0.05,
               pend_len : float = 0.7, 
               pend_damp : float = 0.005,
               pend_inertia : float = 0, # Ignored in simulation since we don't have physical characteristics yet
               motor_k_emf : float | list[float] = 0.4,
               motor_k_torque : float | list[float] = 0.4,
               motor_inductance : float | list[float] = 100e-4,
               motor_resistance : float | list[float] = 4,
               motor_gearbox : float = 1,
               motor_current_limit : float = 1,
               wheel_radius : float = 0.07,
               angle_sensor : MockSensor | None = None,
               position_sensor : MockSensor | None = None,
               ts : float = -1):
    self.angle_sensor = angle_sensor if angle_sensor else MockSensor(False)
    self.position_sensor = position_sensor if position_sensor else MockSensor(False)

    self.M = cart_mass
    self.b = cart_damping
    self.cart_coulomb_F = cart_coulomb_friction
    self.m = pend_mass
    self.L = pend_len
    self.c = pend_damp
    self.I = pend_inertia

    # Check if we're in symbolic mode
    is_symbolic = isinstance(cart_mass, sp.Basic)

    if is_symbolic:
      # Keep symbolic parameters as-is
      self.m_Ke = motor_k_emf if isinstance(motor_k_emf, list) else motor_k_emf
      self.m_Kt = motor_k_torque if isinstance(motor_k_torque, list) else motor_k_torque
      self.m_L = motor_inductance if isinstance(motor_inductance, list) else motor_inductance
      self.m_R = motor_resistance if isinstance(motor_resistance, list) else motor_resistance
    else:
      # Numeric mode: convert to numpy arrays
      self.m_Ke = np.array(motor_k_emf) if isinstance(motor_k_emf, list) else np.array([motor_k_emf])
      self.m_Kt = np.array(motor_k_torque) if isinstance(motor_k_torque, list) else np.array([motor_k_torque])
      self.m_L = np.array(motor_inductance) if isinstance(motor_inductance, list) else np.array([motor_inductance])
      self.m_R = np.array(motor_resistance) if isinstance(motor_resistance, list) else np.array([motor_resistance])

    self.m_G = motor_gearbox
    self.r = wheel_radius
    
    self.motor_current_limit = motor_current_limit

    if ts > 0:
      self.J = self.calculate_jacobian(ts)
      state_dim = 4 + self.motor_count
      self.H = np.zeros((2, state_dim))
      self.H[0, 0] = 1  # Extract x (position)
      self.H[1, 2] = 1  # Extract theta (angle)
    else:
      self.J = None
      self.H = None

  @property
  def motor_count(self):
    if isinstance(self.m_Ke, (list, np.ndarray)):
      return len(self.m_Ke)
    else:
      return 1

  """
  State:
  |     x     |
  |   x_dot   |
  |   theta   |
  | theta_dot |
  | i_1...n   |
  """
  def dxdt(self, t, x : np.ndarray, V : float | np.ndarray = 0, T : float = 0, k=100):
    is_sympy = isinstance(self.M, sp.Basic) or isinstance(x, sp.Matrix) or (isinstance(x, (list, np.ndarray)) and len(x) > 0 and isinstance(x[0], sp.Basic))
    is_casadi = isinstance(x[2], ca.SX) if not is_sympy else False

    if is_sympy:
      sin_func, cos_func, sum_func, tanh_func = sp.sin, sp.cos, sum, sp.tanh
    elif is_casadi:
      sin_func, cos_func, sum_func, tanh_func = ca.sin, ca.cos, ca.sum1, ca.tanh
    else:
      sin_func, cos_func, sum_func, tanh_func = np.sin, np.cos, np.sum, np.tanh

    sth = sin_func(x[2])
    cth = cos_func(x[2])
    det = (self.M+self.m)*(self.m*self.L**2 + self.I) - (self.m*self.L*cth)**2 # type: ignore

    # Handle motor forces
    # Coulomb friction:
    # - Symbolic/CasADi (linearisation): zero, because static friction is indeterminate at the
    #   upright equilibrium (x_dot=0) and must not appear as artificial damping in the A matrix.
    # - Numeric simulation: tanh approximation with high k (~500) so the cart is effectively
    #   stuck below the ~4.5 V threshold; residual creep velocity ≈ atanh(F_motor/F_c)/k < 0.3 mm/s.
    if is_sympy or is_casadi:
      coulomb = 0
    else:
      coulomb = self.cart_coulomb_F * tanh_func(k * x[1])  # type: ignore
    if is_sympy or is_casadi:
      if self.motor_count == 1:
        motor_force_contribution = self.m_G/self.r * x[4] * self.m_Kt # type: ignore
      else:
        motor_force_contribution = sum(self.m_G/self.r * x[4+i] * self.m_Kt[i] for i in range(self.motor_count)) # type: ignore
      F_motors = motor_force_contribution - self.b*x[1] - coulomb # type: ignore
    else:
      # Numeric case
      motor_forces = (self.m_G/self.r * x[4:] * self.m_Kt) - self.b*x[1] # type: ignore
      F_motors = sum_func(motor_forces) - coulomb # type: ignore

    main_state_list = [
      x[1],
      (1/det) * ((self.m*self.L**2 + self.I)*F_motors - self.m*self.L*cth*T + self.m*self.L*self.I*sth*x[3]**2 + self.m**2*self.L**3*sth*x[3]**2 - self.m**2*self.L**2*self.g*cth*sth + self.m*self.L*self.c*cth*x[3]), # type: ignore
      x[3],
      (1/det) * (-self.m*self.L*cth*F_motors + (self.M+self.m)*T - self.m**2*self.L**2*cth*sth*x[3]**2 + (self.M+self.m)*self.m*self.g*self.L*sth - (self.M+self.m)*self.c*x[3]) # type: ignore
    ]

    if is_sympy or is_casadi:
      current_states_list = []
      for i in range(self.motor_count):
        if self.motor_count == 1:
          if isinstance(V, sp.Matrix):
            V_val = V[0]
          elif is_casadi and hasattr(V, 'shape'):
            V_val = V
          else:
            V_val = V
          di_dt = -self.m_R / self.m_L * x[4] - (self.m_Ke*self.m_G) / (self.m_L * self.r) * x[1] + 1/self.m_L * V_val # type: ignore
        else:
          if isinstance(V, sp.Matrix):
            V_val = V[i] if V.shape[0] > 1 else V[0]
          elif is_casadi:
            # For CasADi: check if it's a vector or scalar
            if hasattr(V, 'shape') and V.shape[0] > 1: # type: ignore
              V_val = V[i] # type: ignore
            else:
              V_val = V
          elif hasattr(V, '__iter__'):
            V_val = V[i] # type: ignore
          else:
            V_val = V
          di_dt = -self.m_R[i] / self.m_L[i] * x[4+i] - (self.m_Ke[i]*self.m_G) / (self.m_L[i] * self.r) * x[1] + 1/self.m_L[i] * V_val # type: ignore
        current_states_list.append(di_dt)
      print(current_states_list)

      if is_sympy:
        return sp.Matrix(main_state_list + current_states_list)
      else:  # is_casadi
        return ca.vertcat(*main_state_list, *current_states_list)
    else:
      # Numeric case
      current_states = -self.m_R / self.m_L * x[4:] - (self.m_Ke*self.m_G) / (self.m_L * self.r) * x[1] + np.ones(np.size(self.m_L))/self.m_L * V # type: ignore

      # Current limit - only apply when running a numerical evaluation
      if isinstance(current_states, np.ndarray):
        for i in range(0,len(current_states)):
          if x[4+i] >= self.motor_current_limit and current_states[i] > 0: # type: ignore
            current_states[i] = 0.0
          elif x[4+i] <= -self.motor_current_limit and current_states[i] < 0: # type: ignore
            current_states[i] = 0.0

      if not isinstance(current_states, np.ndarray):
        current_states = np.array([current_states])

      main_state = np.array(main_state_list)
      return np.hstack([main_state.reshape((main_state.size,)), current_states.reshape((current_states.size,))])
  
  
  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 4 + self.motor_count else np.zeros((4 + self.motor_count,))
    self._t = 0

  def step(self, dt : float, V : float | np.ndarray = 0, T : float = 0):
    self.state = odeint(self.dxdt,self.state, [self._t, self._t+dt], tfirst=True, args=(V,T,))[-1]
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
  
  ### Linearisation calculations for LQR tuning
  
  @staticmethod
  def get_linearised_symbolic(n_motors):
    M,b,F_c,m,L,c,I,m_G,r,g = sp.symbols('M b F_c m L c I m_G r g', positive=True, real=True)  # parameters

    m_Kt = []; m_Ke = []; m_R = []; m_L = []
    for i in range(n_motors):
      m_Kt.append(sp.Symbol(f"m_Kt{i}"))
      m_Ke.append(sp.Symbol(f"m_Ke{i}"))
      m_R.append(sp.Symbol(f"m_R{i}"))
      m_L.append(sp.Symbol(f"m_L{i}"))

    system = CartPendulumSystem(
      cart_mass = M,
      cart_damping = b,
      cart_coulomb_friction = F_c,
      pend_mass = m,
      pend_len = L,
      pend_damp = c,
      pend_inertia = I,
      motor_k_emf = m_Ke,
      motor_k_torque = m_Kt,
      motor_inductance = m_L,
      motor_resistance = m_R,
      motor_gearbox = m_G,
      wheel_radius = r
    )
    system.g = g

    x1,x2,x3,x4 = sp.symbols('x1 x2 x3 x4')  # states and input
    inputs = [sp.Symbol(f"u{i}") for i in range(n_motors)]
    x_current = [sp.Symbol(f"x{i+5}") for i in range(n_motors)]

    x = sp.Matrix([x1, x2, x3, x4] + x_current)
    u = sp.Matrix(inputs)
    f = sp.Matrix(system.dxdt(0, x, u, 0)) # type: ignore

    # Linearization point
    equilibrium = {x1:0, x2:0, x3:0, x4:0}
    for var in x_current:
      equilibrium[var] = 0

    # Compute Jacobians for A and B matrices
    A = f.jacobian(x)  # df/dx
    B = f.jacobian(u)  # df/du

    # Evaluate at equilibrium
    A_lin = A.subs(equilibrium)
    B_lin = B.subs(equilibrium)

    # Return matrices along with the symbols used
    symbols_dict = {
      'M': M, 'b': b, 'F_c': F_c, 'm': m, 'L': L, 'c': c, 'I': I,
      'm_G': m_G, 'r': r, 'g': g,
      'm_Kt': m_Kt, 'm_Ke': m_Ke, 'm_R': m_R, 'm_L': m_L
    }

    return A_lin, B_lin, symbols_dict
  
  def get_linearised_matrices_single_input(self):
    """
    Get numeric linearized A and B matrices using symbolic computation.
    Substitutes the actual system parameters into symbolic matrices.
    """
    sym_A_lin, sym_B_lin, symbols = self.get_linearised_symbolic(self.motor_count)

    subs_dict = {
      symbols['M']: self.M,
      symbols['b']: self.b,
      symbols['F_c']: self.cart_coulomb_F,
      symbols['m']: self.m,
      symbols['L']: self.L,
      symbols['c']: self.c,
      symbols['I']: self.I,
      symbols['m_G']: self.m_G,
      symbols['r']: self.r,
      symbols['g']: self.g
    }

    for i in range(self.motor_count):
      subs_dict[symbols['m_Kt'][i]] = self.m_Kt[i] if self.motor_count > 1 else self.m_Kt[0] # type: ignore
      subs_dict[symbols['m_Ke'][i]] = self.m_Ke[i] if self.motor_count > 1 else self.m_Ke[0] # type: ignore
      subs_dict[symbols['m_R'][i]] = self.m_R[i] if self.motor_count > 1 else self.m_R[0] # type: ignore
      subs_dict[symbols['m_L'][i]] = self.m_L[i] if self.motor_count > 1 else self.m_L[0] # type: ignore

    A = np.array(sym_A_lin.evalf(subs=subs_dict).tolist(), dtype=float)
    B = np.array(sym_B_lin.evalf(subs=subs_dict).tolist(), dtype=float)

    return A, B


  ### Jacobian calculations for EKF

  # u = [V1, V2, ..., Vn, T]^T for n motors
  def dynamics(self, x : np.ndarray, u : np.ndarray, Ts : float):
    V = u[:self.motor_count]
    T = u[self.motor_count]

    x_dot = self.dxdt(0, x, V = V, T = T)

    if isinstance(x_dot, sp.Matrix):
      return x + x_dot * Ts

    is_sx = isinstance(x_dot, ca.SX)

    if not is_sx:
      # Numeric path: convert any CasADi DM to plain numpy (DM can leak in via
      # the covariance/state update in the EKF when J is a CasADi Function output)
      if hasattr(x, 'full'):
        x = np.array(x.full()).squeeze()
      elif not isinstance(x, np.ndarray):
        x = np.asarray(x, dtype=float)
      if hasattr(x_dot, 'full'):
        x_dot = np.array(x_dot.full()).squeeze()
      exp_func = np.exp
    else:
      exp_func = ca.exp

    # Euler for mechanical states
    mech_next = x[:4] + x_dot[:4] * Ts

    # Exact ZOH discretization for current states: unconditionally stable
    # Solves di/dt = -(R/L)*i + f exactly over [0, Ts] with f held constant
    current_next = []
    for i in range(self.motor_count):
      a = -float(self.m_R[i]) / float(self.m_L[i])  # decay rate -R/L
      V_i = V[i]
      forcing = -(float(self.m_Ke[i]) * self.m_G) / (float(self.m_L[i]) * self.r) * x[1] + V_i / float(self.m_L[i])
      eaTs = exp_func(a * Ts)
      current_next.append(eaTs * x[4+i] + (eaTs - 1.0) / a * forcing)

    if is_sx:
      return ca.vertcat(mech_next, *current_next)
    else:
      return np.hstack([mech_next, np.array(current_next, dtype=float)])
  
  def calculate_jacobian(self, Ts : float, generate_c : bool = False):
    print("Calculating system jacobian" + " code gen" if generate_c else "")
    X = ca.SX.sym('X',4 + self.motor_count) # type: ignore
    U = ca.SX.sym('U',self.motor_count + 1) # type: ignore

    Xnext = self.dynamics(X,U,Ts)
    J_sym = ca.jacobian(Xnext, X)

    fnc = ca.Function('J', [X,U], [J_sym])
    if generate_c:
      J_sym_sub = ca.substitute(J_sym, U[2], 0) # Eliminate torque intput
      TS = ca.SX.sym('Ts', 1) # type: ignore
      dynamics = self.dynamics(X,U,TS[0])
      dynamics_sub = ca.substitute(dynamics, U[2], 0)
      U_new = ca.vertcat(U[0], U[1])

      jac_sub = ca.Function('pend_system_jacobian', [X,U_new], [J_sym_sub])
      sys_sub = ca.Function('pend_system', [X,U_new, TS], [dynamics_sub])
      # fnc_sub.generate('jacobian.c')

      cpp_file = "pendulum_system_calculations.cpp"
      # CasADi's C code generator
      codegen = ca.CodeGenerator(cpp_file, dict(cpp=True, with_header=True))
      codegen.add(sys_sub)
      codegen.add(jac_sub)
      codegen.generate()

    return fnc