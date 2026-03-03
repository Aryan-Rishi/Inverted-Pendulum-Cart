import numpy as np
from scipy.integrate import odeint
import casadi as ca

import sympy as sp

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle

import os, sys
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
from python_modelling.src.mock_sensor import MockSensor

class MotorSystem:
  def __init__(self,
               rotor_inertia : float = 1e-4,
               damping : float = 1e-5,
               motor_k_emf : float = 0.4,
               motor_k_torque : float = 0.4,
               motor_inductance : float = 100e-4,
               motor_resistance : float = 4,
               motor_gearbox : float = 1,
               motor_current_limit : float = 1,
               angle_sensor : MockSensor | None = None,
               velocity_sensor : MockSensor | None = None,
               ts : float = -1):
    self.angle_sensor = angle_sensor if angle_sensor else MockSensor(False)
    self.velocity_sensor = velocity_sensor if velocity_sensor else MockSensor(False)

    self.J = rotor_inertia
    self.b = damping

    # Check if we're in symbolic mode
    is_symbolic = isinstance(rotor_inertia, sp.Basic)

    if is_symbolic:
      # Keep symbolic parameters as-is
      self.Ke = motor_k_emf
      self.Kt = motor_k_torque
      self.L = motor_inductance
      self.R = motor_resistance
    else:
      # Numeric mode: convert to scalars
      self.Ke = motor_k_emf
      self.Kt = motor_k_torque
      self.L = motor_inductance
      self.R = motor_resistance

    self.G = motor_gearbox
    self.motor_current_limit = motor_current_limit

    if ts > 0:
      self.jacobian_func = self.calculate_jacobian(ts)
      state_dim = 3
      self.H = np.zeros((2, state_dim))
      self.H[0, 0] = 1  # Extract theta (angle)
      self.H[1, 1] = 1  # Extract omega (velocity)
    else:
      self.jacobian_func = None
      self.H = None

  """
  State:
  |   theta   | (rotor angle)
  |   omega   | (angular velocity)
  |     i     | (motor current)
  """
  def dxdt(self, t, x : np.ndarray, V : float = 0, T_load : float = 0):
    is_sympy = isinstance(self.J, sp.Basic) or isinstance(x, sp.Matrix) or (isinstance(x, (list, np.ndarray)) and len(x) > 0 and isinstance(x[0], sp.Basic))
    is_casadi = isinstance(x[0], ca.SX) if not is_sympy else False

    omega = x[1]
    i = x[2]

    # Dynamics equations
    dtheta_dt = omega
    domega_dt = (self.Kt * self.G * i - self.b * omega - T_load) / self.J # type: ignore

    if is_sympy or is_casadi:
      if isinstance(V, sp.Matrix):
        V_val = V[0]
      elif is_casadi and hasattr(V, 'shape'):
        V_val = V if not hasattr(V, '__len__') else V[0] # type: ignore
      else:
        V_val = V
      di_dt = (V_val - self.Ke * self.G * omega - self.R * i) / self.L # type: ignore
    else:
      di_dt = (V - self.Ke * self.G * omega - self.R * i) / self.L # type: ignore

    state_list = [dtheta_dt, domega_dt, di_dt]

    if is_sympy:
      return sp.Matrix(state_list)
    elif is_casadi:
      return ca.vertcat(*state_list)
    else:
      # Numeric case - apply current limiting
      result = np.array(state_list)

      # Current limit - only apply when running a numerical evaluation
      if isinstance(result, np.ndarray):
        if i >= self.motor_current_limit and di_dt > 0:
          result[2] = 0.0
        elif i <= -self.motor_current_limit and di_dt < 0:
          result[2] = 0.0

      return result


  def init(self, state : np.ndarray | list[float | int] | None = None):
    self.state = np.array(state, dtype=float) if state and len(state) == 3 else np.zeros(3)
    self._t = 0

  def step(self, dt : float, V : float = 0, T_load : float = 0):
    self.state = odeint(self.dxdt, self.state, [self._t, self._t+dt], tfirst=True, args=(V, T_load,))[-1]
    self._t += dt

  def render(self, line_collection : list[Line2D | Circle] | None = None):
    theta = self.state[0]

    if line_collection:
      # Update existing visualization
      if isinstance(line_collection[0], Circle):
        # Rotor body stays centered
        pass

      if isinstance(line_collection[1], Line2D):
        # Rotor indicator line
        line_collection[1].set_data([0, 0.08*np.sin(theta)], [0, 0.08*np.cos(theta)])

      if isinstance(line_collection[2], Circle):
        # Shaft center
        pass

      return line_collection

    else:
      line_collection = []

      # Draw motor body (circle)
      rotor_body = Circle((0, 0), radius=0.1, edgecolor='k', facecolor='lightgray', linewidth=2, zorder=1)
      line_collection.append(rotor_body); plt.gca().add_patch(rotor_body)

      # Draw rotor position indicator
      line_collection.extend(plt.plot([0, 0.08*np.sin(theta)], [0, 0.08*np.cos(theta)], 'r', linewidth=2, zorder=3))

      # Draw shaft center
      shaft = Circle((0, 0), radius=0.015, color='k', zorder=4)
      line_collection.append(shaft); plt.gca().add_patch(shaft)

      return line_collection

  def get_sensor_state(self):
    return self.angle_sensor.get_reading(self.state[0]), self.velocity_sensor.get_reading(self.state[1])

  ### Linearisation calculations for LQR tuning

  @staticmethod
  def get_linearised_symbolic():
    J, b, Ke, Kt, L, R, G = sp.symbols('J b Ke Kt L R G', positive=True, real=True)  # parameters

    system = MotorSystem(
      rotor_inertia = J,
      damping = b,
      motor_k_emf = Ke,
      motor_k_torque = Kt,
      motor_inductance = L,
      motor_resistance = R,
      motor_gearbox = G
    )

    x1, x2, x3 = sp.symbols('x1 x2 x3')  # states
    u = sp.Symbol('u')  # input voltage
    T_load = sp.Symbol('T_load')  # external torque

    x = sp.Matrix([x1, x2, x3])
    u_vec = sp.Matrix([u])
    f = sp.Matrix(system.dxdt(0, x, u, T_load)) # type: ignore

    # Linearization point (at rest, no current, no load)
    equilibrium = {x1: 0, x2: 0, x3: 0, T_load: 0}

    # Compute Jacobians for A and B matrices
    A = f.jacobian(x)  # df/dx
    B = f.jacobian(u_vec)  # df/du

    # Evaluate at equilibrium
    A_lin = A.subs(equilibrium)
    B_lin = B.subs(equilibrium)

    # Return matrices along with the symbols used
    symbols_dict = {
      'J': J, 'b': b, 'Ke': Ke, 'Kt': Kt, 'L': L, 'R': R, 'G': G
    }

    return A_lin, B_lin, symbols_dict

  def get_linearised_matrices(self):
    """
    Get numeric linearized A and B matrices using symbolic computation.
    Substitutes the actual system parameters into symbolic matrices.
    """
    sym_A_lin, sym_B_lin, symbols = self.get_linearised_symbolic()

    subs_dict = {
      symbols['J']: self.J,
      symbols['b']: self.b,
      symbols['Ke']: self.Ke,
      symbols['Kt']: self.Kt,
      symbols['L']: self.L,
      symbols['R']: self.R,
      symbols['G']: self.G
    }

    A = np.array(sym_A_lin.evalf(subs=subs_dict).tolist(), dtype=float)
    B = np.array(sym_B_lin.evalf(subs=subs_dict).tolist(), dtype=float)

    return A, B


  ### Jacobian calculations for EKF

  # u = [V, T_load]^T
  def dynamics(self, x : np.ndarray, u : np.ndarray, Ts : float):
    V = u[0]
    T_load = u[1] if len(u) > 1 else 0

    x_dot = self.dxdt(0, x, V=V, T_load=T_load)
    if isinstance(x_dot, ca.SX) or isinstance(x_dot, sp.Matrix):
      return x + x_dot * Ts
    else:
      return x + x_dot.squeeze() * Ts

  def calculate_jacobian(self, Ts : float, generate_c : bool = False):
    print("Calculating motor system jacobian" + (" with code gen" if generate_c else ""))
    X = ca.SX.sym('X', 3) # type: ignore
    U = ca.SX.sym('U', 2) # type: ignore  # [V, T_load]

    Xnext = self.dynamics(X, U, Ts)
    J_sym = ca.jacobian(Xnext, X)

    fnc = ca.Function('J', [X, U], [J_sym])

    if generate_c:
      # Eliminate torque load input for simplified version
      J_sym_sub = ca.substitute(J_sym, U[1], 0)
      TS = ca.SX.sym('Ts', 1) # type: ignore
      dynamics = self.dynamics(X, U, TS[0])
      dynamics_sub = ca.substitute(dynamics, U[1], 0)
      U_new = ca.vertcat(U[0])

      jac_sub = ca.Function('motor_system_jacobian', [X, U_new], [J_sym_sub])
      sys_sub = ca.Function('motor_system', [X, U_new, TS], [dynamics_sub])

      cpp_file = "motor_system_calculations.cpp"
      # CasADi's C code generator
      codegen = ca.CodeGenerator(cpp_file, dict(cpp=True, with_header=True))
      codegen.add(sys_sub)
      codegen.add(jac_sub)
      codegen.generate()

    return fnc
