import sys
import os
sys.path.extend([os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'system-controller')),
                 os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'python-modelling'))])

from state_estimator import ExtendedKalmanObserver
from src.pend_system import CartPendulumSystem
from src.mock_sensor import MockSensor
from lqr_controller import LQRController

import numpy as np
from scipy.optimize import minimize

time = 10
sim_timestep = 0.002
n_controller_steps = int(time/sim_timestep)
starting_angle = 5

system = CartPendulumSystem(ts = sim_timestep, pend_damp=0.01, angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2*np.pi/1000))
system.init([0,0,starting_angle / 180 * np.pi,0])
controller = LQRController()

Q0 = np.array([
  [1, 0, 0, 0],
  [0, 1, 0, 0],
  [0, 0, 1, 0],
  [0, 0, 0, 1]
])
R0 = np.array([
  [1, 0],
  [0,   1]
])
x0 = np.hstack([Q0.reshape((-1,)), R0.reshape((-1,))])
def to_qr(x):
  Q = x[:16].reshape((4,4))
  R = x[16:].reshape((2,2))
  return Q,R


def optim_fnc(x : np.ndarray):
  Q,R = to_qr(x)
  observer = ExtendedKalmanObserver(system, sim_timestep, Q, R)

  state_history = []
  true_state_history = []
  for _ in range(n_controller_steps):
    observer.update(np.array(system.get_sensor_state()).T)
    state = observer.state
      
    # Store state history
    state_history.append(state)
    true_state_history.append(system.state)

    control_signal = controller.update(state, sim_timestep)
    observer.predict(np.array([control_signal,0])) # type: ignore

    # Disturbance impulse at pole
    system.step(sim_timestep, control_signal)
  error = np.array(true_state_history) - np.array(state_history)
  mse = (error**2).mean()
  
  return mse

res = minimize(optim_fnc, x0, options={'disp':True}, method="Nelder-Mead")
print(to_qr(res.x),sep="\n")