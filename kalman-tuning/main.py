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

encoder_resolution = 2*np.pi / 1000
encoder_variance = encoder_resolution**2 / 12

R_fixed = np.array([
    [1, 0], # Replace with wheel encoder variance + some noise due to slip
    [0, encoder_variance]
])


# Initial guess for process noise (log-space)
x0 = np.log([
    1e-6,  # cart position
    1e-6,  # cart velocity
    1e-4,  # pendulum angle
    1e-4   # pendulum angular velocity
])


def to_qr(x):
    q = np.exp(x)              # enforce positivity

    Q_min = np.diag([1e-6, 1e-6, 1e-6, 1e-4])
    Q = np.diag(q)
    Q = np.maximum(Q, Q_min)

    R = R_fixed
    return Q, R

def optim_fnc(x: np.ndarray):
    Q, R = to_qr(x)
    observer = ExtendedKalmanObserver(system, sim_timestep, Q, R)

    log_likelihood = 0.0

    for k in range(n_controller_steps):
        y = np.array(system.get_sensor_state()).T

        # YOU NEED innovation & covariance from the EKF
        nu, S = observer.update(y, return_innovation=True)
        if nu is None or S is None:
            raise Exception("Invalid returns")

        if k > 200:  # skip transient
            log_likelihood += (
                np.log(np.linalg.det(S)) +
                nu.T @ np.linalg.inv(S) @ nu
            )

        state = observer.state
        control_signal = controller.update(state, sim_timestep)
        observer.predict(np.array([control_signal, 0]))
        system.step(sim_timestep, control_signal)

    return log_likelihood

print("Running tuning process")
res = minimize(
    optim_fnc,
    x0,
    method="Powell",
    options={"disp": True, "maxiter": 200}
)
print(to_qr(res.x),sep="\n")