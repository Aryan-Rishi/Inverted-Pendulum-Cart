from system_controller.lqi_controller import calc_lqi
from system_controller.lqr_controller import calc_lqr
import python_modelling.config as config
from python_modelling.src.pend_system import CartPendulumSystem
from python_modelling.src.pend_system import MockSensor

import numpy as np

system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01,
                            pend_len=0.6,
                            cart_coulomb_friction=config.cart_coulomb_friction,
                            cart_damping=1.5,
                            cart_mass=1.773 - 0.055,
                            position_sensor = MockSensor(noise=False, magnitude=0.02, resolution = 5.3899874e-4),
                            angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2.0*np.pi/(1000*4)),
                            motor_current_limit=config.current_limit,
                            motor_k_emf=[0.497, 0.497],
                            motor_k_torque=[0.258 * 2, 0.258 * 2],
                            motor_inductance=[5e-3 / 2, 5e-3 / 2],
                            motor_resistance=[6.5 / 2, 6.5 / 2],
                            wheel_radius=50e-3
                            )
system.calculate_jacobian(config.sim_timestep, generate_c=False)

lqi_Q = np.diag([10.0, 0.5, 80.0, 40.0, 0.001, 0.001, 0.5, 0.05])  # matches main.py
gains = calc_lqi(*system.get_linearised_matrices_single_input(), Q = lqi_Q)
for g in gains:
  print(*g,sep=",",end=",\n")

print()
lqr_Q = np.diag([0.5, 0.2, 5, 1, 0.01, 0.01])  # [∫x weight, ∫theta weight]
gains = calc_lqr(*system.get_linearised_matrices_single_input(), Q = lqr_Q)
for g in gains:
  print(*g,sep=",",end=",\n")