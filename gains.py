from system_controller.lqi_controller import calc_lqi
from system_controller.lqr_controller import calc_lqr
import python_modelling.config as config
from python_modelling.src.pend_system import CartPendulumSystem
from python_modelling.src.pend_system import MockSensor

import numpy as np

system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01,
                            pend_len=0.6,
                            cart_coulomb_friction=config.cart_coulomb_friction - 2,
                            # cart_damping=0.15,
                            cart_mass=1.497 - 0.055,
                            position_sensor = MockSensor(noise=False, magnitude=0.02, resolution = 5.3899874e-4),
                            angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2.0*np.pi/(1000*4)),
                            motor_current_limit=config.current_limit,
                            motor_k_emf=[0.497, 0.497],
                            motor_k_torque=[0.258, 0.2],
                            motor_inductance=[5e-3, 5e-3],
                            motor_resistance=[6.5, 6.5],
                            wheel_radius=50e-3
                            )
system.calculate_jacobian(config.sim_timestep, generate_c=False)

# lqi_Q = np.diag([3.0, 0.2, 15.0, 10.0, 0.001, 0.001, 0.15, 0.1])  # [∫x weight, ∫theta weight]
lqi_Q = np.diag([0.5, 0.1, 3.0, 1.0, 0.001, 0.001, 0.05, 0.05])  # [∫x weight, ∫theta weight]
gains = calc_lqi(*system.get_linearised_matrices_single_input(), Q = lqi_Q)
for g in gains:
  print(*g,sep=",",end=",\n")

print()
lqr_Q = np.diag([0.5, 0.2, 5, 1, 0.01, 0.01])  # [∫x weight, ∫theta weight]
gains = calc_lqr(*system.get_linearised_matrices_single_input(), Q = lqr_Q)
for g in gains:
  print(*g,sep=",",end=",\n")