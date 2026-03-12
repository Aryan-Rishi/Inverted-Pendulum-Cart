from system_controller.lqi_controller import LQIController, calc_lqi
import python_modelling.config as config
from python_modelling.src.pend_system import CartPendulumSystem
from python_modelling.src.pend_system import MockSensor

import numpy as np

system = CartPendulumSystem(ts = config.sim_timestep, pend_damp=0.01, 
                            position_sensor = MockSensor(noise=False, magnitude=0.02, resolution = 5.3899874e-4),
                            angle_sensor = MockSensor(noise = False, magnitude=0.001, resolution = 2.0*np.pi/(1000*4)),
                            motor_current_limit=config.current_limit,
                            motor_k_emf=[0.497, 0.497],
                            motor_k_torque=[0.258, 0.258],
                            motor_inductance=[5e-3, 5e-3],
                            motor_resistance=[6.5, 6.5],
                            wheel_radius=50e-3
                            )
system.calculate_jacobian(config.sim_timestep, generate_c=False)

# lqi_Q = np.diag([1.0, 0.5, 4.5, 3, 0.5, 0.5, 0.15, 0.3])  # [∫x weight, ∫theta weight]
lqi_Q = np.diag([4.0, 1, 3.5, 6, 0.1, 0.1, 0.02, 0.1])  # [∫x weight, ∫theta weight]
gains = calc_lqi(*system.get_linearised_matrices_single_input(), Q = lqi_Q)
for g in gains:
  print(*g,sep=",",end=",\n")