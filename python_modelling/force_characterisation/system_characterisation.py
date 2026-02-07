import sys, os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))
import pickle as pkl

import matplotlib.pyplot as plt
import matplotlib.animation as anim
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, FancyArrow

import numpy as np

from main import step_sys_and_render, control_history
import config

from src.pend_system import CartPendulumSystem
from system_controller.lqr_controller import LQRController as Controller

import numpy as np
import scipy.linalg
import sys
import os

def calc_lqr(A : np.ndarray, B : np.ndarray) -> np.ndarray:
  # Default Q and R (Identity-based)
  Q = np.eye(A.shape[0])
  R = np.eye(B.shape[1])

  # Solve LQR (Algebraic Riccati Equation)
  K_matrix = scipy.linalg.solve_continuous_are(A, B, Q, R)
  # Gain K = inv(R) * B.T * P
  P = K_matrix
  K_gain = np.linalg.inv(R) @ B.T @ P
  return K_gain


frame_num = 0
def autoclose_system(fig, frame_count, system : CartPendulumSystem, controller, render : list[Line2D | FancyArrow | Circle]):
  global frame_num
  if frame_num < frame_count: return step_sys_and_render(system, controller, None, render, None, 0)
  plt.close(fig)
  return []


def characterise():
  parameter_ranges = {
    'cart_mass': [0.5, 0.75, 1.0, 1.25, 1.5],
    'pend_len': [0.6, 0.7, 0.8, 0.9, 1.0],
    'starting_angle;pend-len-0.6' : [5, 10, 15, 20, 25],
    'starting_angle;pend-len-0.8' : [5, 10, 15, 20, 25],
    'starting_angle;pend-len-1.0' : [5, 10, 15, 20, 25]
  }
  default_system_params = {'cart_mass' : 1.0, 'pend_len': 0.8}
  default_starting_angle = 10
  permanent_system_params = {'pend_damp': 0.01, 'angle_sensor': None, 'position_sensor': None}
  
  sim_time = 20
  
  data = {}
  
  for param in parameter_ranges.keys():
    for value in parameter_ranges[param]:
      params = default_system_params.copy()
      print(f'{param}:{value}')
      
      if 'starting_angle' in param:
        params['pend_len'] = float(param.split('_')[-1].split('-')[-1])
        system = CartPendulumSystem(**params, **permanent_system_params)
        system.init([0,0,value * np.pi/180,0])
      else:
        params[param] = value
        system = CartPendulumSystem(**params, **permanent_system_params)
        system.init([0,0,default_starting_angle * np.pi/180,0])
      c = Controller()
      c.K = calc_lqr(*system.get_linearised_matrices_single_input())
        
      global frame_num
      control_history.clear(); frame_num = 0; # Reset
      frames = int(sim_time/config.render_timestep)
      
      
      for _ in range(0, frames):
        step_sys_and_render(system, c, None, [], None, 0)
      
      # fig, ax = plt.subplots(1,1)
      # ax.set_aspect("equal")
      # ax.set_xlim(-0.5,0.5); ax.set_ylim(-0.1,1)
      # render = system.render()
      # animation = anim.FuncAnimation(fig, lambda x : autoclose_system(fig, frames, system, c, render), 
      #                               interval = config.render_timestep*1000, frames=frames, repeat=False, blit=True)
      # plt.show()
      
      data[f'{param}:{value}'] = control_history.copy()
      # plt.figure()
      # plt.plot(control_history)
      # plt.show()
      
  with open("python_modelling/force_characterisation/datadump.pkl", "wb") as f:
    pkl.dump(data, f)

if __name__ == "__main__":
  characterise()