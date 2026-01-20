import numpy as np

BUFFER_SIZE = 20

class BasicObserver():
  """
  Very basic moving-window based observer for estimating the system state
  """

  def __init__(self, initial_readings : list[float] = [0,0], *args, **kwargs):
    self.x_cache = [0.0] * BUFFER_SIZE
    self.theta_cache = [0.0] * BUFFER_SIZE

    self.x_cache[0] = initial_readings[0]
    self.theta_cache[0] = initial_readings[1]

  def update(self, readings):
    self.x_cache.insert(0,readings[0])
    del self.x_cache[-1]

    self.theta_cache.insert(0,readings[1])
    del self.theta_cache[-1]

  @property
  def state(self):
    return [self.x_cache[0],
            sum(self.x_cache) / BUFFER_SIZE,
            self.theta_cache[0],
            sum(self.theta_cache) / BUFFER_SIZE]