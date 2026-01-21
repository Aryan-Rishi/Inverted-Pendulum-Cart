from numpy.random import normal
from math import trunc

class MockSensor:
  def __init__(self, noise : bool = False, magnitude : float = 0, resolution : float = 0):
    self.noise = noise
    self.magnitude = magnitude
    self.resolution = resolution

  def get_reading(self, true_value):
    noised_value = true_value if not self.noise else true_value + normal(0, self.magnitude)

    if self.resolution > 0:
      return float(trunc(noised_value / self.resolution) * self.resolution)
    else: return noised_value