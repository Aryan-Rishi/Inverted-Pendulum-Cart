from numpy.random import normal
from numpy import sign
from math import trunc

class MockSensor:
  def __init__(self, noise : bool = False, magnitude : float = 0, resolution : float = 0, bias_resolution : bool = False):
    self.noise = noise
    self.magnitude = magnitude
    self.resolution = resolution

    self.induced_bias = resolution / 2 if bias_resolution else 0

  def get_reading(self, true_value):
    noised_value = true_value if not self.noise else true_value + normal(0, self.magnitude)

    if self.resolution > 0:
      return float(trunc(noised_value / self.resolution) * self.resolution) + sign(noised_value)*self.induced_bias
    else: return noised_value