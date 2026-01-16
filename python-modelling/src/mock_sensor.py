from numpy.random import normal

class MockSensor:
  def __init__(self, noise : bool, magnitude : float = 0):
    self.noise = noise
    self.magnitude = magnitude

  def get_reading(self, true_value):
    return true_value if not self.noise else true_value + normal(0, self.magnitude)