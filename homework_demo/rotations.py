import numpy as np
from numpy.typing import NDArray

def rotation_matrix(theta: float, x: float, y: float) -> NDArray[np.float64]:
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1]])
