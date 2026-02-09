import numpy as np
import math
import System as syst

def get_spring_constant():
    # Calculate the normal force using a spring-damper model for contact during initial constrained motion
    hi = (1 - syst.vp**2) / (math.pi * syst.Ep)
    hj = (1 - syst.vf**2) / (math.pi * syst.Ef)

    k = (4 * math.sqrt(syst.r_p)) / (3 * math.pi * (hi + hj))

    k *= 1e-3  # Rescale for unit consistency (N/m)
    print(k)

    return k
