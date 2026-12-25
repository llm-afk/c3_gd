"""Single-axis linear sensitivity check. Run offline with Python + NumPy."""
import numpy as np


def radius(actual_r, actual_l, model_r, model_l, bandwidth, cutoff, delay):
    """Maximum closed-loop pole modulus, delay in additional control ticks."""
    dt = 1 / 10000
    a = np.exp(-actual_r * dt / actual_l)
    b = (1 - a) / actual_r
    sine = np.sin(np.pi * cutoff * dt)
    alpha = 2 * sine / (np.sqrt(1 + sine**2) + sine)
    kp = 2 * np.pi * bandwidth * model_l
    k = np.pi * bandwidth * model_r * dt
    # ZOH plant b/(z-a), trapezoidal PI, feedback alpha*z/(z+alpha-1).
    den = np.polymul(np.polymul([1, -a], [1, -1]), [1, alpha-1])
    num = b * alpha * np.array([kp+k, k-kp, 0])
    return max(abs(np.roots(np.polyadd(np.r_[den, np.zeros(delay)], num))))


if __name__ == "__main__":
    print("R_ohm L_uH model_L_uH BW_Hz LP_Hz delay0 delay1 delay2")
    for r, l, model, bw, lp in [
        (.11, 135, 135, 400, 2000), (.11, 135, 135, 400, 500),
        (.11, 135, 135, 1000, 2000), (.11, 60, 135, 400, 2000),
        (.11, 40, 135, 400, 2000), (.11, 40, 40, 400, 2000),
        (.22, 270, 135, 400, 2000),
    ]:
        poles = [radius(r, l*1e-6, .11, model*1e-6, bw, lp, n) for n in range(3)]
        print(r, l, model, bw, lp, *(f"{v:.4f}" for v in poles))
