"""Deterministic offline J-Link signals. No event loop or device access."""
import numpy as np


# Example names only. No file parsing or probe traffic in this UI preview.
EXAMPLES = [
    ("axis_current_fb.current.ia", "float32"), ("axis_current_fb.current.ib", "float32"),
    ("axis_current_fb.current.ic", "float32"), ("axis_current_fb.vbus_v", "float32"),
    ("axis_current_fb.theta_e", "uint16"), ("axis_current_fb.omega_e_rad_s", "float32"),
    ("axis_fb.iq_cmd_a", "float32"), ("axis_fb.iq_measured_a", "float32"),
    ("axis_fb.position_rad", "float32"), ("axis_fb.output_torque_nm", "float32"),
    ("axis_fb.motor_c", "float32"), ("axis_fb.driver_c", "float32"),
    ("axis_encoder_fb.pri_raw", "uint16"), ("axis_encoder_fb.sec_raw", "uint16"),
    ("axis_fb.current_offset.ia", "float32"), ("axis_fb.current_offset.ib", "float32"),
    ("axis_fb.current_offset.ic", "float32"), ("axis_fb.encoder.pri_raw", "uint16"),
    ("axis_fb.encoder.sec_raw", "uint16"), ("axis_fb.resistance.effective_ohm", "float32"),
]
RTT_EXAMPLES = [("Iq 目标", "float32"), ("Iq 实际", "float32"), ("Id 实际", "float32")]

# At 12 channels, one float64 output block occupies 416 KiB. Keep work bounded
# even when prefilling ten seconds or catching up after an event-loop stall.
BLOCK_ROWS = 4096


def channel_selection(options, selected):
    """Keep original source identities when columns are reordered or removed."""
    order = [name for name, _ in options]
    indices = [order.index(name) for name in selected]
    return indices, sum(np.dtype(options[i][1]).itemsize for i in indices)


def sample_times(first, end, hz, offset=0.):
    """Use absolute sample indices so blocks have no cumulative clock drift."""
    for start in range(first, end, BLOCK_ROWS):
        t = np.arange(start, min(start + BLOCK_ROWS, end), dtype=np.float64)
        t /= hz
        t += offset
        yield t


def synthesize(t, indices, hss):
    """Produce time and selected channels in the same column layout as Samples."""
    rows = np.empty((len(t), len(indices) + 1), order="F")
    rows[:, 0] = t
    phase = t*5.6 + np.sin(t*2.45)*.38
    if hss:
        amplitude = 2.4 + .7*np.sin(t*1.9)
        for col, i in enumerate(indices, 1):
            signal = rows[:, col]
            np.multiply(phase, 1 + i//3*.17, out=signal)
            signal -= i*2*np.pi/3
            np.sin(signal, out=signal)
            signal *= amplitude
    else:
        for col, i in enumerate(indices, 1):
            if i == 0:
                rows[:, col] = 2.5*np.tanh(5*np.sin(phase*.52))
            elif i == 1:
                rows[:, col] = 2.43*np.tanh(5*np.sin(phase*.52-.15)) + .08*np.sin(t*52)
            elif i == 2:
                rows[:, col] = .18*np.cos(phase*1.3) + .045*np.sin(t*64)
            else:
                raise IndexError(i)
    return rows
