"""ISA troposphere (U.S. Standard Atmosphere 1976 constants, valid 0-11 km)."""
import numpy as np

G0, R_AIR, T0, P0, LAPSE = 9.80665, 287.05287, 288.15, 101325.0, 0.0065


def isa(h):
    """T [K], p [Pa], rho [kg/m^3], a [m/s] at geopotential altitude h [m]."""
    T = T0 - LAPSE * h
    p = P0 * (T / T0) ** (G0 / (R_AIR * LAPSE))
    return T, p, p / (R_AIR * T), np.sqrt(1.4 * R_AIR * T)
