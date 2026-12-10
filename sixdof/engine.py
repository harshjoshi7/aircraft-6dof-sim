"""Engine and propeller thrust, identical to web/js/physics.js (ENGINE, thrust()).

Used only by the closed-loop (autothrottle) simulations; the open-loop verification cases
keep the constant trim thrust of the Nelson reference condition. ASSUMED values (not from
Nelson): Continental E-185 take-off rating 205 hp, propeller efficiency 0.80, static-thrust
cap 2900 N. Thrust = min(throttle T_static sigma, eta P throttle lapse / max(V, 1)) with the
Gagg-Ferrar power lapse sigma - (1 - sigma)/7.55.
"""
P_SHAFT = 205 * 745.7      # W
ETA_PROP = 0.80
T_STATIC = 2900.0          # N


def thrust(throttle, V, rho):
    sigma = rho / 1.225
    lapse = max(0.0, sigma - (1 - sigma) / 7.55)
    P = throttle * P_SHAFT * lapse
    return min(throttle * T_STATIC * sigma, ETA_PROP * P / max(V, 1.0))
