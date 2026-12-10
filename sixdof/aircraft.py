"""Aircraft data: North American Navion (general-aviation airplane).

Source: R. C. Nelson, "Flight Stability and Automatic Control", 2nd ed., Appendix B,
Table B.1 and Figure B.1 (data from Teper, STI TR 176-1, 1969, and Heffley & Jewell,
NASA CR-2144, 1972). Flight condition: sea level, M = 0.158. All derivatives per rad,
stability axes.

Data as printed (imperial) are converted to SI with exact conversion factors.

Note on Cn_beta: the scanned table consulted shows "-0.071". A negative Cn_beta means
static directional instability, which contradicts the Navion's flying qualities and the
sign conventions of the same table (Cn_r < 0, Cy_beta < 0 for a stable aircraft). It is
taken here as +0.071 (weathercock stable). This is flagged in the README.
"""
from dataclasses import dataclass

FT = 0.3048                 # m
LBF = 4.4482216152605       # N
SLUG_FT2 = 1.3558179483314  # kg m^2
G0 = 9.80665


@dataclass(frozen=True)
class Aircraft:
    name: str
    W: float      # weight [N]
    S: float      # wing area [m^2]
    b: float      # span [m]
    c: float      # mean chord [m]
    Ix: float
    Iy: float
    Iz: float
    Ixz: float
    # longitudinal (reference condition values and derivatives)
    CL0: float
    CD0_ref: float     # drag coefficient at the reference condition
    CLa: float
    CDa: float
    Cma: float
    CLadot: float
    Cmadot: float
    CLq: float
    Cmq: float
    CLde: float
    Cmde: float
    # lateral-directional
    CYb: float
    Clb: float
    Cnb: float
    Clp: float
    Cnp: float
    Clr: float
    Cnr: float
    Clda: float
    Cnda: float
    CYdr: float
    Cldr: float
    Cndr: float

    @property
    def m(self):
        return self.W / G0

    @property
    def K_polar(self):
        """Parabolic polar CD = CDp + K CL^2 chosen to reproduce both the reference CD
        and the tabulated CD_alpha:  dCD/dalpha = 2 K CL0 CLa = CDa."""
        return self.CDa / (2.0 * self.CL0 * self.CLa)

    @property
    def CDp(self):
        return self.CD0_ref - self.K_polar * self.CL0 ** 2


NAVION = Aircraft(
    name="Navion (Nelson Table B.1)",
    W=2750 * LBF, S=184 * FT ** 2, b=33.4 * FT, c=5.7 * FT,
    Ix=1048 * SLUG_FT2, Iy=3000 * SLUG_FT2, Iz=3530 * SLUG_FT2, Ixz=0.0,
    CL0=0.41, CD0_ref=0.05, CLa=4.44, CDa=0.33, Cma=-0.683, CLadot=0.0, Cmadot=-4.36,
    CLq=3.8, Cmq=-9.96, CLde=0.355, Cmde=-0.923,
    CYb=-0.564, Clb=-0.074, Cnb=+0.071, Clp=-0.410, Cnp=-0.0575, Clr=0.107, Cnr=-0.125,
    Clda=-0.134, Cnda=-0.0035, CYdr=0.157, Cldr=0.107, Cndr=-0.072,
)
