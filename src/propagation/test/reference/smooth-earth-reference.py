#!/usr/bin/env python3
#
# Copyright (c) 2026 IPM Group
#
# SPDX-License-Identifier: GPL-2.0-only
#
# Author: ka ru <ipm.grp@googlemail.com>
#
"""Reference values for smooth-earth-propagation-loss-model-test-suite.cc.

1. Smooth-earth diffraction loss over free space (ITU-R P.526-16) on a flat height profile,
   computed with the independent P.526 implementation of pycraf
   (https://github.com/bwinkel/pycraf, used there for ITU-R P.452):
   pycraf.pathprof.loss_diffraction(...)[1] (L_dsph). Effective earth radius factor 4/3
   (delta_N = 39.25), ground relative permittivity 22, conductivity 0.003 S/m (pycraf's fixed
   values), receiver at 2 m.

2. Beyond-horizon P.526-16 sec. 3.1.1 loss for other grounds and frequencies (sea water, 30 MHz),
   which PathProp cannot set: pycraf 2.1's spherical-earth helper _L_dft_helper (a cdef function
   in pycraf/pathprof/cyprop.pyx, about lines 1547-1608), transcribed below with its units
   (frequency in GHz, distances and radius in km).

    pip install pycraf
    python3 smooth-earth-reference.py
"""

import math

import astropy.units as u
import numpy as np
from pycraf import pathprof

print("// frequency Hz, polarization (0 H, 1 V), h1 m, h2 m, distance m, loss dB")
for pol in (0, 1):
    for f in (868e6, 2440e6):
        for h1 in (100.0, 300.0):
            for dkm in (30, 40, 60, 80, 100):
                d = np.linspace(0, dkm, int(dkm * 10) + 1)
                pp = pathprof.PathProp(
                    f * u.Hz,
                    293 * u.K,
                    1013 * u.hPa,
                    0 * u.deg,
                    0 * u.deg,
                    0 * u.deg,
                    0 * u.deg,
                    h1 * u.m,
                    2 * u.m,
                    100 * u.m,
                    50 * u.percent,
                    hprof_dists=d * u.km,
                    hprof_heights=np.zeros_like(d) * u.m,
                    hprof_bearing=0 * u.deg,
                    hprof_backbearing=180 * u.deg,
                    delta_N=39.25 * u.dimensionless_unscaled / u.km,
                    N0=325 * u.dimensionless_unscaled,
                    generic_heights=True,
                    polarization=pol,
                )
                loss = pathprof.loss_diffraction(pp)[1].value
                print(f"{{{f:.0f}, {pol}, {h1:.0f}, 2, {dkm * 1000}, {loss:.2f}}},")


def l_dft(a_km, d_km, f_ghz, h_te, h_re, pol, eps_r, sigma):
    """pycraf cyprop.pyx _L_dft_helper (P.526-16 sec. 3.1.1), loss relative to free space, dB."""
    k = 0.036 * (a_km * f_ghz) ** (-1 / 3) * ((eps_r - 1) ** 2 + (18 * sigma / f_ghz) ** 2) ** -0.25
    if pol == 1:
        k *= (eps_r**2 + (18 * sigma / f_ghz) ** 2) ** 0.5
    k2 = k * k
    k4 = k2 * k2
    beta = (1 + 1.6 * k2 + 0.67 * k4) / (1 + 4.5 * k2 + 1.53 * k4)
    x = 21.88 * beta * (f_ghz / a_km**2) ** (1 / 3) * d_km
    y = 0.9575 * beta * (f_ghz**2 / a_km) ** (1 / 3)
    f_x = (
        11 + 10 * math.log10(x) - 17.6 * x if x >= 1.6 else -20 * math.log10(x) - 5.6488 * x**1.425
    )

    def g(yy):
        b = beta * yy
        res = (
            17.6 * math.sqrt(b - 1.1) - 5 * math.log10(b - 1.1) - 8
            if b > 2
            else 20 * math.log10(b + 0.1 * b**3)
        )
        return max(res, 2 + 20 * math.log10(k))

    return -f_x - g(y * h_te) - g(y * h_re)


print("// frequency Hz, polarization, h1 m, h2 m, distance m, permittivity, conductivity, loss dB")
ae_km = 4 / 3 * 6371
for f, pol, h1, h2, dkm, eps, sig in (
    (868e6, 1, 300, 2, 100, 70, 5),
    (868e6, 0, 300, 2, 100, 70, 5),
    (30e6, 1, 50, 50, 80, 70, 5),
    (30e6, 1, 50, 50, 80, 15, 0.005),
    (30e6, 0, 50, 50, 80, 15, 0.005),
    (5.8e9, 0, 1000, 5, 200, 15, 0.005),
):
    loss = l_dft(ae_km, dkm, f / 1e9, h1, h2, pol, eps, sig)
    print(f"{{{f:.0f}, {pol}, {h1}, {h2}, {dkm * 1000}, {eps}, {sig}, {loss:.3f}}},")
