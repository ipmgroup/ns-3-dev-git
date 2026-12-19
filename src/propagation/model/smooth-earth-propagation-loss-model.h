/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#ifndef SMOOTH_EARTH_PROPAGATION_LOSS_MODEL_H
#define SMOOTH_EARTH_PROPAGATION_LOSS_MODEL_H

#include "propagation-loss-model.h"

namespace ns3
{

/**
 * @ingroup propagation
 * @brief Path loss over a smooth spherical earth: free space, ground reflection and diffraction.
 *
 * Positions are x, y = ground plane (distance along the earth surface) and z = antenna height above
 * ground; heights below 0.1 m are taken as 0.1 m. The earth has the effective radius k * 6371 km
 * (k = 4/3 for the standard atmosphere).
 *
 * Loss = free-space loss (straight-line distance) + excess loss A from three regions:
 *  - Line of sight, the path clears the earth bulge at the reflection point by at least
 *    h_req = 0.552 sqrt(d1 d2 lambda / d) (about 0.6 of the first Fresnel zone, ITU-R P.526-16
 *    sec. 3.2): spherical two-ray, A = -20 log10 |1 + D rho Gamma exp(-j 2 pi delta / lambda)|.
 *    Reflection point d1, d2 from the cubic of P.526-16 sec. 3.2, heights h1', h2' above the
 *    tangent plane there, divergence factor D, Fresnel reflection coefficient Gamma of the ground
 *    (permittivity, conductivity, polarisation), roughness factor
 *    rho = exp(-8 (pi sigma_h sin psi / lambda)^2) and the exact path difference delta of the
 *    direct and the reflected ray over the tangent plane.
 *  - Line of sight with 0 <= h < h_req: P.526-16 sec. 3.2 interpolates the smooth-earth diffraction
 *    loss A_h at grazing (modified earth radius) as (1 - h/h_req) A_h. That value assumes no
 *    ground-reflection interference, so this model returns the larger of it and the two-ray loss
 *    (a model choice, not part of P.526); a two-ray gain is kept in proportion to h/h_req so that
 *    the loss is continuous at h = h_req.
 *  - Beyond the radio horizon d >= sqrt(2 a_e) (sqrt(h1) + sqrt(h2)): smooth-earth diffraction of
 *    P.526-16 sec. 3.1.1 (F(X) + G(Y1) + G(Y2)).
 *
 * The diffraction part matches the P.526 implementation of pycraf 2.1 (used there for P.452)
 * within 0.01 dB on a flat profile. Terrain, clutter, tropospheric scatter, ducting and the surface
 * wave (ITU-R P.368, significant below about 30 MHz) are not modelled.
 *
 * @see ITU-R P.526-16 "Propagation by diffraction", ITU-R P.527 "Electrical characteristics of the
 * surface of the Earth".
 */
class SmoothEarthPropagationLossModel : public PropagationLossModel
{
  public:
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    /// Constructor
    SmoothEarthPropagationLossModel();

    // Delete copy constructor and assignment operator to avoid misuse
    SmoothEarthPropagationLossModel(const SmoothEarthPropagationLossModel&) = delete;
    SmoothEarthPropagationLossModel& operator=(const SmoothEarthPropagationLossModel&) = delete;

    /**
     * @brief Excess loss over free space.
     * @param groundDistance distance along the earth surface, m
     * @param h1 first antenna height above ground, m
     * @param h2 second antenna height above ground, m
     * @return excess loss in dB (negative = gain from the ground reflection)
     */
    double GetExcessLossDb(double groundDistance, double h1, double h2) const;

    /**
     * @brief Radio horizon distance sqrt(2 a_e) (sqrt(h1) + sqrt(h2)); heights below 0.1 m are
     * taken as 0.1 m, as in the loss computation.
     * @param h1 first antenna height above ground, m
     * @param h2 second antenna height above ground, m
     * @return distance, m
     */
    double GetHorizonDistance(double h1, double h2) const;

  private:
    double DoCalcRxPower(double txPowerDbm,
                         Ptr<MobilityModel> a,
                         Ptr<MobilityModel> b) const override;
    int64_t DoAssignStreams(int64_t stream) override;

    /**
     * @brief Smooth-earth diffraction loss over free space of ITU-R P.526-16 sec. 3.1.1.
     * @param groundDistance distance along the earth surface, m (> 0)
     * @param h1 first antenna height above ground, m (> 0)
     * @param h2 second antenna height above ground, m (> 0)
     * @param ae earth radius used by the formula, m
     * @return loss in dB
     */
    double GetDiffractionLossDb(double groundDistance, double h1, double h2, double ae) const;

    /**
     * @brief Two-ray excess loss over the sphere (negative = gain).
     * @param groundDistance distance along the earth surface, m (> 0)
     * @param h1 first antenna height above ground, m (> 0)
     * @param h2 second antenna height above ground, m (> 0)
     * @return loss in dB, or NaN if a terminal is below the tangent plane at the reflection point
     */
    double GetTwoRayLossDb(double groundDistance, double h1, double h2) const;

    /**
     * @brief Distances from each terminal to the specular reflection point (ITU-R P.526-16
     * sec. 3.2).
     * @param groundDistance distance along the earth surface, m (> 0)
     * @param h1 first antenna height above ground, m (> 0)
     * @param h2 second antenna height above ground, m (> 0)
     * @param [out] d1 distance from terminal 1, m
     * @param [out] d2 distance from terminal 2, m
     */
    void ReflectionPoint(double groundDistance, double h1, double h2, double& d1, double& d2) const;

    /**
     * @brief Effective earth radius k * 6371 km.
     * @return the effective earth radius, m
     */
    double EffectiveRadius() const;

    double m_frequency;    ///< Hz
    double m_kFactor;      ///< effective earth radius factor
    double m_permittivity; ///< relative permittivity of the ground
    double m_conductivity; ///< ground conductivity, S/m
    bool m_vertical;       ///< vertical polarisation
    double m_roughness;    ///< rms surface height, m
    double m_minDistance;  ///< below this ground distance the excess loss is 0, m
};

} // namespace ns3

#endif /* SMOOTH_EARTH_PROPAGATION_LOSS_MODEL_H */
