/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "smooth-earth-propagation-loss-model.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/mobility-model.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("SmoothEarthPropagationLossModel");
NS_OBJECT_ENSURE_REGISTERED(SmoothEarthPropagationLossModel);

namespace
{
constexpr double SPEED_OF_LIGHT = 299792458.0; ///< speed of light in vacuum, m/s
constexpr double EARTH_RADIUS = 6371e3;        ///< mean earth radius, m
constexpr double MIN_HEIGHT = 0.1;             ///< heights below this are taken as this, m
} // namespace

TypeId
SmoothEarthPropagationLossModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::SmoothEarthPropagationLossModel")
            .SetParent<PropagationLossModel>()
            .SetGroupName("Propagation")
            .AddConstructor<SmoothEarthPropagationLossModel>()
            .AddAttribute("Frequency",
                          "Carrier frequency, Hz (30 MHz to 30 GHz; the surface wave of lower "
                          "frequencies is not modelled).",
                          DoubleValue(868e6),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_frequency),
                          MakeDoubleChecker<double>(30e6, 30e9))
            .AddAttribute("KFactor",
                          "Effective earth radius factor (4/3 = standard atmosphere).",
                          DoubleValue(4.0 / 3.0),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_kFactor),
                          MakeDoubleChecker<double>(0.1))
            .AddAttribute("Permittivity",
                          "Relative permittivity of the ground (ITU-R P.527: average ground 15, "
                          "dry 3-7, sea 70-80).",
                          DoubleValue(15.0),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_permittivity),
                          MakeDoubleChecker<double>(1.0))
            .AddAttribute("Conductivity",
                          "Ground conductivity, S/m (average ground 0.005, sea 5).",
                          DoubleValue(0.005),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_conductivity),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("VerticalPolarization",
                          "Vertical (true) or horizontal polarisation.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&SmoothEarthPropagationLossModel::m_vertical),
                          MakeBooleanChecker())
            .AddAttribute("Roughness",
                          "Rms height of the ground irregularities, m (scales the reflected ray).",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_roughness),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("MinDistance",
                          "Ground distance below which only free-space loss is used, m.",
                          DoubleValue(1.0),
                          MakeDoubleAccessor(&SmoothEarthPropagationLossModel::m_minDistance),
                          MakeDoubleChecker<double>(0.0));
    return tid;
}

SmoothEarthPropagationLossModel::SmoothEarthPropagationLossModel()
    : m_frequency(868e6),
      m_kFactor(4.0 / 3.0),
      m_permittivity(15.0),
      m_conductivity(0.005),
      m_vertical(true),
      m_roughness(0.0),
      m_minDistance(1.0)
{
    NS_LOG_FUNCTION(this);
}

double
SmoothEarthPropagationLossModel::EffectiveRadius() const
{
    return m_kFactor * EARTH_RADIUS;
}

double
SmoothEarthPropagationLossModel::GetHorizonDistance(double h1, double h2) const
{
    return std::sqrt(2 * EffectiveRadius()) *
           (std::sqrt(std::max(h1, MIN_HEIGHT)) + std::sqrt(std::max(h2, MIN_HEIGHT)));
}

double
SmoothEarthPropagationLossModel::GetDiffractionLossDb(double groundDistance,
                                                      double h1,
                                                      double h2,
                                                      double ae) const
{
    NS_LOG_FUNCTION(this << groundDistance << h1 << h2 << ae);
    double d = groundDistance;
    // ITU-R P.526-16 sec. 3.1.1, distances in km, frequency in MHz
    double fm = m_frequency / 1e6;
    double aek = ae / 1e3;
    double dk = d / 1e3;
    double x = 18000 * m_conductivity / fm;
    double kh = 0.36 * std::pow(aek * fm, -1.0 / 3.0) *
                std::pow(std::pow(m_permittivity - 1, 2) + x * x, -0.25);
    double k = m_vertical ? kh * std::sqrt(m_permittivity * m_permittivity + x * x) : kh;
    double k2 = k * k;
    double beta = (1 + 1.6 * k2 + 0.67 * k2 * k2) / (1 + 4.5 * k2 + 1.53 * k2 * k2);
    double bigX = 2.188 * beta * std::pow(fm, 1.0 / 3.0) * std::pow(aek, -2.0 / 3.0) * dk;
    double fx = bigX >= 1.6 ? 11 + 10 * std::log10(bigX) - 17.6 * bigX
                            : -20 * std::log10(bigX) - 5.6488 * std::pow(bigX, 1.425);
    auto g = [&](double h) {
        double y = 9.575e-3 * beta * std::pow(fm, 2.0 / 3.0) * std::pow(aek, -1.0 / 3.0) * h;
        double b = beta * y;
        double gy = b > 2 ? 17.6 * std::sqrt(b - 1.1) - 5 * std::log10(b - 1.1) - 8
                          : 20 * std::log10(b + 0.1 * b * b * b);
        return std::max(gy, 2 + 20 * std::log10(k));
    };
    return -(fx + g(h1) + g(h2));
}

void
SmoothEarthPropagationLossModel::ReflectionPoint(double groundDistance,
                                                 double h1,
                                                 double h2,
                                                 double& d1,
                                                 double& d2) const
{
    double d = groundDistance;
    // ITU-R P.526-16 sec. 3.2 (also P.452): d1 = d/2 (1 + b)
    double ae = EffectiveRadius();
    double c = (h1 - h2) / (h1 + h2);
    double m = d * d / (4 * ae * (h1 + h2));
    double arg = 1.5 * c * std::sqrt(3 * m / std::pow(m + 1, 3));
    double b = 2 * std::sqrt((m + 1) / (3 * m)) *
               std::cos(M_PI / 3 + std::acos(std::clamp(arg, -1.0, 1.0)) / 3);
    d1 = d / 2 * (1 + b);
    d2 = d - d1;
}

double
SmoothEarthPropagationLossModel::GetTwoRayLossDb(double groundDistance, double h1, double h2) const
{
    NS_LOG_FUNCTION(this << groundDistance << h1 << h2);
    double d = groundDistance;
    double ae = EffectiveRadius();
    double lambda = SPEED_OF_LIGHT / m_frequency;
    double d1;
    double d2;
    ReflectionPoint(d, h1, h2, d1, d2);
    double h1p = h1 - d1 * d1 / (2 * ae);
    double h2p = h2 - d2 * d2 / (2 * ae);
    if (h1p <= 0 || h2p <= 0)
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    // rays over the tangent plane at the reflection point: exact lengths, also at short range and
    // high elevation, where the small-angle path difference 2 h1' h2' / d is off by a wavelength
    double direct = std::hypot(d, h1p - h2p);
    double reflected = std::hypot(d, h1p + h2p);
    double delta = reflected - direct;
    double psi = std::atan2(h1p + h2p, d); // grazing angle
    double div = 1.0 / std::sqrt(1 + 2 * d1 * d2 / (ae * d * std::tan(psi)));
    std::complex<double> eps(m_permittivity, -60 * lambda * m_conductivity);
    double s = std::sin(psi);
    std::complex<double> r = std::sqrt(eps - std::cos(psi) * std::cos(psi));
    std::complex<double> gamma = m_vertical ? (eps * s - r) / (eps * s + r) : (s - r) / (s + r);
    double rho = std::exp(-8 * std::pow(M_PI * m_roughness * s / lambda, 2));
    std::complex<double> a =
        1.0 + div * rho * (direct / reflected) * gamma *
                  std::exp(std::complex<double>(0, -2 * M_PI * delta / lambda));
    return -20 * std::log10(std::max(std::abs(a), 1e-6));
}

double
SmoothEarthPropagationLossModel::GetExcessLossDb(double groundDistance, double h1, double h2) const
{
    NS_LOG_FUNCTION(this << groundDistance << h1 << h2);
    double d = groundDistance;
    if (h1 < 0 || h2 < 0)
    {
        NS_LOG_WARN("antenna below ground (" << h1 << " / " << h2 << " m): taken as " << MIN_HEIGHT
                                             << " m");
    }
    h1 = std::max(h1, MIN_HEIGHT);
    h2 = std::max(h2, MIN_HEIGHT);
    // d <= 0 covers MinDistance = 0 (ReflectionPoint divides by d)
    if (d <= 0 || d < m_minDistance)
    {
        return 0.0;
    }
    double ae = EffectiveRadius();
    if (d >= GetHorizonDistance(h1, h2))
    {
        NS_LOG_LOGIC("beyond the radio horizon: smooth-earth diffraction");
        return GetDiffractionLossDb(d, h1, h2, ae);
    }
    double lambda = SPEED_OF_LIGHT / m_frequency;
    double d1;
    double d2;
    ReflectionPoint(d, h1, h2, d1, d2);
    // clearance of the straight path above the earth bulge at the reflection point
    double h = ((h1 - d1 * d1 / (2 * ae)) * d2 + (h2 - d2 * d2 / (2 * ae)) * d1) / d;
    double hreq = 0.552 * std::sqrt(d1 * d2 * lambda / d);
    double twoRay = GetTwoRayLossDb(d, h1, h2);
    if (std::isnan(twoRay))
    {
        twoRay = 0.0;
    }
    if (h >= hreq)
    {
        NS_LOG_LOGIC("line of sight, clearance " << h << " >= " << hreq << " m: two-ray");
        return twoRay;
    }
    double w = std::max(h, 0.0) / hreq;
    double aem = 0.5 * std::pow(d / (std::sqrt(h1) + std::sqrt(h2)), 2);
    double ah = std::max(GetDiffractionLossDb(d, h1, h2, aem), 0.0);
    NS_LOG_LOGIC("line of sight, clearance " << h << " < " << hreq
                                             << " m: P.526 interpolation or two-ray");
    // P.526 sec. 3.2 interpolation (1 - w) A_h assumes no ground-reflection interference; near
    // grazing the two-ray loss collapses (divergence -> 0), so the larger of the two is used. A
    // two-ray gain (negative loss) is kept in proportion to w, so that at w = 1 this is the two-ray
    // value and at the horizon (w = 0) the diffraction value: continuous at both borders.
    return std::max((1 - w) * ah + w * std::min(twoRay, 0.0), twoRay);
}

double
SmoothEarthPropagationLossModel::DoCalcRxPower(double txPowerDbm,
                                               Ptr<MobilityModel> a,
                                               Ptr<MobilityModel> b) const
{
    NS_LOG_FUNCTION(this << txPowerDbm << a << b);
    Vector pa = a->GetPosition();
    Vector pb = b->GetPosition();
    double dg = std::hypot(pa.x - pb.x, pa.y - pb.y);
    double d3 = std::max(std::hypot(dg, pa.z - pb.z), 1.0);
    double fspl = 20 * std::log10(4 * M_PI * d3 * m_frequency / SPEED_OF_LIGHT);
    double excess = GetExcessLossDb(dg, pa.z, pb.z);
    NS_LOG_DEBUG("ground distance " << dg << " m, heights " << pa.z << " / " << pb.z
                                    << " m, free space " << fspl << " dB, excess " << excess
                                    << " dB");
    return txPowerDbm - fspl - excess;
}

int64_t
SmoothEarthPropagationLossModel::DoAssignStreams(int64_t)
{
    return 0;
}

} // namespace ns3
