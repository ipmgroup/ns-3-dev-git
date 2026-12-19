/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/smooth-earth-propagation-loss-model.h"
#include "ns3/test.h"

#include <algorithm>
#include <cmath>
#include <complex>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("SmoothEarthPropagationLossModelTest");

/**
 * @ingroup propagation-tests
 *
 * @brief Excess loss against the ITU-R P.526-16 smooth-earth diffraction of pycraf 2.1.
 *
 * Reference values: src/propagation/test/reference/smooth-earth-reference.py. Points where P.526
 * gives 0 dB (path clearance of at least about 0.6 of the first Fresnel zone) are skipped. Beyond
 * the radio horizon the model is the P.526 formula itself (tolerance 0.05 dB), also checked for sea
 * water, 30 MHz and 5.8 GHz. Inside the horizon, with less clearance, the model takes the larger of
 * the P.526 interpolation and the spherical two-ray loss; at these points the two-ray loss is the
 * larger one, so they check the order of magnitude only (tolerance 2 dB).
 */
class SmoothEarthReferenceTestCase : public TestCase
{
  public:
    SmoothEarthReferenceTestCase()
        : TestCase("Smooth earth against P.526 reference values")
    {
    }

  private:
    void DoRun() override
    {
        /// One reference point.
        struct Ref
        {
            double f;    ///< frequency, Hz
            int pol;     ///< 0 horizontal, 1 vertical
            double h1;   ///< height, m
            double h2;   ///< height, m
            double d;    ///< ground distance, m
            double loss; ///< excess loss over free space, dB
        };

        const Ref refs[] = {
            {868000000, 0, 100, 2, 30000, 16.15},   {868000000, 0, 100, 2, 40000, 22.08},
            {868000000, 0, 100, 2, 60000, 37.69},   {868000000, 0, 100, 2, 80000, 54.09},
            {868000000, 0, 100, 2, 100000, 70.77},  {868000000, 0, 300, 2, 30000, 4.47},
            {868000000, 0, 300, 2, 40000, 8.47},    {868000000, 0, 300, 2, 60000, 16.13},
            {868000000, 0, 300, 2, 80000, 28.03},   {868000000, 0, 300, 2, 100000, 44.71},
            {2440000000, 0, 100, 2, 30000, 8.30},   {2440000000, 0, 100, 2, 40000, 15.54},
            {2440000000, 0, 100, 2, 60000, 37.25},  {2440000000, 0, 100, 2, 80000, 60.91},
            {2440000000, 0, 100, 2, 100000, 84.84}, {2440000000, 0, 300, 2, 30000, 0.00},
            {2440000000, 0, 300, 2, 40000, 0.00},   {2440000000, 0, 300, 2, 60000, 8.59},
            {2440000000, 0, 300, 2, 80000, 24.43},  {2440000000, 0, 300, 2, 100000, 48.36},
            {868000000, 1, 100, 2, 30000, 16.15},   {868000000, 1, 100, 2, 40000, 22.08},
            {868000000, 1, 100, 2, 60000, 37.69},   {868000000, 1, 100, 2, 80000, 54.09},
            {868000000, 1, 100, 2, 100000, 70.76},  {868000000, 1, 300, 2, 30000, 4.47},
            {868000000, 1, 300, 2, 40000, 8.47},    {868000000, 1, 300, 2, 60000, 16.14},
            {868000000, 1, 300, 2, 80000, 28.04},   {868000000, 1, 300, 2, 100000, 44.71},
            {2440000000, 1, 100, 2, 30000, 8.31},   {2440000000, 1, 100, 2, 40000, 15.54},
            {2440000000, 1, 100, 2, 60000, 37.25},  {2440000000, 1, 100, 2, 80000, 60.90},
            {2440000000, 1, 100, 2, 100000, 84.84}, {2440000000, 1, 300, 2, 30000, 0.00},
            {2440000000, 1, 300, 2, 40000, 0.00},   {2440000000, 1, 300, 2, 60000, 8.59},
            {2440000000, 1, 300, 2, 80000, 24.43},  {2440000000, 1, 300, 2, 100000, 48.36},
        };
        for (const auto& r : refs)
        {
            if (r.loss == 0)
            {
                // the path clears 0.6 of the first Fresnel zone: P.526 gives no diffraction loss,
                // and the model returns the two-ray ripple instead (checked in the other test case)
                continue;
            }
            auto m = CreateObject<SmoothEarthPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(r.f));
            m->SetAttribute("Permittivity", DoubleValue(22.0));
            m->SetAttribute("Conductivity", DoubleValue(0.003));
            m->SetAttribute("VerticalPolarization", BooleanValue(r.pol == 1));
            double tol = r.d >= m->GetHorizonDistance(r.h1, r.h2) ? 0.05 : 2.0;
            double loss = m->GetExcessLossDb(r.d, r.h1, r.h2);
            NS_LOG_INFO("f " << r.f << " pol " << r.pol << " h1 " << r.h1 << " d " << r.d
                             << " loss " << loss << " ref " << r.loss);
            NS_TEST_EXPECT_MSG_EQ_TOL(loss,
                                      r.loss,
                                      tol,
                                      "f " << r.f / 1e6 << " MHz, h1 " << r.h1 << " m, d " << r.d
                                           << " m");
        }

        /// Beyond-horizon reference point with its own ground.
        struct GroundRef
        {
            double f;     ///< frequency, Hz
            int pol;      ///< 0 horizontal, 1 vertical
            double h1;    ///< height, m
            double h2;    ///< height, m
            double d;     ///< ground distance, m
            double eps;   ///< relative permittivity
            double sigma; ///< conductivity, S/m
            double loss;  ///< excess loss over free space, dB
        };

        const GroundRef grounds[] = {
            {868000000, 1, 300, 2, 100000, 70, 5, 44.706},
            {868000000, 0, 300, 2, 100000, 70, 5, 44.712},
            {30000000, 1, 50, 50, 80000, 70, 5, 22.705},
            {30000000, 1, 50, 50, 80000, 15, 0.005, 36.317},
            {30000000, 0, 50, 50, 80000, 15, 0.005, 36.295},
            {5800000000, 0, 1000, 5, 200000, 15, 0.005, 113.601},
        };
        for (const auto& r : grounds)
        {
            auto m = CreateObject<SmoothEarthPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(r.f));
            m->SetAttribute("Permittivity", DoubleValue(r.eps));
            m->SetAttribute("Conductivity", DoubleValue(r.sigma));
            m->SetAttribute("VerticalPolarization", BooleanValue(r.pol == 1));
            NS_TEST_EXPECT_MSG_EQ_TOL(m->GetExcessLossDb(r.d, r.h1, r.h2),
                                      r.loss,
                                      0.01,
                                      "f " << r.f / 1e6 << " MHz, eps " << r.eps << ", sigma "
                                           << r.sigma << ", pol " << r.pol);
        }
    }
};

/**
 * @ingroup propagation-tests
 *
 * @brief Two-ray region over an (almost) flat earth against the closed form, the Brewster angle of
 * vertical polarisation and the roughness factor.
 *
 * With KFactor = 1000 the earth is flat for a 1 km path (divergence factor 1, reflection point
 * d h1 / (h1 + h2)), so the excess loss is -20 log10 |1 + (r_d / r_r) Gamma exp(-j k (r_r - r_d))|
 * with the ray lengths r_d, r_r over the plane.
 */
class SmoothEarthTwoRayTestCase : public TestCase
{
  public:
    SmoothEarthTwoRayTestCase()
        : TestCase("Smooth earth two-ray region")
    {
    }

  private:
    void DoRun() override
    {
        const double f = 868e6;
        const double lambda = 299792458.0 / f;
        const double eps = 15.0;
        const double d = 1000.0;
        // grazing angle equal to the Brewster angle of a lossless ground: tan(psi) = 1 / sqrt(eps)
        const double h = d / std::sqrt(eps) / 2;
        auto make = [&](bool vertical, double roughness) {
            auto m = CreateObject<SmoothEarthPropagationLossModel>();
            m->SetAttribute("Frequency", DoubleValue(f));
            m->SetAttribute("KFactor", DoubleValue(1000.0));
            m->SetAttribute("Permittivity", DoubleValue(eps));
            m->SetAttribute("Conductivity", DoubleValue(0.0));
            m->SetAttribute("VerticalPolarization", BooleanValue(vertical));
            m->SetAttribute("Roughness", DoubleValue(roughness));
            return m;
        };
        // vertical polarisation at the Brewster angle: no reflected wave
        NS_TEST_EXPECT_MSG_EQ_TOL(make(true, 0)->GetExcessLossDb(d, h, h),
                                  0.0,
                                  0.01,
                                  "Brewster angle");
        // horizontal polarisation: closed form over a plane
        for (double h2 : {2.0, 30.0, h})
        {
            double h1 = h;
            double rd = std::hypot(d, h1 - h2);
            double rr = std::hypot(d, h1 + h2);
            double s = (h1 + h2) / rr;
            double root = std::sqrt(eps - (1 - s * s));
            double gamma = (s - root) / (s + root);
            double ph = 2 * M_PI * (rr - rd) / lambda;
            double re = 1 + rd / rr * gamma * std::cos(ph);
            double im = -rd / rr * gamma * std::sin(ph);
            double expected = -10 * std::log10(re * re + im * im);
            NS_TEST_EXPECT_MSG_EQ_TOL(make(false, 0)->GetExcessLossDb(d, h1, h2),
                                      expected,
                                      0.05,
                                      "horizontal, h2 " << h2 << " m");
        }
        // Lossy ground, both polarisations. The closed form above re-derives the model's formula;
        // here the expected value is computed in the opposite time convention (exp(-j w t):
        // eps = eps_r + j 60 lambda sigma, phase factor exp(+j k delta)). The physical result is
        // the same, so a sign flip of only one of the two terms in the model is caught.
        for (bool vertical : {false, true})
        {
            const double sigma = 0.05;
            const double h1 = h;
            const double h2 = 10.0;
            double rd = std::hypot(d, h1 - h2);
            double rr = std::hypot(d, h1 + h2);
            double s = (h1 + h2) / rr;
            std::complex<double> e(eps, 60 * lambda * sigma);
            std::complex<double> root = std::sqrt(e - (1 - s * s));
            std::complex<double> gamma =
                vertical ? (e * s - root) / (e * s + root) : (s - root) / (s + root);
            std::complex<double> total =
                1.0 +
                rd / rr * gamma * std::exp(std::complex<double>(0, 2 * M_PI * (rr - rd) / lambda));
            double expected = -20 * std::log10(std::abs(total));
            auto m = make(vertical, 0);
            m->SetAttribute("Conductivity", DoubleValue(sigma));
            NS_TEST_EXPECT_MSG_EQ_TOL(m->GetExcessLossDb(d, h1, h2),
                                      expected,
                                      0.05,
                                      "lossy ground, vertical " << vertical);
        }

        // a ground much rougher than the wavelength reflects nothing coherently
        NS_TEST_EXPECT_MSG_EQ_TOL(make(false, 10.0)->GetExcessLossDb(d, h, 2.0),
                                  0.0,
                                  0.01,
                                  "rough ground");
    }
};

/**
 * @ingroup propagation-tests
 *
 * @brief Continuity at the region borders, monotonic loss beyond the horizon, two-ray bounds and
 * the received power through the PropagationLossModel interface.
 */
class SmoothEarthConsistencyTestCase : public TestCase
{
  public:
    SmoothEarthConsistencyTestCase()
        : TestCase("Smooth earth consistency")
    {
    }

  private:
    void DoRun() override
    {
        auto m = CreateObject<SmoothEarthPropagationLossModel>();
        double dh = m->GetHorizonDistance(300, 2);
        // sqrt(2 * 4/3 * 6371 km) * (sqrt(300) + sqrt(2)) = 77.2 km
        NS_TEST_EXPECT_MSG_EQ_TOL(dh, 77.19e3, 50, "radio horizon 300 m / 2 m");
        NS_TEST_EXPECT_MSG_EQ_TOL(m->GetExcessLossDb(dh - 1, 300, 2),
                                  m->GetExcessLossDb(dh + 1, 300, 2),
                                  0.5,
                                  "continuous at the horizon");
        double prev = m->GetExcessLossDb(dh, 300, 2);
        for (double d = dh + 1000; d < dh + 50e3; d += 1000)
        {
            double l = m->GetExcessLossDb(d, 300, 2);
            NS_TEST_EXPECT_MSG_GT(l, prev, "monotonic beyond the horizon at " << d << " m");
            prev = l;
        }
        // short range, large clearance: the ground reflection adds at most 6 dB, and nulls exist
        double minL = 1e9;
        double maxL = -1e9;
        for (double d = 500; d < 5000; d += 10)
        {
            double l = m->GetExcessLossDb(d, 300, 2);
            minL = std::min(minL, l);
            maxL = std::max(maxL, l);
        }
        NS_TEST_EXPECT_MSG_GT(minL, -6.03, "reflection gain at most 6 dB");
        NS_TEST_EXPECT_MSG_GT(maxL, 5.0, "two-ray nulls present");

        // no jump where the two-ray region meets the P.526 interpolation (h = h_req) or the horizon
        double maxStep = 0;
        prev = m->GetExcessLossDb(15e3, 300, 2);
        for (double d = 15e3 + 10; d < dh + 5e3; d += 10)
        {
            double l = m->GetExcessLossDb(d, 300, 2);
            maxStep = std::max(maxStep, std::abs(l - prev));
            prev = l;
        }
        NS_TEST_EXPECT_MSG_LT(maxStep, 0.3, "largest step over 10 m between 15 km and the horizon");

        // co-located on the ground plane (ground distance 0) with MinDistance 0: free space only
        auto m0 = CreateObject<SmoothEarthPropagationLossModel>();
        m0->SetAttribute("MinDistance", DoubleValue(0.0));
        NS_TEST_EXPECT_MSG_EQ(m0->GetExcessLossDb(0.0, 10, 10), 0.0, "ground distance 0");

        // CalcRxPower = tx - free space (3D distance) - excess loss (ground distance)
        auto a = CreateObject<ConstantPositionMobilityModel>();
        auto b = CreateObject<ConstantPositionMobilityModel>();
        a->SetPosition(Vector(0, 0, 2));
        b->SetPosition(Vector(90e3, 0, 300));
        double d3 = std::hypot(90e3, 298.0);
        double fspl = 20 * std::log10(4 * M_PI * d3 * 868e6 / 299792458.0);
        NS_TEST_EXPECT_MSG_EQ_TOL(m->CalcRxPower(20, a, b),
                                  20 - fspl - m->GetExcessLossDb(90e3, 2, 300),
                                  1e-9,
                                  "CalcRxPower");
        // reciprocal
        NS_TEST_EXPECT_MSG_EQ_TOL(m->CalcRxPower(20, a, b),
                                  m->CalcRxPower(20, b, a),
                                  1e-9,
                                  "reciprocal");
    }
};

/**
 * @ingroup propagation-tests
 *
 * @brief SmoothEarthPropagationLossModel test suite.
 */
class SmoothEarthPropagationLossModelTestSuite : public TestSuite
{
  public:
    SmoothEarthPropagationLossModelTestSuite()
        : TestSuite("smooth-earth-propagation-loss-model", Type::UNIT)
    {
        AddTestCase(new SmoothEarthReferenceTestCase, TestCase::Duration::QUICK);
        AddTestCase(new SmoothEarthTwoRayTestCase, TestCase::Duration::QUICK);
        AddTestCase(new SmoothEarthConsistencyTestCase, TestCase::Duration::QUICK);
    }
};

/// Static variable for test initialization
static SmoothEarthPropagationLossModelTestSuite g_smoothEarthTestSuite;
