/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

/**
 * @file
 * @ingroup propagation
 *
 * Prints the path loss of SmoothEarthPropagationLossModel next to Friis and two-ray ground over
 * distance, for a ground terminal and an elevated one (e.g. a drone). Beyond the radio horizon the
 * smooth-earth loss grows by tens of dB within a few kilometres, which the flat-earth models miss.
 *
 *   ./ns3 run "smooth-earth-propagation-loss-example --frequency=868e6 --h1=300 --h2=2"
 */

#include "ns3/command-line.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/smooth-earth-propagation-loss-model.h"

#include <iomanip>
#include <iostream>

using namespace ns3;

int
main(int argc, char* argv[])
{
    double frequency = 868e6;
    double h1 = 300;
    double h2 = 2;
    double maxDistance = 120e3;
    double step = 5e3;

    CommandLine cmd(__FILE__);
    cmd.AddValue("frequency", "Carrier frequency, Hz", frequency);
    cmd.AddValue("h1", "Height of the first terminal above ground, m", h1);
    cmd.AddValue("h2", "Height of the second terminal above ground, m", h2);
    cmd.AddValue("maxDistance", "Largest ground distance, m", maxDistance);
    cmd.AddValue("step", "Distance step, m", step);
    cmd.Parse(argc, argv);

    auto smooth = CreateObject<SmoothEarthPropagationLossModel>();
    smooth->SetAttribute("Frequency", DoubleValue(frequency));
    auto friis = CreateObject<FriisPropagationLossModel>();
    friis->SetFrequency(frequency);
    auto twoRay = CreateObject<TwoRayGroundPropagationLossModel>();
    twoRay->SetFrequency(frequency);

    auto a = CreateObject<ConstantPositionMobilityModel>();
    auto b = CreateObject<ConstantPositionMobilityModel>();
    a->SetPosition(Vector(0, 0, h1));

    std::cout << "# radio horizon " << smooth->GetHorizonDistance(h1, h2) / 1e3 << " km\n";
    std::cout << "# distance_km friis_db two_ray_db smooth_earth_db\n";
    std::cout << std::fixed << std::setprecision(1);
    for (double d = step; d <= maxDistance; d += step)
    {
        b->SetPosition(Vector(d, 0, h2));
        std::cout << d / 1e3 << ' ' << -friis->CalcRxPower(0, a, b) << ' '
                  << -twoRay->CalcRxPower(0, a, b) << ' ' << -smooth->CalcRxPower(0, a, b) << '\n';
    }
    return 0;
}
