/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "lr20xx-rician-fading.h"

#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/uinteger.h"

#include <cmath>
#include <complex>
#include <numbers>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("Lr20xxRicianFading");
NS_OBJECT_ENSURE_REGISTERED(Lr20xxRicianFading);

namespace
{
/// Speed of light in vacuum, m/s
constexpr double SPEED_OF_LIGHT = 299792458.0;
/// 2 pi
constexpr double TWO_PI = 2.0 * std::numbers::pi;
} // namespace

TypeId
Lr20xxRicianFading::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::Lr20xxRicianFading")
            .SetParent<Object>()
            .SetGroupName("Lr20xx")
            .AddConstructor<Lr20xxRicianFading>()
            .AddAttribute("KFactor",
                          "Rician K factor in dB (LOS power over diffuse power); -100 = Rayleigh.",
                          DoubleValue(6.0),
                          MakeDoubleAccessor(&Lr20xxRicianFading::m_kDb),
                          MakeDoubleChecker<double>())
            .AddAttribute("Frequency",
                          "Carrier frequency in Hz (for the Doppler spread).",
                          DoubleValue(868e6),
                          MakeDoubleAccessor(&Lr20xxRicianFading::m_frequency),
                          MakeDoubleChecker<double>(1e6))
            .AddAttribute(
                "DopplerSpeed",
                "Speed in m/s for the Doppler spread; negative = relative speed of the nodes.",
                DoubleValue(-1.0),
                MakeDoubleAccessor(&Lr20xxRicianFading::m_speed),
                MakeDoubleChecker<double>())
            .AddAttribute("OscillatorCount",
                          "Number of sinusoids in the diffuse component.",
                          UintegerValue(32),
                          MakeUintegerAccessor(&Lr20xxRicianFading::m_oscillators),
                          MakeUintegerChecker<uint32_t>(4, 512));
    return tid;
}

Lr20xxRicianFading::Lr20xxRicianFading()
    : m_kDb(6.0),
      m_frequency(868e6),
      m_speed(-1.0),
      m_oscillators(32),
      m_uniform(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
}

void
Lr20xxRicianFading::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_links.clear();
    m_uniform = nullptr;
    Object::DoDispose();
}

int64_t
Lr20xxRicianFading::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    m_uniform->SetStream(stream);
    return 1;
}

double
Lr20xxRicianFading::GetDopplerHz(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const
{
    double v = m_speed >= 0 ? m_speed : a->GetRelativeSpeed(b);
    return v * m_frequency / SPEED_OF_LIGHT;
}

Time
Lr20xxRicianFading::GetCoherenceTime(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const
{
    double fd = GetDopplerHz(a, b);
    return fd > 0 ? Seconds(0.423 / fd) : Time::Max();
}

Lr20xxRicianFading::Link&
Lr20xxRicianFading::GetLink(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b)
{
    // reciprocal channel: one state per unordered pair
    auto key = std::make_pair(PeekPointer(a), PeekPointer(b));
    if (key.first > key.second)
    {
        std::swap(key.first, key.second);
    }
    auto it = m_links.find(key);
    if (it != m_links.end())
    {
        return it->second;
    }
    Link l;
    for (uint32_t i = 0; i < m_oscillators; i++)
    {
        l.cosAlpha.push_back(std::cos(m_uniform->GetValue(0, TWO_PI)));
        l.phase.push_back(m_uniform->GetValue(0, TWO_PI));
    }
    l.losPhase = m_uniform->GetValue(0, TWO_PI);
    return m_links.emplace(key, l).first->second;
}

double
Lr20xxRicianFading::GetGainDb(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b, Time t)
{
    Link& l = GetLink(a, b);
    double fd = GetDopplerHz(a, b);
    double ts = t.GetSeconds();
    double k = std::pow(10.0, m_kDb / 10.0);
    std::complex<double> diffuse(0, 0);
    for (uint32_t i = 0; i < l.cosAlpha.size(); i++)
    {
        double ph = TWO_PI * fd * l.cosAlpha[i] * ts + l.phase[i];
        diffuse += std::complex<double>(std::cos(ph), std::sin(ph));
    }
    diffuse /= std::sqrt(static_cast<double>(l.cosAlpha.size())); // unit mean power
    // LOS ray at the maximum Doppler (radial motion), random start phase; the phase uses the
    // absolute time, so the speed must be constant over the simulation (as with a
    // ConstantVelocityMobilityModel)
    double losPh = TWO_PI * fd * ts + l.losPhase;
    std::complex<double> los(std::cos(losPh), std::sin(losPh));
    std::complex<double> h = std::sqrt(k / (k + 1)) * los + std::sqrt(1 / (k + 1)) * diffuse;
    double p = std::norm(h);
    return 10.0 * std::log10(std::max(p, 1e-12));
}

} // namespace ns3
