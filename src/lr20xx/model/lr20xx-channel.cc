/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "lr20xx-channel.h"

#include "lr20xx-rician-fading.h"

#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("Lr20xxChannel");
NS_OBJECT_ENSURE_REGISTERED(Lr20xxChannel);

TypeId
Lr20xxChannel::GetTypeId()
{
    static TypeId tid = TypeId("ns3::Lr20xxChannel")
                            .SetParent<Object>()
                            .SetGroupName("Lr20xx")
                            .AddConstructor<Lr20xxChannel>();
    return tid;
}

Lr20xxChannel::Lr20xxChannel()
    : m_delay(CreateObject<ConstantSpeedPropagationDelayModel>())
{
    NS_LOG_FUNCTION(this);
}

void
Lr20xxChannel::DoDispose()
{
    NS_LOG_FUNCTION(this);
    // the radios and the channel point to each other; disposing the radios breaks the cycle
    for (const auto& phy : m_phys)
    {
        phy->Dispose();
    }
    m_phys.clear();
    m_loss = nullptr;
    m_delay = nullptr;
    m_fading = nullptr;
    Object::DoDispose();
}

void
Lr20xxChannel::Add(Ptr<Lr20xxPhy> phy)
{
    NS_LOG_FUNCTION(this << phy);
    if (m_phys.empty())
    {
        // there is no Node or NetDevice to dispose the radios: do it at Simulator::Destroy()
        Simulator::ScheduleDestroy(&Lr20xxChannel::Dispose, Ptr<Lr20xxChannel>(this));
    }
    m_phys.push_back(phy);
    phy->SetChannel(this);
}

void
Lr20xxChannel::SetPropagationLossModel(Ptr<PropagationLossModel> loss)
{
    NS_LOG_FUNCTION(this << loss);
    m_loss = loss;
}

void
Lr20xxChannel::SetPropagationDelayModel(Ptr<PropagationDelayModel> delay)
{
    NS_LOG_FUNCTION(this << delay);
    m_delay = delay;
}

void
Lr20xxChannel::SetFading(Ptr<Lr20xxRicianFading> fading)
{
    NS_LOG_FUNCTION(this << fading);
    m_fading = fading;
}

Ptr<Lr20xxRicianFading>
Lr20xxChannel::GetFading() const
{
    return m_fading;
}

double
Lr20xxChannel::GetMeanRxPowerDbm(Ptr<const Lr20xxPhy> tx, Ptr<const Lr20xxPhy> rx) const
{
    double p = tx->GetTxPowerDbm() + tx->GetAntennaGainDb() + rx->GetAntennaGainDb();
    if (m_loss)
    {
        p = m_loss->CalcRxPower(p, tx->GetMobility(), rx->GetMobility());
    }
    return p;
}

int64_t
Lr20xxChannel::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    int64_t used = 0;
    if (m_fading)
    {
        used += m_fading->AssignStreams(stream + used);
    }
    for (const auto& phy : m_phys)
    {
        used += phy->AssignStreams(stream + used);
    }
    if (m_loss)
    {
        used += m_loss->AssignStreams(stream + used);
    }
    if (m_delay)
    {
        used += m_delay->AssignStreams(stream + used);
    }
    return used;
}

void
Lr20xxChannel::Send(Ptr<Lr20xxPhy> sender, Ptr<Packet> packet, Time duration, double bandwidthHz)
{
    NS_LOG_FUNCTION(this << sender << packet << duration << bandwidthHz);
    for (const auto& rx : m_phys)
    {
        if (rx == sender)
        {
            continue;
        }
        Time delay =
            m_delay ? m_delay->GetDelay(sender->GetMobility(), rx->GetMobility()) : Time(0);
        Lr20xxSignal s;
        s.packet = packet;
        s.sender = sender->GetMobility();
        s.meanRxDbm = GetMeanRxPowerDbm(sender, rx);
        s.start = Simulator::Now() + delay;
        s.end = s.start + duration;
        s.mode = sender->GetMode();
        s.frequency = sender->GetFrequency();
        s.bandwidthHz = bandwidthHz;
        Simulator::Schedule(delay, &Lr20xxPhy::StartRx, rx, s);
    }
}

} // namespace ns3
