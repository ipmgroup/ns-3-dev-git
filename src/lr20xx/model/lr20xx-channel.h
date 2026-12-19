/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#ifndef LR20XX_CHANNEL_H
#define LR20XX_CHANNEL_H

#include "lr20xx-phy.h"

#include "ns3/object.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"

#include <vector>

namespace ns3
{

class Lr20xxRicianFading;

/**
 * @ingroup lr20xx
 * @brief Shared medium of LR20xx radios.
 *
 * Mean received power = transmit power + both antenna gains + the PropagationLossModel chain. Fast
 * fading (optional Lr20xxRicianFading) is applied by the receiving Lr20xxPhy per packet segment, so
 * it can change inside a long packet.
 *
 * The channel and its radios refer to each other. As there is no Node or NetDevice that would
 * dispose them, the channel disposes itself and its radios at Simulator::Destroy(); create a new
 * channel and new radios for each simulation run.
 */
class Lr20xxChannel : public Object
{
  public:
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    /// Constructor
    Lr20xxChannel();

    /**
     * @brief Attach a radio.
     * @param phy the radio
     */
    void Add(Ptr<Lr20xxPhy> phy);

    /**
     * @brief Set the mean path loss (no fast fading in this chain; without a model the received
     * power equals the transmit power plus the antenna gains).
     * @param loss propagation loss model chain
     */
    void SetPropagationLossModel(Ptr<PropagationLossModel> loss);

    /**
     * @brief Set the propagation delay.
     * @param delay propagation delay model
     */
    void SetPropagationDelayModel(Ptr<PropagationDelayModel> delay);

    /**
     * @brief Set the fast fading.
     * @param fading fading model (nullptr = none)
     */
    void SetFading(Ptr<Lr20xxRicianFading> fading);

    /**
     * @brief Get the fast fading.
     * @return the fading model or nullptr
     */
    Ptr<Lr20xxRicianFading> GetFading() const;

    /**
     * @brief Mean received power at a radio.
     * @param tx transmitter
     * @param rx receiver
     * @return power, dBm
     */
    double GetMeanRxPowerDbm(Ptr<const Lr20xxPhy> tx, Ptr<const Lr20xxPhy> rx) const;

    /**
     * @brief Assign fixed random variable streams to the fading, every attached radio, the path
     * loss model and the delay model, in this order.
     * @param stream first stream index
     * @return number of streams used
     */
    int64_t AssignStreams(int64_t stream);

    /**
     * @brief Deliver a transmission to every other radio.
     * @param sender transmitting radio
     * @param packet packet, or nullptr for a burst
     * @param duration time on air
     * @param bandwidthHz occupied bandwidth, Hz
     */
    void Send(Ptr<Lr20xxPhy> sender, Ptr<Packet> packet, Time duration, double bandwidthHz);

  protected:
    void DoDispose() override;

  private:
    std::vector<Ptr<Lr20xxPhy>> m_phys; ///< attached radios
    Ptr<PropagationLossModel> m_loss;   ///< mean path loss
    Ptr<PropagationDelayModel> m_delay; ///< propagation delay
    Ptr<Lr20xxRicianFading> m_fading;   ///< fast fading or nullptr
};

} // namespace ns3

#endif /* LR20XX_CHANNEL_H */
