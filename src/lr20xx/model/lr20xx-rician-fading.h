/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#ifndef LR20XX_RICIAN_FADING_H
#define LR20XX_RICIAN_FADING_H

#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"

#include <map>
#include <utility>
#include <vector>

namespace ns3
{

class MobilityModel;

/**
 * @ingroup lr20xx
 * @brief Time-correlated Rician fast fading for a moving link.
 *
 * The diffuse part is a Clarke/Jakes sum of sinusoids (OscillatorCount random arrival angles and
 * phases per link) with maximum Doppler f_d = v * f / c, v being the relative speed of the two
 * nodes (or the DopplerSpeed attribute when it is set). The line-of-sight part has power
 * K / (K + 1); the mean power gain is 1. A very small K gives Rayleigh fading. Unlike
 * NakagamiPropagationLossModel, which draws an independent value on every call, consecutive packets
 * see a correlated channel, so a fade lasts about 0.4 / f_d and hits a run of packets.
 *
 * The phases are 2 pi f_d t with the absolute time t, so the speed must be constant over the
 * simulation. The LOS ray has the full Doppler shift f_d (radial motion). When both nodes move,
 * f_d is computed from their relative speed, not from the double-Clarke mobile-to-mobile spectrum.
 */
class Lr20xxRicianFading : public Object
{
  public:
    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    /// Constructor
    Lr20xxRicianFading();

    /**
     * @brief Power gain of the link at time t.
     * @param a one end
     * @param b the other end
     * @param t time
     * @return gain in dB (mean linear power gain 1)
     */
    double GetGainDb(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b, Time t);

    /**
     * @brief Coherence time 0.423 / f_d of the link (Time::Max() when f_d is 0).
     * @param a one end
     * @param b the other end
     * @return coherence time
     */
    Time GetCoherenceTime(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const;

    /**
     * @brief Assign a fixed random variable stream.
     * @param stream first stream index
     * @return number of streams used
     */
    int64_t AssignStreams(int64_t stream);

  protected:
    void DoDispose() override;

  private:
    /// Per-link sum-of-sinusoids state.
    struct Link
    {
        std::vector<double> cosAlpha; ///< cosine of the arrival angles
        std::vector<double> phase;    ///< initial phases
        double losPhase;              ///< LOS phase offset
    };

    /**
     * @brief Maximum Doppler shift of the link.
     * @param a one end
     * @param b the other end
     * @return f_d, Hz
     */
    double GetDopplerHz(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b) const;

    /**
     * @brief State of a link (created on first use; one per unordered pair).
     * @param a one end
     * @param b the other end
     * @return the state
     */
    Link& GetLink(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b);

    double m_kDb;                         ///< Rician K factor, dB
    double m_frequency;                   ///< carrier frequency, Hz
    double m_speed;                       ///< Doppler speed override, m/s (< 0: from mobility)
    uint32_t m_oscillators;               ///< sinusoids per link
    Ptr<UniformRandomVariable> m_uniform; ///< angle and phase draws
    std::map<std::pair<const MobilityModel*, const MobilityModel*>, Link>
        m_links; ///< per-link state
};

} // namespace ns3

#endif /* LR20XX_RICIAN_FADING_H */
