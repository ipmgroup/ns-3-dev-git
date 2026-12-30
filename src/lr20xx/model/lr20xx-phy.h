/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#ifndef LR20XX_PHY_H
#define LR20XX_PHY_H

#include "lr20xx-phy-mode.h"

#include "ns3/callback.h"
#include "ns3/nstime.h"
#include "ns3/object.h"
#include "ns3/packet.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-callback.h"

#include <list>

namespace ns3
{

class MobilityModel;
class Lr20xxChannel;

/**
 * @ingroup lr20xx
 * @brief Result of one reception, handed to the receive callback and the Rx trace.
 */
struct Lr20xxRxInfo
{
    bool synced;         ///< preamble and sync word detected
    bool crcOk;          ///< synced, and payload and CRC received without error
    uint32_t byteErrors; ///< wrong payload bytes after demodulation (CRC bytes not counted)
    double meanRssiDbm;  ///< mean received power over the packet, dBm
    double minSinrDb;    ///< worst SINR over the packet segments, dB
};

/**
 * @ingroup lr20xx
 * @brief A signal on the air as seen by one receiver.
 */
struct Lr20xxSignal
{
    Ptr<Packet> packet;              ///< the packet (nullptr for an interferer burst)
    Ptr<const MobilityModel> sender; ///< transmitter position
    double meanRxDbm;                ///< received power without fast fading, dBm
    Time start;                      ///< arrival of the first bit
    Time end;                        ///< arrival of the last bit
    Lr20xxPhyMode mode;              ///< modulation of the signal
    double frequency;                ///< centre frequency, Hz
    double bandwidthHz;              ///< occupied bandwidth, Hz
};

/**
 * @ingroup lr20xx
 * @brief Half-duplex LR20xx transceiver (LoRa, FLRC or FSK) at packet level.
 *
 * Reception is decided when the last bit arrives. The packet is split into segments no longer than
 * MaxSegment; in each segment the signal and every overlapping signal get their own fast fading,
 * the SINR (interference treated as Gaussian noise, scaled by the spectral overlap) gives a bit
 * error rate from Lr20xxPhyMode (with the WaterfallSlope attribute), and each payload byte is drawn
 * wrong or right. An FLRC or FSK packet whose sync word has a bit error is reported as not
 * synchronised, and so is a LoRa packet unless four consecutive preamble symbols, and then every
 * sync word and start-of-frame symbol, have a symbol-averaged SINR within LockMargin of the
 * required SINR. The receiver reports the number of wrong bytes; whether they can be repaired (e.g.
 * by an application-layer code) is left to the user.
 *
 * The receiver locks to the first signal it can demodulate (Lr20xxPhyMode::CanReceive) whose
 * instantaneous power is above sensitivity - LockMargin; while it is locked or transmitting, later
 * packets are lost but still interfere. With CaptureThreshold >= 0 a later packet that it can also
 * demodulate and that arrives that many dB stronger takes the lock.
 */
class Lr20xxPhy : public Object
{
  public:
    /**
     * Receive callback.
     * The arguments are the received packet and the reception result.
     */
    using RxCallback = Callback<void, Ptr<Packet>, const Lr20xxRxInfo&>;

    /**
     * TracedCallback signature for the Rx trace.
     * @param packet the received packet
     * @param info reception result
     */
    using RxTracedCallback = void (*)(Ptr<const Packet> packet, const Lr20xxRxInfo& info);

    /**
     * @brief Get the type ID.
     * @return the object TypeId
     */
    static TypeId GetTypeId();

    /// Constructor
    Lr20xxPhy();
    /// Destructor
    ~Lr20xxPhy() override;

    /**
     * @brief Set the modem setting for transmit and receive.
     * @param mode the mode
     */
    void SetMode(const Lr20xxPhyMode& mode);

    /**
     * @brief Get the modem setting.
     * @return the mode
     */
    const Lr20xxPhyMode& GetMode() const;

    /**
     * @brief Set the position of this radio.
     * @param mobility the mobility model
     */
    void SetMobility(Ptr<MobilityModel> mobility);

    /**
     * @brief Get the position of this radio.
     * @return the mobility model
     */
    Ptr<MobilityModel> GetMobility() const;

    /**
     * @brief Attach to a channel (called by Lr20xxChannel::Add).
     * @param channel the channel
     */
    void SetChannel(Ptr<Lr20xxChannel> channel);

    /**
     * @brief Set the callback invoked for every locked reception.
     * @param cb the callback
     */
    void SetReceiveCallback(RxCallback cb);

    /**
     * @brief Transmit a packet now.
     * @param packet the packet; its size is the payload length
     * @return false if the radio is already transmitting
     */
    bool Send(Ptr<Packet> packet);

    /**
     * @brief Transmit a burst that carries no packet (an interferer); like Send(), it aborts a
     * reception in progress.
     * @param duration burst length
     * @param bandwidthHz occupied bandwidth, Hz
     * @return false if the radio is already transmitting
     */
    bool SendBurst(Time duration, double bandwidthHz);

    /**
     * @brief Get the transmit power.
     * @return transmit power at the antenna connector, dBm
     */
    double GetTxPowerDbm() const;

    /**
     * @brief Get the antenna gain.
     * @return antenna gain minus cable loss, dB
     */
    double GetAntennaGainDb() const;

    /**
     * @brief Get the centre frequency.
     * @return frequency, Hz
     */
    double GetFrequency() const;

    /**
     * @brief Start receiving a signal (called by the channel).
     * @param signal the arriving signal
     */
    void StartRx(const Lr20xxSignal& signal);

    /**
     * @brief Assign fixed random variable streams.
     * @param stream first stream index
     * @return number of streams used
     */
    int64_t AssignStreams(int64_t stream);

  protected:
    void DoDispose() override;

  private:
    /**
     * @brief Start a transmission (half duplex: aborts a reception in progress).
     * @param packet the packet, or nullptr for a burst
     * @param duration time on air
     * @param bandwidthHz occupied bandwidth, Hz
     * @return false if the radio is already transmitting
     */
    bool StartTx(Ptr<Packet> packet, Time duration, double bandwidthHz);

    /**
     * @brief Decide the reception of the locked signal at its last bit.
     * @param rxId number of the reception (ignored if the lock moved on since)
     */
    void EndRx(uint64_t rxId);

    /// End of the own transmission
    void EndTx();

    /**
     * @brief Received power of a signal including fast fading.
     * @param s the signal
     * @param t time
     * @return power, dBm
     */
    double InstantPowerDbm(const Lr20xxSignal& s, Time t) const;

    /**
     * @brief Share of an interferer's power that reaches the demodulator.
     * @param s the interfering signal
     * @return linear factor in (0, 1]
     */
    double OverlapFactor(const Lr20xxSignal& s) const;

    /// Forget signals that can no longer overlap a reception to be decided
    void Purge();

    Lr20xxPhyMode m_mode;              ///< modem setting
    Ptr<MobilityModel> m_mobility;     ///< position
    Ptr<Lr20xxChannel> m_channel;      ///< channel
    RxCallback m_rxCallback;           ///< receive callback
    double m_txPowerDbm;               ///< transmit power, dBm
    double m_antennaGainDb;            ///< antenna gain - cable loss, dB
    double m_noiseFigureDb;            ///< receiver noise figure, dB
    double m_frequency;                ///< centre frequency, Hz
    double m_lockMarginDb;             ///< detection margin below sensitivity, dB
    double m_acrDb;                    ///< adjacent channel rejection, dB (< 0: from the mode)
    double m_blockingDb;               ///< blocking rejection, dB (< 0: from the mode)
    double m_captureDb;                ///< capture threshold, dB (< 0: off)
    double m_slope;                    ///< waterfall slope of the BER curve (<= 0: from the mode)
    Time m_maxSegment;                 ///< longest reception segment
    bool m_transmitting;               ///< transmitting now
    bool m_locked;                     ///< receiving a packet now
    std::list<Lr20xxSignal> m_signals; ///< recent signals on the air
    std::list<Lr20xxSignal>::iterator m_lockedSignal; ///< the signal being received
    uint64_t m_rxId;                                  ///< number of the current reception
    Ptr<UniformRandomVariable> m_uniform;             ///< error draws
    TracedCallback<Ptr<const Packet>, const Lr20xxRxInfo&> m_rxTrace; ///< Rx trace
};

} // namespace ns3

#endif /* LR20XX_PHY_H */
