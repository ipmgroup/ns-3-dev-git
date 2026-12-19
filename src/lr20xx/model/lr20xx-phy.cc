/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "lr20xx-phy.h"

#include "lr20xx-channel.h"
#include "lr20xx-rician-fading.h"

#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/mobility-model.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("Lr20xxPhy");
NS_OBJECT_ENSURE_REGISTERED(Lr20xxPhy);

namespace
{
/**
 * Convert a power level.
 * @param dbm power, dBm
 * @return power, mW
 */
double
DbmToMw(double dbm)
{
    return std::pow(10.0, dbm / 10.0);
}

/// LoRa preamble symbols that must be detected (a receiver needs only a few of them)
constexpr uint32_t LORA_DETECT_SYMBOLS = 4;
} // namespace

TypeId
Lr20xxPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::Lr20xxPhy")
            .SetParent<Object>()
            .SetGroupName("Lr20xx")
            .AddConstructor<Lr20xxPhy>()
            .AddAttribute("TxPower",
                          "Transmit power at the antenna connector in dBm (after any external PA).",
                          DoubleValue(22.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_txPowerDbm),
                          MakeDoubleChecker<double>())
            .AddAttribute("AntennaGain",
                          "Antenna gain minus cable loss in dB, used for transmit and receive.",
                          DoubleValue(2.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_antennaGainDb),
                          MakeDoubleChecker<double>())
            .AddAttribute("NoiseFigure",
                          "Receiver noise figure in dB (sets the noise floor; the datasheet "
                          "sensitivity is kept for a lone signal).",
                          DoubleValue(4.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_noiseFigureDb),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("Frequency",
                          "Centre frequency in Hz.",
                          DoubleValue(868e6),
                          MakeDoubleAccessor(&Lr20xxPhy::m_frequency),
                          MakeDoubleChecker<double>(1e6))
            .AddAttribute("LockMargin",
                          "A packet is detected when its power at the start is above sensitivity "
                          "minus this margin, dB. For LoRa, the SINR averaged over a symbol must "
                          "also stay above the required SINR minus this margin for four "
                          "consecutive preamble symbols and then every sync word and "
                          "start-of-frame symbol.",
                          DoubleValue(3.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_lockMarginDb),
                          MakeDoubleChecker<double>())
            .AddAttribute("AdjacentChannelRejection",
                          "Rejection of the part of an interferer's spectrum outside the channel, "
                          "for a centre offset below 1 MHz, dB. Negative: the datasheet-based "
                          "value of the mode (Lr20xxPhyMode::GetAdjacentChannelRejectionDb).",
                          DoubleValue(-1.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_acrDb),
                          MakeDoubleChecker<double>())
            .AddAttribute("BlockingRejection",
                          "Rejection of an interferer at a centre offset of 1 MHz or more, dB. "
                          "Negative: the datasheet-based value of the mode "
                          "(Lr20xxPhyMode::GetBlockingRejectionDb).",
                          DoubleValue(-1.0),
                          MakeDoubleAccessor(&Lr20xxPhy::m_blockingDb),
                          MakeDoubleChecker<double>())
            .AddAttribute(
                "CaptureThreshold",
                "While locked, switch to a later packet of the same mode that arrives this "
                "many dB stronger (re-sync on its preamble); negative = never.",
                DoubleValue(-1.0),
                MakeDoubleAccessor(&Lr20xxPhy::m_captureDb),
                MakeDoubleChecker<double>())
            .AddAttribute(
                "WaterfallSlope",
                "Steepness of the bit error curve around the sensitivity: the SINR "
                "margin is multiplied by this factor before the BPSK curve is evaluated "
                "(1 gives uncoded BPSK). Zero or negative (the default): the value measured "
                "on an LR2021 for the modulation (Lr20xxPhyMode::GetWaterfallSlope: FLRC "
                "0.6, LoRa 1.4; FSK 1, not measured). The PER at the sensitivity does not "
                "depend on it.",
                DoubleValue(-1.0),
                MakeDoubleAccessor(&Lr20xxPhy::m_slope),
                MakeDoubleChecker<double>())
            .AddAttribute("MaxSegment",
                          "Longest packet segment with constant fading and interference.",
                          TimeValue(MicroSeconds(500)),
                          MakeTimeAccessor(&Lr20xxPhy::m_maxSegment),
                          MakeTimeChecker(MicroSeconds(10)))
            .AddTraceSource("Rx",
                            "A locked packet ended (synced or not).",
                            MakeTraceSourceAccessor(&Lr20xxPhy::m_rxTrace),
                            "ns3::Lr20xxPhy::RxTracedCallback");
    return tid;
}

Lr20xxPhy::Lr20xxPhy()
    : m_txPowerDbm(22.0),
      m_antennaGainDb(2.0),
      m_noiseFigureDb(4.0),
      m_frequency(868e6),
      m_lockMarginDb(3.0),
      m_acrDb(-1.0),
      m_blockingDb(-1.0),
      m_captureDb(-1.0),
      m_slope(-1.0),
      m_maxSegment(MicroSeconds(500)),
      m_transmitting(false),
      m_locked(false),
      m_rxId(0),
      m_uniform(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
    m_lockedSignal = m_signals.end();
}

Lr20xxPhy::~Lr20xxPhy()
{
    NS_LOG_FUNCTION(this);
}

void
Lr20xxPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_locked = false;
    m_transmitting = false;
    m_mobility = nullptr;
    m_channel = nullptr;
    m_signals.clear();
    m_lockedSignal = m_signals.end();
    m_rxCallback = MakeNullCallback<void, Ptr<Packet>, const Lr20xxRxInfo&>();
    m_uniform = nullptr;
    Object::DoDispose();
}

int64_t
Lr20xxPhy::AssignStreams(int64_t stream)
{
    NS_LOG_FUNCTION(this << stream);
    m_uniform->SetStream(stream);
    return 1;
}

void
Lr20xxPhy::SetMode(const Lr20xxPhyMode& mode)
{
    NS_LOG_FUNCTION(this << mode);
    m_mode = mode;
}

const Lr20xxPhyMode&
Lr20xxPhy::GetMode() const
{
    return m_mode;
}

void
Lr20xxPhy::SetMobility(Ptr<MobilityModel> mobility)
{
    NS_LOG_FUNCTION(this << mobility);
    m_mobility = mobility;
}

Ptr<MobilityModel>
Lr20xxPhy::GetMobility() const
{
    return m_mobility;
}

void
Lr20xxPhy::SetChannel(Ptr<Lr20xxChannel> channel)
{
    NS_LOG_FUNCTION(this << channel);
    m_channel = channel;
}

void
Lr20xxPhy::SetReceiveCallback(RxCallback cb)
{
    NS_LOG_FUNCTION(this);
    m_rxCallback = cb;
}

double
Lr20xxPhy::GetTxPowerDbm() const
{
    return m_txPowerDbm;
}

double
Lr20xxPhy::GetAntennaGainDb() const
{
    return m_antennaGainDb;
}

double
Lr20xxPhy::GetFrequency() const
{
    return m_frequency;
}

bool
Lr20xxPhy::Send(Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << packet);
    return StartTx(packet, m_mode.GetTimeOnAir(packet->GetSize()), m_mode.GetBandwidthHz());
}

bool
Lr20xxPhy::SendBurst(Time duration, double bandwidthHz)
{
    NS_LOG_FUNCTION(this << duration << bandwidthHz);
    return StartTx(nullptr, duration, bandwidthHz);
}

bool
Lr20xxPhy::StartTx(Ptr<Packet> packet, Time duration, double bandwidthHz)
{
    NS_ASSERT_MSG(m_channel, "Lr20xxPhy is not attached to a channel");
    if (m_transmitting)
    {
        NS_LOG_LOGIC("already transmitting");
        return false;
    }
    // half duplex: a reception in progress is lost
    if (m_locked)
    {
        NS_LOG_LOGIC("reception aborted by a transmission");
    }
    m_locked = false;
    m_lockedSignal = m_signals.end();
    m_transmitting = true;
    m_channel->Send(this, packet, duration, bandwidthHz);
    Simulator::Schedule(duration, &Lr20xxPhy::EndTx, this);
    return true;
}

void
Lr20xxPhy::EndTx()
{
    NS_LOG_FUNCTION(this);
    m_transmitting = false;
}

double
Lr20xxPhy::InstantPowerDbm(const Lr20xxSignal& s, Time t) const
{
    Ptr<Lr20xxRicianFading> f = m_channel->GetFading();
    if (!f)
    {
        return s.meanRxDbm;
    }
    return s.meanRxDbm + f->GetGainDb(s.sender, m_mobility, t);
}

double
Lr20xxPhy::OverlapFactor(const Lr20xxSignal& s) const
{
    // the share of the interferer's spectrum inside our channel passes in full, the rest is
    // rejected by the ACR (near offsets) or the blocking rejection (from GetBlockingOffsetHz on)
    double myBw = m_mode.GetBandwidthHz();
    double lo = std::max(m_frequency - myBw / 2, s.frequency - s.bandwidthHz / 2);
    double hi = std::min(m_frequency + myBw / 2, s.frequency + s.bandwidthHz / 2);
    double share = hi > lo ? (hi - lo) / s.bandwidthHz : 0.0;
    double offset = std::abs(s.frequency - m_frequency);
    double rej = 0;
    if (offset >= m_mode.GetBlockingOffsetHz())
    {
        rej = m_blockingDb >= 0 ? m_blockingDb : m_mode.GetBlockingRejectionDb(offset);
    }
    else
    {
        rej = m_acrDb >= 0 ? m_acrDb : m_mode.GetAdjacentChannelRejectionDb();
    }
    return share + (1.0 - share) * std::pow(10.0, -rej / 10.0);
}

void
Lr20xxPhy::Purge()
{
    // a signal can be forgotten once it ended before anything that may still be decided started:
    // the locked packet, or a packet that could still start now
    Time horizon = Simulator::Now();
    if (m_locked)
    {
        horizon = std::min(horizon, m_lockedSignal->start);
    }
    for (auto it = m_signals.begin(); it != m_signals.end();)
    {
        if (it->end < horizon && !(m_locked && it == m_lockedSignal))
        {
            it = m_signals.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void
Lr20xxPhy::StartRx(const Lr20xxSignal& signal)
{
    NS_LOG_FUNCTION(this << signal.meanRxDbm << signal.frequency);
    Purge();
    m_signals.push_back(signal);
    auto it = std::prev(m_signals.end());
    bool sameMode = signal.packet && m_mode.CanReceive(signal.mode) &&
                    std::abs(signal.frequency - m_frequency) < m_mode.GetBandwidthHz() / 4;
    if (m_transmitting || !sameMode)
    {
        return;
    }
    double p = InstantPowerDbm(signal, signal.start);
    if (m_locked)
    {
        if (m_captureDb < 0 || p < InstantPowerDbm(*m_lockedSignal, signal.start) + m_captureDb)
        {
            return;
        }
        NS_LOG_DEBUG("capture by a packet " << p << " dBm");
    }
    else if (p < m_mode.GetSensitivityDbm() - m_lockMarginDb)
    {
        return;
    }
    m_locked = true;
    m_lockedSignal = it;
    m_rxId++;
    NS_LOG_LOGIC("locked to a packet at " << p << " dBm");
    Simulator::Schedule(signal.end - signal.start, &Lr20xxPhy::EndRx, this, m_rxId);
}

void
Lr20xxPhy::EndRx(uint64_t rxId)
{
    NS_LOG_FUNCTION(this << rxId);
    if (!m_locked || rxId != m_rxId)
    {
        return; // the reception was aborted by a transmission or taken over by a capture
    }
    auto it = m_lockedSignal;
    m_locked = false;
    m_lockedSignal = m_signals.end();
    const Lr20xxSignal& s = *it;

    double noiseMw = DbmToMw(m_mode.GetNoiseFloorDbm(m_noiseFigureDb));
    double reqSinr = m_mode.GetRequiredSinrDb(m_noiseFigureDb);
    double slope = m_slope > 0 ? m_slope : m_mode.GetWaterfallSlope();
    uint32_t payload = s.packet->GetSize();
    Time dur = s.end - s.start;
    uint32_t nSeg = std::max<uint32_t>(
        1,
        static_cast<uint32_t>(std::ceil(dur.GetSeconds() / m_maxSegment.GetSeconds())));
    // preamble and sync word take their share of the airtime at the start, the coded payload
    // (with CRC) the rest
    // the frame layout is that of the packet (a LoRa receiver accepts other preamble lengths)
    double syncShare = s.mode.GetPreambleShare(payload);
    double syncBits = m_mode.GetSyncBits();
    // FLRC and FSK: the sync word is the last part of the uncoded header
    double syncFrom = syncShare * (1.0 - s.mode.GetSyncShareOfHeader());

    // noise plus interference power over [t0, t1) with the fading at tm, mW
    auto noiseAndInterference = [&](Time t0, Time t1, Time tm) {
        double intMw = 0;
        for (auto j = m_signals.begin(); j != m_signals.end(); ++j)
        {
            if (j == it || j->end <= t0 || j->start >= t1)
            {
                continue;
            }
            double timeShare = (std::min(j->end, t1) - std::max(j->start, t0)).GetSeconds() /
                               (t1 - t0).GetSeconds();
            intMw += DbmToMw(InstantPowerDbm(*j, tm)) * OverlapFactor(*j) * timeShare;
        }
        return noiseMw + intMw;
    };

    Lr20xxRxInfo info{true, false, 0, 0.0, 1e9};
    if (m_mode.GetModulation() == Lr20xxModulation::LORA)
    {
        // LoRa: the preamble is detected by correlation over whole chirps. The SINR is averaged
        // over each symbol (powers at the start, middle and end of the symbol). The packet is
        // detected if LORA_DETECT_SYMBOLS consecutive preamble symbols, and then every sync word
        // and start-of-frame symbol, are no more than LockMargin below the required SINR. The
        // symbol layout is that of the packet, whose preamble may differ from the receiver's.
        Time tsym = s.mode.GetSymbolTime();
        uint32_t nPre = s.mode.GetPreambleSymbols();
        auto symbolOk = [&](Time t0, Time t1) {
            double sig = 0;
            double ni = 0;
            for (double x : {0.0, 0.5, 1.0})
            {
                Time t = t0 + (t1 - t0) * x;
                sig += DbmToMw(InstantPowerDbm(s, t)) / 3;
                ni += noiseAndInterference(t0, t1, t) / 3;
            }
            return 10 * std::log10(sig / ni) - reqSinr >= -m_lockMarginDb;
        };
        uint32_t run = 0;
        bool detected = false;
        for (uint32_t k = 0; k < nPre && !detected; k++)
        {
            Time t0 = s.start + tsym * k;
            run = symbolOk(t0, t0 + tsym) ? run + 1 : 0;
            detected = run >= std::min(LORA_DETECT_SYMBOLS, nPre);
        }
        // sync word (2 symbols) and start of frame (2.25, plus 2 for SF5 and SF6), symbol by
        // symbol; they end where the payload starts
        Time syncStart = s.start + tsym * nPre;
        Time syncEnd = s.start + dur * syncShare;
        for (Time t0 = syncStart; detected && t0 < syncEnd; t0 += tsym)
        {
            detected = symbolOk(t0, std::min(t0 + tsym, syncEnd));
        }
        info.synced = detected;
    }
    bool crcError = false;
    // payload and the 2-byte CRC follow the sync word
    uint32_t frameBytes = payload + 2;
    double rssiSumMw = 0;
    double bytesDone = 0;
    for (uint32_t k = 0; k < nSeg; k++)
    {
        Time t0 = s.start + dur * (static_cast<double>(k) / nSeg);
        Time t1 = s.start + dur * (static_cast<double>(k + 1) / nSeg);
        Time tm = (t0 + t1) / 2;
        double sigMw = DbmToMw(InstantPowerDbm(s, tm));
        rssiSumMw += sigMw;
        double sinrDb = 10 * std::log10(sigMw / noiseAndInterference(t0, t1, tm));
        info.minSinrDb = std::min(info.minSinrDb, sinrDb);
        double margin = sinrDb - reqSinr;
        double ber = m_mode.GetBer(margin, slope);

        // which part of the frame this segment covers
        double f0 = static_cast<double>(k) / nSeg;
        double f1 = static_cast<double>(k + 1) / nSeg;
        if (syncBits > 0 && f1 > syncFrom && f0 < syncShare)
        {
            // FLRC and FSK: the sync word bits must be right
            double here = std::min(f1, syncShare) - std::max(f0, syncFrom);
            double syncBitsHere = syncBits * here / (syncShare - syncFrom);
            double pSync = std::exp(syncBitsHere * std::log1p(-ber));
            if (m_uniform->GetValue() >= pSync)
            {
                info.synced = false;
            }
        }
        if (f1 > syncShare)
        {
            double bytesHere = frameBytes * (f1 - std::max(f0, syncShare)) / (1 - syncShare);
            double target = bytesDone + bytesHere;
            uint32_t from = static_cast<uint32_t>(std::lround(bytesDone));
            uint32_t to =
                std::min<uint32_t>(frameBytes, static_cast<uint32_t>(std::lround(target)));
            double pByteOk = std::exp(8.0 * std::log1p(-ber));
            for (uint32_t b = from; b < to; b++)
            {
                if (m_uniform->GetValue() >= pByteOk)
                {
                    if (b < payload)
                    {
                        info.byteErrors++;
                    }
                    else
                    {
                        crcError = true;
                    }
                }
            }
            bytesDone = target;
        }
    }
    info.crcOk = info.synced && info.byteErrors == 0 && !crcError;
    info.meanRssiDbm = 10 * std::log10(rssiSumMw / nSeg);
    NS_LOG_DEBUG("rx " << m_mode << " rssi " << info.meanRssiDbm << " minSinr " << info.minSinrDb
                       << " synced " << info.synced << " crcOk " << info.crcOk << " byteErrors "
                       << info.byteErrors);
    m_rxTrace(s.packet, info);
    if (!m_rxCallback.IsNull())
    {
        m_rxCallback(s.packet, info);
    }
}

} // namespace ns3
