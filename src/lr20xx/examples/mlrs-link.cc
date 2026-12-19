/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/*
 * mLRS long-range RC and MAVLink link over an LR20xx radio (Semtech LR2021): link quality, failsafe
 * and serial throughput against distance, mode, transmit power, propagation and interference.
 *
 * The link model follows mLRS (github.com/olliw42/mLRS, Common/common_conf.h, Common/setup.h,
 * Common/sx-drivers/lr20xx_driver.h, CommonRx/mlrs-rx.cpp):
 *  - one 91-byte frame up (Tx, ground) and one 91-byte frame down (Rx, vehicle) per frame period
 *    (20 ms at 50 Hz, 32 ms at 31 Hz, 53 ms at 19 Hz, 9 ms for FLRC 111 Hz); the frame carries its
 *    own CRC, the radio CRC is off; any byte error makes the frame invalid (no FEC);
 *  - both ends hop together over a list of channels, one channel per frame period; the bind
 *    channel is not used for hopping;
 *  - the receiver answers right after the uplink frame (turnaround 0.5 ms, an estimate);
 *  - receiver connection: LISTEN on one channel (it moves on after 1.5 x number of hop channels
 *    frame periods), SYNC after a valid frame, CONNECTED after max(5, channels / 2) valid frames
 *    (5 for a reconnect after a failsafe), back to LISTEN (failsafe) after 1250 ms without a valid
 *    frame; the receiver transmits only in SYNC and CONNECTED;
 *  - uplink payload 64 bytes and downlink payload 82 bytes of serial (MAVLink) data per frame.
 *
 * The vehicle circles the ground station at the given distance (so the distance stays fixed and the
 * fading sees the flight speed as Doppler); one run per distance in --distances.
 *
 * Output: one CSV row per distance on stdout (header first).
 *
 * Example:
 *   ./ns3 run "mlrs-link --mode=31hz --band=868 --txPower=22 --prop=smoothearth-rician
 *              --distances=1000,10000,30000"
 */

#include "ns3/core-module.h"
#include "ns3/lr20xx-module.h"
#include "ns3/mobility-module.h"
#include "ns3/propagation-module.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("MlrsLink");

namespace
{

/// mLRS frame on air: FRAME_TX_RX_LEN = 91 bytes including the frame's own 2-byte CRC. The
/// lr20xx model always adds a 2-byte CRC to the payload, so 89 bytes give the same frame.
const uint32_t kFrameBytes = 89;
const uint32_t kUpPayload = 64;   // FRAME_TX_PAYLOAD_LEN, serial bytes per uplink frame
const uint32_t kDownPayload = 82; // FRAME_RX_PAYLOAD_LEN, serial bytes per downlink frame
const double kConnectTmoS = 1.25; // CONNECT_TMO_MS
const uint32_t kConnectSyncCnt = 5;
const double kTurnaroundS = 0.5e-3; // Rx: end of the uplink frame to the start of the reply

/// One mLRS mode on the LR20xx: radio setting and frame period.
struct MlrsMode
{
    std::string name;  ///< mLRS name
    std::string radio; ///< lr20xx mode string
    double periodS;    ///< frame period
    uint32_t hop2g4;   ///< hop channels at 2.4 GHz (FHSS_NUM_2P4_GHZ*)
};

/// mLRS modes allowed for the LR20xx (setup.h Mode_allowed_mask, lr20xx_driver.h)
MlrsMode
GetMode(const std::string& name, const std::string& band)
{
    bool g24 = band == "2g4";
    if (name == "50hz" && g24)
    {
        return {"50 Hz", "lora:5:812:5:12:implicit:li", 0.020, 24};
    }
    if (name == "31hz")
    {
        return g24 ? MlrsMode{"31 Hz", "lora:6:812:5:12:implicit:li", 0.032, 18}
                   : MlrsMode{"31 Hz", "lora:5:500:5:12:implicit", 0.032, 0};
    }
    if (name == "19hz")
    {
        return g24 ? MlrsMode{"19 Hz", "lora:7:812:5:12:implicit:li", 0.053, 12}
                   : MlrsMode{"19 Hz", "lora:6:500:5:12:implicit", 0.053, 0};
    }
    if (name == "19hz7x" && !g24)
    {
        // 19 Hz plus the LR20xx SX127x compatibility setting (EnableSx127xCompatibility in
        // lr20xx_driver.h): the same radio setting for the link budget
        return {"19 Hz 7x", "lora:6:500:5:12:implicit", 0.053, 0};
    }
    if (name == "flrc" && g24)
    {
        // LR20XX_FLRC_BR_650_BW_888, CR 1/2
        return {"FLRC 111 Hz", "flrc:650:6", 0.009, 24};
    }
    if (name == "fsk" && !g24)
    {
        // 100 kbit/s, 50 kHz deviation, 16-bit preamble, 16-bit sync word
        return {"FSK 50 Hz", "fsk:100:16:16", 0.020, 0};
    }
    NS_ABORT_MSG("mode " << name << " is not offered by mLRS for the LR20xx in band " << band
                         << " (868/915: 31hz 19hz 19hz7x fsk; 2g4: 50hz 31hz 19hz flrc)");
    return {};
}

/// Hop channel list of a band (Common/fhss.h), Hz
std::vector<double>
Channels(const std::string& band)
{
    std::vector<double> f;
    if (band == "868")
    {
        for (int i = 0; i < 10; i++)
        {
            f.push_back(863.275e6 + i * 0.525e6);
        }
    }
    else if (band == "915")
    {
        for (int i = 0; i < 43; i++)
        {
            f.push_back(902.4e6 + i * 0.6e6);
        }
    }
    else
    {
        for (int i = 0; i < 80; i++)
        {
            f.push_back(2401e6 + i * 1e6);
        }
    }
    return f;
}

/// Payload marker: frame index and direction
struct FrameTag
{
    uint32_t frame;
    uint8_t up;
};

struct Stats
{
    uint32_t frames = 0;
    uint32_t upValid = 0;
    uint32_t downSent = 0;
    uint32_t downValid = 0;
    uint32_t failsafes = 0;
    uint32_t connects = 0;
    double connectedS = 0;
    double maxGapS = 0;
    double rssiSum = 0;
    uint32_t rssiN = 0;
};

/// Receiver (vehicle) state as in CommonRx/mlrs-rx.cpp
enum RxState : uint8_t
{
    LISTEN,
    SYNC,
    CONNECTED
};

} // namespace

int
main(int argc, char* argv[])
{
    std::string modeName = "31hz";
    std::string band = "868";
    std::string prop = "fspl";
    std::string distances = "1000,5000,10000,20000";
    double txPower = 22.0;
    double antennaGain = 2.0;
    double noiseFigure = 4.0;
    double vehicleHeight = 100.0;
    double groundHeight = 2.0;
    double speed = 20.0;
    double kFactor = 6.0;
    double duration = 30.0;
    uint32_t hopChannels = 0;
    bool header = true;
    uint32_t seed = 1;
    std::string intType = "none"; // none | burst | same
    double intPower = 14.0;
    double intDist = 1000.0;
    double intHeight = -1.0;
    double intDuty = 0.1;
    double intBurstUs = 2000.0;
    double intBwHz = 0.0;
    double intFreq = 0.0;
    double earthK = 4.0 / 3.0;
    double groundEps = 15.0;
    double groundSigma = 0.005;

    CommandLine cmd(__FILE__);
    cmd.AddValue("mode", "mLRS mode: 50hz 31hz 19hz 19hz7x fsk flrc", modeName);
    cmd.AddValue("band", "868, 915 (FCC) or 2g4", band);
    cmd.AddValue("prop", "fspl, tworay-rician, smoothearth or smoothearth-rician", prop);
    cmd.AddValue("distances", "comma-separated ground distances in m", distances);
    cmd.AddValue("txPower", "TX power at the antenna connector, both ends, dBm", txPower);
    cmd.AddValue("antennaGain", "antenna gain - cable loss per side, dB", antennaGain);
    cmd.AddValue("noiseFigure", "receiver noise figure, dB", noiseFigure);
    cmd.AddValue("vehicleHeight", "vehicle height above ground, m", vehicleHeight);
    cmd.AddValue("groundHeight", "ground antenna height, m", groundHeight);
    cmd.AddValue("speed", "vehicle speed (Doppler of the fading), m/s", speed);
    cmd.AddValue("kFactor", "Rician K factor, dB", kFactor);
    cmd.AddValue("duration", "simulated seconds per distance", duration);
    cmd.AddValue("hopChannels", "hop channels (0: the mLRS number for mode and band)", hopChannels);
    cmd.AddValue("header", "print the CSV header", header);
    cmd.AddValue("seed", "RNG run number", seed);
    cmd.AddValue("intType",
                 "interferer: none, burst (noise-like, fixed frequency) or same (a second mLRS "
                 "ground transmitter, same mode, own hop sequence)",
                 intType);
    cmd.AddValue("intPower", "interferer TX power (EIRP - antenna gain), dBm", intPower);
    cmd.AddValue("intDist",
                 "interferer distance from the vehicle's ground track centre, m",
                 intDist);
    cmd.AddValue("intHeight",
                 "interferer antenna height, m (< 0: as the ground station)",
                 intHeight);
    cmd.AddValue("intDuty", "interferer duty cycle 0..1", intDuty);
    cmd.AddValue("intBurstUs", "interferer burst length (burst type), us", intBurstUs);
    cmd.AddValue("intBw", "interferer bandwidth, Hz (burst type)", intBwHz);
    cmd.AddValue("intFreq",
                 "interferer centre frequency, Hz (burst type; 0: band centre, -1, -2, ...: on the "
                 "first, second, ... hop channel)",
                 intFreq);
    cmd.AddValue("earthK", "effective earth radius factor (smoothearth)", earthK);
    cmd.AddValue("groundEps", "ground relative permittivity (smoothearth)", groundEps);
    cmd.AddValue("groundSigma", "ground conductivity S/m (smoothearth)", groundSigma);
    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(band != "868" && band != "915" && band != "2g4",
                    "--band must be 868, 915 or 2g4");
    Lr20xxBand radioBand = band == "2g4" ? Lr20xxBand::HF_2G4 : Lr20xxBand::SUB_GHZ;
    MlrsMode mm = GetMode(modeName, band);
    Lr20xxPhyMode mode = Lr20xxPhyMode::Parse(radioBand, mm.radio);
    Time toa = mode.GetTimeOnAir(kFrameBytes);
    NS_ABORT_MSG_IF(2 * toa.GetSeconds() + kTurnaroundS > mm.periodS,
                    "frame period too short for two frames");

    std::vector<double> chans = Channels(band);
    uint32_t nHop = hopChannels;
    if (nHop == 0)
    {
        // FHSS_NUM_868_MHZ 6, FHSS_NUM_915_MHZ_FCC 25, 2.4 GHz by frame rate
        nHop = band == "868" ? 6 : band == "915" ? 25 : mm.hop2g4;
    }
    nHop = std::min<uint32_t>(nHop, chans.size() - 1); // the bind channel is not used for hopping
    // mlrs-rx.cpp: max(5, channels / 2) valid frames for the first connect, CONNECT_SYNC_CNT (5)
    // for every reconnect after a failsafe
    uint32_t syncMaxFirst = std::max(kConnectSyncCnt, nHop / 2);
    uint32_t listenHop = static_cast<uint32_t>(1.5 * nHop);

    std::vector<double> dist;
    {
        std::string d = distances;
        std::replace(d.begin(), d.end(), ',', ' ');
        std::istringstream is(d);
        double x;
        while (is >> x)
        {
            dist.push_back(x);
        }
    }

    if (header)
    {
        std::cout << "mode,radio,band,prop,tx_dbm,int_type,int_dbm,int_dist_m,int_duty,distance_m,"
                     "period_ms,toa_us,hop,sens_dbm,mean_rx_dbm,rssi_dbm,lq_up_pct,lq_down_pct,"
                     "lq_up_min_pct,connected_pct,failsafes,max_gap_ms,up_Bps,down_Bps\n";
    }

    for (double d : dist)
    {
        RngSeedManager::SetSeed(12345);
        RngSeedManager::SetRun(seed);

        Ptr<Lr20xxChannel> channel = CreateObject<Lr20xxChannel>();
        double fc = (chans.front() + chans.back()) / 2;
        Ptr<PropagationLossModel> loss;
        Ptr<Lr20xxRicianFading> fad;
        if (prop == "tworay-rician" || prop == "smoothearth-rician")
        {
            fad = CreateObject<Lr20xxRicianFading>();
            fad->SetAttribute("KFactor", DoubleValue(kFactor));
            fad->SetAttribute("Frequency", DoubleValue(fc));
            fad->SetAttribute("DopplerSpeed", DoubleValue(speed));
            fad->AssignStreams(100);
            channel->SetFading(fad);
        }
        if (prop == "fspl")
        {
            Ptr<FriisPropagationLossModel> f = CreateObject<FriisPropagationLossModel>();
            f->SetFrequency(fc);
            loss = f;
        }
        else if (prop == "tworay-rician")
        {
            Ptr<TwoRayGroundPropagationLossModel> t =
                CreateObject<TwoRayGroundPropagationLossModel>();
            t->SetFrequency(fc);
            loss = t;
        }
        else if (prop == "smoothearth" || prop == "smoothearth-rician")
        {
            Ptr<SmoothEarthPropagationLossModel> se =
                CreateObject<SmoothEarthPropagationLossModel>();
            se->SetAttribute("Frequency", DoubleValue(fc));
            se->SetAttribute("KFactor", DoubleValue(earthK));
            se->SetAttribute("Permittivity", DoubleValue(groundEps));
            se->SetAttribute("Conductivity", DoubleValue(groundSigma));
            loss = se;
        }
        else
        {
            NS_ABORT_MSG("--prop must be fspl, tworay-rician, smoothearth or smoothearth-rician");
        }
        channel->SetPropagationLossModel(loss);

        auto makePhy = [&](Vector pos, Vector vel, double pwr) {
            Ptr<ConstantVelocityMobilityModel> mob = CreateObject<ConstantVelocityMobilityModel>();
            mob->SetPosition(pos);
            mob->SetVelocity(vel);
            Ptr<Lr20xxPhy> phy = CreateObject<Lr20xxPhy>();
            phy->SetMode(mode);
            phy->SetMobility(mob);
            phy->SetAttribute("TxPower", DoubleValue(pwr));
            phy->SetAttribute("AntennaGain", DoubleValue(antennaGain));
            phy->SetAttribute("NoiseFigure", DoubleValue(noiseFigure));
            phy->SetAttribute("Frequency", DoubleValue(chans[0]));
            channel->Add(phy);
            return phy;
        };
        // ground Tx module at the origin, vehicle Rx at (d, 0, h) flying tangentially
        Ptr<Lr20xxPhy> gnd = makePhy(Vector(0, 0, groundHeight), Vector(0, 0, 0), txPower);
        Ptr<Lr20xxPhy> veh = makePhy(Vector(d, 0, vehicleHeight), Vector(0, speed, 0), txPower);
        gnd->AssignStreams(1);
        veh->AssignStreams(2);

        // hop sequence: nHop channels drawn from the list without the bind channel (mLRS: from the
        // bind phrase, Common/fhss.cpp; bind channel 0 on 868, 19 on 915, 46 on 2.4 GHz)
        const uint32_t bindCh = band == "868" ? 0 : band == "915" ? 19 : 46;
        Ptr<UniformRandomVariable> u = CreateObject<UniformRandomVariable>();
        u->SetStream(6);
        std::vector<uint32_t> idx;
        for (uint32_t i = 0; i < chans.size(); i++)
        {
            if (i != bindCh)
            {
                idx.push_back(i);
            }
        }
        for (uint32_t i = 0; i + 1 < idx.size(); i++)
        {
            std::swap(idx[i], idx[i + u->GetInteger(0, idx.size() - 1 - i)]);
        }
        std::vector<double> hop;
        for (uint32_t i = 0; i < nHop; i++)
        {
            hop.push_back(chans[idx[i]]);
        }

        uint32_t nFrames = static_cast<uint32_t>(duration / mm.periodS);
        Time period = Seconds(mm.periodS);
        Stats st;
        st.frames = nFrames;
        std::vector<uint8_t> upOk(nFrames, 0);
        std::vector<uint8_t> downOk(nFrames, 0);

        RxState rxState = LISTEN;
        uint32_t syncCnt = 0;
        bool connectedOnce = false;
        uint32_t listenCnt = 0;
        uint32_t listenCh = 0;
        double lastValid = -1e9;
        double connectedSince = -1;
        double prevValid = 0;

        auto tagOf = [](Ptr<Packet> p) {
            FrameTag t;
            p->CopyData(reinterpret_cast<uint8_t*>(&t), sizeof(t));
            return t;
        };
        // receive callbacks
        std::function<void(Ptr<Packet>, const Lr20xxRxInfo&)> onVeh =
            [&](Ptr<Packet> p, const Lr20xxRxInfo& info) {
                FrameTag t = tagOf(p);
                if (!t.up || t.frame >= nFrames || !info.crcOk)
                {
                    return;
                }
                upOk[t.frame] = 1;
                st.rssiSum += info.meanRssiDbm;
                st.rssiN++;
            };
        std::function<void(Ptr<Packet>, const Lr20xxRxInfo&)> onGnd =
            [&](Ptr<Packet> p, const Lr20xxRxInfo& info) {
                FrameTag t = tagOf(p);
                if (t.up || t.frame >= nFrames || !info.crcOk)
                {
                    return;
                }
                downOk[t.frame] = 1;
            };
        veh->SetReceiveCallback(Callback<void, Ptr<Packet>, const Lr20xxRxInfo&>(onVeh));
        gnd->SetReceiveCallback(Callback<void, Ptr<Packet>, const Lr20xxRxInfo&>(onGnd));

        auto send = [](Ptr<Lr20xxPhy> phy, uint32_t frame, bool up) {
            std::vector<uint8_t> buf(kFrameBytes, 0);
            FrameTag t{frame, static_cast<uint8_t>(up ? 1 : 0)};
            std::memcpy(buf.data(), &t, sizeof(t));
            phy->Send(Create<Packet>(buf.data(), kFrameBytes));
        };

        // frame k: set frequencies, Tx sends; after the frame the receiver decides and answers
        std::function<void(uint32_t)> frameStart;
        std::function<void(uint32_t)> afterUplink;
        frameStart = [&](uint32_t k) {
            double f = hop[k % nHop];
            gnd->SetAttribute("Frequency", DoubleValue(f));
            veh->SetAttribute("Frequency",
                              DoubleValue(rxState == LISTEN ? hop[listenCh % nHop] : f));
            send(gnd, k, true);
            Simulator::Schedule(toa + Seconds(kTurnaroundS / 2),
                                [&afterUplink, k]() { afterUplink(k); });
            if (k + 1 < nFrames)
            {
                Simulator::Schedule(period, [&frameStart, k]() { frameStart(k + 1); });
            }
        };
        afterUplink = [&](uint32_t k) {
            double now = Simulator::Now().GetSeconds();
            bool valid = upOk[k];
            if (valid)
            {
                st.upValid++;
                st.maxGapS = std::max(st.maxGapS, now - prevValid);
                prevValid = now;
                lastValid = now;
                if (rxState == LISTEN)
                {
                    rxState = SYNC;
                    syncCnt = 0;
                }
                else if (rxState == SYNC &&
                         ++syncCnt >= (connectedOnce ? kConnectSyncCnt : syncMaxFirst))
                {
                    rxState = CONNECTED;
                    connectedOnce = true;
                    st.connects++;
                    connectedSince = now;
                }
            }
            if (rxState != LISTEN && now - lastValid >= kConnectTmoS)
            {
                if (rxState == CONNECTED)
                {
                    st.failsafes++;
                    st.connectedS += now - connectedSince;
                }
                rxState = LISTEN;
                listenCnt = 0;
            }
            if (rxState == LISTEN)
            {
                if (++listenCnt >= listenHop)
                {
                    listenCnt = 0;
                    listenCh++;
                }
                return; // no reply while listening
            }
            st.downSent++;
            Simulator::Schedule(Seconds(kTurnaroundS / 2), [&, k]() { send(veh, k, false); });
        };
        Simulator::Schedule(Seconds(0), [&frameStart]() { frameStart(0); });

        Time simEnd = period * nFrames;
        if (intType != "none")
        {
            Ptr<Lr20xxPhy> ip =
                makePhy(Vector(0, intDist, intHeight < 0 ? groundHeight : intHeight),
                        Vector(0, 0, 0),
                        intPower);
            ip->AssignStreams(3);
            Ptr<UniformRandomVariable> v = CreateObject<UniformRandomVariable>();
            v->SetStream(4);
            if (intType == "burst")
            {
                // intFreq < 0: on hop channel -intFreq - 1 of this run's hop sequence
                double fi = intFreq > 0   ? intFreq
                            : intFreq < 0 ? hop[static_cast<uint32_t>(-intFreq - 1) % nHop]
                                          : fc;
                ip->SetAttribute("Frequency", DoubleValue(fi));
                Time burst = MicroSeconds(intBurstUs);
                double bw = intBwHz > 0 ? intBwHz : mode.GetBandwidthHz();
                Time per = Seconds(burst.GetSeconds() / std::max(intDuty, 1e-6));
                for (Time t = Seconds(v->GetValue(0, per.GetSeconds())); t < simEnd; t += per)
                {
                    Time jitter = Seconds(v->GetValue(-0.25, 0.25) * per.GetSeconds());
                    Time at = std::max(Time(0), t + jitter);
                    Simulator::Schedule(at, [ip, burst, bw]() { ip->SendBurst(burst, bw); });
                }
            }
            else if (intType == "same")
            {
                // a second mLRS ground transmitter: same mode and channel list, its own hop
                // sequence and frame timing; duty = share of its frames sent
                std::vector<double> hop2;
                for (uint32_t i = 0; i < nHop; i++)
                {
                    hop2.push_back(chans[v->GetInteger(0, chans.size() - 1)]);
                }
                Time offset = Seconds(v->GetValue(0, mm.periodS));
                for (uint32_t k = 0; k < nFrames; k++)
                {
                    if (v->GetValue() >= intDuty)
                    {
                        continue;
                    }
                    double f2 = hop2[k % nHop];
                    Simulator::Schedule(offset + period * k, [ip, f2]() {
                        ip->SetAttribute("Frequency", DoubleValue(f2));
                        std::vector<uint8_t> buf(kFrameBytes, 0);
                        FrameTag t{0xFFFFFFFFu, 1};
                        std::memcpy(buf.data(), &t, sizeof(t));
                        ip->Send(Create<Packet>(buf.data(), kFrameBytes));
                    });
                }
            }
            else
            {
                NS_ABORT_MSG("--intType must be none, burst or same");
            }
        }

        double meanRx = channel->GetMeanRxPowerDbm(gnd, veh);
        Simulator::Stop(simEnd + Seconds(0.1));
        Simulator::Run();
        double endS = simEnd.GetSeconds();
        if (rxState == CONNECTED)
        {
            st.connectedS += endS - connectedSince;
        }
        st.maxGapS = std::max(st.maxGapS, endS - prevValid);
        Simulator::Destroy();

        for (uint32_t k = 0; k < nFrames; k++)
        {
            st.downValid += downOk[k];
        }
        // link quality over 1 s windows (LQ_AVERAGING_MS), worst window
        uint32_t win = std::max<uint32_t>(1, static_cast<uint32_t>(std::lround(1.0 / mm.periodS)));
        double lqMin = 100;
        for (uint32_t k = 0; k + win <= nFrames; k += win)
        {
            uint32_t ok = 0;
            for (uint32_t j = k; j < k + win; j++)
            {
                ok += upOk[j];
            }
            lqMin = std::min(lqMin, 100.0 * ok / win);
        }

        std::cout << std::fixed << std::setprecision(2) << '"' << mm.name << '"' << ",\""
                  << mode.GetName() << "\"," << band << ',' << prop << ',' << txPower << ','
                  << intType << ',' << intPower << ',' << intDist << ',' << intDuty << ',' << d
                  << ',' << mm.periodS * 1e3 << ',' << toa.GetMicroSeconds() << ',' << nHop << ','
                  << mode.GetSensitivityDbm() << ',' << meanRx << ','
                  << (st.rssiN ? st.rssiSum / st.rssiN : -999.0) << ','
                  << 100.0 * st.upValid / nFrames << ',' << 100.0 * st.downValid / nFrames << ','
                  << lqMin << ',' << 100.0 * st.connectedS / endS << ',' << st.failsafes << ','
                  << st.maxGapS * 1e3 << ',' << kUpPayload * st.upValid / endS << ','
                  << kDownPayload * st.downValid / endS << "\n";
    }
    return 0;
}
