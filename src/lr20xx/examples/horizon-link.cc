/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/*
 * HORIZON long-range video link over an LR20xx radio (LoRa or FLRC): packet loss, block-FEC residual
 * loss and video goodput against distance, transmit power, propagation and interference.
 *
 * The link model follows HORIZON-Video-Link (format/README.md, radio_firmware/src/radio.h):
 *  - one 255-byte packet per slot; FLRC slot = time on air + 506 us, LoRa SF5 BW1000 slot = 17.54 ms;
 *  - every 64th slot is a command slot (the transmitter listens), the others carry video or parity;
 *  - each packet carries RS(253,237): up to 8 wrong bytes are repaired, the 2-byte seq16 is not covered;
 *  - block FEC K + M with interleaving depth D: d blocks of K video packets, then their parity; a block
 *    rebuilds all its video packets if at most M of its K + M packets are lost;
 *  - each video packet carries 231 bytes of the H.265 stream.
 *
 * The drone circles the ground station at the given distance (so the distance stays fixed and the
 * fading sees the flight speed as Doppler); one run per distance in --distances.
 *
 * Output: one CSV row per distance on stdout (header first).
 *
 * Example:
 *   ./ns3 run "horizon-link --mode=flrc:2600:9 --band=2g4 --txPower=32.5 --prop=tworay-rician
 *              --distances=1000,5000,10000"
 */

#include "ns3/core-module.h"
#include "ns3/lr20xx-module.h"
#include "ns3/mobility-module.h"
#include "ns3/propagation-module.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("HorizonLink");

namespace
{

const uint32_t kPacket = 255;    // seq16 + 253-byte entry
const uint32_t kSymbol = 231;    // video bytes per video packet
const uint32_t kRsRepair = 8;    // RS(253,237) corrects 8 byte errors
const uint32_t kCmdPeriod = 64;  // every 64th slot is a command slot

/// What happened to one slot's packet at the receiver.
enum SlotKind : uint8_t
{
    VIDEO,
    PARITY,
    CMD
};

struct RunStats
{
    uint32_t sent = 0;        // data packets sent (video + parity)
    uint32_t detected = 0;    // locked and synced
    uint32_t crcClean = 0;    // no byte error (the radio CRC passes)
    uint32_t rsOk = 0;        // delivered after RS repair
    uint32_t videoSent = 0;
    uint32_t videoLost = 0;   // after block FEC
    uint32_t burstMax = 0;    // longest run of lost packets (after RS)
    double rssiSum = 0;
    uint32_t rssiN = 0;
    double sinrMin = 1e9;
};

/// Received flags indexed by slot; filled by the receive callback.
struct Receiver
{
    std::vector<int8_t> ok; // -1 not received, 0 damaged beyond repair, 1 delivered
    std::vector<int32_t> errs; // byte errors of a synced packet, -1 = missed
    RunStats* st;
    Ptr<UniformRandomVariable> u;

    void OnRx(Ptr<Packet> p, const Lr20xxRxInfo& info)
    {
        uint32_t slot = 0;
        p->CopyData(reinterpret_cast<uint8_t*>(&slot), sizeof(slot));
        if (slot >= ok.size() || !info.synced)
        {
            return;
        }
        st->detected++;
        errs[slot] = static_cast<int32_t>(info.byteErrors);
        st->rssiSum += info.meanRssiDbm;
        st->rssiN++;
        st->sinrMin = std::min(st->sinrMin, info.minSinrDb);
        if (info.byteErrors == 0)
        {
            st->crcClean++;
        }
        // seq16 (2 bytes) is outside the RS code: approximate by the share of errors that hit it
        bool ok16 = true;
        if (info.byteErrors > 0)
        {
            double pHit = 1.0 - std::pow(1.0 - 2.0 / kPacket, info.byteErrors);
            ok16 = u->GetValue() >= pHit;
        }
        bool good = info.byteErrors <= kRsRepair && ok16;
        ok[slot] = good ? 1 : 0;
        if (good)
        {
            st->rsOk++;
        }
    }
};

/// Slot schedule of the block FEC: kind of every slot and, for data slots, (group, block, index).
struct Plan
{
    std::vector<SlotKind> kind;
    std::vector<int32_t> group; // FEC group id per slot
    std::vector<int16_t> block; // block inside the group
};

Plan
MakePlan(uint32_t slots, uint32_t k, uint32_t m, uint32_t d)
{
    Plan p;
    p.kind.resize(slots);
    p.group.assign(slots, -1);
    p.block.assign(slots, -1);
    uint32_t pos = 0; // position inside the current group: d*k video then d*m parity
    int32_t g = 0;
    for (uint32_t s = 0; s < slots; s++)
    {
        if (s % kCmdPeriod == 0)
        {
            p.kind[s] = CMD;
            continue;
        }
        if (m == 0)
        {
            p.kind[s] = VIDEO;
            continue;
        }
        p.group[s] = g;
        if (pos < d * k)
        {
            p.kind[s] = VIDEO;
            p.block[s] = pos % d;
        }
        else
        {
            p.kind[s] = PARITY;
            p.block[s] = (pos - d * k) / m;
        }
        if (++pos == d * (k + m))
        {
            pos = 0;
            g++;
        }
    }
    return p;
}

void
Evaluate(const Plan& plan, const std::vector<int8_t>& ok, uint32_t k, uint32_t m, uint32_t d,
         RunStats& st)
{
    // burst lengths over data slots
    uint32_t run = 0;
    for (uint32_t s = 0; s < ok.size(); s++)
    {
        if (plan.kind[s] == CMD)
        {
            continue;
        }
        run = ok[s] == 1 ? 0 : run + 1;
        st.burstMax = std::max(st.burstMax, run);
    }
    if (m == 0)
    {
        for (uint32_t s = 0; s < ok.size(); s++)
        {
            if (plan.kind[s] == VIDEO)
            {
                st.videoSent++;
                st.videoLost += ok[s] == 1 ? 0 : 1;
            }
        }
        return;
    }
    // per (group, block): lost video, lost total; only complete groups count
    int32_t lastGroup = -1;
    for (uint32_t s = 0; s < ok.size(); s++)
    {
        lastGroup = std::max(lastGroup, plan.group[s]);
    }
    std::vector<uint32_t> lostAll(static_cast<size_t>(lastGroup + 1) * d, 0);
    std::vector<uint32_t> lostVid(lostAll.size(), 0);
    std::vector<uint32_t> nVid(lostAll.size(), 0);
    for (uint32_t s = 0; s < ok.size(); s++)
    {
        if (plan.group[s] < 0 || plan.group[s] == lastGroup)
        {
            continue; // the last group may be cut by the end of the run
        }
        size_t i = static_cast<size_t>(plan.group[s]) * d + plan.block[s];
        bool lost = ok[s] != 1;
        lostAll[i] += lost;
        if (plan.kind[s] == VIDEO)
        {
            nVid[i]++;
            lostVid[i] += lost;
        }
    }
    for (size_t i = 0; i < lostAll.size(); i++)
    {
        st.videoSent += nVid[i];
        if (lostAll[i] > m)
        {
            st.videoLost += lostVid[i];
        }
    }
    (void)k;
}

} // namespace

int
main(int argc, char* argv[])
{
    std::string modeText = "flrc:520:6";
    std::string bandText = "868";
    std::string prop = "fspl";
    std::string distances = "1000,2000,5000,10000,20000";
    double txPower = 22.0;
    double antennaGain = 2.0;
    double noiseFigure = 4.0;
    double droneHeight = 100.0;
    double groundHeight = 2.0;
    double speed = 20.0;
    double kFactor = 6.0;
    double systemLossDb = 0.0;
    uint32_t slots = 4000;
    std::string fec = "8,4,1";
    bool header = true;
    uint32_t seed = 1;
    // interference
    std::string intType = "none"; // none | burst | same
    double intPower = 20.0;
    double intDist = 1000.0;      // from the ground receiver
    double intHeight = -1.0;      // < 0: ground antenna height
    double intDuty = 0.1;
    double intBurstUs = 2000.0;
    double intBwHz = 0.0;         // 0 = same as the link
    double intOffsetHz = 0.0;
    double capture = -1.0;
    double earthK = 4.0 / 3.0;
    double groundEps = 15.0;
    double groundSigma = 0.005;
    double roughness = 0.0;
    std::string traceFile;

    CommandLine cmd(__FILE__);
    cmd.AddValue("mode",
                 "lora:SF:BW_kHz (HORIZON: implicit header, 12-symbol preamble) or flrc:KBPS:CR12",
                 modeText);
    cmd.AddValue("band", "868 (sub-GHz, 868 MHz) or 2g4 (2440 MHz)", bandText);
    cmd.AddValue("prop",
                 "fspl (Friis), tworay-rician (flat two-ray + fading), smoothearth (sphere: two-ray + "
                 "P.526 diffraction) or smoothearth-rician",
                 prop);
    cmd.AddValue("distances", "comma-separated ground distances in m", distances);
    cmd.AddValue("txPower", "TX power at the antenna connector, dBm", txPower);
    cmd.AddValue("antennaGain", "antenna gain - cable loss per side, dB", antennaGain);
    cmd.AddValue("noiseFigure", "receiver noise figure, dB", noiseFigure);
    cmd.AddValue("systemLoss", "extra fixed loss (body, polarisation, margin), dB", systemLossDb);
    cmd.AddValue("droneHeight", "drone height above ground, m", droneHeight);
    cmd.AddValue("groundHeight", "ground antenna height, m", groundHeight);
    cmd.AddValue("speed", "drone speed (Doppler of the fading), m/s", speed);
    cmd.AddValue("kFactor", "Rician K factor, dB", kFactor);
    cmd.AddValue("slots", "slots simulated per distance", slots);
    cmd.AddValue("fec", "block FEC K,M,D (M = 0: off)", fec);
    cmd.AddValue("header", "print the CSV header", header);
    cmd.AddValue("seed", "RNG run number", seed);
    cmd.AddValue("intType", "interferer: none, burst (noise-like) or same (another link, same mode)",
                 intType);
    cmd.AddValue("intPower", "interferer TX power (EIRP - antenna gain), dBm", intPower);
    cmd.AddValue("intDist", "interferer distance from the ground receiver, m", intDist);
    cmd.AddValue("intHeight", "interferer antenna height, m (< 0: as the ground station)", intHeight);
    cmd.AddValue("intDuty", "interferer duty cycle 0..1", intDuty);
    cmd.AddValue("intBurstUs", "interferer burst length (burst type), us", intBurstUs);
    cmd.AddValue("intBw", "interferer bandwidth, Hz (0 = link bandwidth)", intBwHz);
    cmd.AddValue("intOffset", "interferer centre frequency offset, Hz", intOffsetHz);
    cmd.AddValue("trace",
                 "write per-slot results (slot,kind,byte_errors; -1 = missed) of the last distance to FILE",
                 traceFile);
    cmd.AddValue("earthK", "effective earth radius factor (smoothearth)", earthK);
    cmd.AddValue("groundEps", "ground relative permittivity (smoothearth)", groundEps);
    cmd.AddValue("groundSigma", "ground conductivity S/m (smoothearth)", groundSigma);
    cmd.AddValue("roughness", "rms ground roughness m (smoothearth)", roughness);
    cmd.AddValue("capture", "capture threshold in dB for a later stronger packet (< 0: off)", capture);
    cmd.Parse(argc, argv);

    Lr20xxBand band = bandText == "2g4" ? Lr20xxBand::HF_2G4 : Lr20xxBand::SUB_GHZ;
    double freq = band == Lr20xxBand::HF_2G4 ? 2440e6 : 868e6;
    // the HORIZON firmware sends LoRa with implicit header and a 12-symbol preamble
    // (radio_firmware/src/radio.h LORA_PREAMBLE, LR20XX_RADIO_LORA_PKT_IMPLICIT)
    if (modeText.rfind("lora:", 0) == 0 && std::count(modeText.begin(), modeText.end(), ':') == 2)
    {
        modeText += ":5:12:implicit";
    }
    Lr20xxPhyMode mode = Lr20xxPhyMode::Parse(band, modeText);
    uint32_t fk = 8;
    uint32_t fm = 4;
    uint32_t fd = 1;
    {
        std::string f = fec;
        std::replace(f.begin(), f.end(), ',', ' ');
        std::istringstream is(f);
        is >> fk >> fm >> fd;
        NS_ABORT_MSG_IF(fk < 1 || fd < 1, "bad --fec");
    }
    Time toa = mode.GetTimeOnAir(kPacket);
    Time slot = mode.GetModulation() == Lr20xxModulation::FLRC ? toa + MicroSeconds(506)
                                                               : MicroSeconds(17540);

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
        std::cout << "mode,band,prop,tx_dbm,fec,int_type,int_dbm,int_dist_m,int_duty,distance_m,"
                     "slot_us,toa_us,sens_dbm,mean_rx_dbm,rssi_dbm,detect_pct,crc_clean_pct,"
                     "pkt_loss_pct,video_loss_pct,burst_max,video_kbps,link_kbps,horizon_km\n";
    }

    for (double d : dist)
    {
        RngSeedManager::SetSeed(12345);
        RngSeedManager::SetRun(seed);

        Ptr<Lr20xxChannel> channel = CreateObject<Lr20xxChannel>();
        Ptr<PropagationLossModel> loss;
        if (prop == "fspl")
        {
            Ptr<FriisPropagationLossModel> f = CreateObject<FriisPropagationLossModel>();
            f->SetFrequency(freq);
            f->SetSystemLoss(std::pow(10.0, systemLossDb / 10.0));
            loss = f;
        }
        else if (prop == "tworay-rician")
        {
            Ptr<TwoRayGroundPropagationLossModel> t =
                CreateObject<TwoRayGroundPropagationLossModel>();
            t->SetFrequency(freq);
            t->SetSystemLoss(std::pow(10.0, systemLossDb / 10.0));
            loss = t;
            Ptr<Lr20xxRicianFading> fad = CreateObject<Lr20xxRicianFading>();
            fad->SetAttribute("KFactor", DoubleValue(kFactor));
            fad->SetAttribute("Frequency", DoubleValue(freq));
            fad->SetAttribute("DopplerSpeed", DoubleValue(speed));
            fad->AssignStreams(100);
            channel->SetFading(fad);
        }
        else if (prop == "smoothearth" || prop == "smoothearth-rician")
        {
            Ptr<SmoothEarthPropagationLossModel> se =
                CreateObject<SmoothEarthPropagationLossModel>();
            se->SetAttribute("Frequency", DoubleValue(freq));
            se->SetAttribute("KFactor", DoubleValue(earthK));
            se->SetAttribute("Permittivity", DoubleValue(groundEps));
            se->SetAttribute("Conductivity", DoubleValue(groundSigma));
            se->SetAttribute("Roughness", DoubleValue(roughness));
            loss = se;
            if (prop == "smoothearth-rician")
            {
                Ptr<Lr20xxRicianFading> fad = CreateObject<Lr20xxRicianFading>();
                fad->SetAttribute("KFactor", DoubleValue(kFactor));
                fad->SetAttribute("Frequency", DoubleValue(freq));
                fad->SetAttribute("DopplerSpeed", DoubleValue(speed));
                fad->AssignStreams(100);
                channel->SetFading(fad);
            }
        }
        else
        {
            NS_ABORT_MSG("--prop must be fspl, tworay-rician, smoothearth or smoothearth-rician");
        }
        if (systemLossDb != 0 && (prop == "smoothearth" || prop == "smoothearth-rician"))
        {
            Ptr<RandomPropagationLossModel> sys = CreateObject<RandomPropagationLossModel>();
            sys->SetAttribute("Variable",
                              StringValue("ns3::ConstantRandomVariable[Constant=" +
                                          std::to_string(systemLossDb) + "]"));
            loss->SetNext(sys);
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
            phy->SetAttribute("Frequency", DoubleValue(freq));
            phy->SetAttribute("CaptureThreshold", DoubleValue(capture));
            channel->Add(phy);
            return phy;
        };
        // drone at (d, 0, h) flying tangentially: the distance stays constant over the short run
        Ptr<Lr20xxPhy> tx =
            makePhy(Vector(d, 0, droneHeight), Vector(0, speed, 0), txPower);
        Ptr<Lr20xxPhy> rx = makePhy(Vector(0, 0, groundHeight), Vector(0, 0, 0), txPower);
        tx->AssignStreams(1);
        rx->AssignStreams(2);

        RunStats st;
        Receiver r;
        r.ok.assign(slots, -1);
        r.errs.assign(slots, -1);
        r.st = &st;
        r.u = CreateObject<UniformRandomVariable>();
        r.u->SetStream(5);
        rx->SetReceiveCallback(MakeCallback(&Receiver::OnRx, &r));
        Plan plan = MakePlan(slots, fk, fm, fd);

        for (uint32_t s = 0; s < slots; s++)
        {
            if (plan.kind[s] == CMD)
            {
                continue;
            }
            st.sent++;
            Simulator::Schedule(slot * s, [tx, s]() {
                std::vector<uint8_t> buf(kPacket, 0);
                std::memcpy(buf.data(), &s, sizeof(s));
                tx->Send(Create<Packet>(buf.data(), kPacket));
            });
        }

        Time simEnd = slot * slots;
        if (intType != "none")
        {
            Ptr<Lr20xxPhy> ip = makePhy(Vector(0, intDist, intHeight < 0 ? groundHeight : intHeight),
                                      Vector(0, 0, 0),
                                      intPower);
            ip->SetAttribute("Frequency", DoubleValue(freq + intOffsetHz));
            ip->AssignStreams(3);
            Ptr<UniformRandomVariable> u = CreateObject<UniformRandomVariable>();
            u->SetStream(4);
            if (intType == "burst")
            {
                Time burst = MicroSeconds(intBurstUs);
                double bw = intBwHz > 0 ? intBwHz : mode.GetBandwidthHz();
                Time period = Seconds(burst.GetSeconds() / std::max(intDuty, 1e-6));
                for (Time t = Seconds(u->GetValue(0, period.GetSeconds())); t < simEnd; t += period)
                {
                    Time jitter = Seconds(u->GetValue(-0.25, 0.25) * period.GetSeconds());
                    Time at = std::max(Time(0), t + jitter);
                    Simulator::Schedule(at, [ip, burst, bw]() { ip->SendBurst(burst, bw); });
                }
            }
            else if (intType == "same")
            {
                // another HORIZON link of the same mode, its own unsynchronised slots, duty = share of
                // its slots used
                Time offset = Seconds(u->GetValue(0, slot.GetSeconds()));
                for (uint32_t s = 0; s < slots; s++)
                {
                    if (u->GetValue() >= intDuty)
                    {
                        continue;
                    }
                    uint32_t foreign = 0xFFFFFFFFu; // not one of our slots
                    Simulator::Schedule(offset + slot * s, [ip, foreign]() {
                        std::vector<uint8_t> buf(kPacket, 0);
                        std::memcpy(buf.data(), &foreign, sizeof(foreign));
                        ip->Send(Create<Packet>(buf.data(), kPacket));
                    });
                }
            }
            else
            {
                NS_ABORT_MSG("--intType must be none, burst or same");
            }
        }

        double meanRx = channel->GetMeanRxPowerDbm(tx, rx);
        Simulator::Stop(simEnd + Seconds(0.1));
        Simulator::Run();
        Simulator::Destroy();

        Evaluate(plan, r.ok, fk, fm, fd, st);
        if (!traceFile.empty())
        {
            std::ofstream tf(traceFile);
            tf << "slot,kind,byte_errors\n";
            for (uint32_t s = 0; s < slots; s++)
            {
                tf << s << ',' << (plan.kind[s] == CMD ? 'C' : 'D') << ',' << r.errs[s] << '\n';
            }
        }
        double runS = (slot * slots).GetSeconds();
        double videoKbps = (st.videoSent - st.videoLost) * kSymbol * 8.0 / runS / 1e3;
        double linkKbps = st.videoSent * kSymbol * 8.0 / runS / 1e3;
        std::ostringstream fecTxt;
        fecTxt << fk << "+" << fm << "x" << fd;
        std::cout << std::fixed << std::setprecision(2) << '"' << mode.GetName() << '"' << ','
                  << bandText << ',' << prop << ',' << txPower << ',' << fecTxt.str() << ','
                  << intType << ',' << intPower << ',' << intDist << ',' << intDuty << ',' << d
                  << ',' << slot.GetMicroSeconds() << ',' << toa.GetMicroSeconds() << ','
                  << mode.GetSensitivityDbm() << ',' << meanRx << ','
                  << (st.rssiN ? st.rssiSum / st.rssiN : -999.0) << ','
                  << 100.0 * st.detected / st.sent << ',' << 100.0 * st.crcClean / st.sent << ','
                  << 100.0 * (st.sent - st.rsOk) / st.sent << ','
                  << (st.videoSent ? 100.0 * st.videoLost / st.videoSent : 100.0) << ','
                  << st.burstMax << ',' << videoKbps << ',' << linkKbps << ','
                  << 4.12 * (std::sqrt(droneHeight) + std::sqrt(groundHeight)) << "\n";
    }
    return 0;
}
