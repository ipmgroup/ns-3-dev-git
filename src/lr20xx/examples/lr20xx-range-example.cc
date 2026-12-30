/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

/**
 * @file
 * @ingroup lr20xx
 * Packet error rate of an LR20xx link between a ground station and a node in the air, over
 * distance.
 *
 * A ground station (antenna 2 m above ground) sends packets to a node at --height (an aircraft).
 * For each distance the example prints the mean received power, the share of packets received
 * with a correct CRC and the share that were missed (not locked to, or preamble or sync word not
 * detected). The mean path loss is
 * SmoothEarthPropagationLossModel (earth curvature, ground reflection, diffraction beyond the
 * horizon) or Friis; the optional Rician fading makes consecutive packets see a correlated channel
 * for a node moving at --speed.
 *
 * Usage examples:
 *
 *     ./ns3 run "lr20xx-range-example --mode=flrc:520:6 --txPower=22"
 *     ./ns3 run "lr20xx-range-example --mode=lora:7:125 --band=subghz --height=100 --fading=1"
 *     ./ns3 run "lr20xx-range-example --mode=flrc:2600:9 --band=2g4 --frequency=2440e6"
 */

#include "ns3/command-line.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/double.h"
#include "ns3/lr20xx-channel.h"
#include "ns3/lr20xx-phy-mode.h"
#include "ns3/lr20xx-phy.h"
#include "ns3/lr20xx-rician-fading.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/smooth-earth-propagation-loss-model.h"

#include <cmath>
#include <iomanip>
#include <iostream>

using namespace ns3;

namespace
{

/// Counters of one distance point
struct Counters
{
    uint32_t ok = 0;      ///< received with a correct CRC
    uint32_t errors = 0;  ///< synchronised, with payload or CRC errors
    uint32_t locked = 0;  ///< locked to (synchronised or not)
    double rssiSumMw = 0; ///< sum of the mean RSSI of locked packets, mW
};

/**
 * Count one reception.
 * @param c the counters
 * @param info reception result
 */
void
OnRx(Counters* c, Ptr<Packet> /* packet */, const Lr20xxRxInfo& info)
{
    c->locked++;
    c->rssiSumMw += std::pow(10.0, info.meanRssiDbm / 10.0);
    if (info.crcOk)
    {
        c->ok++;
    }
    else if (info.synced)
    {
        c->errors++;
    }
}

} // namespace

int
main(int argc, char* argv[])
{
    std::string modeText = "flrc:520:6";
    std::string bandText = "subghz";
    double frequency = 868e6;
    double txPower = 22.0;
    double antennaGain = 2.0;
    double height = 300.0;
    double speed = 20.0;
    bool fading = false;
    double kFactor = 6.0;
    bool friis = false;
    uint32_t payload = 64;
    uint32_t packets = 500;
    double minKm = 10.0;
    double maxKm = 100.0;
    double stepKm = 10.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("mode",
                 "lora:SF:BW_kHz[:CR[:PREAMBLE]][:implicit|explicit][:li], flrc:KBPS:CR12 "
                 "(6 = 1/2, 9 = 3/4) or fsk:KBPS:PREAMBLE_BITS:SYNC_BITS (subghz)",
                 modeText);
    cmd.AddValue("band", "subghz or 2g4", bandText);
    cmd.AddValue("frequency", "carrier frequency, Hz", frequency);
    cmd.AddValue("txPower", "transmit power at the antenna connector, dBm", txPower);
    cmd.AddValue("antennaGain", "antenna gain minus cable loss at both ends, dB", antennaGain);
    cmd.AddValue("height", "antenna height of the airborne node, m", height);
    cmd.AddValue("speed", "radial speed of the airborne node, m/s (sets the Doppler)", speed);
    cmd.AddValue("fading", "add time-correlated Rician fading", fading);
    cmd.AddValue("kFactor", "Rician K factor, dB", kFactor);
    cmd.AddValue("friis", "use Friis instead of the smooth-earth model", friis);
    cmd.AddValue("payload", "payload length, bytes", payload);
    cmd.AddValue("packets", "packets per distance", packets);
    cmd.AddValue("minKm", "first distance, km", minKm);
    cmd.AddValue("maxKm", "last distance, km", maxKm);
    cmd.AddValue("stepKm", "distance step, km", stepKm);
    cmd.Parse(argc, argv);

    Lr20xxBand band = bandText == "2g4" ? Lr20xxBand::HF_2G4 : Lr20xxBand::SUB_GHZ;
    Lr20xxPhyMode mode = Lr20xxPhyMode::Parse(band, modeText);
    Time toa = mode.GetTimeOnAir(payload);

    std::cout << mode << ", " << payload << " B, time on air " << toa.As(Time::MS)
              << ", sensitivity " << mode.GetSensitivityDbm() << " dBm, " << txPower
              << " dBm, heights 2 m / " << height << " m, " << (friis ? "Friis" : "smooth earth")
              << (fading ? " + Rician" : "") << std::endl;
    std::cout << std::setw(8) << "km" << std::setw(12) << "rssi_dBm" << std::setw(10) << "ok_%"
              << std::setw(12) << "missed_%" << std::endl;

    int64_t stream = 1;
    for (double km = minKm; km <= maxKm + 1e-9; km += stepKm)
    {
        Ptr<PropagationLossModel> loss;
        if (friis)
        {
            loss = CreateObjectWithAttributes<FriisPropagationLossModel>("Frequency",
                                                                         DoubleValue(frequency));
        }
        else
        {
            loss =
                CreateObjectWithAttributes<SmoothEarthPropagationLossModel>("Frequency",
                                                                            DoubleValue(frequency));
        }
        auto channel = CreateObject<Lr20xxChannel>();
        channel->SetPropagationLossModel(loss);
        if (fading)
        {
            auto f = CreateObject<Lr20xxRicianFading>();
            f->SetAttribute("Frequency", DoubleValue(frequency));
            f->SetAttribute("KFactor", DoubleValue(kFactor));
            stream += f->AssignStreams(stream);
            channel->SetFading(f);
        }

        auto makePhy = [&](Vector pos, Vector vel) {
            auto mob = CreateObject<ConstantVelocityMobilityModel>();
            mob->SetPosition(pos);
            mob->SetVelocity(vel);
            auto phy = CreateObject<Lr20xxPhy>();
            phy->SetAttribute("TxPower", DoubleValue(txPower));
            phy->SetAttribute("AntennaGain", DoubleValue(antennaGain));
            phy->SetAttribute("Frequency", DoubleValue(frequency));
            phy->SetMode(mode);
            phy->SetMobility(mob);
            stream += phy->AssignStreams(stream);
            channel->Add(phy);
            return phy;
        };
        auto ground = makePhy(Vector(0, 0, 2), Vector(0, 0, 0));
        auto air = makePhy(Vector(km * 1e3, 0, height), Vector(speed, 0, 0));

        double meanRxDbm = channel->GetMeanRxPowerDbm(ground, air);
        Counters c;
        air->SetReceiveCallback(MakeBoundCallback(&OnRx, &c));
        Time period = toa + MilliSeconds(1);
        for (uint32_t i = 0; i < packets; i++)
        {
            Simulator::Schedule(period * i,
                                [ground, payload]() { ground->Send(Create<Packet>(payload)); });
        }
        Simulator::Run();
        Simulator::Destroy();

        // missed: never locked to, or preamble / sync word not detected
        uint32_t detected = c.ok + c.errors;
        double rssi = c.locked ? 10 * std::log10(c.rssiSumMw / c.locked) : meanRxDbm;
        std::cout << std::fixed << std::setprecision(1) << std::setw(8) << km << std::setw(12)
                  << rssi << std::setw(10) << 100.0 * c.ok / packets << std::setw(12)
                  << 100.0 * (packets - detected) / packets << std::endl;
    }
    return 0;
}
