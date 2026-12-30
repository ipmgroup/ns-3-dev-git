/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "ns3/constant-position-mobility-model.h"
#include "ns3/constant-velocity-mobility-model.h"
#include "ns3/double.h"
#include "ns3/lr20xx-channel.h"
#include "ns3/lr20xx-phy-mode.h"
#include "ns3/lr20xx-phy.h"
#include "ns3/lr20xx-rician-fading.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using namespace ns3;

/**
 * @defgroup lr20xx-tests LR20xx module tests
 * @ingroup lr20xx
 * @ingroup tests
 */

/**
 * @ingroup lr20xx-tests
 * @brief Time on air against values computed independently from the Semtech LR20xx driver
 * formulas (lr20xx_get_flrc_time_on_air_in_us, lr20xx_radio_lora_get_time_on_air_numerator) and
 * against a measurement on an LR2021.
 */
class Lr20xxTimeOnAirTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxTimeOnAirTest()
        : TestCase("LR20xx time on air")
    {
    }

  private:
    void DoRun() override
    {
        // FLRC 520 CR 1/2, 255 B: ceil(12 (6 + 16 + 2040) / 6) + 85 = 4209 bits, ceil(4209 / 0.52)
        auto f520 = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 6);
        NS_TEST_EXPECT_MSG_EQ(f520.GetTimeOnAir(255).GetMicroSeconds(), 8095, "FLRC 520");
        // FLRC 2600 CR 3/4, 255 B: ceil(12 * 2062 / 9) + 85 = 2835 bits -> 1091 us
        auto f2600 = Lr20xxPhyMode::Flrc(Lr20xxBand::HF_2G4, 2600, 9);
        NS_TEST_EXPECT_MSG_EQ(f2600.GetTimeOnAir(255).GetMicroSeconds(), 1091, "FLRC 2600");
        // the same with 10 B, uncoded: 16 + 80 + 85 = 181 bits -> 70 us
        auto unc = Lr20xxPhyMode::Flrc(Lr20xxBand::HF_2G4, 2600, 12);
        NS_TEST_EXPECT_MSG_EQ(unc.GetTimeOnAir(10).GetMicroSeconds(), 70, "FLRC uncoded");

        struct Lora
        {
            uint8_t sf;      ///< spreading factor
            double bw;       ///< bandwidth, Hz
            uint8_t cr;      ///< coding rate denominator
            uint16_t pre;    ///< preamble symbols (0: default)
            bool expl;       ///< explicit header
            uint32_t bytes;  ///< payload
            int64_t us;      ///< expected time on air
            const char* why; ///< case
        };

        // driver numerator (4 (Npre + 4 + 2 fine + Ndata) + 1) 2^(SF-2) - 1, divided by the
        // bandwidth
        const Lora cases[] = {
            {7, 125e3, 5, 8, false, 20, 51448, "SF7 BW125 implicit"},
            {7, 125e3, 5, 0, true, 20, 56568, "SF7 BW125 explicit, default preamble 8"},
            {5, 1000e3, 5, 12, false, 255, 17159, "SF5 BW1000 implicit"},
            {5, 1000e3, 5, 0, true, 255, 17319, "SF5 BW1000 explicit, default preamble 12"},
            {12, 125e3, 5, 0, true, 64, 2793464, "SF12 BW125, LDRO"},
            {11, 250e3, 5, 0, true, 20, 329724, "SF11 BW250, no LDRO"},
            {11, 203e3, 5, 0, true, 20, 456507, "SF11 BW203, LDRO"},
        };
        for (const auto& c : cases)
        {
            auto m = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, c.sf, c.bw, c.cr, c.pre, c.expl);
            NS_TEST_EXPECT_MSG_EQ_TOL(m.GetTimeOnAir(c.bytes).GetMicroSeconds(), c.us, 1, c.why);
        }
        // LR2021 measurement, SF5 BW1000 CR 4/5, 255 B, 12-symbol preamble, implicit header:
        // 17.21 ms from SetTx to the TX_DONE interrupt (includes the ramp-up)
        auto sf5 = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3, 5, 12, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(sf5.GetTimeOnAir(255).GetMicroSeconds(), 17210, 100, "measured");
        // FLRC: the preamble share of the airtime counts the coded bits (10 B, CR 1/2: 85 / 289)
        auto f = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 6);
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPreambleShare(10), 85.0 / 289.0, 1e-12, "FLRC share");

        // LoRa long interleaving, implicit header, 89 B + 2 B CRC = 91 B, preamble 12: values from
        // the long-interleaver branch of lr20xx_radio_lora_get_time_on_air_numerator, computed
        // independently in Python
        const struct
        {
            uint8_t sf;      ///< spreading factor
            int64_t us;      ///< expected time on air
            const char* why; ///< case
        } li[] = {{5, 7890, "SF5 BW812 LI"},
                  {6, 13417, "SF6 BW812 LI"},
                  {7, 23525, "SF7 BW812 LI"}};

        for (const auto& c : li)
        {
            auto m = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, c.sf, 812e3, 5, 12, false, true);
            NS_TEST_EXPECT_MSG_EQ_TOL(m.GetTimeOnAir(89).GetMicroSeconds(), c.us, 1, c.why);
        }
        // the short interleaver at the same setting is longer
        auto si = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 5, 812e3, 5, 12, false, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(si.GetTimeOnAir(89).GetMicroSeconds(), 8127, 1, "SF5 BW812 SI");
        // long interleaver, explicit header (other branch of the driver formula) and CR 4/8
        // (driver enum LR20XX_RADIO_LORA_CR_LI_4_8 = 7, coding rate denominator 8)
        auto liExp = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 5, 812e3, 5, 12, true, true);
        NS_TEST_EXPECT_MSG_EQ_TOL(liExp.GetTimeOnAir(89).GetMicroSeconds(),
                                  8206,
                                  1,
                                  "SF5 BW812 LI explicit");
        auto li48 = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 7, 812e3, 8, 8, true, true);
        NS_TEST_EXPECT_MSG_EQ_TOL(li48.GetTimeOnAir(89).GetMicroSeconds(),
                                  35979,
                                  1,
                                  "SF7 BW812 LI CR 4/8 explicit");

        // FSK 100 kbit/s, 16-bit preamble, 16-bit sync word, 89 B + 16 CRC bits:
        // (16 + 16 + 712 + 16) bits / 100 kbit/s = 7600 us
        auto fsk = Lr20xxPhyMode::Fsk(100000, 16, 16);
        NS_TEST_EXPECT_MSG_EQ(fsk.GetTimeOnAir(89).GetMicroSeconds(), 7600, "FSK 100 kbit/s");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetPreambleShare(89), 32.0 / 760.0, 1e-12, "FSK share");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetSyncShareOfHeader(), 0.5, 1e-12, "FSK sync share");
    }
};

/**
 * @ingroup lr20xx-tests
 * @brief Error model: 1 % PER at the datasheet sensitivity and reference payload, and the PER
 * curve against values computed independently (Python, BER = 0.5 erfc(sqrt(g)), sync word,
 * payload and CRC bits).
 */
class Lr20xxSensitivityTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxSensitivityTest()
        : TestCase("LR20xx PER at sensitivity")
    {
    }

  private:
    void DoRun() override
    {
        for (auto m : {Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 2600, 9),
                       Lr20xxPhyMode::Flrc(Lr20xxBand::HF_2G4, 260, 9),
                       Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3)})
        {
            for (double slope : {1.0, 3.0})
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(m.GetPsr(0.0, m.GetReferencePayload(), slope),
                                          0.99,
                                          1e-6,
                                          m.GetName());
            }
            // longer packets fail more
            NS_TEST_EXPECT_MSG_LT(m.GetPsr(0.0, 255), m.GetPsr(0.0, 10), m.GetName());
        }
        // 10-byte FLRC sub-GHz packet: 32 sync + 80 payload + 16 CRC bits
        auto f = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 9);
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-1.0, 10, 3.0), 0.6200, 1e-3, "S=3, -1 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-2.0, 10, 3.0), 0.0228, 1e-3, "S=3, -2 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-1.0, 10, 1.0), 0.9528, 1e-3, "S=1, -1 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-3.0, 10, 1.0), 0.6200, 1e-3, "S=1, -3 dB");
        // measured slopes: FLRC 0.6, LoRa 1.4 (LoRa: 64-byte reference payload, 16 CRC bits)
        auto l = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3);
        NS_TEST_EXPECT_MSG_EQ(f.GetWaterfallSlope(), 0.6, "FLRC slope");
        NS_TEST_EXPECT_MSG_EQ(l.GetWaterfallSlope(), 1.4, "LoRa slope");
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-3.0, 10, 0.6), 0.8728, 1e-3, "S=0.6, -3 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(f.GetPsr(-6.0, 10, 0.6), 0.4477, 1e-3, "S=0.6, -6 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(l.GetPsr(-2.0, 64, 1.4), 0.4715, 1e-3, "S=1.4, -2 dB");

        // datasheet tables (CR 3/4); CR 1/2 as CR 3/4, uncoded 4 dB worse (estimate)
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 2600, 9).GetSensitivityDbm(),
            -100.5,
            1e-9,
            "table sub-GHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::Flrc(Lr20xxBand::HF_2G4, 2600, 9).GetSensitivityDbm(),
            -99.0,
            1e-9,
            "table 2.4 GHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 6).GetSensitivityDbm(),
            -108.5,
            1e-9,
            "CR 1/2");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 12).GetSensitivityDbm(),
            -104.5,
            1e-9,
            "uncoded");
        // the default mode is FLRC 520 CR 1/2 sub-GHz
        NS_TEST_EXPECT_MSG_EQ((Lr20xxPhyMode() == Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 6)),
                              true,
                              "default mode");
        NS_TEST_EXPECT_MSG_EQ_TOL(Lr20xxPhyMode().GetSensitivityDbm(), -108.5, 1e-9, "default");

        // FSK: datasheet Table 3-14 at 0.1 % BER, 100 kbit/s -110.5 dBm, Bw333; BER 1e-3 at zero
        // margin for any slope; 16 sync + 80 payload + 16 CRC bits: 0.999^112 = 0.8940
        auto fsk = Lr20xxPhyMode::Fsk(100000, 16, 16);
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetSensitivityDbm(), -110.5, 1e-9, "FSK 100 table");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetBandwidthHz(), 333e3, 1e-6, "FSK 100 bandwidth");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetBer(0.0, 1.0), 1e-3, 1e-9, "FSK BER at sensitivity");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetBer(0.0, 2.5), 1e-3, 1e-9, "FSK BER, other slope");
        NS_TEST_EXPECT_MSG_EQ_TOL(fsk.GetPsr(0.0, 10), 0.8940, 1e-4, "FSK PSR 10 B");
        NS_TEST_EXPECT_MSG_EQ(fsk.GetWaterfallSlope(), 1.0, "FSK slope (not measured)");
        NS_TEST_EXPECT_MSG_EQ(fsk.GetSyncBits(), 16, "FSK sync bits");

        // mode strings
        NS_TEST_EXPECT_MSG_EQ((Lr20xxPhyMode::Parse(Lr20xxBand::SUB_GHZ, "fsk:100:16:16") == fsk),
                              true,
                              "parse fsk");
        NS_TEST_EXPECT_MSG_EQ(
            (Lr20xxPhyMode::Parse(Lr20xxBand::HF_2G4, "lora:5:812:5:12:implicit:li") ==
             Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 5, 812e3, 5, 12, false, true)),
            true,
            "parse LoRa LI");
        NS_TEST_EXPECT_MSG_EQ(
            (Lr20xxPhyMode::Parse(Lr20xxBand::HF_2G4, "lora:5:812:5:12:implicit:li") ==
             Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 5, 812e3, 5, 12, false, false)),
            false,
            "LI differs from SI");
    }
};

/**
 * @ingroup lr20xx-tests
 * @brief Rician fading has unit mean power and is correlated over less than the coherence time.
 */
class Lr20xxFadingTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxFadingTest()
        : TestCase("LR20xx Rician fading")
    {
    }

  private:
    void DoRun() override
    {
        auto a = CreateObject<ConstantVelocityMobilityModel>();
        auto f = CreateObject<Lr20xxRicianFading>();
        f->SetAttribute("KFactor", DoubleValue(0.0));
        f->SetAttribute("DopplerSpeed", DoubleValue(20.0));
        f->SetAttribute("Frequency", DoubleValue(868e6));
        f->AssignStreams(7);
        // the time average of one sum-of-sinusoids realisation deviates from 1 (slow beats of
        // oscillators with close Doppler shifts: standard deviation about 0.045 per link over
        // 100 s); average over 8 independent links (about 0.016). The fading keys a link by the
        // mobility model pointers, so every model is kept alive to get a new link each time.
        const int links = 8;
        const int n = 20000;
        double sum = 0;
        double near = 0;
        std::vector<Ptr<ConstantVelocityMobilityModel>> others;
        for (int k = 0; k < links; k++)
        {
            auto b = CreateObject<ConstantVelocityMobilityModel>();
            b->SetPosition(Vector(1000, 0, 100));
            others.push_back(b);
            for (int i = 0; i < n; i++)
            {
                Time t = MilliSeconds(static_cast<uint64_t>(i) * 5);
                double g0 = f->GetGainDb(a, b, t);
                double g1 = f->GetGainDb(a, b, t + MicroSeconds(100));
                sum += std::pow(10.0, g0 / 10.0);
                near += std::abs(g1 - g0);
            }
        }
        // f_d = 58 Hz, coherence 7.3 ms: 100 us apart the gain hardly moves
        NS_TEST_EXPECT_MSG_EQ_TOL(sum / (links * n), 1.0, 0.1, "mean power");
        NS_TEST_EXPECT_MSG_LT(near / (links * n), 0.5, "correlation over 100 us");
        NS_TEST_EXPECT_MSG_EQ_TOL(f->GetCoherenceTime(a, others.front()).GetMilliSeconds(),
                                  7,
                                  1,
                                  "coherence");
    }
};

/**
 * @ingroup lr20xx-tests
 * @brief FLRC packet reception through Lr20xxChannel: the PER around the sensitivity, an
 * interferer in the channel, beside it and far away, and half duplex.
 */
class Lr20xxLinkTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxLinkTest()
        : TestCase("LR20xx link"),
          m_ok(0)
    {
    }

  private:
    /// What the receiver does during every packet
    enum class RxAction
    {
        NONE,  ///< only receive
        SEND,  ///< send a packet
        BURST, ///< send a burst
    };

    /**
     * Count a reception with a correct CRC.
     * @param info reception result
     */
    void OnRx(Ptr<Packet> /* packet */, const Lr20xxRxInfo& info)
    {
        if (info.crcOk)
        {
            m_ok++;
        }
    }

    /**
     * Send packets over a link with a fixed received power (no path loss, no fading).
     * @param rxDbm received power of the wanted signal, dBm
     * @param intDbm received power of an interferer burst over every packet, dBm (NaN: none)
     * @param intOffsetHz frequency offset of the interferer, Hz
     * @param action what the receiver does during every packet
     * @param mode modem setting of all radios
     * @return share of the packets received with a correct CRC
     */
    double Run(double rxDbm,
               double intDbm,
               double intOffsetHz,
               RxAction action,
               const Lr20xxPhyMode& mode = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 9))
    {
        const uint32_t n = 400;
        const uint32_t payload = 10;
        // no PropagationLossModel: the received power equals the transmit power
        auto channel = CreateObject<Lr20xxChannel>();
        auto make = [&](double txDbm, double freq, double x) {
            auto phy = CreateObject<Lr20xxPhy>();
            phy->SetAttribute("TxPower", DoubleValue(txDbm));
            phy->SetAttribute("AntennaGain", DoubleValue(0.0));
            phy->SetAttribute("Frequency", DoubleValue(freq));
            phy->SetMode(mode);
            auto mob = CreateObject<ConstantPositionMobilityModel>();
            mob->SetPosition(Vector(x, 0, 0));
            phy->SetMobility(mob);
            channel->Add(phy);
            return phy;
        };
        auto tx = make(rxDbm, 868e6, 0);
        auto rx = make(0.0, 868e6, 10);
        Ptr<Lr20xxPhy> interferer;
        if (!std::isnan(intDbm))
        {
            interferer = make(intDbm, 868e6 + intOffsetHz, 20);
        }
        channel->AssignStreams(11);
        m_ok = 0;
        rx->SetReceiveCallback(MakeCallback(&Lr20xxLinkTest::OnRx, this));
        Time toa = mode.GetTimeOnAir(payload);
        double bw = mode.GetBandwidthHz();
        for (uint32_t i = 0; i < n; i++)
        {
            Time t = (toa + MilliSeconds(1)) * i;
            Simulator::Schedule(t, [tx, payload]() { tx->Send(Create<Packet>(payload)); });
            if (interferer)
            {
                Simulator::Schedule(t, [interferer, toa, bw]() { interferer->SendBurst(toa, bw); });
            }
            if (action == RxAction::SEND)
            {
                Simulator::Schedule(t + toa / 4,
                                    [rx, payload]() { rx->Send(Create<Packet>(payload)); });
            }
            else if (action == RxAction::BURST)
            {
                Simulator::Schedule(t + toa / 4,
                                    [rx, bw]() { rx->SendBurst(MicroSeconds(50), bw); });
            }
        }
        Simulator::Run();
        Simulator::Destroy();
        return static_cast<double>(m_ok) / n;
    }

    void DoRun() override
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        auto mode = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 9);
        double sens = mode.GetSensitivityDbm();
        double slope = mode.GetWaterfallSlope();
        double reqSinr = mode.GetRequiredSinrDb(4.0); // default NoiseFigure
        // without interference the SINR margin is the power over the sensitivity; the packet
        // (425 us) is one segment, so the share of good packets is the analytic packet success
        // rate with the mode's measured waterfall slope (checked against independently computed
        // values in Lr20xxSensitivityTest); 400 packets give a standard deviation of 0.012 at the
        // -2 dB point and 0.005 at the sensitivity (tolerances of 5 standard deviations)
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(sens - 2, nan, 0, RxAction::NONE),
                                  mode.GetPsr(-2, 10, slope),
                                  0.06,
                                  "-2 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(sens, nan, 0, RxAction::NONE), 0.99, 0.025, "0 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(sens + 3, nan, 0, RxAction::NONE), 1.0, 0.01, "3 dB above");
        // more than LockMargin (3 dB) below the sensitivity the receiver does not lock
        NS_TEST_EXPECT_MSG_EQ(Run(sens - 4, nan, 0, RxAction::NONE), 0.0, "4 dB below");
        // a co-channel interferer 10 dB stronger than the signal: SINR -10 dB
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(-70, -60, 0, RxAction::NONE),
                                  mode.GetPsr(-10 - reqSinr, 10, slope),
                                  0.02,
                                  "co-channel");
        // adjacent channel (900 kHz, 600 kHz wide channels, ACR 50 dB): 40 dB stronger leaves
        // 10 dB SINR, 60 dB stronger leaves -10 dB
        NS_TEST_EXPECT_MSG_EQ(Run(-70, -30, 900e3, RxAction::NONE), 1.0, "adjacent +40 dB");
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(-70, -10, 900e3, RxAction::NONE),
                                  mode.GetPsr(-10 - reqSinr, 10, slope),
                                  0.02,
                                  "adjacent +60 dB");
        // 40 MHz away the blocking rejection (65 dB) applies
        NS_TEST_EXPECT_MSG_EQ(Run(-70, -40, 40e6, RxAction::NONE), 1.0, "blocking");
        // half duplex: a receiver that starts a packet or a burst loses the reception
        NS_TEST_EXPECT_MSG_EQ(Run(-70, nan, 0, RxAction::SEND), 0.0, "half duplex, packet");
        NS_TEST_EXPECT_MSG_EQ(Run(-70, nan, 0, RxAction::BURST), 0.0, "half duplex, burst");

        // FSK 100 kbit/s, 32-bit sync word (the datasheet measurement conditions): at the
        // sensitivity the BER is 0.1 %, so 10-byte packets (32 + 80 + 16 bits) succeed with
        // 0.999^128 = 0.880 (standard deviation 0.016 with 400 packets, tolerance 5.2 of them);
        // 3 dB above nearly all; more than LockMargin below none
        auto fsk = Lr20xxPhyMode::Fsk(100000, 32, 32);
        double fskSens = fsk.GetSensitivityDbm();
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(fskSens, nan, 0, RxAction::NONE, fsk),
                                  fsk.GetPsr(0, 10, fsk.GetWaterfallSlope()),
                                  0.085,
                                  "FSK at sensitivity");
        NS_TEST_EXPECT_MSG_EQ_TOL(Run(fskSens + 3, nan, 0, RxAction::NONE, fsk),
                                  fsk.GetPsr(3, 10, fsk.GetWaterfallSlope()),
                                  0.03,
                                  "FSK 3 dB above");
        NS_TEST_EXPECT_MSG_EQ(Run(fskSens - 4, nan, 0, RxAction::NONE, fsk), 0.0, "FSK 4 dB below");
    }

    uint32_t m_ok; ///< packets received with a correct CRC
};

/**
 * @ingroup lr20xx-tests
 * @brief A long LoRa packet (SF12, 2.8 s): an interferer at its start still counts when the
 * reception is decided, after other signals came and went; the preamble, sync word and start of
 * frame decide detection, with the packet's own preamble length.
 */
class Lr20xxLongPacketTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxLongPacketTest()
        : TestCase("LR20xx long LoRa packet")
    {
    }

  private:
    /**
     * Store the reception result.
     * @param info reception result
     */
    void OnRx(Ptr<Packet> /* packet */, const Lr20xxRxInfo& info)
    {
        m_info = info;
        m_count++;
    }

    /**
     * Send one SF12 packet at -120 dBm (sensitivity -141.5 dBm).
     * @param burstDbm power of a co-channel burst, dBm (NaN: none)
     * @param burstStart start of the burst
     * @param burstLength length of the burst
     * @param txPreamble preamble symbols of the packet
     * @param rxPreamble preamble symbols the receiver is set to
     */
    void Run(double burstDbm,
             Time burstStart,
             Time burstLength,
             uint16_t txPreamble = 8,
             uint16_t rxPreamble = 8)
    {
        auto txMode = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 12, 125e3, 5, txPreamble);
        auto rxMode = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 12, 125e3, 5, rxPreamble);
        auto channel = CreateObject<Lr20xxChannel>();
        auto make = [&](double txDbm, double freq, double x, const Lr20xxPhyMode& mode) {
            auto phy = CreateObject<Lr20xxPhy>();
            phy->SetAttribute("TxPower", DoubleValue(txDbm));
            phy->SetAttribute("AntennaGain", DoubleValue(0.0));
            phy->SetAttribute("Frequency", DoubleValue(freq));
            phy->SetMode(mode);
            auto mob = CreateObject<ConstantPositionMobilityModel>();
            mob->SetPosition(Vector(x, 0, 0));
            phy->SetMobility(mob);
            channel->Add(phy);
            return phy;
        };
        auto tx = make(-120, 868e6, 0, txMode);
        auto rx = make(0, 868e6, 1, rxMode);
        auto burst = make(std::isnan(burstDbm) ? -200 : burstDbm, 868e6, 2, txMode);
        auto other = make(-60, 900e6, 3, txMode);
        channel->AssignStreams(5);
        m_count = 0;
        rx->SetReceiveCallback(MakeCallback(&Lr20xxLongPacketTest::OnRx, this));
        Simulator::Schedule(Seconds(0), [tx]() { tx->Send(Create<Packet>(64)); });
        if (!std::isnan(burstDbm))
        {
            Simulator::Schedule(burstStart,
                                [burst, burstLength]() { burst->SendBurst(burstLength, 125e3); });
        }
        // unrelated signals far away arrive later and end long before the packet
        Simulator::Schedule(Seconds(1.5), [other]() { other->SendBurst(MilliSeconds(10), 125e3); });
        Simulator::Schedule(Seconds(2.2), [other]() { other->SendBurst(MilliSeconds(10), 125e3); });
        Simulator::Run();
        Simulator::Destroy();
    }

    void DoRun() override
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        Run(nan, Seconds(0), Seconds(0));
        NS_TEST_EXPECT_MSG_EQ(m_count, 1, "one reception");
        NS_TEST_EXPECT_MSG_EQ(m_info.crcOk, true, "clean packet");
        // a -80 dBm burst over the payload (1 s to 1.3 s, after the 0.4 s preamble): SINR -40 dB,
        // 17.5 dB below the -22.5 dB that SF12 BW125 needs (datasheet co-channel rejection 22.5 dB)
        Run(-80, Seconds(1.0), MilliSeconds(300));
        NS_TEST_EXPECT_MSG_EQ(m_info.synced, true, "preamble clean");
        NS_TEST_EXPECT_MSG_LT(m_info.minSinrDb, -39.0, "burst still counted at the end");
        NS_TEST_EXPECT_MSG_EQ(m_info.crcOk, false, "payload hit");
        // a -90 dBm burst (SINR -30 dB) over the preamble: the packet is not detected
        Run(-90, MilliSeconds(1), MilliSeconds(300));
        NS_TEST_EXPECT_MSG_EQ(m_count, 1, "locked before the burst");
        NS_TEST_EXPECT_MSG_EQ(m_info.synced, false, "preamble hit");
        // symbols of 32.768 ms: preamble 0-262 ms, sync word and start of frame 262-401 ms; a
        // burst over the sync word and start of frame only prevents detection as well
        Run(-90, MilliSeconds(270), MilliSeconds(125));
        NS_TEST_EXPECT_MSG_EQ(m_info.synced, false, "sync word hit");
        // a 16-symbol preamble seen by a receiver set to 8: a burst over the first 8 symbols
        // leaves 8 clean ones, and the packet (sync word at 524-664 ms) is detected
        Run(-90, MilliSeconds(1), MilliSeconds(260), 16, 8);
        NS_TEST_EXPECT_MSG_EQ(m_info.synced, true, "long preamble, start hit");
        NS_TEST_EXPECT_MSG_EQ(m_info.crcOk, true, "long preamble, payload clean");
        // an 8-symbol preamble seen by a receiver set to 16: a burst at 402-530 ms hits the
        // payload of the packet, not a preamble; it covers only about four symbols, so it is made
        // 10 dB stronger than the others (SINR -40 dB, BER near 0.5 with the LoRa slope 1.4)
        Run(-80, MilliSeconds(402), MilliSeconds(128), 8, 16);
        NS_TEST_EXPECT_MSG_EQ(m_info.synced, true, "short preamble, preamble clean");
        NS_TEST_EXPECT_MSG_EQ(m_info.crcOk, false, "short preamble, payload hit");
    }

    Lr20xxRxInfo m_info{}; ///< last reception
    uint32_t m_count{0};   ///< receptions
};

/**
 * @ingroup lr20xx-tests
 * @brief LoRa preamble detection under fast fading does not depend on MaxSegment: the preamble
 * SINR is averaged per symbol, so the share of detected packets is the same for 0.5 ms and 8 ms
 * segments, and close to 1 at a 15 dB mean margin.
 */
class Lr20xxFadingDetectionTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxFadingDetectionTest()
        : TestCase("LR20xx LoRa detection under fading")
    {
    }

  private:
    /**
     * Count a synchronised reception.
     * @param info reception result
     */
    void OnRx(Ptr<Packet> /* packet */, const Lr20xxRxInfo& info)
    {
        if (info.synced)
        {
            m_synced++;
        }
    }

    /**
     * Send LoRa SF10 BW125 packets 15 dB above the sensitivity through Rician fading (K 6 dB,
     * 20 m/s at 868 MHz: coherence time 7.3 ms, shorter than the 8.2 ms symbol).
     * @param maxSegment the MaxSegment attribute of the receiver
     * @return share of the packets that were detected
     */
    double Run(Time maxSegment)
    {
        const uint32_t n = 300;
        auto mode = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 10, 125e3);
        auto channel = CreateObject<Lr20xxChannel>();
        auto fading = CreateObject<Lr20xxRicianFading>();
        fading->SetAttribute("KFactor", DoubleValue(6.0));
        fading->SetAttribute("DopplerSpeed", DoubleValue(20.0));
        channel->SetFading(fading);
        auto make = [&](double txDbm, double x) {
            auto phy = CreateObject<Lr20xxPhy>();
            phy->SetAttribute("TxPower", DoubleValue(txDbm));
            phy->SetAttribute("AntennaGain", DoubleValue(0.0));
            phy->SetAttribute("MaxSegment", TimeValue(maxSegment));
            phy->SetMode(mode);
            auto mob = CreateObject<ConstantPositionMobilityModel>();
            mob->SetPosition(Vector(x, 0, 0));
            phy->SetMobility(mob);
            channel->Add(phy);
            return phy;
        };
        auto tx = make(mode.GetSensitivityDbm() + 15, 0);
        auto rx = make(0, 1);
        channel->AssignStreams(3);
        m_synced = 0;
        rx->SetReceiveCallback(MakeCallback(&Lr20xxFadingDetectionTest::OnRx, this));
        Time period = mode.GetTimeOnAir(20) + MilliSeconds(10);
        for (uint32_t i = 0; i < n; i++)
        {
            Simulator::Schedule(period * i, [tx]() { tx->Send(Create<Packet>(20)); });
        }
        Simulator::Run();
        Simulator::Destroy();
        return static_cast<double>(m_synced) / n;
    }

    void DoRun() override
    {
        double fine = Run(MicroSeconds(500));
        double coarse = Run(MilliSeconds(8));
        NS_TEST_EXPECT_MSG_GT(fine, 0.98, "detected at 15 dB margin");
        NS_TEST_EXPECT_MSG_EQ_TOL(fine, coarse, 0.02, "independent of MaxSegment");
    }

    uint32_t m_synced{0}; ///< detected packets
};

/**
 * @ingroup lr20xx-tests
 * @brief LoRa sensitivity from the datasheet tables, bandwidth spelling, parsing, equality,
 * rejection figures.
 */
class Lr20xxLoraTableTest : public TestCase
{
  public:
    /// Constructor
    Lr20xxLoraTableTest()
        : TestCase("LR20xx LoRa table")
    {
    }

  private:
    void DoRun() override
    {
        // LR20xx datasheet Rev. 2.1, Table 3-17 and 3-18
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 12, 125e3).GetSensitivityDbm(),
            -141.5,
            1e-9,
            "sub-GHz SF12 BW125");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3).GetSensitivityDbm(),
            -112.5,
            1e-9,
            "sub-GHz SF5 BW1000");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 12, 203e3).GetSensitivityDbm(),
            -137.0,
            1e-9,
            "2.4 GHz SF12 BW203");
        // the datasheet labels 812 kHz "800": both spellings and the SX1280 812.5 kHz select it
        for (double bw : {800e3, 812e3, 812.5e3})
        {
            auto m = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 12, bw);
            NS_TEST_EXPECT_MSG_EQ_TOL(m.GetSensitivityDbm(), -132.0, 1e-9, "BW 812");
            NS_TEST_EXPECT_MSG_EQ(m.GetBandwidthHz(), 812e3, "BW 812");
        }
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 9, 62.5e3).GetSensitivityDbm(),
            -135.0,
            1e-9,
            "BW 62.5");
        // parsing and equality: header and preamble are part of the mode
        auto p = Lr20xxPhyMode::Parse(Lr20xxBand::SUB_GHZ, "lora:5:1000:5:12:implicit");
        NS_TEST_EXPECT_MSG_EQ(
            (p == Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3, 5, 12, false)),
            true,
            "parse");
        NS_TEST_EXPECT_MSG_EQ((p == Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 5, 1000e3)),
                              false,
                              "explicit differs");
        // the header word may follow the coding rate directly
        NS_TEST_EXPECT_MSG_EQ((Lr20xxPhyMode::Parse(Lr20xxBand::SUB_GHZ, "lora:7:125:5:implicit") ==
                               Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3, 5, 0, false)),
                              true,
                              "parse lora:7:125:5:implicit");
        NS_TEST_EXPECT_MSG_EQ((Lr20xxPhyMode::Parse(Lr20xxBand::SUB_GHZ, "LoRa:7:125") ==
                               Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3)),
                              true,
                              "parse defaults");
        // a receiver takes packets with another preamble length, not with another header
        auto rx = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3, 5, 8);
        NS_TEST_EXPECT_MSG_EQ(
            rx.CanReceive(Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3, 5, 16)),
            true,
            "preamble length");
        NS_TEST_EXPECT_MSG_EQ(
            rx.CanReceive(Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3, 5, 8, false)),
            false,
            "header type");
        // ACR and blocking from the datasheet (Tables 3-17 and 3-18)
        auto sf12 = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 12, 125e3);
        auto sf7 = Lr20xxPhyMode::LoRa(Lr20xxBand::SUB_GHZ, 7, 125e3);
        NS_TEST_EXPECT_MSG_EQ_TOL(sf12.GetAdjacentChannelRejectionDb(), 75.0, 1e-9, "ACR SF12");
        NS_TEST_EXPECT_MSG_EQ_TOL(sf7.GetBlockingRejectionDb(1e6), 64.0, 1e-9, "BI SF7 1 MHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(sf7.GetBlockingRejectionDb(2e6), 76.0, 1e-9, "BI SF7 2 MHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(sf12.GetBlockingRejectionDb(10e6), 100.0, 1e-9, "BI SF12 10 MHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(sf12.GetBlockingRejectionDb(40e6), 100.0, 1e-9, "BI beyond");
        // halfway in log(offset) between 2 and 10 MHz
        NS_TEST_EXPECT_MSG_EQ_TOL(sf7.GetBlockingRejectionDb(2e6 * std::sqrt(5.0)),
                                  81.0,
                                  1e-9,
                                  "BI log interpolation");
        auto hf7 = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 7, 812e3);
        auto hf12 = Lr20xxPhyMode::LoRa(Lr20xxBand::HF_2G4, 12, 812e3);
        NS_TEST_EXPECT_MSG_EQ_TOL(hf7.GetAdjacentChannelRejectionDb(), 53.0, 1e-9, "2.4 ACR SF7");
        NS_TEST_EXPECT_MSG_EQ_TOL(hf12.GetAdjacentChannelRejectionDb(), 68.0, 1e-9, "2.4 ACR SF12");
        NS_TEST_EXPECT_MSG_EQ_TOL(hf7.GetBlockingRejectionDb(2e6), 54.0, 1e-9, "2.4 BI SF7");
        NS_TEST_EXPECT_MSG_EQ_TOL(hf12.GetBlockingRejectionDb(10e6), 82.0, 1e-9, "2.4 BI SF12");
        // blocking starts at the first datasheet offset, but not inside two channel widths
        NS_TEST_EXPECT_MSG_EQ_TOL(sf7.GetBlockingOffsetHz(), 1e6, 1e-9, "offset 125 kHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(hf7.GetBlockingOffsetHz(), 2e6, 1e-9, "offset 2.4 GHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 2600, 9).GetBlockingOffsetHz(),
            2 * 2666e3,
            1e-6,
            "offset FLRC 2600");
    }
};

/**
 * @ingroup lr20xx-tests
 * @brief LR20xx test suite.
 */
class Lr20xxTestSuite : public TestSuite
{
  public:
    /// Constructor
    Lr20xxTestSuite()
        : TestSuite("lr20xx", Type::UNIT)
    {
        AddTestCase(new Lr20xxTimeOnAirTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxSensitivityTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxFadingTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxLoraTableTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxLinkTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxLongPacketTest, TestCase::Duration::QUICK);
        AddTestCase(new Lr20xxFadingDetectionTest, TestCase::Duration::QUICK);
    }
};

static Lr20xxTestSuite g_lr20xxTestSuite; ///< static instance
