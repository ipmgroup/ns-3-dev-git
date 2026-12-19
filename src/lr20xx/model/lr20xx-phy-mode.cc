/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#include "lr20xx-phy-mode.h"

#include "ns3/abort.h"
#include "ns3/assert.h"
#include "ns3/log.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <sstream>
#include <vector>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("Lr20xxPhyMode");

namespace
{

/// LoRa bandwidths of the LR20xx driver, Hz (lr20xx_radio_lora_get_bw_in_hz)
const std::vector<double> LORA_BANDWIDTHS =
    {31250, 62500, 125000, 203000, 250000, 406000, 500000, 812000, 1000000};

/// FLRC sync word bits that must be received without error
constexpr uint32_t FLRC_SYNC_BITS = 32;
/// FLRC bits before the coded part: preamble 32 + training sequence 21 + sync word 32
constexpr uint32_t FLRC_UNCODED_BITS = 85;
/// CRC length, bits (all modulations)
constexpr uint32_t CRC_BITS = 16;
/// Waterfall slope fitted to the PER curve measured on an LR2021 (FLRC 520 kbit/s, CR 1/2)
constexpr double FLRC_WATERFALL_SLOPE = 0.6;
/// Waterfall slope fitted to the PER curve measured on an LR2021 (LoRa SF5, 1 MHz, CR 4/5)
constexpr double LORA_WATERFALL_SLOPE = 1.4;
/// FSK waterfall slope: not measured, 1 (the plain BPSK-like curve) is an estimate
constexpr double FSK_WATERFALL_SLOPE = 1.0;
/// FSK bit error rate at the datasheet sensitivity (Table 3-14 is given at 0.1 % BER)
constexpr double FSK_BER_AT_SENSITIVITY = 1e-3;

/// One row of the FLRC or FSK sensitivity tables.
struct SensRow
{
    double key;   ///< FLRC or FSK raw bit rate, kbit/s
    double sens;  ///< sensitivity in dBm at 1 % PER
    double bwKhz; ///< receiver channel filter bandwidth, kHz
};

/// LR20xx datasheet Rev. 2.1, Table 3-12 (FLRC sub-GHz, 10-byte payload), CR 3/4, BT 0.5
const std::vector<SensRow> FLRC_SENSITIVITY_SUB_GHZ = {{2600, -100.5, 2666},
                                                       {2080, -101.5, 2666},
                                                       {1300, -104.5, 1200},
                                                       {1040, -105.0, 1200},
                                                       {650, -107.0, 600},
                                                       {520, -108.5, 600},
                                                       {325, -110.0, 300},
                                                       {260, -111.0, 300}};
/// LR20xx datasheet Rev. 2.1, Table 3-13 (FLRC 2.4 GHz, 31-byte payload), CR 3/4, BT 0.5
const std::vector<SensRow> FLRC_SENSITIVITY_2G4 = {{2600, -99.0, 2666},
                                                   {2080, -100.0, 2666},
                                                   {1300, -101.5, 1200},
                                                   {1040, -102.5, 1200},
                                                   {650, -104.0, 600},
                                                   {520, -105.0, 600},
                                                   {325, -108.0, 300},
                                                   {260, -108.5, 300}};

/**
 * LR20xx datasheet Rev. 2.1, Table 3-14 (FSK sub-GHz, 0.1 % BER, G13 rx_boost 7): bit rate in
 * kbit/s, sensitivity, receiver bandwidth (Bw555 etc.) in kHz.
 */
const std::vector<SensRow> FSK_SENSITIVITY_SUB_GHZ = {{250, -106.0, 555},
                                                      {100, -110.5, 333},
                                                      {50, -116.0, 138},
                                                      {38.4, -113.0, 185},
                                                      {4.8, -121.5, 27},
                                                      {1.2, -124.5, 17}};

/// One row of the LoRa sensitivity tables.
struct LoraSensRow
{
    Lr20xxBand band; ///< radio path
    double bwKhz;    ///< LoRa bandwidth, kHz
    int sf;          ///< spreading factor
    double sens;     ///< sensitivity in dBm at 1 % PER, CR 4/5, 64-byte payload
};

/**
 * LR20xx datasheet Rev. 2.1, Table 3-17 (LoRa sub-GHz) and Table 3-18 (LoRa 2.4 GHz). The tables
 * label the SX1280-compatible bandwidths 200, 400 and 800 kHz and the narrow ones 31 and 62 kHz;
 * the bandwidths below are those of the Semtech driver (lr20xx_radio_lora_get_bw_in_hz).
 */
const std::vector<LoraSensRow> LORA_SENSITIVITY = {
    {Lr20xxBand::SUB_GHZ, 1000, 5, -112.5},   {Lr20xxBand::SUB_GHZ, 1000, 6, -115.5},
    {Lr20xxBand::SUB_GHZ, 1000, 7, -118},     {Lr20xxBand::SUB_GHZ, 1000, 8, -120},
    {Lr20xxBand::SUB_GHZ, 1000, 9, -123},     {Lr20xxBand::SUB_GHZ, 1000, 10, -126},
    {Lr20xxBand::SUB_GHZ, 1000, 11, -129},    {Lr20xxBand::SUB_GHZ, 1000, 12, -131},
    {Lr20xxBand::SUB_GHZ, 812, 5, -113},      {Lr20xxBand::SUB_GHZ, 812, 6, -115.5},
    {Lr20xxBand::SUB_GHZ, 812, 7, -118},      {Lr20xxBand::SUB_GHZ, 812, 8, -121},
    {Lr20xxBand::SUB_GHZ, 812, 9, -124},      {Lr20xxBand::SUB_GHZ, 812, 10, -126.5},
    {Lr20xxBand::SUB_GHZ, 812, 11, -130},     {Lr20xxBand::SUB_GHZ, 812, 12, -132},
    {Lr20xxBand::SUB_GHZ, 500, 5, -116},      {Lr20xxBand::SUB_GHZ, 500, 6, -119},
    {Lr20xxBand::SUB_GHZ, 500, 7, -122},      {Lr20xxBand::SUB_GHZ, 500, 8, -124.5},
    {Lr20xxBand::SUB_GHZ, 500, 9, -127.5},    {Lr20xxBand::SUB_GHZ, 500, 10, -130},
    {Lr20xxBand::SUB_GHZ, 500, 11, -133},     {Lr20xxBand::SUB_GHZ, 500, 12, -135.5},
    {Lr20xxBand::SUB_GHZ, 406, 5, -117},      {Lr20xxBand::SUB_GHZ, 406, 6, -120},
    {Lr20xxBand::SUB_GHZ, 406, 7, -122.5},    {Lr20xxBand::SUB_GHZ, 406, 8, -125.5},
    {Lr20xxBand::SUB_GHZ, 406, 9, -128.5},    {Lr20xxBand::SUB_GHZ, 406, 10, -130.5},
    {Lr20xxBand::SUB_GHZ, 406, 11, -134},     {Lr20xxBand::SUB_GHZ, 406, 12, -136.5},
    {Lr20xxBand::SUB_GHZ, 250, 5, -119},      {Lr20xxBand::SUB_GHZ, 250, 6, -122},
    {Lr20xxBand::SUB_GHZ, 250, 7, -124.5},    {Lr20xxBand::SUB_GHZ, 250, 8, -127.5},
    {Lr20xxBand::SUB_GHZ, 250, 9, -130},      {Lr20xxBand::SUB_GHZ, 250, 10, -133},
    {Lr20xxBand::SUB_GHZ, 250, 11, -135.5},   {Lr20xxBand::SUB_GHZ, 250, 12, -138.5},
    {Lr20xxBand::SUB_GHZ, 203, 5, -119},      {Lr20xxBand::SUB_GHZ, 203, 6, -122.5},
    {Lr20xxBand::SUB_GHZ, 203, 7, -125},      {Lr20xxBand::SUB_GHZ, 203, 8, -128},
    {Lr20xxBand::SUB_GHZ, 203, 9, -131},      {Lr20xxBand::SUB_GHZ, 203, 10, -133.5},
    {Lr20xxBand::SUB_GHZ, 203, 11, -136},     {Lr20xxBand::SUB_GHZ, 203, 12, -139},
    {Lr20xxBand::SUB_GHZ, 125, 5, -122},      {Lr20xxBand::SUB_GHZ, 125, 6, -125},
    {Lr20xxBand::SUB_GHZ, 125, 7, -127.5},    {Lr20xxBand::SUB_GHZ, 125, 8, -130.5},
    {Lr20xxBand::SUB_GHZ, 125, 9, -133},      {Lr20xxBand::SUB_GHZ, 125, 10, -136},
    {Lr20xxBand::SUB_GHZ, 125, 11, -138.5},   {Lr20xxBand::SUB_GHZ, 125, 12, -141.5},
    {Lr20xxBand::SUB_GHZ, 62.5, 5, -124.5},   {Lr20xxBand::SUB_GHZ, 62.5, 6, -126.5},
    {Lr20xxBand::SUB_GHZ, 62.5, 7, -129},     {Lr20xxBand::SUB_GHZ, 62.5, 8, -132},
    {Lr20xxBand::SUB_GHZ, 62.5, 9, -135},     {Lr20xxBand::SUB_GHZ, 62.5, 10, -137.5},
    {Lr20xxBand::SUB_GHZ, 62.5, 11, -140.5},  {Lr20xxBand::SUB_GHZ, 62.5, 12, -143},
    {Lr20xxBand::SUB_GHZ, 31.25, 5, -128},    {Lr20xxBand::SUB_GHZ, 31.25, 6, -130.5},
    {Lr20xxBand::SUB_GHZ, 31.25, 7, -133},    {Lr20xxBand::SUB_GHZ, 31.25, 8, -135.5},
    {Lr20xxBand::SUB_GHZ, 31.25, 9, -138},    {Lr20xxBand::SUB_GHZ, 31.25, 10, -142},
    {Lr20xxBand::SUB_GHZ, 31.25, 11, -144.5}, {Lr20xxBand::SUB_GHZ, 31.25, 12, -147},
    {Lr20xxBand::HF_2G4, 1000, 5, -110},      {Lr20xxBand::HF_2G4, 1000, 6, -113},
    {Lr20xxBand::HF_2G4, 1000, 7, -115.5},    {Lr20xxBand::HF_2G4, 1000, 8, -118.5},
    {Lr20xxBand::HF_2G4, 1000, 9, -121.5},    {Lr20xxBand::HF_2G4, 1000, 10, -123.5},
    {Lr20xxBand::HF_2G4, 1000, 11, -126.5},   {Lr20xxBand::HF_2G4, 1000, 12, -129.5},
    {Lr20xxBand::HF_2G4, 812, 5, -111},       {Lr20xxBand::HF_2G4, 812, 6, -114},
    {Lr20xxBand::HF_2G4, 812, 7, -116.5},     {Lr20xxBand::HF_2G4, 812, 8, -119.5},
    {Lr20xxBand::HF_2G4, 812, 9, -122.5},     {Lr20xxBand::HF_2G4, 812, 10, -125},
    {Lr20xxBand::HF_2G4, 812, 11, -128},      {Lr20xxBand::HF_2G4, 812, 12, -130.5},
    {Lr20xxBand::HF_2G4, 500, 5, -112.5},     {Lr20xxBand::HF_2G4, 500, 6, -116},
    {Lr20xxBand::HF_2G4, 500, 7, -118.5},     {Lr20xxBand::HF_2G4, 500, 8, -121.5},
    {Lr20xxBand::HF_2G4, 500, 9, -124},       {Lr20xxBand::HF_2G4, 500, 10, -127},
    {Lr20xxBand::HF_2G4, 500, 11, -129.5},    {Lr20xxBand::HF_2G4, 500, 12, -132.5},
    {Lr20xxBand::HF_2G4, 406, 5, -114},       {Lr20xxBand::HF_2G4, 406, 6, -117},
    {Lr20xxBand::HF_2G4, 406, 7, -119.5},     {Lr20xxBand::HF_2G4, 406, 8, -123},
    {Lr20xxBand::HF_2G4, 406, 9, -125.5},     {Lr20xxBand::HF_2G4, 406, 10, -128},
    {Lr20xxBand::HF_2G4, 406, 11, -131},      {Lr20xxBand::HF_2G4, 406, 12, -134},
    {Lr20xxBand::HF_2G4, 203, 5, -117},       {Lr20xxBand::HF_2G4, 203, 6, -120},
    {Lr20xxBand::HF_2G4, 203, 7, -123},       {Lr20xxBand::HF_2G4, 203, 8, -125.5},
    {Lr20xxBand::HF_2G4, 203, 9, -128.5},     {Lr20xxBand::HF_2G4, 203, 10, -131},
    {Lr20xxBand::HF_2G4, 203, 11, -134},      {Lr20xxBand::HF_2G4, 203, 12, -137},
};

/**
 * Find the row of an FLRC or FSK bit rate.
 * @param table the table
 * @param key bit rate, kbit/s
 * @return the row (aborts if missing)
 */
const SensRow&
Lookup(const std::vector<SensRow>& table, double key)
{
    for (const auto& r : table)
    {
        if (std::abs(r.key - key) < 1e-6)
        {
            return r;
        }
    }
    NS_ABORT_MSG("LR20xx: no datasheet sensitivity for bit rate " << key << " kbit/s");
    return table.front();
}

/**
 * Inverse of erfc on (0, 1) by bisection (called once per mode).
 * @param y value of erfc
 * @return x with erfc(x) = y
 */
double
ErfcInv(double y)
{
    double lo = 0.0;
    double hi = 10.0;
    for (int i = 0; i < 200; i++)
    {
        double mid = 0.5 * (lo + hi);
        if (std::erfc(mid) > y)
        {
            lo = mid;
        }
        else
        {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

/**
 * Low data rate optimisation as the LR20xx driver recommends
 * (lr20xx_radio_lora_get_recommended_ppm_offset).
 * @param sf spreading factor
 * @param bwHz bandwidth, Hz (one of LORA_BANDWIDTHS)
 * @return true if LDRO (PPM offset 1/4) is on
 */
bool
RecommendedLdro(uint8_t sf, double bwHz)
{
    if (sf != 11 && sf != 12)
    {
        return false;
    }
    if (bwHz == 1000000 || bwHz == 500000)
    {
        return false;
    }
    if (bwHz == 250000)
    {
        return sf == 12;
    }
    return true;
}

} // namespace

Lr20xxPhyMode::Lr20xxPhyMode(Lr20xxModulation mod, Lr20xxBand band)
    : m_mod(mod),
      m_band(band),
      m_sf(7),
      m_loraBwHz(125e3),
      m_crDen(5),
      m_preamble(8),
      m_explicitHeader(true),
      m_ldro(false),
      m_longInterleaving(false),
      m_kbps(520),
      m_cr12(6),
      m_fskBps(100000),
      m_fskPreamble(16),
      m_fskSync(16),
      m_sensDbm(0),
      m_rxBwHz(1),
      m_refPayload(1),
      m_gRef(1.0)
{
}

Lr20xxPhyMode::Lr20xxPhyMode()
    : Lr20xxPhyMode(DefaultMode())
{
}

const Lr20xxPhyMode&
Lr20xxPhyMode::DefaultMode()
{
    static const Lr20xxPhyMode mode = Flrc(Lr20xxBand::SUB_GHZ, 520, 6);
    return mode;
}

Lr20xxPhyMode
Lr20xxPhyMode::LoRa(Lr20xxBand band,
                    uint8_t sf,
                    double bwHz,
                    uint8_t crDenominator,
                    uint16_t preambleSymbols,
                    bool explicitHeader,
                    bool longInterleaving)
{
    NS_LOG_FUNCTION(unsigned(sf) << bwHz << unsigned(crDenominator) << preambleSymbols
                                 << explicitHeader << longInterleaving);
    NS_ABORT_MSG_IF(sf < 5 || sf > 12, "LoRa SF must be 5..12");
    NS_ABORT_MSG_IF(crDenominator < 5 || crDenominator > 8, "LoRa CR must be 4/5..4/8");
    NS_ABORT_MSG_IF(longInterleaving && crDenominator == 7,
                    "LoRa long interleaving supports CR 4/5, 4/6 and 4/8 only");
    double bw = 0;
    for (double b : LORA_BANDWIDTHS)
    {
        if (std::abs(bwHz - b) <= 0.02 * b)
        {
            bw = b;
        }
    }
    NS_ABORT_MSG_IF(bw == 0, "LR20xx: unsupported LoRa bandwidth " << bwHz << " Hz");
    const LoraSensRow* row = nullptr;
    for (const auto& r : LORA_SENSITIVITY)
    {
        if (r.band == band && r.sf == sf && std::abs(r.bwKhz * 1e3 - bw) < 1.0)
        {
            row = &r;
        }
    }
    NS_ABORT_MSG_IF(!row,
                    "LR20xx: no datasheet LoRa sensitivity for SF"
                        << unsigned(sf) << " BW " << bw / 1e3 << " kHz in this band");
    Lr20xxPhyMode m(Lr20xxModulation::LORA, band);
    m.m_sf = sf;
    m.m_loraBwHz = bw;
    m.m_crDen = crDenominator;
    m.m_preamble = preambleSymbols != 0 ? preambleSymbols : (sf <= 6 ? 12 : 8);
    m.m_explicitHeader = explicitHeader;
    m.m_longInterleaving = longInterleaving;
    m.m_ldro = RecommendedLdro(sf, bw);
    m.m_sensDbm = row->sens;
    m.m_rxBwHz = bw;
    m.m_refPayload = 64;
    m.Calibrate();
    return m;
}

Lr20xxPhyMode
Lr20xxPhyMode::Flrc(Lr20xxBand band, uint16_t kbps, uint8_t crTwelfths)
{
    NS_LOG_FUNCTION(kbps << unsigned(crTwelfths));
    NS_ABORT_MSG_IF(crTwelfths != 6 && crTwelfths != 8 && crTwelfths != 9 && crTwelfths != 12,
                    "FLRC CR (twelfths) must be 6, 8, 9 or 12");
    const auto& row =
        Lookup(band == Lr20xxBand::SUB_GHZ ? FLRC_SENSITIVITY_SUB_GHZ : FLRC_SENSITIVITY_2G4, kbps);
    // The LR20xx tables are at CR 3/4 only. Offsets for the other rates are estimates from the
    // SX1280 FLRC table (SX1280 datasheet Rev 3.3, Table 6-5: at 1.3 Mb/s CR 1/2 -99, CR 3/4 -100,
    // uncoded -96 dBm; at 0.325 Mb/s CR 3/4 -106, uncoded -101 dBm): CR 1/2 and 2/3 as CR 3/4,
    // uncoded 4 dB worse.
    double crOffset = crTwelfths == 12 ? 4.0 : 0.0;
    Lr20xxPhyMode m(Lr20xxModulation::FLRC, band);
    m.m_kbps = kbps;
    m.m_cr12 = crTwelfths;
    m.m_sensDbm = row.sens + crOffset;
    m.m_rxBwHz = row.bwKhz * 1e3;
    m.m_refPayload = band == Lr20xxBand::SUB_GHZ ? 10 : 31;
    m.Calibrate();
    return m;
}

Lr20xxPhyMode
Lr20xxPhyMode::Fsk(uint32_t bitRateBps, uint16_t preambleBits, uint8_t syncBits)
{
    NS_LOG_FUNCTION(bitRateBps << preambleBits << unsigned(syncBits));
    NS_ABORT_MSG_IF(syncBits == 0 || syncBits > 64, "FSK sync word must be 1..64 bits");
    const auto& row = Lookup(FSK_SENSITIVITY_SUB_GHZ, bitRateBps / 1e3);
    Lr20xxPhyMode m(Lr20xxModulation::FSK, Lr20xxBand::SUB_GHZ);
    m.m_fskBps = bitRateBps;
    m.m_fskPreamble = preambleBits;
    m.m_fskSync = syncBits;
    m.m_sensDbm = row.sens;
    m.m_rxBwHz = row.bwKhz * 1e3;
    m.m_refPayload = 10;
    m.Calibrate();
    return m;
}

Lr20xxPhyMode
Lr20xxPhyMode::Parse(Lr20xxBand band, const std::string& text)
{
    NS_LOG_FUNCTION(text);
    std::vector<std::string> tok;
    std::string cur;
    for (char c : text + ":")
    {
        if (c == ':')
        {
            tok.push_back(cur);
            cur.clear();
        }
        else
        {
            cur.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
        }
    }
    // a number token: no blanks, within [lo, hi], an integer unless fractions are allowed
    auto number = [&text](const std::string& t, double lo, double hi, bool integer) {
        std::size_t used = 0;
        double v = 0;
        try
        {
            v = std::stod(t, &used);
        }
        catch (const std::exception&)
        {
            used = 0;
        }
        NS_ABORT_MSG_IF(t.empty() || std::isspace(static_cast<unsigned char>(t.front())) ||
                            used != t.size(),
                        "LR20xx mode: bad number '" << t << "' in " << text);
        NS_ABORT_MSG_IF((integer && v != std::floor(v)) || v < lo || v > hi,
                        "LR20xx mode: '" << t << "' is not in [" << lo << ", " << hi << "] in "
                                         << text);
        return v;
    };
    NS_ABORT_MSG_IF(tok.size() < 3,
                    "LR20xx mode must be lora:SF:BW_kHz[:CR[:PREAMBLE]][:implicit|explicit][:li], "
                    "flrc:KBPS:CR12 or fsk:KBPS:PREAMBLE_BITS:SYNC_BITS, got "
                        << text);
    if (tok[0] == "flrc")
    {
        NS_ABORT_MSG_IF(tok.size() != 3, "FLRC mode must be flrc:KBPS:CR12, got " << text);
        return Flrc(band,
                    static_cast<uint16_t>(number(tok[1], 1, 65535, true)),
                    static_cast<uint8_t>(number(tok[2], 1, 12, true)));
    }
    if (tok[0] == "fsk")
    {
        NS_ABORT_MSG_IF(tok.size() != 4 || band != Lr20xxBand::SUB_GHZ,
                        "FSK mode must be fsk:KBPS:PREAMBLE_BITS:SYNC_BITS (sub-GHz), got "
                            << text);
        return Fsk(static_cast<uint32_t>(std::lround(number(tok[1], 0.1, 1e4, false) * 1e3)),
                   static_cast<uint16_t>(number(tok[2], 0, 65535, true)),
                   static_cast<uint8_t>(number(tok[3], 1, 64, true)));
    }
    NS_ABORT_MSG_IF(tok[0] != "lora",
                    "LR20xx mode must start with lora, flrc or fsk, got " << text);
    bool longInterleaving = false;
    if (tok.back() == "li")
    {
        longInterleaving = true;
        tok.pop_back();
    }
    bool explicitHeader = true;
    if (tok.back() == "implicit" || tok.back() == "explicit")
    {
        explicitHeader = tok.back() == "explicit";
        tok.pop_back();
    }
    NS_ABORT_MSG_IF(
        tok.size() > 5,
        "LoRa mode must be lora:SF:BW_kHz[:CR[:PREAMBLE]][:implicit|explicit][:li], got " << text);
    double cr = tok.size() > 3 ? number(tok[3], 5, 8, true) : 5;
    double preamble = tok.size() > 4 ? number(tok[4], 1, 65535, true) : 0;
    return LoRa(band,
                static_cast<uint8_t>(number(tok[1], 5, 12, true)),
                number(tok[2], 1, 1e4, false) * 1e3,
                static_cast<uint8_t>(cr),
                static_cast<uint16_t>(preamble),
                explicitHeader,
                longInterleaving);
}

void
Lr20xxPhyMode::Calibrate()
{
    // BER that gives 1 % PER at the reference length, counting every bit that must be right: the
    // sync word (FLRC), the payload and the CRC. The FSK table is given at a BER instead.
    double bits = GetSyncBits() + 8.0 * m_refPayload + CRC_BITS;
    double berRef =
        m_mod == Lr20xxModulation::FSK ? FSK_BER_AT_SENSITIVITY : 1.0 - std::pow(0.99, 1.0 / bits);
    double x = ErfcInv(2.0 * berRef);
    m_gRef = x * x;
}

uint32_t
Lr20xxPhyMode::FlrcCodedBits(uint32_t payloadBytes) const
{
    // lr20xx_get_flrc_time_on_air_numerator, fixed length (no header): tail 6 bits when coded
    uint32_t tail = m_cr12 == 12 ? 0 : 6;
    return (12u * (tail + CRC_BITS + 8u * payloadBytes) + m_cr12 - 1u) / m_cr12;
}

uint64_t
Lr20xxPhyMode::LoraToaNumerator(uint32_t payloadBytes) const
{
    // datasheet LORA_PL_LR1 / LORA_PL_LR2: 255 bytes, 253 with the long interleaver and CRC
    const uint32_t maxPayload = m_longInterleaving ? 253 : 255;
    NS_ABORT_MSG_IF(payloadBytes > maxPayload,
                    "LR20xx LoRa payload must be at most "
                        << maxPayload << " bytes for " << GetName() << ", got " << payloadBytes);
    // lr20xx_radio_lora_get_time_on_air_numerator, CRC on
    const int64_t sf = m_sf;
    const int64_t fineSynch = sf <= 6 ? 1 : 0;
    const int64_t totalBytes = payloadBytes + CRC_BITS / 8;
    const int64_t bitsPerSymbol = sf - (m_ldro ? 2 : 0);
    if (m_longInterleaving)
    {
        const int64_t num = 4;
        const int64_t den = m_crDen;
        int64_t ceilNum = 0;
        int64_t ceilDen = 0;
        if (!m_explicitHeader)
        {
            const int64_t bitsSymbolStart = sf - 2 + 2 * fineSynch;
            if (8 * totalBytes * den <= 7 * num * bitsSymbolStart)
            {
                ceilNum = 8 * totalBytes * den;
                ceilDen = num * bitsSymbolStart;
            }
            else
            {
                ceilNum =
                    8 * num * bitsPerSymbol + 8 * totalBytes * den - num * bitsSymbolStart * 8;
                ceilDen = num * bitsPerSymbol;
            }
        }
        else
        {
            int64_t header = (sf * 4 + fineSynch * 8 - 28) & ~int64_t{7};
            if (header < 8 * totalBytes && header > 8 * static_cast<int64_t>(payloadBytes))
            {
                header = 8 * static_cast<int64_t>(payloadBytes);
            }
            int64_t payloadBits = std::max<int64_t>(0, 8 * totalBytes - header);
            ceilNum = payloadBits * den + 8 * num * bitsPerSymbol;
            ceilDen = num * bitsPerSymbol;
        }
        int64_t dataSymbols = (ceilNum + ceilDen - 1) / ceilDen;
        int64_t intermed = m_preamble + 4 + 2 * fineSynch + dataSymbols;
        return static_cast<uint64_t>((4 * intermed + 1) * (int64_t{1} << (sf - 2)) - 1);
    }
    int64_t headerBits = sf * 4 + fineSynch * 8 - 8;
    if (m_explicitHeader)
    {
        headerBits -= 20;
    }
    int64_t payloadBits = std::max<int64_t>(0, 8 * totalBytes - headerBits);
    int64_t den = 4 * bitsPerSymbol;
    int64_t dataSymbols = (payloadBits + den - 1) / den * m_crDen + 8;
    int64_t intermed = m_preamble + 4 + 2 * fineSynch + dataSymbols;
    return static_cast<uint64_t>((4 * intermed + 1) * (int64_t{1} << (sf - 2)) - 1);
}

uint64_t
Lr20xxPhyMode::LoraPreambleNumerator() const
{
    // preamble, 2 sync symbols and 2.25 start-of-frame symbols (plus 2 for SF5 and SF6)
    const int64_t fineSynch = m_sf <= 6 ? 1 : 0;
    return static_cast<uint64_t>((4 * (m_preamble + 4 + 2 * fineSynch) + 1) *
                                 (int64_t{1} << (m_sf - 2)));
}

Time
Lr20xxPhyMode::GetTimeOnAir(uint32_t payloadBytes) const
{
    if (m_mod == Lr20xxModulation::FLRC)
    {
        uint32_t bits = FlrcCodedBits(payloadBytes) + FLRC_UNCODED_BITS;
        return MicroSeconds((bits * 1000u + m_kbps - 1u) / m_kbps);
    }
    if (m_mod == Lr20xxModulation::FSK)
    {
        // lr20xx_radio_fsk_get_time_on_air_numerator: fixed length, no address, CRC_BITS
        uint64_t bits = m_fskPreamble + m_fskSync + 8u * payloadBytes + CRC_BITS;
        return MicroSeconds((bits * 1000000u + m_fskBps - 1u) / m_fskBps);
    }
    return Seconds(static_cast<double>(LoraToaNumerator(payloadBytes)) / m_loraBwHz);
}

double
Lr20xxPhyMode::GetPreambleShare(uint32_t payloadBytes) const
{
    if (m_mod == Lr20xxModulation::FLRC)
    {
        return static_cast<double>(FLRC_UNCODED_BITS) /
               (FLRC_UNCODED_BITS + FlrcCodedBits(payloadBytes));
    }
    if (m_mod == Lr20xxModulation::FSK)
    {
        double header = m_fskPreamble + m_fskSync;
        return header / (header + 8.0 * payloadBytes + CRC_BITS);
    }
    return static_cast<double>(LoraPreambleNumerator()) /
           static_cast<double>(LoraToaNumerator(payloadBytes));
}

uint32_t
Lr20xxPhyMode::GetSyncBits() const
{
    switch (m_mod)
    {
    case Lr20xxModulation::FLRC:
        return FLRC_SYNC_BITS;
    case Lr20xxModulation::FSK:
        return m_fskSync;
    default:
        return 0;
    }
}

double
Lr20xxPhyMode::GetSyncShareOfHeader() const
{
    switch (m_mod)
    {
    case Lr20xxModulation::FLRC:
        return static_cast<double>(FLRC_SYNC_BITS) / FLRC_UNCODED_BITS;
    case Lr20xxModulation::FSK:
        return static_cast<double>(m_fskSync) / (m_fskPreamble + m_fskSync);
    default:
        return 0.0;
    }
}

double
Lr20xxPhyMode::GetBandwidthHz() const
{
    return m_rxBwHz;
}

double
Lr20xxPhyMode::GetSensitivityDbm() const
{
    return m_sensDbm;
}

uint32_t
Lr20xxPhyMode::GetReferencePayload() const
{
    return m_refPayload;
}

double
Lr20xxPhyMode::GetNoiseFloorDbm(double noiseFigureDb) const
{
    return -174.0 + 10.0 * std::log10(m_rxBwHz) + noiseFigureDb;
}

double
Lr20xxPhyMode::GetRequiredSinrDb(double noiseFigureDb) const
{
    return m_sensDbm - GetNoiseFloorDbm(noiseFigureDb);
}

double
Lr20xxPhyMode::GetBer(double sinrMarginDb, double slope) const
{
    double g = m_gRef * std::pow(10.0, slope * sinrMarginDb / 10.0);
    return 0.5 * std::erfc(std::sqrt(g));
}

double
Lr20xxPhyMode::GetPsr(double sinrMarginDb, uint32_t payloadBytes, double slope) const
{
    double ber = GetBer(sinrMarginDb, slope);
    double bits = GetSyncBits() + 8.0 * payloadBytes + CRC_BITS;
    return std::exp(bits * std::log1p(-ber));
}

double
Lr20xxPhyMode::GetWaterfallSlope() const
{
    switch (m_mod)
    {
    case Lr20xxModulation::FLRC:
        return FLRC_WATERFALL_SLOPE;
    case Lr20xxModulation::FSK:
        return FSK_WATERFALL_SLOPE;
    default:
        return LORA_WATERFALL_SLOPE;
    }
}

double
Lr20xxPhyMode::GetAdjacentChannelRejectionDb() const
{
    if (m_mod != Lr20xxModulation::LORA)
    {
        return 50.0;
    }
    double t = (m_sf - 7) / 5.0;
    return m_band == Lr20xxBand::SUB_GHZ ? 61.0 + t * (75.0 - 61.0) : 53.0 + t * (68.0 - 53.0);
}

double
Lr20xxPhyMode::GetBlockingRejectionDb(double offsetHz) const
{
    struct Point
    {
        double offsetHz; ///< interferer offset, Hz
        double dbLow;    ///< rejection at SF7 (FLRC: the only value), dB
        double dbHigh;   ///< rejection at SF12, dB
    };

    std::vector<Point> points;
    if (m_mod != Lr20xxModulation::LORA)
    {
        points = {{1e6, 65.0, 65.0}, {2e6, 70.0, 70.0}, {10e6, 79.0, 79.0}};
    }
    else if (m_band == Lr20xxBand::SUB_GHZ)
    {
        points = {{1e6, 64.0, 79.0}, {2e6, 76.0, 89.0}, {10e6, 86.0, 100.0}};
    }
    else
    {
        points = {{2e6, 54.0, 68.0}, {10e6, 67.0, 82.0}};
    }
    double t = m_mod != Lr20xxModulation::LORA ? 0.0 : (m_sf - 7) / 5.0;
    auto at = [t](const Point& p) { return p.dbLow + t * (p.dbHigh - p.dbLow); };
    if (offsetHz <= points.front().offsetHz)
    {
        return at(points.front());
    }
    for (size_t i = 1; i < points.size(); i++)
    {
        if (offsetHz <= points[i].offsetHz)
        {
            double x = std::log10(offsetHz / points[i - 1].offsetHz) /
                       std::log10(points[i].offsetHz / points[i - 1].offsetHz);
            return at(points[i - 1]) + x * (at(points[i]) - at(points[i - 1]));
        }
    }
    return at(points.back());
}

double
Lr20xxPhyMode::GetBlockingOffsetHz() const
{
    double first = (m_mod == Lr20xxModulation::LORA && m_band == Lr20xxBand::HF_2G4) ? 2e6 : 1e6;
    return std::max(first, 2.0 * m_rxBwHz);
}

Time
Lr20xxPhyMode::GetSymbolTime() const
{
    if (m_mod != Lr20xxModulation::LORA)
    {
        return Time(0);
    }
    return Seconds(std::pow(2.0, m_sf) / m_loraBwHz);
}

uint16_t
Lr20xxPhyMode::GetPreambleSymbols() const
{
    return m_mod == Lr20xxModulation::LORA ? m_preamble : 0;
}

double
Lr20xxPhyMode::GetRawBitRate() const
{
    if (m_mod == Lr20xxModulation::FLRC)
    {
        return m_kbps * 1e3;
    }
    if (m_mod == Lr20xxModulation::FSK)
    {
        return m_fskBps;
    }
    return m_sf * m_loraBwHz / std::pow(2.0, m_sf) * 4.0 / m_crDen;
}

Lr20xxModulation
Lr20xxPhyMode::GetModulation() const
{
    return m_mod;
}

Lr20xxBand
Lr20xxPhyMode::GetBand() const
{
    return m_band;
}

std::string
Lr20xxPhyMode::GetName() const
{
    std::ostringstream os;
    if (m_mod == Lr20xxModulation::FLRC)
    {
        os << "FLRC " << m_kbps << " CR " << unsigned(m_cr12) << "/12";
    }
    else if (m_mod == Lr20xxModulation::FSK)
    {
        os << "FSK " << m_fskBps / 1e3 << " kbit/s";
    }
    else
    {
        os << "LoRa SF" << unsigned(m_sf) << " BW" << m_loraBwHz / 1e3 << " CR 4/"
           << unsigned(m_crDen) << (m_longInterleaving ? " LI" : "");
    }
    return os.str();
}

bool
Lr20xxPhyMode::CanReceive(const Lr20xxPhyMode& other) const
{
    if (m_mod == Lr20xxModulation::LORA && other.m_mod == Lr20xxModulation::LORA)
    {
        return m_band == other.m_band && m_sf == other.m_sf && m_loraBwHz == other.m_loraBwHz &&
               m_crDen == other.m_crDen && m_explicitHeader == other.m_explicitHeader &&
               m_ldro == other.m_ldro && m_longInterleaving == other.m_longInterleaving;
    }
    return *this == other;
}

bool
Lr20xxPhyMode::operator==(const Lr20xxPhyMode& other) const
{
    if (m_mod != other.m_mod || m_band != other.m_band)
    {
        return false;
    }
    if (m_mod == Lr20xxModulation::FLRC)
    {
        return m_kbps == other.m_kbps && m_cr12 == other.m_cr12;
    }
    if (m_mod == Lr20xxModulation::FSK)
    {
        return m_fskBps == other.m_fskBps && m_fskPreamble == other.m_fskPreamble &&
               m_fskSync == other.m_fskSync;
    }
    return m_sf == other.m_sf && m_loraBwHz == other.m_loraBwHz && m_crDen == other.m_crDen &&
           m_preamble == other.m_preamble && m_explicitHeader == other.m_explicitHeader &&
           m_ldro == other.m_ldro && m_longInterleaving == other.m_longInterleaving;
}

std::ostream&
operator<<(std::ostream& os, const Lr20xxPhyMode& mode)
{
    os << mode.GetName();
    return os;
}

} // namespace ns3
