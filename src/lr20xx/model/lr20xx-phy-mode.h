/*
 * Copyright (c) 2026 IPM Group
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: ka ru <ipm.grp@googlemail.com>
 */

#ifndef LR20XX_PHY_MODE_H
#define LR20XX_PHY_MODE_H

#include "ns3/nstime.h"

#include <cstdint>
#include <ostream>
#include <string>

namespace ns3
{

/**
 * @defgroup lr20xx LR20xx LoRa, FLRC and FSK radio
 *
 * Packet-level model of Semtech LR20xx transceivers with LoRa, FLRC and sub-GHz (G)FSK modulation.
 */

/**
 * @ingroup lr20xx
 * @brief Radio path of a Semtech LR20xx.
 */
enum class Lr20xxBand : uint8_t
{
    SUB_GHZ, ///< LF path, 150-960 MHz (PA_LF up to +22 dBm)
    HF_2G4   ///< HF path, 1.5-2.5 GHz (PA_HF up to +12 dBm)
};

/**
 * @ingroup lr20xx
 * @brief Modulation family.
 */
enum class Lr20xxModulation : uint8_t
{
    LORA, ///< LoRa chirp spread spectrum
    FLRC, ///< Fast Long Range Communication (GMSK with convolutional code)
    FSK   ///< (G)FSK, uncoded
};

/**
 * @ingroup lr20xx
 * @brief One LR20xx modem setting: time on air, receiver bandwidth and a packet error model.
 *
 * Time on air follows the Semtech LR20xx driver: lr20xx_get_flrc_time_on_air_in_us for FLRC
 * (fixed length, 2-byte CRC, 32-bit preamble, 21-bit training sequence and 32-bit sync word),
 * lr20xx_radio_lora_get_time_on_air_numerator for LoRa (2-byte CRC, short or long interleaving, low
 * data rate optimisation where lr20xx_radio_lora_get_recommended_ppm_offset recommends it) and
 * lr20xx_radio_fsk_get_time_on_air_numerator for FSK (fixed length, no address byte, 2-byte CRC).
 *
 * The error model is anchored on the datasheet sensitivity (1 % PER at the reference payload
 * length of that table; FSK: 0.1 % BER). Bit errors are taken as independent with a BPSK-like
 * waterfall: BER = 0.5 erfc(sqrt(g)), g = g_ref * 10^(S (SINR - SINR_ref) / 10), where SINR_ref =
 * sensitivity - noise floor, S is the waterfall slope and g_ref is chosen so that the sync word
 * (FLRC, FSK) and every bit of the reference payload are right with probability 0.99 at SINR_ref
 * (FSK: so that the BER is 0.1 %). The noise floor is -174 dBm/Hz + 10 log10(receiver bandwidth)
 * + noise figure. This is an engineering approximation: it reproduces the datasheet sensitivity,
 * not the exact shape of the coded FLRC or LoRa waterfall.
 */
class Lr20xxPhyMode
{
  public:
    /// Default: FLRC 520 kbit/s, CR 1/2, sub-GHz (the same as Flrc(SUB_GHZ, 520, 6))
    Lr20xxPhyMode();

    /**
     * @brief LoRa mode; sensitivity from the datasheet tables (all SF and bandwidths listed).
     * @param band radio path
     * @param sf spreading factor 5..12
     * @param bwHz LoRa bandwidth in Hz: 31.25e3, 62.5e3, 125e3, 203e3, 250e3, 406e3, 500e3,
     *        812e3 or 1000e3; a value within 2 % is taken as the nearest one (e.g. 812.5e3)
     * @param crDenominator coding rate 4/crDenominator, 5..8 (short interleaving)
     * @param preambleSymbols preamble length in symbols; 0 selects the datasheet recommendation
     *        (12 for SF5 and SF6, 8 otherwise)
     * @param explicitHeader true for an explicit (variable length) header, false for implicit
     * @param longInterleaving true for the LR20xx long interleaver (LR20XX_RADIO_LORA_CR_LI_4_x);
     *        only the time on air and the longest payload (253 instead of 255 bytes) change, the
     *        sensitivity is that of the CR 4/5 table
     * @return the mode (aborts for a combination missing from the datasheet)
     */
    static Lr20xxPhyMode LoRa(Lr20xxBand band,
                              uint8_t sf,
                              double bwHz,
                              uint8_t crDenominator = 5,
                              uint16_t preambleSymbols = 0,
                              bool explicitHeader = true,
                              bool longInterleaving = false);

    /**
     * @brief Sub-GHz (G)FSK mode, uncoded, fixed length.
     *
     * Sensitivity from LR20xx datasheet Rev. 2.1, Table 3-14 (0.1 % BER, sub-GHz): 250, 100, 50,
     * 38.4, 4.8 and 1.2 kbit/s. The error model is anchored at a BER of 0.1 % at that sensitivity;
     * the waterfall slope defaults to 1 (not measured).
     * @param bitRateBps bit rate, bit/s: 250000, 100000, 50000, 38400, 4800 or 1200
     * @param preambleBits preamble length, bits
     * @param syncBits sync word length, bits, 1 to 64 (must be received without error)
     * @return the mode
     */
    static Lr20xxPhyMode Fsk(uint32_t bitRateBps, uint16_t preambleBits, uint8_t syncBits);

    /**
     * @brief FLRC mode.
     * @param band radio path
     * @param kbps raw bit rate: 260 325 520 650 1040 1300 2080 2600
     * @param crTwelfths coding rate in twelfths: 6 = 1/2, 8 = 2/3, 9 = 3/4, 12 = uncoded
     * @return the mode
     */
    static Lr20xxPhyMode Flrc(Lr20xxBand band, uint16_t kbps, uint8_t crTwelfths);

    /**
     * @brief Parse a mode string.
     *
     * "flrc:KBPS:CR12" (e.g. "flrc:2600:9"),
     * "lora:SF:BW_kHz[:CR_DEN[:PREAMBLE]][:implicit|explicit][:li]" (e.g. "lora:7:125",
     * "lora:5:1000:5:12:implicit", "lora:5:812:5:12:implicit:li"; li = long interleaving) or
     * "fsk:KBPS:PREAMBLE_BITS:SYNC_BITS" (sub-GHz only, e.g. "fsk:100:128:16"); missing LoRa fields
     * take the defaults of LoRa().
     * @param band radio path
     * @param text the mode string
     * @return the mode; aborts on a malformed string
     */
    static Lr20xxPhyMode Parse(Lr20xxBand band, const std::string& text);

    /**
     * @brief Time on air of a packet.
     * @param payloadBytes payload length, bytes (LoRa: at most 255, 253 with the long
     *        interleaver; aborts above)
     * @return time on air
     */
    Time GetTimeOnAir(uint32_t payloadBytes) const;

    /**
     * @brief Share of the time on air before the payload (LoRa: preamble, sync and start-of-frame
     * symbols; FLRC: the 85 uncoded bits of preamble, training sequence and sync word; FSK: the
     * preamble and sync word bits).
     * @param payloadBytes payload length, bytes (LoRa: at most 255, 253 with the long
     *        interleaver; aborts above)
     * @return share in (0, 1)
     */
    double GetPreambleShare(uint32_t payloadBytes) const;

    /**
     * @brief Bits of the sync word that must be received without error (FLRC: 32; FSK: the
     * configured sync word; LoRa: 0, where detection is decided on the SINR of the preamble
     * instead).
     * @return number of bits
     */
    uint32_t GetSyncBits() const;

    /**
     * @brief Share of the uncoded header (preamble, training sequence, sync word) taken by the sync
     * word, which comes last (FLRC 32 / 85, FSK sync / (preamble + sync), LoRa 0).
     * @return share in [0, 1]
     */
    double GetSyncShareOfHeader() const;

    /**
     * @brief Receiver channel bandwidth used for the noise floor and the spectral overlap.
     * @return bandwidth, Hz
     */
    double GetBandwidthHz() const;

    /**
     * @brief Datasheet sensitivity at 1 % PER for the reference payload.
     * @return sensitivity, dBm
     */
    double GetSensitivityDbm() const;

    /**
     * @brief Payload length the datasheet sensitivity refers to.
     * @return length, bytes
     */
    uint32_t GetReferencePayload() const;

    /**
     * @brief SINR at the datasheet sensitivity.
     * @param noiseFigureDb receiver noise figure, dB
     * @return SINR, dB
     */
    double GetRequiredSinrDb(double noiseFigureDb) const;

    /**
     * @brief Thermal noise floor in the receiver bandwidth.
     * @param noiseFigureDb receiver noise figure, dB
     * @return noise power, dBm
     */
    double GetNoiseFloorDbm(double noiseFigureDb) const;

    /**
     * @brief Bit error rate at a given SINR margin over the reference SINR.
     * @param sinrMarginDb SINR minus GetRequiredSinrDb(), dB
     * @param slope waterfall slope: the margin is multiplied by it before the BPSK curve is
     *        evaluated (1 = uncoded BPSK; larger values give a steeper curve). The BER at zero
     *        margin does not depend on it.
     * @return bit error probability
     */
    double GetBer(double sinrMarginDb, double slope = 1.0) const;

    /**
     * @brief Packet success probability: sync word and every payload bit correct.
     * @param sinrMarginDb SINR minus GetRequiredSinrDb(), dB
     * @param payloadBytes payload length, bytes
     * @param slope waterfall slope, see GetBer()
     * @return probability (0.99 at zero margin and the reference payload; FSK: 0.999 per bit)
     */
    double GetPsr(double sinrMarginDb, uint32_t payloadBytes, double slope = 1.0) const;

    /**
     * @brief Measured waterfall slope of this modulation (see GetBer()).
     *
     * Fitted to PER curves measured on an LR2021 at 868 MHz with 255-byte packets through a
     * shielded, attenuated cable: FLRC 520 kbit/s CR 1/2 gives 0.6 (PER from 2 % to 50 % over
     * 3.7 dB), LoRa SF5 1 MHz CR 4/5 gives 1.4 (over 1.4 dB). The FLRC value is used for every
     * FLRC setting and the LoRa value for every spreading factor and bandwidth; the other settings
     * were not measured. Depending on the PER estimator near the lock edge and on the measured
     * transmit power step, the fits range from 0.53 to 0.65 (FLRC) and 1.2 to 1.65 (LoRa).
     * @return waterfall slope S (dimensionless) for GetBer()
     */
    double GetWaterfallSlope() const;

    /**
     * @brief Adjacent channel rejection of this mode from the datasheet.
     *
     * LoRa sub-GHz: 61 dB at SF7 and 75 dB at SF12 (LORA_ACR7, LORA_ACR12: 125 kHz, offset
     * 1.5 BW); LoRa 2.4 GHz: 53 and 68 dB (LORA_2G4_ACR7, LORA_2G4_ACR12: 812 kHz); linear in SF.
     * FLRC: the datasheet gives no value; the (G)FSK value FSK_ACR, 50 dB, is used as an estimate.
     * FSK: FSK_ACR, 50 dB (4.8 kbit/s, Table 3-14), for every bit rate.
     * @return rejection, dB
     */
    double GetAdjacentChannelRejectionDb() const;

    /**
     * @brief Blocking rejection of this mode from the datasheet.
     *
     * Interpolated linearly in log(offset) between the datasheet offsets and held constant
     * outside them. LoRa sub-GHz: 64/76/86 dB at SF7 and 79/89/100 dB at SF12 at 1/2/10 MHz
     * (LORA_BI_SF7_*, LORA_BI_SF12_*); LoRa 2.4 GHz: 54/67 dB at SF7 and 68/82 dB at SF12 at
     * 2/10 MHz (LORA_2G4_BI7_*, LORA_2G4_BI12_*); linear in SF. FSK: 65/70/79 dB at 1/2/10 MHz
     * (FSK_BI1_3, FSK_BI2_3, FSK_BI10_3, 4.8 kbit/s); FLRC: the same (G)FSK values as an estimate.
     * @param offsetHz centre frequency offset of the interferer, Hz
     * @return rejection, dB
     */
    double GetBlockingRejectionDb(double offsetHz) const;

    /**
     * @brief Centre frequency offset from which the blocking rejection applies instead of the
     * adjacent channel rejection: the first datasheet blocking offset (1 MHz; 2 MHz for LoRa at
     * 2.4 GHz), but at least twice the receiver bandwidth.
     * @return offset, Hz
     */
    double GetBlockingOffsetHz() const;

    /**
     * @brief LoRa symbol duration (2^SF / bandwidth).
     * @return symbol time (zero for FLRC and FSK)
     */
    Time GetSymbolTime() const;

    /**
     * @brief LoRa preamble length.
     * @return preamble symbols (zero for FLRC and FSK)
     */
    uint16_t GetPreambleSymbols() const;

    /**
     * @brief Whether a receiver set to this mode can demodulate a packet sent with another mode:
     * equal modes, except that the preamble length may differ (a receiver needs only a few
     * preamble symbols).
     * @param other the mode of the packet
     * @return true if the packet can be received
     */
    bool CanReceive(const Lr20xxPhyMode& other) const;

    /**
     * @brief Raw bit rate on air (for LoRa the equivalent bit rate).
     * @return bit rate, bit/s
     */
    double GetRawBitRate() const;

    /**
     * @brief Get the modulation family.
     * @return modulation
     */
    Lr20xxModulation GetModulation() const;

    /**
     * @brief Get the radio path.
     * @return band
     */
    Lr20xxBand GetBand() const;

    /**
     * @brief Short human-readable name, e.g. "FLRC 2600 CR 9/12".
     * @return the name
     */
    std::string GetName() const;

    /**
     * @brief Two modes are equal when a receiver set to one can demodulate the other.
     * @param other the other mode
     * @return true if every modem parameter is the same
     */
    bool operator==(const Lr20xxPhyMode& other) const;

  private:
    /**
     * @brief Raw constructor used by the factory functions (no table lookup, no calibration).
     * @param mod modulation family
     * @param band radio path
     */
    Lr20xxPhyMode(Lr20xxModulation mod, Lr20xxBand band);

    /**
     * @brief The default mode, built once.
     * @return FLRC 520 kbit/s, CR 1/2, sub-GHz
     */
    static const Lr20xxPhyMode& DefaultMode();

    /// Compute m_gRef from the sensitivity, the sync word and the reference payload
    void Calibrate();

    /**
     * @brief LoRa time on air in units of 1 / bandwidth (the driver's numerator).
     * @param payloadBytes payload length, bytes
     * @return numerator
     */
    uint64_t LoraToaNumerator(uint32_t payloadBytes) const;

    /**
     * @brief LoRa preamble, sync and start-of-frame length in units of 1 / bandwidth.
     * @return numerator
     */
    uint64_t LoraPreambleNumerator() const;

    /**
     * @brief Number of FLRC bits on air after the sync word (coded payload, CRC and tail).
     * @param payloadBytes payload length, bytes
     * @return bits
     */
    uint32_t FlrcCodedBits(uint32_t payloadBytes) const;

    Lr20xxModulation m_mod;  ///< modulation family
    Lr20xxBand m_band;       ///< radio path
    uint8_t m_sf;            ///< LoRa spreading factor
    double m_loraBwHz;       ///< LoRa bandwidth, Hz
    uint8_t m_crDen;         ///< LoRa coding rate denominator (4/x)
    uint16_t m_preamble;     ///< LoRa preamble, symbols
    bool m_explicitHeader;   ///< LoRa explicit header
    bool m_ldro;             ///< LoRa low data rate optimisation
    bool m_longInterleaving; ///< LoRa long interleaver
    uint16_t m_kbps;         ///< FLRC raw bit rate, kbit/s
    uint8_t m_cr12;          ///< FLRC coding rate, twelfths
    uint32_t m_fskBps;       ///< FSK bit rate, bit/s
    uint16_t m_fskPreamble;  ///< FSK preamble, bits
    uint8_t m_fskSync;       ///< FSK sync word, bits
    double m_sensDbm;        ///< sensitivity, dBm
    double m_rxBwHz;         ///< receiver bandwidth, Hz
    uint32_t m_refPayload;   ///< reference payload of the sensitivity, bytes
    double m_gRef;           ///< per-bit SNR at the sensitivity (1 % PER; FSK: 0.1 % BER)
};

/**
 * @ingroup lr20xx
 * @brief Stream the mode name.
 * @param os output stream
 * @param mode the mode
 * @return the stream
 */
std::ostream& operator<<(std::ostream& os, const Lr20xxPhyMode& mode);

} // namespace ns3

#endif /* LR20XX_PHY_MODE_H */
