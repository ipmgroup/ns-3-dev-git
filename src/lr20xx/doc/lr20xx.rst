.. include:: replace.txt
.. highlight:: cpp

LR20xx LoRa, FLRC and FSK radio
===============================

This module models links between Semtech LR20xx transceivers (LR2021 and family) at packet level,
with the two long-range modulations of the chip, LoRa and FLRC (Fast Long Range Communication, a
GMSK modulation with a convolutional code and bit rates of 260 kbit/s to 2.6 Mbit/s), and sub-GHz
(G)FSK. It answers questions such as how far a link reaches with a given modulation, transmit
power and antenna height, how many packets a moving node loses in fades, and what another
transmitter in or near the channel does to the link, for example on air-to-ground links.

The module contains no protocol of its own: the user sends packets and gets, for every packet, the
number of wrong payload bytes and whether the CRC passed. Forward error correction, framing and
retransmission are left to the application.

The source code is in ``src/lr20xx``. The module has four classes:

* ``ns3::Lr20xxPhyMode`` is one modem setting: modulation, spreading factor, bandwidth, coding
  rate, preamble, header and interleaver (LoRa), bit rate and coding rate (FLRC) or bit rate,
  preamble and sync word (FSK), and the radio path (sub-GHz or 2.4 GHz). It computes the time on
  air and holds the packet error model.
* ``ns3::Lr20xxPhy`` is a half-duplex transceiver. It sends packets or interferer bursts and
  decides the reception of each packet.
* ``ns3::Lr20xxChannel`` delivers a transmission to every other radio with the mean received
  power from a ``PropagationLossModel`` chain and the delay from a ``PropagationDelayModel``.
* ``ns3::Lr20xxRicianFading`` is time-correlated fast fading for a moving link.

There is no ``NetDevice``: the module stops at the PHY. Packets are sent with
``Lr20xxPhy::Send`` and delivered to the callback set with ``Lr20xxPhy::SetReceiveCallback``.

Scope and Limitations
---------------------

* Packet level only: no symbol-level LoRa, FLRC or FSK demodulation. The PER curve is a calibrated
  approximation (see `Error model`_). Bit errors are drawn independently; after a Viterbi decoder
  (FLRC) or the LoRa diagonal interleaver real errors come in bursts, so the number of wrong bytes
  per failed packet is only indicative.
* Interference is treated as Gaussian noise. The quasi-orthogonality of LoRa spreading factors and
  the capture effect inside LoRa are not modelled; a LoRa interferer of another spreading factor
  counts as noise.
* Adjacent channel and blocking rejection come from the few datasheet values (LoRa, FSK) or from the
  (G)FSK values (FLRC, an estimate), measured with a single tone and at a single bandwidth
  (125 kHz LoRa sub-GHz, 812 kHz LoRa at 2.4 GHz, 4.8 kbit/s FSK); they are used for every
  bandwidth and bit rate. See `Interference`_.
* The FLRC sensitivity is in the LR20xx datasheet for coding rate 3/4 only. For the other rates
  the model uses offsets estimated from the SX1280 FLRC table [3]_: CR 1/2 and CR 2/3 as CR 3/4,
  uncoded 4 dB worse.
* The LoRa sensitivity is that of the datasheet conditions (CR 4/5, 64-byte payload, explicit
  header, 8-symbol preamble). The same value is used for CR 4/6 to 4/8 and for implicit header,
  which is conservative (the extra coding gain of CR 4/6 to 4/8 is not credited).
* The LoRa explicit header is not drawn separately: header errors are part of the payload errors.
* The ``WaterfallSlope`` (steepness of the PER curve) was measured on one LR2021 for two settings
  only, FLRC 520 kbit/s CR 1/2 and LoRa SF5 1 MHz CR 4/5 at 868 MHz (see `Validation`_); the FLRC
  value is used for every FLRC setting and the LoRa value for every spreading factor and
  bandwidth. The datasheet gives no PER curve.
* FLRC packets have fixed length, a 2-byte CRC, a 32-bit preamble and a 32-bit sync word; LoRa
  packets have a CRC and short interleaving (coding rates 4/5 to 4/8) or the long interleaver
  (``longInterleaving``, coding rates 4/5, 4/6, 4/8). The long interleaver changes only the time
  on air and the longest payload (253 instead of 255 bytes); the sensitivity is taken from the
  CR 4/5 table (the datasheet gives no long-interleaver values).
* (G)FSK is modelled for the sub-GHz path only: 2-FSK without a Gaussian filter, uncoded, fixed
  length, no address byte, with a 2-byte CRC. The sensitivity rows of the datasheet FSK table
  (250, 100, 50, 38.4, 4.8, 1.2 kbit/s) are given at 0.1 % BER with the boosted receiver gain
  (``rx_boost`` 7; the LoRa tables are not boosted) for one deviation and filter each; the model
  anchors its BER curve at 0.1 % at that sensitivity for any deviation, filter or sync word length.
  The FSK waterfall slope is 1 (not measured).
* The LoRa bandwidths 203, 406 and 812 kHz are the values of the driver; the chip runs at
  203.125, 406.25 and 812.5 kHz (0.06 % difference in time on air).
* The fading uses the absolute simulation time in its phases, so the node speeds must be constant
  (``ConstantVelocityMobilityModel``). Mobile-to-mobile (double-Clarke) Doppler spectra are not
  modelled.
* No MAC, no ``NetDevice``, no energy model, no frequency hopping.
* The transmit power is taken as given at the antenna connector; an external amplifier is modelled
  by setting ``TxPower``.

Time on air
-----------

FLRC uses the formula of the Semtech LR20xx driver, ``lr20xx_get_flrc_time_on_air_in_us`` [2]_:
the payload, a 16-bit CRC and (when coded) 6 tail bits are encoded with the coding rate, and 85
uncoded bits (32-bit preamble, 21-bit training sequence, 32-bit sync word) are added.

(G)FSK uses ``lr20xx_radio_fsk_get_time_on_air_numerator`` [2]_ with a fixed-length packet
(implicit header, no address byte): preamble, sync word, payload and a 16-bit CRC at the bit rate.

LoRa uses the symbol count of ``lr20xx_radio_lora_get_time_on_air_numerator`` [2]_ with CRC on,
for the short interleaver (the default) and the long interleaver (``longInterleaving`` in
``Lr20xxPhyMode::LoRa``, ``:li`` in a mode string).
The header is explicit by default (``explicitHeader = false`` selects implicit), and the default
preamble is 12 symbols for SF5 and SF6 and 8 otherwise, as the datasheet recommends [1]_. The low
data rate optimisation is switched on where ``lr20xx_radio_lora_get_recommended_ppm_offset``
recommends it: SF11 and SF12, except at 500 kHz and 1 MHz, and SF11 at 250 kHz.

The LoRa bandwidths are those of the driver: 31.25, 62.5, 125, 203, 250, 406, 500, 812 kHz and
1 MHz. The datasheet tables label 203, 406 and 812 kHz as 200, 400 and 800 kHz; a bandwidth within
2 % of a supported one selects it, so 800e3 and 812.5e3 both give 812 kHz.

Error model
-----------

The receiver bandwidth, the sensitivity and the payload length of the sensitivity measurement are
taken from the datasheet [1]_: FLRC from Tables 3-12 (sub-GHz, 10-byte payload) and 3-13 (2.4 GHz,
31-byte payload), LoRa from Tables 3-17 and 3-18 (every spreading factor and bandwidth listed,
64-byte payload), FSK from Table 3-14 (sub-GHz). The FLRC and LoRa sensitivity is the received
power for 1 % packet error rate (PER); the FSK sensitivity is given at 0.1 % bit error rate (BER),
measured with 10-byte packets, a 32-bit sync word and a 2-byte CRC.

The noise floor is :math:`-174 + 10\log_{10}(B) + NF` dBm, with :math:`B` the receiver bandwidth and
:math:`NF` the ``NoiseFigure`` attribute. The SINR at the sensitivity is the reference SINR of the
mode. Bit errors are taken as independent with a BPSK-like curve,

.. math::

  \mathrm{BER} = \tfrac{1}{2}\,\mathrm{erfc}\sqrt{g},\qquad
  g = g_\mathrm{ref}\,10^{S(\mathrm{SINR} - \mathrm{SINR}_\mathrm{ref})/10},

where :math:`g_\mathrm{ref}` is chosen so that every bit that must be right is right with
probability 0.99 at the reference SINR and the reference payload length: the 32-bit FLRC sync
word, the payload and the 16-bit CRC. The simulated PER at the datasheet sensitivity is therefore
1 %, for any :math:`S`. For FSK :math:`g_\mathrm{ref}` gives a BER of 0.1 % at the sensitivity
instead, as in the datasheet; with the conditions of the datasheet measurement (32-bit sync word,
10-byte payload, 2-byte CRC) that is a PER of 12 %, close to the 13 % quoted there.

:math:`S` is the ``WaterfallSlope`` attribute of ``Lr20xxPhy``. With :math:`S = 1` the curve is
that of uncoded BPSK; a smaller :math:`S` gives a flatter curve, a larger one a steeper curve. By
default :math:`S` comes from the mode (``Lr20xxPhyMode::GetWaterfallSlope``): 0.6 for FLRC and 1.4
for LoRa, fitted to PER curves measured on an LR2021 (see `Validation`_), and 1 for FSK (not
measured). For a 10-byte FLRC packet (sync word, payload and CRC) the PER is:

=================  ==========  ==========  ==========  ==========
Below sensitivity  0 dB        1 dB        2 dB        3 dB
=================  ==========  ==========  ==========  ==========
:math:`S = 0.6`    1 %         2.7 %       6.2 %       12.7 %
:math:`S = 1`      1 %         4.7 %       15.8 %      38 %
:math:`S = 1.4`    1 %         8.0 %       32.7 %      72 %
:math:`S = 3`      1 %         38 %        97.7 %      100 %
=================  ==========  ==========  ==========  ==========

For comparison, a 64-byte LoRa packet (the LoRa reference length) with :math:`S = 1.4` has a PER of
1 %, 11.3 %, 52.9 % and 94.7 % at the same margins.

The measured FLRC curve is flatter than uncoded BPSK: the PER of a 255-byte packet rises from 2 %
to 50 % over 3.7 dB. LoRa is steeper (1.4 dB). Independently of :math:`S`, the receiver locks only
down to the sensitivity minus ``LockMargin`` (see `Reception`_).

Reception
---------

A receiver locks to the first packet it can demodulate (``Lr20xxPhyMode::CanReceive``: same
modulation, setting and header; for LoRa the preamble length may differ) on its channel whose power
at the start is above the sensitivity minus ``LockMargin``. While locked or transmitting it misses
later packets, which still count as interference. With ``CaptureThreshold`` set, a later packet
that it can also demodulate and that is stronger by that many dB takes over the lock. Starting a
transmission, packet or burst, aborts a reception in progress.

At the end of the packet the reception is decided over segments no longer than ``MaxSegment``.
For each segment the power of the packet and of every overlapping signal is evaluated with its own
fading at the middle of the segment, and the SINR gives the bit error rate. The packet is mapped
onto the segments in proportion to its airtime, with the layout of the packet's own mode: first
the preamble and sync word (``Lr20xxPhyMode::GetPreambleShare``), then the coded payload and CRC.

* FLRC: the 32 sync word bits, the last part of the 85 uncoded bits, must be right, otherwise the
  packet is reported as not synchronised. FSK: the same for the configured sync word, which follows
  the preamble.
* LoRa: the preamble is detected by correlation over whole chirps with the full processing gain.
  The SINR is averaged over each symbol (power at its start, middle and end). The packet is
  detected when four consecutive preamble symbols, and then every sync word and start-of-frame
  symbol, are no more than ``LockMargin`` below the reference SINR. The result does not depend on
  ``MaxSegment``.

Each payload and CRC byte is then drawn wrong or right. The receive callback gets the number of
wrong payload bytes and ``crcOk`` (synchronised, no wrong payload or CRC byte).

Interference
------------

Interference is added as noise. The share of the interferer's spectrum inside the receiver
bandwidth passes in full; the rest is attenuated by the adjacent channel rejection (ACR) at small
centre offsets and by the blocking rejection from ``Lr20xxPhyMode::GetBlockingOffsetHz`` on: the
first datasheet blocking offset (1 MHz; 2 MHz for LoRa at 2.4 GHz), but at least two receiver
bandwidths, so that the adjacent channel of a wide mode still gets the ACR. By default the values
come from the mode (``GetAdjacentChannelRejectionDb`` and ``GetBlockingRejectionDb``), linear in the
spreading factor between SF7 and SF12:

=====================  ==============  ======================================================
Mode                   ACR             Blocking at 1 / 2 / 10 MHz
=====================  ==============  ======================================================
LoRa sub-GHz           61 to 75 dB     64 / 76 / 86 dB (SF7) to 79 / 89 / 100 dB (SF12)
LoRa 2.4 GHz           53 to 68 dB     - / 54 / 67 dB (SF7) to - / 68 / 82 dB (SF12)
FSK sub-GHz            50 dB           65 / 70 / 79 dB
FLRC (estimate)        50 dB           65 / 70 / 79 dB (the (G)FSK values)
=====================  ==============  ======================================================

The sources are the datasheet values LORA_ACR7/12 (125 kHz, offset 1.5 BW), LORA_BI_SF7_* and
LORA_BI_SF12_* (Table 3-17), LORA_2G4_ACR7/12 and LORA_2G4_BI7_*/BI12_* (812 kHz, Table 3-18), and
FSK_ACR and FSK_BI*_3 (4.8 kbit/s, Table 3-14), used for FSK and for FLRC, which has no figures of
its own. Between the offsets the blocking is interpolated linearly in log(offset), and held
constant outside them. All datasheet rejection figures are for a single tone interferer with the
wanted signal at the sensitivity + 3 dB. The ``AdjacentChannelRejection`` and
``BlockingRejection`` attributes override them.

For reference, with the wanted signal 3 dB above the sensitivity the model tolerates a co-channel
noise-like interferer at about +5.5 dB for LoRa SF7 at 125 kHz, +19.5 dB for SF12 and -6.7 dB for
FLRC 520 kbit/s, against the datasheet co-channel rejection of 7.25 dB, 22.5 dB and -2 dB (FLRC at
650 kbit/s); the differences of 2 to 5 dB are expected from a tone measurement against a noise
model.

Fading
------

``Lr20xxRicianFading`` adds a line-of-sight component of power :math:`K/(K+1)` and a diffuse
component built as a sum of sinusoids with the Clarke/Jakes spectrum [4]_. The maximum Doppler
shift is :math:`f_d = v f / c`, where :math:`v` is the relative speed of the two nodes (or the
``DopplerSpeed`` attribute). The gain changes continuously over time, so a fade of about
:math:`0.4/f_d` hits a run of consecutive packets and can change inside a long packet. This is the
main difference from ``NakagamiPropagationLossModel``, which draws an independent value for every
packet. The fading is applied by the receiver, so it is not part of the ``PropagationLossModel``
chain of the channel. The line-of-sight ray has the full Doppler shift (radial motion).

Usage
-----

.. sourcecode:: cpp

    Ptr<Lr20xxChannel> channel = CreateObject<Lr20xxChannel>();
    channel->SetPropagationLossModel(CreateObjectWithAttributes<SmoothEarthPropagationLossModel>(
        "Frequency", DoubleValue(868e6)));
    channel->SetFading(CreateObjectWithAttributes<Lr20xxRicianFading>(
        "Frequency", DoubleValue(868e6), "KFactor", DoubleValue(6.0)));

    Lr20xxPhyMode mode = Lr20xxPhyMode::Flrc(Lr20xxBand::SUB_GHZ, 520, 6); // 520 kbit/s, CR 1/2

    Ptr<Lr20xxPhy> ground = CreateObject<Lr20xxPhy>();
    ground->SetAttribute("TxPower", DoubleValue(22.0));
    ground->SetMode(mode);
    ground->SetMobility(groundMobility);
    channel->Add(ground);
    // ... the same for the airborne node, then:
    channel->AssignStreams(1);
    air->SetReceiveCallback(MakeCallback(&OnRx));
    ground->Send(Create<Packet>(64));

A mode can also be given as a string, e.g. ``Lr20xxPhyMode::Parse(band, "lora:7:125")``,
``"lora:5:1000:5:12:implicit"``, ``"lora:5:812:5:12:implicit:li"`` (long interleaver),
``"flrc:2600:9"`` or ``"fsk:100:32:32"`` (bit rate in kbit/s, preamble and sync word in bits).

The channel and its radios refer to each other; the channel disposes itself and its radios at
``Simulator::Destroy()``, so a new channel and new radios are needed for each simulation run.

The path loss in this example is ``SmoothEarthPropagationLossModel`` (ITU-R P.526 [5]_).

Helpers
~~~~~~~

Not applicable: the radios are created and attached to the channel directly.

Attributes
~~~~~~~~~~

``Lr20xxPhy``:

* ``TxPower``: transmit power at the antenna connector, dBm (default 22).
* ``AntennaGain``: antenna gain minus cable loss, transmit and receive, dB (default 2).
* ``NoiseFigure``: receiver noise figure, dB (default 4).
* ``Frequency``: centre frequency, Hz (default 868 MHz).
* ``LockMargin``: detection margin below the sensitivity (and, for LoRa, below the required SINR
  during the preamble, sync word and start of frame), dB (default 3).
* ``AdjacentChannelRejection``, ``BlockingRejection``: rejection of an interferer, dB; negative
  (the default) takes the value of the mode.
* ``CaptureThreshold``: capture by a stronger packet, dB; negative (the default) disables capture.
* ``WaterfallSlope``: steepness of the PER curve; zero or negative (the default) takes the
  value of the modulation (FLRC 0.6 and LoRa 1.4, measured; FSK 1, not measured).
* ``MaxSegment``: longest segment with constant fading and interference (default 500 us).

``Lr20xxRicianFading``: ``KFactor`` (dB), ``Frequency`` (Hz), ``DopplerSpeed`` (m/s, negative uses
the node velocities), ``OscillatorCount``.

Traces
~~~~~~

``Lr20xxPhy::Rx`` fires for every packet the receiver locked to, with the packet and an
``Lr20xxRxInfo`` (synchronised or not, CRC correct or not, number of wrong payload bytes, mean RSSI,
worst segment SINR).

Examples and Tests
------------------

``lr20xx-range-example.cc``: a ground station sends packets to an airborne node at a series of
distances; the example prints the received power, the share of packets received with a correct CRC
and the share that were missed (not locked to, or preamble or sync word not detected). The mode,
band, power, height, speed, fading and path loss model (``SmoothEarthPropagationLossModel`` or
Friis) are set on the command line.

The test suite ``lr20xx`` contains:

* ``LR20xx time on air``: FLRC and LoRa time on air against values computed independently from the
  driver formulas (implicit and explicit header, default preambles, with and without low data rate
  optimisation, 203 kHz) and against a measurement on an LR2021 (17.21 ms from ``SetTx`` to
  ``TX_DONE`` for LoRa SF5, 1 MHz, 255 bytes, implicit header), the LoRa long interleaver
  (SF5 to SF7 implicit, SF5 CR 4/5 and SF7 CR 4/8 explicit, at 812 kHz), and (G)FSK;
* ``LR20xx PER at sensitivity``: 1 % PER at the sensitivity and the reference length for both
  slopes, the PER curve against independently computed values (including the measured slopes),
  the FLRC table values and coding rate offsets, the default mode, the FSK table value, its 0.1 %
  BER anchor and the FSK and long-interleaver mode strings;
* ``LR20xx Rician fading``: unit mean power, correlation over 100 us, coherence time;
* ``LR20xx LoRa table``: table values, bandwidth spelling, parsing, mode equality and
  ``CanReceive``, ACR and blocking figures for both bands and the blocking interpolation;
* ``LR20xx link``: FLRC reception through the channel 2 dB below, at, 3 dB above and 4 dB below the
  sensitivity, a co-channel interferer, an adjacent-channel interferer 40 and 60 dB stronger, a
  blocking interferer 40 MHz away, and half duplex (a packet or a burst sent during a reception);
  FSK 100 kbit/s with a 32-bit sync word at, 3 dB above and 4 dB below the sensitivity;
* ``LR20xx long LoRa packet``: an SF12 packet of 2.8 s with a strong burst over its payload, while
  unrelated signals come and go, is lost; a burst over its preamble, or over its sync word
  and start of frame only, prevents detection; packets whose preamble is longer or shorter than
  the receiver's setting are detected and decoded with their own frame layout (a burst right after
  the start of frame of the shorter packet hits its payload, not a preamble);
* ``LR20xx LoRa detection under fading``: LoRa SF10 packets 15 dB above the sensitivity under
  Rician fading are detected, with the same result for 0.5 ms and 8 ms segments.

Validation
----------

* All 112 LoRa, 16 FLRC and 6 FSK sensitivity values and the FLRC and FSK receiver bandwidths were
  compared with the datasheet tables [1]_.
* The time on air was compared with the driver formulas [2]_ (both LoRa interleavers, FLRC, FSK)
  and with one measurement on an LR2021.
* The model's co-channel tolerance is within 2 to 5 dB of the datasheet co-channel rejection (see
  `Interference`_).

The waterfall slopes were fitted to PER curves measured on one LR2021 receiver (Waveshare
Core2021-HF), fed by a second board, at 868 MHz with 255-byte packets, the receiver counting
received and missed packets. The transmitter was shielded and connected to the receiver by a cable
with 120 dB of fixed attenuators, and its power was stepped by 0.5 dB. A check of the step against
the receiver RSSI (resolution 0.5 dB) on an 80 dB attenuator path gave 0.44 to 0.48 dB per nominal
step in the range of the PER transitions. With a leak-free path (no packets received with the cable
removed) the fit on the nominal step gives:

=========================  =====================  =====================  =====
Setting                    PER 2 % to 50 %        PER 10 % to 90 %       Fit
=========================  =====================  =====================  =====
FLRC 520 kbit/s, CR 1/2    3.7 dB (model 3.3)     3.4 dB (model 3.5)     0.57
LoRa SF5, 1 MHz, CR 4/5    1.4 dB (model 1.4)     1.5 dB (model 1.5)     1.38
=========================  =====================  =====================  =====

where the model widths are those of the defaults 0.6 and 1.4. The fitted values depend on how the
PER is estimated near the lock edge (the receiver stops counting missed packets while unlocked) and
on the step correction: FLRC lies between 0.53 and 0.65, LoRa between 1.2 and 1.65 (only six points
lie in its transition). Two earlier FLRC runs on a path with a leak gave the same shape (fits 0.57
and 0.55). The absolute sensitivity could not be checked this way, because the attenuation of the
cable path is not known to better than a few dB. Other FLRC rates, other spreading factors and the
2.4 GHz band were not measured.

References
----------

.. [1] Semtech, *LR2021/LR2022/LR2012 Datasheet*, Rev. 2.1 (Tables 3-12, 3-13, 3-14, 3-17, 3-18;
   ACR, blocking and co-channel rejection figures).
.. [2] Semtech, LR20xx driver, ``lr20xx_radio_flrc.c`` (``lr20xx_get_flrc_time_on_air_in_us``),
   ``lr20xx_radio_lora.c`` (``lr20xx_radio_lora_get_time_on_air_in_ms``,
   ``lr20xx_radio_lora_get_recommended_ppm_offset``) and ``lr20xx_radio_fsk.c``
   (``lr20xx_radio_fsk_get_time_on_air_numerator``).
.. [3] Semtech, *SX1280/SX1281 Datasheet*, Rev. 3.3, Table 6-5 (FLRC sensitivity per coding rate).
.. [4] Jakes, W. C., *Microwave Mobile Communications*, Wiley, 1974.
.. [5] ITU-R P.526-16, *Propagation by diffraction* (via ``SmoothEarthPropagationLossModel``).
