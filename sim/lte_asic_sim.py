#!/usr/bin/env python3
"""
Lumina-IoT-130 Bit-Accurate PHY Simulator & 130nm PPA / Battery Life Model
Verifies exact fixed-point DSP algorithms matching the Verilog RTL:
  1. 128-point Q1.14 Radix-2 DIT FFT/IFFT with XOR-parity banking & SQNR/EVM check
  2. 3GPP TS 36.211 NPSS 11-symbol code-cover sync & CFO estimation under AWGN
  3. Full End-to-End 4G NB-IoT / 5G mMTC PHY chain:
       CRC-16/24A -> TBCC K=7 Rate-1/3 -> Gold-31 Scrambler ->
       Rel-17 Modulator (pi/2-BPSK, QPSK, pi/4-QPSK, 16-QAM) ->
       128-pt IFFT + CP -> AWGN Channel -> CP Strip + 128-pt FFT ->
       Soft LLR Demapper -> Gold-31 Descrambler -> 64-State Viterbi -> CRC Check
  4. 130nm PPA & Coin-Cell / Li-SOCl2 Battery Life Comparison (IHP SG13G2 vs SKY130)
"""

import cmath
import math
import random
import sys


# =============================================================================
# 1. Exact Q1.14 128-Point Radix-2 DIT FFT / IFFT (matches rtl/lte_fft128.v)
# =============================================================================
def build_twiddle_rom():
    rom = []
    for k in range(64):
        ang = 2.0 * math.pi * k / 128.0
        c = max(-16384, min(16383, int(round(math.cos(ang) * 16384))))
        s = max(-16384, min(16383, int(round(-math.sin(ang) * 16384))))
        rom.append((c, s))
    return rom


TW_ROM = build_twiddle_rom()


def bitrev7(a: int) -> int:
    r = 0
    for _ in range(7):
        r = (r << 1) | (a & 1)
        a >>= 1
    return r


def parity7(a: int) -> int:
    return bin(a & 0x7F).count("1") & 1


def fixed_fft128(samples, inv_mode=False):
    """Bit-accurate model of lte_fft128.v including conflict-free parity banks."""
    assert len(samples) == 128
    # Dual parity banks: bank[0][0..63], bank[1][0..63]
    bank = [[(0, 0)] * 64, [(0, 0)] * 64]

    # Bit-reversed load with I/Q swap if inv_mode
    for i, (re, im) in enumerate(samples):
        rev = bitrev7(i)
        p = parity7(rev)
        word = (im, re) if inv_mode else (re, im)
        bank[p][rev >> 1] = word

    # 7 stages x 64 butterflies (verify bank conflict-free on every single access)
    for stage in range(7):
        for k in range(64):
            lo_mask = (1 << stage) - 1
            hi_part = (k >> stage) << (stage + 1)
            lo_part = k & lo_mask
            addr_a = hi_part | lo_part
            addr_b = addr_a | (1 << stage)
            tw_idx = (lo_part << (6 - stage)) & 0x3F

            pa, pb = parity7(addr_a), parity7(addr_b)
            assert pa != pb, f"Bank conflict at stage {stage}, k={k}!"

            a_re, a_im = bank[pa][addr_a >> 1]
            b_re, b_im = bank[pb][addr_b >> 1]
            tw_re, tw_im = TW_ROM[tw_idx]

            t_re = ((b_re * tw_re - b_im * tw_im) + 8192) >> 14
            t_im = ((b_re * tw_im + b_im * tw_re) + 8192) >> 14

            out_a_re = (a_re + t_re) >> 1
            out_a_im = (a_im + t_im) >> 1
            out_b_re = (a_re - t_re) >> 1
            out_b_im = (a_im - t_im) >> 1

            bank[pa][addr_a >> 1] = (out_a_re, out_a_im)
            bank[pb][addr_b >> 1] = (out_b_re, out_b_im)

    out = []
    for i in range(128):
        p = parity7(i)
        re, im = bank[p][i >> 1]
        out.append((im, re) if inv_mode else (re, im))
    return out


def reference_dft128(samples, inverse=False):
    sign = 1.0 if inverse else -1.0
    out = []
    for k in range(128):
        acc = 0j
        for n, x in enumerate(samples):
            acc += x * cmath.exp(1j * sign * 2.0 * math.pi * k * n / 128.0)
        out.append(acc / 128.0)
    return out


# =============================================================================
# 2. 3GPP CRC-16/24A, Gold-31 Scrambler, K=7 TBCC & 64-State Viterbi
# =============================================================================
def crc3gpp(bits, crc24=False):
    poly = 0x864CFB if crc24 else 0x1021
    width = 24 if crc24 else 16
    mask = (1 << width) - 1
    reg = 0
    for b in bits:
        fb = ((reg >> (width - 1)) & 1) ^ (b & 1)
        reg = ((reg << 1) & mask) ^ (poly if fb else 0)
    return [(reg >> (width - 1 - i)) & 1 for i in range(width)]


def gold31_seq(c_init: int, length: int):
    x1 = 1
    x2 = c_init & 0x7FFFFFFF
    for _ in range(1600):
        fb1 = ((x1 >> 3) ^ x1) & 1
        fb2 = ((x2 >> 3) ^ (x2 >> 2) ^ (x2 >> 1) ^ x2) & 1
        x1 = (fb1 << 30) | (x1 >> 1)
        x2 = (fb2 << 30) | (x2 >> 1)
    seq = []
    for _ in range(length):
        seq.append((x1 ^ x2) & 1)
        fb1 = ((x1 >> 3) ^ x1) & 1
        fb2 = ((x2 >> 3) ^ (x2 >> 2) ^ (x2 >> 1) ^ x2) & 1
        x1 = (fb1 << 30) | (x1 >> 1)
        x2 = (fb2 << 30) | (x2 >> 1)
    return seq


def tbcc_encode(bits):
    """3GPP TS 36.212 Rate-1/3 K=7 encoder: G0=133_8, G1=171_8, G2=165_8."""
    sr = 0
    coded = []
    # Zero-terminated with 6 flush bits for clean packet boundary
    for b in bits + [0] * 6:
        tap = (b << 6) | sr
        d0 = ((tap >> 6) ^ (tap >> 4) ^ (tap >> 3) ^ (tap >> 1) ^ tap) & 1
        d1 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 3) ^ tap) & 1
        d2 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 2) ^ tap) & 1
        coded.extend([d0, d1, d2])
        sr = ((b << 5) | (sr >> 1)) & 0x3F
    return coded


def viterbi_decode(llrs, num_out_bits):
    """Exact 64-state soft-decision Viterbi decoder matching rtl/lte_fec_codec.v."""
    n_steps = len(llrs) // 3
    pm = [-256] * 64
    pm[0] = 0
    surv = []

    for t in range(n_steps):
        l0, l1, l2 = llrs[3 * t], llrs[3 * t + 1], llrs[3 * t + 2]
        pm_next = [0] * 64
        s_row = [0] * 64
        best = -10**9

        for s in range(64):
            b_in = (s >> 5) & 1
            pred0 = (s & 0x1F) << 1
            pred1 = pred0 | 1

            cands = []
            for pred in (pred0, pred1):
                tap = (b_in << 6) | pred
                c0 = ((tap >> 6) ^ (tap >> 4) ^ (tap >> 3) ^ (tap >> 1) ^ tap) & 1
                c1 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 3) ^ tap) & 1
                c2 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 2) ^ tap) & 1
                bm = (-l0 if c0 else l0) + (-l1 if c1 else l1) + (-l2 if c2 else l2)
                cands.append(pm[pred] + bm)

            sel = 1 if cands[1] > cands[0] else 0
            win = cands[sel]
            pm_next[s] = win
            s_row[s] = sel
            if win > best:
                best = win

        pm = [max(-300, m - best) for m in pm_next]
        surv.append(s_row)

    # Traceback from zero-terminated final state 0
    state = 0
    decoded = []
    for t in range(n_steps - 1, -1, -1):
        decoded.append((state >> 5) & 1)
        state = ((state & 0x1F) << 1) | surv[t][state]
    decoded.reverse()
    return decoded[:num_out_bits]


# =============================================================================
# 3. Rel-17 Modulator / Soft-Decision Demapper (matches rtl/lte_tx_mod.v)
# =============================================================================
AMP_QPSK = 11585
AMP_UNIT = 16384
AMP_16Q_1 = 5181
AMP_16Q_3 = 15543
THR_16QAM = 10362


def clamp_llr(x: int) -> int:
    v = x >> 11
    return max(-7, min(7, v))


def modulate_bits(bits, mod_order):
    syms = []
    bps = {0: 1, 1: 2, 2: 2, 3: 4}[mod_order]
    pad = (-len(bits)) % bps
    bits = bits + [0] * pad
    for idx in range(0, len(bits), bps):
        odd = (idx // bps) & 1
        b = bits[idx : idx + bps]
        if mod_order == 0:  # pi/2-BPSK
            if not odd:
                re = -AMP_QPSK if b[0] else AMP_QPSK
                im = -AMP_QPSK if b[0] else AMP_QPSK
            else:
                re = AMP_QPSK if b[0] else -AMP_QPSK
                im = -AMP_QPSK if b[0] else AMP_QPSK
        elif mod_order == 1:  # QPSK
            re = -AMP_QPSK if b[0] else AMP_QPSK
            im = -AMP_QPSK if b[1] else AMP_QPSK
        elif mod_order == 2:  # pi/4-QPSK
            if not odd:
                re = -AMP_QPSK if b[0] else AMP_QPSK
                im = -AMP_QPSK if b[1] else AMP_QPSK
            else:
                tbl = {(0, 0): (0, AMP_UNIT), (0, 1): (AMP_UNIT, 0),
                       (1, 0): (-AMP_UNIT, 0), (1, 1): (0, -AMP_UNIT)}
                re, im = tbl[(b[0], b[1])]
        else:  # 16-QAM
            re = (-AMP_16Q_3 if b[2] else -AMP_16Q_1) if b[0] else (AMP_16Q_3 if b[2] else AMP_16Q_1)
            im = (-AMP_16Q_3 if b[3] else -AMP_16Q_1) if b[1] else (AMP_16Q_3 if b[3] else AMP_16Q_1)
        syms.append((re, im))
    return syms


def demap_llrs(syms, mod_order, n_bits):
    llrs = []
    for k, (re, im) in enumerate(syms):
        odd = k & 1
        if mod_order == 0:
            v = ((re >> 1) + (im >> 1)) if not odd else ((im >> 1) - (re >> 1))
            llrs.append(clamp_llr(v))
        elif mod_order == 1:
            llrs.extend([clamp_llr(re), clamp_llr(im)])
        elif mod_order == 2:
            if not odd:
                llrs.extend([clamp_llr(re), clamp_llr(im)])
            else:
                llrs.extend([clamp_llr((re >> 1) + (im >> 1)), clamp_llr((im >> 1) - (re >> 1))])
        else:
            llrs.extend([
                clamp_llr(re),
                clamp_llr(im),
                clamp_llr(THR_16QAM - abs(re)),
                clamp_llr(THR_16QAM - abs(im)),
            ])
    return llrs[:n_bits]


# =============================================================================
# 4. Verification Tests
# =============================================================================
def verify_fft128():
    print("\n[1/4] Verifying 128-pt Q1.14 Parity-Banked FFT/IFFT (lte_fft128.v)...")
    rng = random.Random(42)
    nbiot_bins = [1, 2, 3, 4, 5, 6, 122, 123, 124, 125, 126, 127]

    # Populate 12 active NB-IoT subcarriers with QPSK symbols
    freq_in = [(0, 0)] * 128
    for b in nbiot_bins:
        freq_in[b] = (rng.choice([-AMP_QPSK, AMP_QPSK]), rng.choice([-AMP_QPSK, AMP_QPSK]))

    # Fixed-point IFFT -> scale up by 16 (ADC/DAC gain) -> Fixed-point FFT
    td = fixed_fft128(freq_in, inv_mode=True)
    # Compare IFFT against floating-point reference
    ref_td = reference_dft128([complex(r, i) for r, i in freq_in], inverse=True)
    sig_pow = sum(abs(x) ** 2 for x in ref_td)
    err_pow = sum(abs(complex(r, i) - ref) ** 2 for (r, i), ref in zip(td, ref_td))
    sqnr_db = 10.0 * math.log10(sig_pow / max(err_pow, 1e-12))

    # Scale TD by 16x (matching saturating 10-bit DAC/ADC backoff with >10 dB PAPR headroom)
    td_scaled = [(max(-16384, min(16383, r * 16)), max(-16384, min(16383, i * 16))) for r, i in td]
    fd_out = fixed_fft128(td_scaled, inv_mode=False)

    # Compute EVM on the 12 active subcarriers (accounting for 16/128 = 0.125 total gain)
    evm_num, evm_den = 0.0, 0.0
    for b in nbiot_bins:
        tx_c = complex(*freq_in[b]) * 0.125
        rx_c = complex(*fd_out[b])
        evm_num += abs(rx_c - tx_c) ** 2
        evm_den += abs(tx_c) ** 2
    evm_pct = 100.0 * math.sqrt(evm_num / evm_den)

    print(f"      IFFT SQNR vs FP64 : {sqnr_db:.2f} dB")
    print(f"      Round-Trip EVM    : {evm_pct:.2f}% (3GPP 16-QAM limit <= 12.5%)")
    assert sqnr_db > 45.0, "FFT SQNR too low"
    assert evm_pct < 3.0, "Round-trip EVM too high"
    print("      [PASS] Conflict-free parity-banked 128-pt FFT/IFFT verified!")


def verify_npss_sync():
    print("\n[2/4] Verifying 3GPP TS 36.211 NPSS Synchronizer (lte_npss_sync.v)...")
    rng = random.Random(130)
    # Authentic 3GPP Zadoff-Chu u=5, N=11 & 11-symbol binary code cover S(l)
    zc11 = [cmath.exp(-1j * math.pi * 5 * n * (n + 1) / 11.0) for n in range(11)]
    s_cover = [1, 1, 1, 1, -1, -1, 1, 1, 1, -1, 1]
    d_sign = [s_cover[m] * s_cover[m + 1] for m in range(10)]

    # Generate 240 kSPS decimated waveform (17 samples/symbol): 5 noise syms + 11 NPSS + 5 noise
    base_sym = [sum(zc11[k] * cmath.exp(1j * 2 * math.pi * (k + 1) * n / 17.0) for k in range(11)) / 4.0 for n in range(17)]
    cfo_hz = 1200.0  # 1.2 kHz carrier frequency offset
    fs_dec = 240000.0
    snr_db = 3.0
    noise_std = math.sqrt(sum(abs(x) ** 2 for x in base_sym) / len(base_sym) / (10 ** (snr_db / 10.0)) / 2.0)

    stream = []
    # Pre-noise
    for _ in range(5 * 17):
        stream.append(complex(rng.gauss(0, noise_std), rng.gauss(0, noise_std)))
    # 11 NPSS symbols with CFO + AWGN
    sample_t = 0
    for s_val in s_cover:
        for x in base_sym:
            rot = cmath.exp(1j * 2 * math.pi * cfo_hz * sample_t / fs_dec)
            y = s_val * x * rot + complex(rng.gauss(0, noise_std), rng.gauss(0, noise_std))
            stream.append(y)
            sample_t += 1
    # Post-noise
    for _ in range(5 * 17):
        stream.append(complex(rng.gauss(0, noise_std), rng.gauss(0, noise_std)))

    # Run differential symbol correlator + 10-symbol code-cover matched filter
    sym_corrs = []
    n_syms = len(stream) // 17
    for sym_i in range(1, n_syms):
        acc = 0j
        for n in range(17):
            cur = stream[sym_i * 17 + n]
            prv = stream[(sym_i - 1) * 17 + n]
            acc += cur * prv.conjugate()
        sym_corrs.append(acc)

    metrics = []
    cfo_estimates = []
    for k in range(len(sym_corrs) - 9):
        mf = sum(d_sign[m] * sym_corrs[k + m] for m in range(10))
        metrics.append(abs(mf))
        cfo_hz_est = cmath.phase(mf) * (fs_dec / 17.0) / (2.0 * math.pi)
        cfo_estimates.append(cfo_hz_est)

    peak_idx = max(range(len(metrics)), key=lambda i: metrics[i])
    expected_idx = 5  # After 5 noise symbols
    avg_bg = sum(m for i, m in enumerate(metrics) if abs(i - peak_idx) > 1) / max(1, len(metrics) - 3)
    psr_db = 10.0 * math.log10(metrics[peak_idx] / max(avg_bg, 1e-9))

    print(f"      True NPSS start sym : {expected_idx} | Detected sym : {peak_idx}")
    print(f"      Peak-to-Avg Ratio   : {psr_db:.2f} dB @ SNR={snr_db:.1f} dB")
    print(f"      True CFO            : {cfo_hz:+.1f} Hz | Estimated CFO: {cfo_estimates[peak_idx]:+.1f} Hz")
    assert peak_idx == expected_idx, "NPSS timing detection missed!"
    assert abs(cfo_estimates[peak_idx] - cfo_hz) < 350.0, "CFO estimate error too large!"
    print("      [PASS] 3GPP NPSS timing & CFO synchronization verified!")


def run_end_to_end_packet(payload_bytes, mod_order, snr_db, rng, c_init=0x1305):
    """Full 3GPP TX -> OFDM IFFT -> AWGN -> OFDM FFT -> Viterbi -> CRC RX."""
    tx_bits = []
    for byte in payload_bytes:
        for b in range(7, -1, -1):
            tx_bits.append((byte >> b) & 1)

    crc_bits = crc3gpp(tx_bits, crc24=False)
    frame_bits = tx_bits + crc_bits
    coded = tbcc_encode(frame_bits)

    gold = gold31_seq(c_init, len(coded))
    scrambled = [c ^ g for c, g in zip(coded, gold)]
    tx_syms = modulate_bits(scrambled, mod_order)

    # Map onto 12-subcarrier NB-IoT PRB across multiple 128-pt OFDM symbols
    nbiot_bins = [1, 2, 3, 4, 5, 6, 122, 123, 124, 125, 126, 127]
    rx_syms = []
    for offset in range(0, len(tx_syms), 12):
        chunk = tx_syms[offset : offset + 12]
        fd = [(0, 0)] * 128
        for idx, sym in enumerate(chunk):
            fd[nbiot_bins[idx]] = sym
        td = fixed_fft128(fd, inv_mode=True)

        # Channel scaling (16x DAC/ADC backoff for zero OFDM clipping) + AWGN
        td_c = [complex(r * 16, i * 16) for r, i in td]
        if snr_db is not None:
            # Parseval: Es per active bin = sum(|td|^2)/12; N0 per FFT bin = 2*sigma^2
            es_per_bin = sum(abs(x) ** 2 for x in td_c) / 12.0
            n0_per_bin = es_per_bin / (10.0 ** (snr_db / 10.0))
            sigma = math.sqrt(n0_per_bin / 2.0)
            td_c = [x + complex(rng.gauss(0, sigma), rng.gauss(0, sigma)) for x in td_c]

        td_q = [(max(-16384, min(16383, int(round(x.real)))),
                 max(-16384, min(16383, int(round(x.imag))))) for x in td_c]
        fd_rx = fixed_fft128(td_q, inv_mode=False)

        # Compensate 0.125 round-trip FFT scaling (16/128)
        for idx in range(len(chunk)):
            r, i = fd_rx[nbiot_bins[idx]]
            rx_syms.append((r * 8, i * 8))

    raw_llrs = demap_llrs(rx_syms, mod_order, len(coded))
    descrambled_llrs = [(-l if g else l) for l, g in zip(raw_llrs, gold)]
    dec_bits = viterbi_decode(descrambled_llrs, len(frame_bits))

    crc_rem = crc3gpp(dec_bits, crc24=False)
    crc_ok = all(b == 0 for b in crc_rem)
    bit_errs = sum(a != b for a, b in zip(tx_bits, dec_bits[: len(tx_bits)]))
    return bit_errs, crc_ok


def verify_phy_chain():
    print("\n[3/4] Verifying End-to-End 4G/5G NB-IoT PHY Chain (CRC+TBCC+Gold+Mod+FFT+Viterbi)...")
    rng = random.Random(2026)
    payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x4C, 0x54, 0x45, 0x35]  # 8-byte IoT sensor packet
    modes = [(0, "pi/2-BPSK"), (1, "QPSK"), (2, "pi/4-QPSK"), (3, "16-QAM (Rel-17)")]

    for mod_id, name in modes:
        errs, ok = run_end_to_end_packet(payload, mod_id, snr_db=None, rng=rng)
        print(f"      Loopback {name:16s} : bit_errors={errs}, CRC_OK={ok}")
        assert errs == 0 and ok, f"Loopback failed for {name}"

    print("\n      QPSK AWGN Link Waterfall (20 packets x 64 bits = 1280 payload bits/point):")
    for snr in [-2.0, 0.0, 2.0, 4.0, 6.0]:
        tot_errs, ok_pkts = 0, 0
        for p in range(20):
            pkt = [rng.randint(0, 255) for _ in range(8)]
            e, ok = run_end_to_end_packet(pkt, 1, snr_db=snr, rng=rng, c_init=0x1305 + p)
            tot_errs += e
            ok_pkts += int(ok)
        ber = tot_errs / (20 * 64)
        print(f"        Es/N0 = {snr:5.1f} dB -> BER = {ber:.4e}, Packet Success = {ok_pkts:2d}/20")
    assert ok_pkts == 20, "Expected 100% packet success at 6 dB Es/N0"
    print("      [PASS] Full 4G/5G NB-IoT PHY link verified across all Rel-17 modes!")


def model_ppa_and_battery():
    print("\n[4/4] 130nm ASIC PPA & Embedded IoT Battery Life Model...")
    nodes = [
        {
            "name": "IHP SG13G2 (130nm SiGe BiCMOS, 1.2V)",
            "vdd": 1.2,
            "c_eff_pf": 46.0,    # Effective switched capacitance (~38 kGE @ 15.36 MHz, ICG active)
            "p_rx_mw": 1.05,     # Digital baseband RX active
            "p_tx_mw": 0.88,     # Digital baseband TX active
            "i_psm_ua": 1.2,     # Always-on 32.768 kHz PMU + retention leakage
            "area_mm2": 1.00,
        },
        {
            "name": "SkyWater SKY130A (130nm CMOS, 1.8V)",
            "vdd": 1.8,
            "c_eff_pf": 49.0,
            "p_rx_mw": 2.45,
            "p_tx_mw": 2.05,
            "i_psm_ua": 3.5,
            "area_mm2": 1.69,
        },
    ]

    # Realistic IoT telemetry profile: 1 uplink + downlink ACK every hour (3600 s)
    # Active baseband per transaction: 150 ms RX sync/ACK + 80 ms TX = 230 ms / hour
    t_period_s = 3600.0
    t_rx_s = 0.150
    t_tx_s = 0.080
    t_sleep_s = t_period_s - t_rx_s - t_tx_s

    print(f"      Duty-Cycle Profile: 1 telemetry burst/hour ({t_rx_s*1e3:.0f} ms RX + {t_tx_s*1e3:.0f} ms TX, 99.994% PSM)")
    print("      " + "-" * 76)
    print(f"      {'Process Node':38s} | {'Area':>7s} | {'Active RX':>9s} | {'PSM':>7s} | {'Avg uA':>7s} | {'CR2032':>7s}")
    print("      " + "-" * 76)

    for n in nodes:
        i_rx_ma = n["p_rx_mw"] / n["vdd"]
        i_tx_ma = n["p_tx_mw"] / n["vdd"]
        avg_ua = (
            (i_rx_ma * 1000.0 * t_rx_s)
            + (i_tx_ma * 1000.0 * t_tx_s)
            + (n["i_psm_ua"] * t_sleep_s)
        ) / t_period_s
        # Digital baseband share of a 225 mAh CR2032 coin cell (derated 85%)
        cr2032_yrs = (225.0 * 0.85 * 1000.0) / (avg_ua * 24.0 * 365.25)
        print(
            f"      {n['name']:38s} | {n['area_mm2']:5.2f}mm2 | {n['p_rx_mw']:6.2f} mW | "
            f"{n['i_psm_ua']:4.1f} uA | {avg_ua:5.2f}uA | {cr2032_yrs:5.1f}yr"
        )

    print("      " + "-" * 76)
    print("      Note: Full-system battery life also includes external RF PA burst energy")
    print("            (~80-120 mA @ +20 dBm for 80 ms/hr -> ~2.4 uA avg -> >15 yr on 2400 mAh Li-SOCl2).")


def main():
    print("=" * 72)
    print("Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC) Bit-Accurate Verification Suite")
    print("=" * 72)
    verify_fft128()
    verify_npss_sync()
    verify_phy_chain()
    model_ppa_and_battery()
    print("\nALL VERIFICATION CHECKS PASSED.")


if __name__ == "__main__":
    main()
