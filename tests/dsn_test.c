#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#include "../main/dsn/dsn_rs.h"
#include "../main/dsn/dsn_phy.h"

static dsn_ws_t g_ws;
static int16_t g_iq[2U * 40000U];

static uint32_t t_rng(uint32_t *st) {
    uint32_t x = *st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *st = x;
    return x;
}

static float t_randn(uint32_t *st) {
    float u1 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    float u2 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.283185307f * u2);
}

static void test_rs_and_dual_basis(void) {
    /* 1. Verify exact CCSDS 131.0-B-4 Annex F golden dual-basis prefix & bijection */
    const uint8_t golden[12] = { 0x00,0x7b,0xaf,0xd4,0x99,0xe2,0x36,0x4d,0xfa,0x81,0x55,0x2e };
    assert(memcmp(DSN_TO_DUAL_BASIS, golden, 12U) == 0);
    for (int i = 0; i < 256; i++) {
        assert(DSN_TO_DUAL_BASIS[DSN_FROM_DUAL_BASIS[i]] == (uint8_t)i);
        assert(DSN_FROM_DUAL_BASIS[DSN_TO_DUAL_BASIS[i]] == (uint8_t)i);
    }

    /* 2. Test RS(255,223) conventional & dual-basis: 0, 1, 8, 16 errors corrected; 17 rejected */
    uint8_t ref[DSN_RS_N];
    uint8_t cw[DSN_RS_N];
    for (int i = 0; i < (int)DSN_RS_K; i++) ref[i] = (uint8_t)(i * 37 + 0x13);
    dsn_rs255_223_encode(ref, true);

    const int err_counts[] = { 0, 1, 8, 16 };
    for (size_t c = 0U; c < 4U; c++) {
        memcpy(cw, ref, DSN_RS_N);
        for (int e = 0; e < err_counts[c]; e++) {
            cw[(e * 13 + 7) % 255] ^= (uint8_t)(0xA5U ^ (uint8_t)e);
        }
        int fixed = dsn_rs255_223_decode(cw, true);
        assert(fixed == err_counts[c]);
        assert(memcmp(cw, ref, DSN_RS_N) == 0);
    }
    /* 17 errors must fail closed (-1) */
    memcpy(cw, ref, DSN_RS_N);
    for (int e = 0; e < 17; e++) cw[(e * 13 + 7) % 255] ^= (uint8_t)(0x55U + e);
    assert(dsn_rs255_223_decode(cw, true) == -1);

    /* 3. Depth I=5 byte-interleaved: 80 consecutive byte burst error corrected verbatim! */
    static uint8_t blk_ref[5U * DSN_RS_N];
    static uint8_t blk[5U * DSN_RS_N];
    for (int d = 0; d < 5; d++) {
        uint8_t tmp[DSN_RS_N];
        for (int i = 0; i < (int)DSN_RS_K; i++) tmp[i] = (uint8_t)(d * 41 + i * 19);
        dsn_rs255_223_encode(tmp, true);
        for (int i = 0; i < (int)DSN_RS_N; i++) blk_ref[i * 5 + d] = tmp[i];
    }
    memcpy(blk, blk_ref, sizeof(blk));
    for (int i = 100; i < 180; i++) blk[i] ^= 0xFFU; /* 80-byte contiguous burst! */
    int burst_fixed = dsn_rs255_223_decode_interleaved(blk, 5U, true);
    assert(burst_fixed == 80);
    assert(memcmp(blk, blk_ref, sizeof(blk)) == 0);

    printf("[PASS] CCSDS Annex F dual-basis + RS(255,223) (16/16 fixed, 17 rejected, I=5 80B burst fixed)\n");
}

static void test_carrier_and_pm(void) {
    /* 1. Faint deep-space residual CW carrier at -12 dB baseband SNR */
    dsn_carrier_hit_t hit;
    dsn_synth_cw_16m(123456.0f, 35.0f, 100.0f, 0x77U, g_iq, 16384U);
    bool det = dsn_carrier_scan_16m(g_iq, 16384U, 10.0f, &g_ws, &hit);
    printf("  CW residual carrier (-12dB BB): det=%d off=%.0fHz (exp 123456) snr=%.1fdB\n",
           det, hit.offset_hz, hit.snr_db);
    assert(det && fabsf(hit.offset_hz - 123456.0f) < 16000.0f);

    /* 2. Full concatenated DSN PCM/PSK/PM + square subcarrier + Viterbi + Dual-Basis RS(255,223) */
    uint8_t msg[DSN_RS_K];
    memset(msg, 0, sizeof(msg));
    /* TM header: ver=0, SCID=0x155, VCID=1, MCFC=99 */
    msg[0] = (uint8_t)(0x155U >> 4);
    msg[1] = (uint8_t)(((0x155U & 0x0FU) << 4) | (1U << 1));
    msg[2] = 99U;
    msg[3] = 100U;
    memcpy(msg + 6U, "VOYAGER-DSN-TEST-OK", 19U);

    /* Inject 12 contiguous byte errors (96 bits!) AFTER encoding to prove RS(255,223) rescues! */
    size_t n = dsn_synth_pm_16m(msg, true, 4000000U, 2000000U, 1.1f,
                                200U, 0.0f, 15000.0f, 0.4f, 220.0f, 50.0f, 0x99U,
                                40, 12, g_iq, 40000U);
    dsn_pm_result_t res;
    bool ok = dsn_rx_pm_16m(g_iq, n, 0.0f, 4000000U, 2000000U, true, &g_ws, &res);
    printf("  DSN PCM/PSK/PM (+15kHz, 12B burst): ok=%d rs_err=%d scid=0x%03x mcfc=%u cfo=%.0fHz snr=%.1fdB asm_err=%d\n",
           ok, res.rs_errors, res.scid, res.mcfc, res.cfo_hz, res.snr_db, res.asm_errs);
    assert(ok && res.rs_ok && res.rs_errors >= 12 && res.scid == 0x155U && res.mcfc == 99U);
    assert(memcmp(res.frame + 6U, "VOYAGER-DSN-TEST-OK", 19U) == 0);
    printf("[PASS] DSN CW residual-carrier + PCM/PSK/PM concatenated Viterbi+RS E2E tests\n");
}

static void test_fault_injections(void) {
    dsn_carrier_hit_t hit;
    dsn_pm_result_t pm;
    /* 1. NULL / short */
    assert(!dsn_carrier_scan_16m(NULL, 16384U, 10.0f, &g_ws, &hit));
    assert(!dsn_rx_pm_16m(g_iq, 100U, 0.0f, 4000000U, 2000000U, true, &g_ws, &pm));
    /* 2. All zeros */
    memset(g_iq, 0, sizeof(g_iq));
    assert(!dsn_carrier_scan_16m(g_iq, 16384U, 10.0f, &g_ws, &hit));
    assert(!dsn_rx_pm_16m(g_iq, 35000U, 0.0f, 4000000U, 2000000U, true, &g_ws, &pm));
    /* 3. Pure Gaussian noise (zero false positives) */
    uint32_t rng = 0xDEADBEEFU;
    for (size_t k = 0U; k < 2U * 35000U; k++) g_iq[k] = (int16_t)(160.0f * t_randn(&rng));
    assert(!dsn_carrier_scan_16m(g_iq, 16384U, 12.0f, &g_ws, &hit));
    assert(!dsn_rx_pm_16m(g_iq, 35000U, 0.0f, 4000000U, 2000000U, true, &g_ws, &pm));
    /* 4. Invalid RS interleave depth */
    assert(dsn_rs255_223_decode_interleaved(NULL, 0U, true) == -1);
    /* 5. Null RS codeword */
    assert(dsn_rs255_223_decode(NULL, true) == -1);
    /* 6. Pure zero-IF DC bias + Gaussian noise (zero RF tone) must not trigger false carrier */
    rng = 0xCAFEBABEU;
    for (size_t k = 0U; k < 16384U; k++) {
        g_iq[2U * k]      = (int16_t)(150.0f + 40.0f * t_randn(&rng));
        g_iq[2U * k + 1U] = (int16_t)(-120.0f + 40.0f * t_randn(&rng));
    }
    assert(!dsn_carrier_scan_16m(g_iq, 16384U, 12.0f, &g_ws, &hit));
    assert(hit.snr_db < 12.0f);
    printf("[PASS] 6/6 Delta #27 fault injections\n");
}

int main(void) {
    printf("=== NoDSN (S-Band Residual-Carrier + Dual-Basis RS(255,223)) Host Suite ===\n");
    test_rs_and_dual_basis();
    test_carrier_and_pm();
    test_fault_injections();
    printf("ALL DSN TESTS PASSED\n");
    return 0;
}
