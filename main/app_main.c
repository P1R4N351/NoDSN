/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoDSN: standalone ESP-IDF receive-only Deep Space Network S-Band (2200-2300 MHz)
 * residual-carrier + PCM/PSK/PM + Viterbi + CCSDS dual-basis RS(255,223) receiver. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dsn_phy.h"
#include "dsn_rs.h"

#define NDSN_CMD_MAX   96U
#define NDSN_CW_SAMPS  16380U

static dsn_ws_t *g_ws;
static int16_t *g_iq;
static uint32_t g_captures;

static bool alloc_buffers(void)
{
    g_ws = (dsn_ws_t *)heap_caps_malloc(sizeof(*g_ws), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_ws) {
        g_ws = (dsn_ws_t *)heap_caps_malloc(sizeof(*g_ws), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    g_iq = (int16_t *)heap_caps_malloc((size_t)ESP_SDR_RX_SPAN_MAX * 2U * sizeof(int16_t),
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g_iq) {
        g_iq = (int16_t *)heap_caps_malloc((size_t)NDSN_CW_SAMPS * 2U * sizeof(int16_t),
                                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    return (g_ws != NULL && g_iq != NULL);
}

static size_t capture_1bank(void)
{
    struct esp_sdr_rx_burst burst = {0};
    if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, NDSN_CW_SAMPS, &burst, 0U, 0U, NULL) != 0 ||
        !burst.words || burst.count < DSN_FFT_N) {
        return 0U;
    }
    g_captures++;
    size_t n = (burst.count < NDSN_CW_SAMPS) ? burst.count : NDSN_CW_SAMPS;
    for (size_t i = 0U; i < n; i++) {
        uint32_t w = burst.words[i];
        g_iq[2U * i]      = esp_sdr_rx_i(w);
        g_iq[2U * i + 1U] = esp_sdr_rx_q(w);
    }
    return n;
}

static size_t capture_3bank(void)
{
    struct esp_sdr_rx_span span = {0};
    if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX,
                                   0U, 0U, NULL, NULL, &span) != 0) {
        return capture_1bank();
    }
    g_captures++;
    size_t wpos = 0U;
    for (unsigned int s = 0U; s < span.segs; s++) {
        for (uint32_t i = 0U; i < span.seg[s].count && wpos < 40000U; i++) {
            uint32_t w = span.seg[s].words[i];
            g_iq[2U * wpos]      = esp_sdr_rx_i(w);
            g_iq[2U * wpos + 1U] = esp_sdr_rx_q(w);
            wpos++;
        }
    }
    return wpos;
}

static void cmd_list(void)
{
    printf("[DSN] S-Band Spacecraft Catalog (%u targets):\n", (unsigned)DSN_CRAFT_COUNT);
    for (size_t i = 0U; i < DSN_CRAFT_COUNT; i++) {
        printf("  %-14s %4" PRIu32 ".%03d MHz  (%s)\n",
               DSN_CRAFT_CATALOG[i].name,
               DSN_CRAFT_CATALOG[i].freq_mhz,
               (int)(DSN_CRAFT_CATALOG[i].freq_offset_khz >= 0.0f ? DSN_CRAFT_CATALOG[i].freq_offset_khz : 0.0f),
               DSN_CRAFT_CATALOG[i].band);
    }
}

static void probe_carrier(uint32_t mhz, const char *label)
{
    if (esp_sdr_set_freq(mhz) != 0) {
        printf("[DSN] tune %" PRIu32 " MHz failed\n", mhz);
        return;
    }
    size_t n = capture_1bank();
    if (n < DSN_FFT_N) {
        printf("[DSN] capture %" PRIu32 " MHz failed\n", mhz);
        return;
    }
    dsn_carrier_hit_t hit;
    bool det = dsn_carrier_scan_16m(g_iq, n, 12.0f, g_ws, &hit);
    printf("{\"type\":\"dsn_carrier\",\"label\":\"%s\",\"freq_mhz\":%" PRIu32
           ",\"detected\":%s,\"offset_hz\":%.0f,\"snr_db\":%.1f,\"peak_db\":%.1f,\"noise_db\":%.1f}\n",
           label, mhz, det ? "true" : "false", (double)hit.offset_hz,
           (double)hit.snr_db, (double)hit.peak_db, (double)hit.noise_db);
}

static void cmd_sweep_dsn(void)
{
    int64_t t0 = esp_timer_get_time();
    for (uint32_t mhz = 2290U; mhz <= 2300U; mhz += 2U) {
        probe_carrier(mhz, "dsn_sband");
        vTaskDelay(1);
    }
    printf("[DSN] Sweep done in %" PRId64 " ms\n", (esp_timer_get_time() - t0) / 1000LL);
}

static void cmd_pm(uint32_t mhz, uint32_t sc_hz, uint32_t sym_hz)
{
    if (esp_sdr_set_freq(mhz) != 0) {
        printf("[DSN] tune %" PRIu32 " MHz failed\n", mhz);
        return;
    }
    size_t n = capture_3bank();
    if (n < 16380U) {
        printf("[DSN] 3-bank capture too short: %zu\n", n);
        return;
    }
    dsn_pm_result_t res;
    if (dsn_rx_pm_16m(g_iq, n, 0.0f, sc_hz, sym_hz, true, g_ws, &res)) {
        printf("{\"type\":\"dsn_tm\",\"freq_mhz\":%" PRIu32 ",\"scid\":%u,\"vcid\":%u"
               ",\"mcfc\":%u,\"rs_errors\":%d,\"asm_errs\":%ld,\"cfo_hz\":%.0f,\"snr_db\":%.1f}\n",
               mhz, (unsigned)res.scid, (unsigned)res.vcid, (unsigned)res.mcfc,
               res.rs_errors, (long)res.asm_errs, (double)res.cfo_hz, (double)res.snr_db);
    } else {
        printf("[DSN] No valid PCM/PSK/PM+RS frame at %" PRIu32 " MHz (samps=%zu)\n", mhz, n);
    }
}

static void dispatch_cmd(char *line)
{
    while (*line == ' ') line++;
    if (*line == '\0' || strcmp(line, "help") == 0) {
        printf("commands: list | craft <name> | carrier <MHz> | sweep_dsn | pm <MHz> <sc_hz> <sym_hz> | status | help\n");
    } else if (strcmp(line, "list") == 0) {
        cmd_list();
    } else if (strcmp(line, "sweep_dsn") == 0) {
        cmd_sweep_dsn();
    } else if (strncmp(line, "carrier ", 8U) == 0) {
        uint32_t mhz = 0U;
        if (sscanf(line + 8, "%" PRIu32, &mhz) == 1 && mhz >= 1842U && mhz <= 2651U) {
            probe_carrier(mhz, "manual");
        } else {
            printf("usage: carrier <1842..2651>\n");
        }
    } else if (strncmp(line, "craft ", 6U) == 0) {
        const char *name = line + 6;
        bool found = false;
        for (size_t i = 0U; i < DSN_CRAFT_COUNT; i++) {
            if (strcasecmp(DSN_CRAFT_CATALOG[i].name, name) == 0) {
                probe_carrier(DSN_CRAFT_CATALOG[i].freq_mhz, DSN_CRAFT_CATALOG[i].name);
                found = true;
                break;
            }
        }
        if (!found) printf("[DSN] unknown craft: %s (try 'list')\n", name);
    } else if (strncmp(line, "pm ", 3U) == 0) {
        uint32_t mhz = 2295U, sc = 4000000U, sym = 2000000U;
        if (sscanf(line + 3, "%" PRIu32 " %" PRIu32 " %" PRIu32, &mhz, &sc, &sym) >= 1 &&
            mhz >= 1842U && mhz <= 2651U && sc > 0U && sym > 0U) {
            cmd_pm(mhz, sc, sym);
        } else {
            printf("usage: pm <1842..2651> <sc_hz> <sym_hz>\n");
        }
    } else if (strcmp(line, "status") == 0) {
        printf("[STATUS] ready=%d freq=%" PRIu32 " MHz ws=%u B caps=%" PRIu32 "\n",
               esp_sdr_ready ? 1 : 0, esp_sdr_get_freq(),
               (unsigned)sizeof(*g_ws), g_captures);
    } else {
        printf("unknown command: %s\n", line);
    }
}

void app_main(void)
{
    printf("\n=== NoDSN (RX-Only S-Band Residual-Carrier + Viterbi + Dual-Basis RS(255,223)) ===\n");
    if (!alloc_buffers()) {
        printf("[ERR] buffer allocation failed\n");
        return;
    }
    int rc = esp_sdr_init();
    if (rc != 0) {
        printf("[ERR] esp_sdr_init failed: %d\n", rc);
        return;
    }
    esp_sdr_rx_set_gain(ESP_SDR_RX_GAIN_AUTO);
    esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_AUTO);
    cmd_list();
    printf("commands: list | craft <name> | carrier <MHz> | sweep_dsn | pm <MHz> <sc_hz> <sym_hz> | status | help\n> ");
    fflush(stdout);

    char cmd[NDSN_CMD_MAX];
    size_t pos = 0U;
    for (;;) {
        int ch = getchar();
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (pos > 0U) {
                cmd[pos] = '\0';
                putchar('\n');
                dispatch_cmd(cmd);
                pos = 0U;
            }
            printf("> ");
            fflush(stdout);
        } else if (pos + 1U < NDSN_CMD_MAX) {
            cmd[pos++] = (char)ch;
        }
    }
}
