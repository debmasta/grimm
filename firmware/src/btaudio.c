/* SPDX-License-Identifier: GPL-3.0-only */
/* GR!MM BT: Bluetooth audio out (A2DP source, SBC) to headphones and speakers, on the FM-1's own radio. The stack is
 * Henri David's own Bluetooth stack from Optimist (bt/br: inquiry, page, Secure Simple Pairing, L2CAP, AVDTP and AOSP's
 * SBC encoder; bt/ble: the shared radio start-up and its stored-trim reader), as fm1-base carries it (GPL-3.0-only OR
 * MPL-2.0, taken here under GPL-3.0; the SBC encoder Apache-2.0, micro-ecc BSD-2-Clause: bt/NOTICE). The radio's
 * drivers are felucca-bsp's (hal/fm1_ble.h, fm1_ble_rf.h, fm1_bredr.h, fm1_rf_cal.h, fm1_rf_regs.h, ble_rf_tables.h).
 *
 * Included by platform.c (the FM-1 build only). What GR!MM calls:
 *   gb_attach()          at boot, interrupts off, before the RAM top is locked: the radio's two interrupts, held
 *   gb_feed(o, n)        the audio interrupt: the output block (24-bit words, Q15 << 7) -> 1: it streams (the FM-1's
 *                        own output is muted then, as in Optimist)
 *   gb_poll()            the main loop: the stack's receptions, the reconnect after a pairing, the keys kept
 *   gb_on(on), gb_scan(), gb_connect(i), gb_hangup(), gb_forget(i), gb_rows(), gb_row(i, name), gb_state()
 *                        the BLUETOOTH page (grimm.c, ui.c)
 * What is kept (flash_store.c's settings sector, its third record): our BR/EDR address and the remembered devices
 * with their link keys (bt_audio.h bta.own, bta.mem). */
#ifndef GRIMM_BT
#define GRIMM_BT 0
#endif
#if GRIMM_BT
#define GB_REV "BT11"                            /* this build (the crash screen and BLUETOOTH show it: which one runs) */
#define FELUCCA_BT_AUDIO 1
#define FELUCCA_FLASH 1
#define FELUCCA_BT_AFH 1                        /* the channels a headset fails on leave the hopping (bt_afh.c) */
#define FELUCCA_BLE 0                           /* no BLE MIDI: the radio is BR/EDR's alone */
#define FELUCCA_BT_DIAG 0
#define FELUCCA_DUAL 0
#define FM1B_BTA_MEM 0                          /* the stack's buffers its own (the pool: TAPE's line is shorter for them) */
#define IN_POOL __attribute__((section(".pool")))
#define BTI_RING 12u                            /* receptions waiting for the main loop (fm1-base's) */
#define BA_ATTR IN_POOL                         /* the link's state, the audio packets' queue: the pool (RAM is GR!MM's) */
#define BP_MQ_ATTR IN_POOL
#define SY_TPS_Q8 (24000000u * 256u / 44100u)   /* TIMER4 ticks a sample, Q8 (bt_acl.c's latency figure) */

/* no console: the stack's prints compile to nothing; its option parser's two helpers */
static void con_puts(const char *s) { (void)s; }
static void con_putc(char c) { (void)c; }
static void con_hex(uint32_t v, uint32_t n) { (void)v, (void)n; }
static void con_dec(uint32_t v) { (void)v; }
static uint32_t con_num(const char **p, int *ok)
{
    const char *s = *p;
    uint32_t v = 0, n = 0;
    while (*s == ' ')
        s++;
    for (; *s >= '0' && *s <= '9'; s++, n++)
        v = v * 10u + (uint32_t)(*s - '0');
    *ok = n > 0;
    *p = s;
    return v;
}
static int con_word(const char **p, const char *w)
{
    const char *s = *p;
    while (*s == ' ')
        s++;
    while (*w && *s == *w)
        s++, w++;
    if (*w || (*s && *s != ' '))
        return 0;
    *p = s;
    return 1;
}

#include "../bt/br/bt_audio.h"
#include "pk.h"                                 /* (the FX tricks' settings: kept in the record) */
struct ble_rf_trims;
static int gb_trims(struct ble_rf_trims *t);
#define BTI_RADIO_TRIMS gb_trims                /* (bt_inq.c bti_radio_up: the board's constants, 187 measured) */
#include "../bt/br/bt_inq.c"

/* the SDK board's values for the three constant records (fm1-base RF-CALIBRATION.md §3.1, §3.3, §3.4): crystal load,
 * PA bias, Wi-Fi per-rate gains (zero: the defaults kept); 187 measured at start-up (fm1_rf_cal_on), as fm1-base */
static const struct ble_rf_trims GB_TRIMS = {{0x0B, 0x0B}, {1, 7, 4, 7, 11, 1, 7}, {0}, {0}};
static int gb_trims(struct ble_rf_trims *t)
{
    *t = GB_TRIMS;
    fm1_rf_cal_on = 1;
    return 1;
}

/* ---- boot: the two interrupts' vectors (held until a run) */
static void gb_attach(void) { bti_attach(); }

/* ---- the audio, last. The audio interrupt only drops its block (16-bit) into a ring; the main loop encodes it
 * (SBC) and queues the packets (gb_pump, from gb_poll). The audio interrupt does no Bluetooth work at all: a busy
 * FM-1 gives the headphones a gap (the ring full: the newest blocks left out, then the stream goes on), never the
 * sound or the FM-1 itself. GB_RN frames: the longest the main loop may stand still (a screen, a save) */
#define GB_RN 3072u                             /* ~70 ms */
static int16_t gb_ring[2u * GB_RN] IN_POOL;
static volatile uint32_t gb_rw, gb_rr;          /* frames written (the audio interrupt), read (the main loop) */
static volatile uint32_t gb_drop;               /* blocks left out (the ring full) */
static volatile uint8_t gb_streaming;           /* the main loop's: the headphones play (the FM-1's speaker silent) */
static uint8_t gb_open;                         /* the audio interrupt fills the ring (AUDIO ON) */
static int gb_feed(const int32_t *o, uint32_t n)
{
    uint32_t w = gb_rw, k, i;
    int32_t q[64];
    if (!gb_open)
        return 0;
    if (w - gb_rr + n > GB_RN) {                /* (full: this block left out) */
        gb_drop++;
        return gb_streaming;
    }
    {
        uint32_t at = w % GB_RN;
        for (k = 0; k < n; k += 32u) {
            out_usb16(o + 2u * k, q, 64u);
            for (i = 0; i < 32u; i++) {
                gb_ring[2u * at] = (int16_t)q[2u * i];
                gb_ring[2u * at + 1u] = (int16_t)q[2u * i + 1u];
                if (++at == GB_RN) at = 0;
            }
        }
    }
    gb_rw = w + n;
    return gb_streaming;
}
/* Each stream begins with GB_HUSH of silence, then GB_RAMP of fade-in: the link's first packets carry nothing loud */
#define GB_HUSH 13230u                          /* 300 ms */
#define GB_RAMP 8820u                           /* 200 ms */
static uint32_t gb_hush = GB_HUSH, gb_ramp;     /* this stream's silence still to send; its fade-in so far */
static void gb_pump(void)                       /* the main loop: what the ring holds, encoded and queued */
{
    int32_t q[64];
    uint32_t i, r;
    gb_open = bta.mode != BTA_OFF;
    if (!gb_open) {
        gb_rr = gb_rw, gb_streaming = 0, gb_hush = GB_HUSH, gb_ramp = 0;
        return;
    }
    for (r = gb_rr; gb_rw - r >= 32u; r += 32u) {
        for (i = 0; i < 32u; i++) {
            uint32_t at = 2u * ((r + i) % GB_RN);
            q[2u * i] = gb_ring[at], q[2u * i + 1u] = gb_ring[at + 1u];
        }
        if (gb_hush) {
            for (i = 0; i < 64u; i++)
                q[i] = 0;
            gb_hush = gb_hush > 32u ? gb_hush - 32u : 0u;
        } else if (gb_ramp < GB_RAMP) {
            int32_t g = (int32_t)(gb_ramp * 256u / GB_RAMP);
            for (i = 0; i < 64u; i++)
                q[i] = q[i] * g >> 8;
            gb_ramp += 32u;
        }
        if (!bt_audio_feed(q, 32u)) {           /* (not streaming: what is waiting dropped; the next stream starts quiet) */
            r = gb_rw;
            gb_streaming = 0, gb_hush = GB_HUSH, gb_ramp = 0;
            break;
        }
        gb_streaming = 1;
    }
    gb_rr = r;
}

/* ---- what is kept: a third record in the settings' sector (flash_store.c gb_put / gb_load) */
#define GB_MAGIC 0x31544247u                    /* "GBT1" */
struct gb_rec {
    uint8_t own[6], own_set, nmem;
    struct bta_mem mem[BTA_MEMS];
    int8_t pk[12];                              /* (the FX tricks' settings: perform.c pk; a record without them: the defaults) */
};
#define GB_REC_V1 (sizeof(struct gb_rec) - 12u)  /* (the record before the tricks' settings) */
_Static_assert(NPK == 12, "the record holds the 12 tricks' settings");
static struct gb_rec gb_rec IN_POOL;            /* as the flash holds it (or will) */
static uint8_t gb_dirty;
static void gb_from_rec(void)
{
    ble_cpy(bta.own, gb_rec.own, sizeof bta.own);
    bta.own_set = gb_rec.own_set;
    ble_cpy((uint8_t *)bta.mem, (const uint8_t *)gb_rec.mem, sizeof bta.mem);
    bta.nmem = gb_rec.nmem <= BTA_MEMS ? gb_rec.nmem : 0u;
}
static void gb_pk_in(void)                      /* the tricks' settings from the record (each kept in its range) */
{
    uint32_t i;
    for (i = 0; i < 12u; i++)
        pk[i] = gb_rec.pk[i] < PK_MIN[i] ? PK_MIN[i] : gb_rec.pk[i] > PK_MAX[i] ? PK_MAX[i] : gb_rec.pk[i];
}
static void gb_to_rec(void)
{
    ble_cpy(gb_rec.own, bta.own, sizeof bta.own);
    gb_rec.own_set = bta.own_set;
    ble_cpy((uint8_t *)gb_rec.mem, (const uint8_t *)bta.mem, sizeof gb_rec.mem);
    gb_rec.nmem = bta.nmem;
    {
        uint32_t i;
        for (i = 0; i < 12u; i++)
            gb_rec.pk[i] = pk[i];
    }
}
#define GB_AT (SETTINGS_AT + 512u)
static int gb_put(void)                         /* the record into the erased sector (none while nothing is kept) */
{
    uint8_t b[12 + sizeof gb_rec];
    uint32_t h[3] = {GB_MAGIC, (uint32_t)sizeof gb_rec, crc32((const uint8_t *)&gb_rec, sizeof gb_rec)};
    memcpy(b, h, sizeof h);
    memcpy(b + 12, &gb_rec, sizeof gb_rec);
    return fs_write(GB_AT, b, sizeof b);
}
static void gb_load(void)                       /* at power-on (a bad or no record: nothing kept) */
{
    static uint8_t b[12 + sizeof gb_rec] IN_POOL;
    uint32_t h[3];
    memset(&gb_rec, 0, sizeof gb_rec);
    {
        uint32_t i;
        for (i = 0; i < 12u; i++) gb_rec.pk[i] = PK_DEF[i];
    }
    if (!flash_ok || st_read(GB_AT, b, sizeof b))
        return;
    memcpy(h, b, sizeof h);
    if (h[0] != GB_MAGIC || (h[1] != sizeof gb_rec && h[1] != GB_REC_V1) || crc32(b + 12, h[1]) != h[2])
        return;
    memcpy(&gb_rec, b + 12, h[1]);              /* (a record before the tricks' settings: theirs stay the defaults) */
    gb_from_rec();
    gb_pk_in();
}
static int gb_save(void)                        /* the sector erased, the settings and the generative slots as the flash had them, this record */
{
    uint32_t took;
    int rc;
    if (!flash_ok)
        return -1;
    if ((rc = fl_erase4k(SETTINGS_AT, &took)) != 0)
        return rc;
    if (set_img_n && (rc = settings_put(set_img, set_img_n)) != 0)
        return rc;
    if ((rc = gsl_put()) != 0)
        return rc;
    return gb_put();
}
static int gb_settled(void)                     /* nothing half-way on the radio: a save's flash window is safe now */
{
    uint32_t st = bta_state();
    return bta.mode == BTA_OFF || !(st == BTA_S_SCANNING || st == BTA_S_PAGING || st == BTA_S_LINKED || st == BTA_S_SETUP);
}

/* ---- the main loop: the receptions; after a fresh pairing the link is let go and the device paged again with the
 * new key (bt_acl.c ba.rejoin), up to GB_TRIES pages GB_GAP_MS apart (a device that just let go may not answer at
 * once: fm1-base bt_own_audio.c) */
#define GB_TRIES 5u
#define GB_GAP_MS 4000u
static uint8_t gb_tries;
static uint32_t gb_t;
static const char *gb_msg;                      /* a line for the header (the page shows it), once */
/* the screen's drawing calls this between its pieces (lcd.c): the ring emptied there too, so a page change or a
 * turned knob no longer leaves the headphones without sound. Only once the main loop runs, never twice at once,
 * never on the crash screen */
static uint8_t gb_loop_ok, gb_pumping;
static void gb_idle(void)
{
    if (!gb_loop_ok || gb_pumping)
        return;
    gb_pumping = 1;
    gb_pump();
    gb_pumping = 0;
}
static void gb_poll(void)
{
    gb_loop_ok = 1;
    bti_poll();
    gb_pumping = 1;
    gb_pump();
    gb_pumping = 0;
    if (bta.key_new) {                          /* (our address made, a device bonded or forgotten: kept when quiet) */
        bta.key_new = 0;
        gb_to_rec();
        gb_dirty = 1;
    }
    if (bta.mode == BTA_OFF)
        return;
    if (bta_rejoin()) {
        gb_tries = 1;
        gb_t = fm1_ms;
        gb_msg = "PAIRED: CONNECTING";
        return;
    }
    {
        const char *w = bta_lost();
        if (w)
            gb_msg = w;
    }
    if (gb_tries && bta_state() == BTA_S_STREAMING)
        gb_tries = 0;
    else if (gb_tries && bta_state() == BTA_S_FAILED && fm1_ms - gb_t >= GB_GAP_MS) {
        if (gb_tries >= GB_TRIES || !bta.nmem) {
            gb_tries = 0;
            gb_msg = "NO ANSWER";
        } else {
            gb_tries++;
            gb_t = fm1_ms;
            (void)bta_page(bta.mem[0].addr);
        }
    }
}

/* ---- the radio's start-up, once, before anything starts the stack: some of its steps leave the flash (XIP) unusable
 * for a moment (hal/fm1_ble_rf.h, group 5's ramp), and GR!MM's audio interrupt reads its tables from the flash: one
 * read there faulted (DBG 0x10, a bus-invalid read in app_audio, with the radio starting). So: the output faded to
 * zeros (fg_begin, as a save's), the audio's and the keys' interrupts masked, the start-up, then both back */
static void fg_begin(void);
static void fg_end(void);
static void gb_radio_up(void)
{
    if (bti_st.rf_up)
        return;
    fg_begin();
    fm1_irq_mask(FM1_IRQ_ALNK0);
    fm1_irq_mask(FM1_IRQ_TIMER5);
    (void)bti_radio_up();
    fm1_irq_unmask(FM1_IRQ_TIMER5);
    fm1_irq_unmask(FM1_IRQ_ALNK0);
    fg_end();
}

/* ---- the page's calls */
static void gb_on(int on)
{
    if (on) {
        gb_radio_up();
        if (bta.mode == BTA_OFF) {
            bta_start(BTA_MAN);
            if (bta.nmem && bta_page(bta.mem[0].addr))   /* (the last device used: connected again, a few tries) */
                gb_tries = 1, gb_t = fm1_ms;
        }
    } else if (bta.mode != BTA_OFF) {
        bta_stop();
        gb_tries = 0;
    }
}
static int gb_is_on(void) { return bta.mode != BTA_OFF; }
static void gb_scan(void)
{
    gb_radio_up();
    if (bta.mode == BTA_OFF)
        bta_start(BTA_MAN);
    bta_scan(1);
}
/* the device list: the remembered ones first (0 the last one used), then what the scan found and is not remembered */
static uint32_t gb_rows(void)
{
    uint32_t n = bta.nmem, i;
    for (i = 0; i < bta.n; i++)
        if (!bta_mem_of(bta.d[i].addr))
            n++;
    return n;
}
static int gb_found_of_row(uint32_t r)          /* -> the found device's index, -1: a remembered one or none */
{
    uint32_t i, k = bta.nmem;
    if (r < bta.nmem)
        return -1;
    for (i = 0; i < bta.n; i++)
        if (!bta_mem_of(bta.d[i].addr) && k++ == r)
            return (int)i;
    return -1;
}
static int gb_row(uint32_t r, char *name)       /* row r's name (17 bytes) -> 1 remembered, 2 found, 0 none */
{
    int f;
    if (r < bta.nmem) {
        str_cpy(name, bta.mem[r].name, 17u);
        return 1;
    }
    if ((f = gb_found_of_row(r)) >= 0) {
        str_cpy(name, bta_dev_name((uint32_t)f), 17u);
        return 2;
    }
    name[0] = 0;
    return 0;
}
static int gb_connect(uint32_t r)               /* -> 0 paging, -1 nothing there */
{
    int f;
    gb_radio_up();
    if (bta.mode == BTA_OFF)
        bta_start(BTA_MAN);
    gb_tries = 0;
    if (r < bta.nmem) {
        uint32_t st = bta_state();
        if ((st == BTA_S_LINKED || st == BTA_S_SETUP || st == BTA_S_STREAMING || st == BTA_S_PAGING) &&
            ble_eq(bp.remote, bta.mem[r].addr, 6))
            return 0;                           /* (that device already: paging it again would end its link) */
        if (r)
            bta_front(r);                       /* (it becomes the last one) */
        if (!bta_page(bta.mem[0].addr))
            return -1;
        gb_tries = 1, gb_t = fm1_ms;
        return 0;
    }
    if ((f = gb_found_of_row(r)) < 0)
        return -1;
    bta_pick((uint32_t)f);
    return 0;
}
static void gb_hangup(void) { bta_hangup(); gb_tries = 0; }
static int gb_forget(uint32_t r)
{
    if (r >= bta.nmem)
        return -1;
    bta_forget(r);
    bta.key_new = 1;
    return 0;
}
static uint32_t gb_state(void) { return bta_state(); }
#endif
