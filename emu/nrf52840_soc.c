/*
 * Pure C11 Nordic nRF52840 SoC & SP-1 Peripheral Models
 * Zero libc/OS dependencies (-nostdlib & wasm32 safe).
 *
 * SPDX-License-Identifier: MIT
 */

#include "nrf52840_soc.h"

/* IRQ numbers (Nordic nRF52840 PS) */
enum {
    IRQ_POWER_CLOCK = 0,
    IRQ_UARTE0      = 2,
    IRQ_TWIM0       = 3,
    IRQ_TWIM1       = 4,
    IRQ_GPIOTE      = 6,
    IRQ_SAADC       = 7,
    IRQ_TIMER0      = 8,
    IRQ_TIMER1      = 9,
    IRQ_TIMER2      = 10,
    IRQ_RTC0        = 11,
    IRQ_RNG         = 13,
    IRQ_RTC1        = 17,
    IRQ_TIMER3      = 26,
    IRQ_TIMER4      = 27,
    IRQ_PWM0        = 28,
    IRQ_PWM1        = 33,
    IRQ_PWM2        = 34,
    IRQ_RTC2        = 36,
    IRQ_I2S         = 37,
    IRQ_USBD        = 39,
    IRQ_UARTE1      = 40,
    IRQ_PWM3        = 45,
    IRQ_SPIM3       = 47
};

static void nrf_zero(void *p, size_t n) {
    uint8_t *b = (uint8_t *)p;
    for (size_t i = 0; i < n; i++) b[i] = 0U;
}

static inline uint32_t sram_rd32(const nrf52840_t *s, uint32_t addr) {
    if (addr >= NRF_SRAM_BASE && (addr - NRF_SRAM_BASE) + 3U < NRF_SRAM_SIZE) {
        uint32_t o = addr - NRF_SRAM_BASE;
        return (uint32_t)s->sram[o] |
               ((uint32_t)s->sram[o + 1U] << 8) |
               ((uint32_t)s->sram[o + 2U] << 16) |
               ((uint32_t)s->sram[o + 3U] << 24);
    }
    if (addr + 3U < NRF_FLASH_SIZE) {
        return (uint32_t)s->flash[addr] |
               ((uint32_t)s->flash[addr + 1U] << 8) |
               ((uint32_t)s->flash[addr + 2U] << 16) |
               ((uint32_t)s->flash[addr + 3U] << 24);
    }
    return 0U;
}

static inline uint8_t dma_rd8(const nrf52840_t *s, uint32_t addr) {
    if (addr >= NRF_SRAM_BASE && (addr - NRF_SRAM_BASE) < NRF_SRAM_SIZE) {
        return s->sram[addr - NRF_SRAM_BASE];
    }
    if (addr < NRF_FLASH_SIZE) {
        return s->flash[addr];
    }
    return 0U;
}

static inline void dma_wr8(nrf52840_t *s, uint32_t addr, uint8_t v) {
    if (addr >= NRF_SRAM_BASE && (addr - NRF_SRAM_BASE) < NRF_SRAM_SIZE) {
        uint32_t o = addr - NRF_SRAM_BASE;
        s->sram[o] = v;
        cm4_mark_sram_page(&s->cpu, o);
    }
}

static inline void dma_wr16(nrf52840_t *s, uint32_t addr, uint16_t v) {
    dma_wr8(s, addr, (uint8_t)(v & 0xFFU));
    dma_wr8(s, addr + 1U, (uint8_t)((v >> 8) & 0xFFU));
}

static inline uint16_t dma_rd16(const nrf52840_t *s, uint32_t addr) {
    return (uint16_t)((uint32_t)dma_rd8(s, addr) | ((uint32_t)dma_rd8(s, addr + 1U) << 8));
}

static void midi_push(nrf52840_t *s, uint8_t b) {
    uint32_t next = (s->midi_head + 1U) % SP1_EMU_MIDI_RING;
    if (next != s->midi_tail) {
        s->midi_ring[s->midi_head] = b;
        s->midi_head = next;
    }
    s->midi_tx_total++;
}

int nrf_pop_midi_byte(nrf52840_t *s) {
    if (s->midi_tail == s->midi_head) return -1;
    uint8_t b = s->midi_ring[s->midi_tail];
    s->midi_tail = (s->midi_tail + 1U) % SP1_EMU_MIDI_RING;
    return (int)b;
}

static void usbd_midi_push(nrf52840_t *s, uint8_t b) {
    uint32_t next = (s->usbd_midi_head + 1U) % SP1_EMU_MIDI_RING;
    if (next != s->usbd_midi_tail) {
        s->usbd_midi_ring[s->usbd_midi_head] = b;
        s->usbd_midi_head = next;
    }
    s->usbd_midi_tx_total++;
}

int nrf_pop_usbd_midi_byte(nrf52840_t *s) {
    if (s->usbd_midi_tail == s->usbd_midi_head) return -1;
    uint8_t b = s->usbd_midi_ring[s->usbd_midi_tail];
    s->usbd_midi_tail = (s->usbd_midi_tail + 1U) % SP1_EMU_MIDI_RING;
    return (int)b;
}

static void usbd_cdc_tx_push(nrf52840_t *s, uint8_t b) {
    uint32_t mask = SP1_EMU_CDC_RING - 1U;
    uint32_t next = (s->usbd_cdc_tx_head + 1U) & mask;
    if (next != s->usbd_cdc_tx_tail) {
        s->usbd_cdc_tx_ring[s->usbd_cdc_tx_head] = b;
        s->usbd_cdc_tx_head = next;
    }
    s->usbd_cdc_tx_total++;
}

int nrf_pop_usbd_cdc_byte(nrf52840_t *s) {
    if (s->usbd_cdc_tx_tail == s->usbd_cdc_tx_head) return -1;
    uint32_t mask = SP1_EMU_CDC_RING - 1U;
    uint8_t b = s->usbd_cdc_tx_ring[s->usbd_cdc_tx_tail];
    s->usbd_cdc_tx_tail = (s->usbd_cdc_tx_tail + 1U) & mask;
    return (int)b;
}

uint32_t nrf_push_usbd_cdc_rx(nrf52840_t *s, const uint8_t *data, uint32_t len) {
    if (!data || len == 0U) return 0U;
    uint32_t mask = SP1_EMU_CDC_RING - 1U;
    uint32_t wr = s->usbd_cdc_rx_head;
    uint32_t rd = s->usbd_cdc_rx_tail;
    uint32_t pushed = 0U;
    for (uint32_t i = 0; i < len; i++) {
        uint32_t next = (wr + 1U) & mask;
        if (next == rd) break;
        s->usbd_cdc_rx_ring[wr] = data[i];
        wr = next;
        pushed++;
    }
    s->usbd_cdc_rx_head = wr;
    return pushed;
}

uint32_t nrf_push_usb_audio_i16(nrf52840_t *s, const int16_t *interleaved_lr, uint32_t frames) {
    if (!interleaved_lr || frames == 0U) return 0U;
    uint32_t mask = SP1_EMU_USB_AUDIO_RING - 1U;
    uint32_t wr = s->usbd_audio_wr;
    uint32_t rd = s->usbd_audio_rd;
    uint32_t pushed = 0U;
    for (uint32_t i = 0; i < frames; i++) {
        uint32_t next = (wr + 1U) & mask;
        if (next == rd) break;
        s->usbd_audio_l[wr] = interleaved_lr[i * 2U + 0U];
        s->usbd_audio_r[wr] = interleaved_lr[i * 2U + 1U];
        wr = next;
        pushed++;
    }
    s->usbd_audio_wr = wr;
    return pushed;
}

static inline uint32_t popcount32(uint32_t x) {
    x -= (x >> 1) & 0x55555555U;
    x = (x & 0x33333333U) + ((x >> 2) & 0x33333333U);
    x = (x + (x >> 4)) & 0x0F0F0F0FU;
    return (x * 0x01010101U) >> 24;
}

uint32_t nrf_get_sram_touched_bytes(const nrf52840_t *s) {
    uint32_t pages = 0U;
    for (uint32_t i = 0U; i < 32U; i++) {
        pages += popcount32(s->cpu.sram_touched_words[i]);
    }
    return pages * 256U;
}

static inline void le16_put(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void le32_put(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

bool nrf_emmc_default_read512(uint32_t lba_512, uint32_t total_blocks_512, uint8_t out512[512]) {
    for (uint32_t i = 0U; i < 512U; i++) out512[i] = 0U;
    uint32_t total = total_blocks_512 ? total_blocks_512 : 7733248U;
    uint32_t part_lba = (total > 4096U) ? 2048U : 1U;
    uint32_t part_secs = (total > part_lba) ? (total - part_lba) : 0U;
    if (part_secs < 65536U) return true;

    uint8_t spc = (part_secs >= 4194304U) ? 64U : ((part_secs >= 524288U) ? 8U : 1U);
    uint32_t rsvd = 32U;
    uint32_t max_clusters = part_secs / spc;
    uint32_t fat_sz = ((max_clusters + 2U) + 127U) / 128U;
    if (fat_sz < 1U) fat_sz = 1U;
    uint32_t data_secs = (part_secs > rsvd + 2U * fat_sz) ? (part_secs - rsvd - 2U * fat_sz) : 0U;
    uint32_t free_clus = (data_secs / spc > 1U) ? ((data_secs / spc) - 1U) : 0U;

    if (lba_512 == 0U) {
        /* Protective / MBR with single FAT32 LBA partition */
        out512[0x1BE + 1] = 0x00U;
        out512[0x1BE + 2] = 0x02U;
        out512[0x1BE + 3] = 0x00U;
        out512[0x1BE + 4] = 0x0CU; /* FAT32 LBA */
        out512[0x1BE + 5] = 0xFEU;
        out512[0x1BE + 6] = 0xFFU;
        out512[0x1BE + 7] = 0xFFU;
        le32_put(&out512[0x1BE + 8], part_lba);
        le32_put(&out512[0x1BE + 12], part_secs);
        out512[0x1FE] = 0x55U;
        out512[0x1FF] = 0xAAU;
    } else if (lba_512 == part_lba || lba_512 == part_lba + 6U) {
        /* FAT32 Volume Boot Record + Backup */
        out512[0x00] = 0xEBU; out512[0x01] = 0x58U; out512[0x02] = 0x90U;
        const char *oem = "MSDOS5.0";
        for (uint32_t i = 0U; i < 8U; i++) out512[0x03 + i] = (uint8_t)oem[i];
        le16_put(&out512[0x0B], 512U);
        out512[0x0D] = spc;
        le16_put(&out512[0x0E], (uint16_t)rsvd);
        out512[0x10] = 2U;
        out512[0x15] = 0xF8U;
        le16_put(&out512[0x18], 63U);
        le16_put(&out512[0x1A], 255U);
        le32_put(&out512[0x1C], part_lba);
        le32_put(&out512[0x20], part_secs);
        le32_put(&out512[0x24], fat_sz);
        le32_put(&out512[0x2C], 2U); /* RootClus */
        le16_put(&out512[0x30], 1U); /* FSInfo */
        le16_put(&out512[0x32], 6U); /* BkBootSec */
        out512[0x40] = 0x80U;
        out512[0x42] = 0x29U;
        le32_put(&out512[0x43], 0x53503130U);
        const char *lab = "SP1_EMMC   ";
        for (uint32_t i = 0U; i < 11U; i++) out512[0x47 + i] = (uint8_t)lab[i];
        const char *fst = "FAT32   ";
        for (uint32_t i = 0U; i < 8U; i++) out512[0x52 + i] = (uint8_t)fst[i];
        out512[0x1FE] = 0x55U;
        out512[0x1FF] = 0xAAU;
    } else if (lba_512 == part_lba + 1U || lba_512 == part_lba + 7U) {
        /* FSInfo */
        le32_put(&out512[0x000], 0x41615252UL);
        le32_put(&out512[0x1E4], 0x61417272UL);
        le32_put(&out512[0x1E8], free_clus);
        le32_put(&out512[0x1EC], 3U);
        out512[0x1FE] = 0x55U;
        out512[0x1FF] = 0xAAU;
    } else if (lba_512 == part_lba + rsvd || lba_512 == part_lba + rsvd + fat_sz) {
        /* FAT1 / FAT2 sector 0 */
        le32_put(&out512[0x00], 0x0FFFFFF8UL);
        le32_put(&out512[0x04], 0x0FFFFFFFUL);
        le32_put(&out512[0x08], 0x0FFFFFFFUL);
    }
    return true;
}

bool nrf_emmc_default_read512_cb(void *ctx, uint32_t lba_512, uint8_t out512[512]) {
    const nrf52840_t *s = (const nrf52840_t *)ctx;
    return nrf_emmc_default_read512(lba_512, s ? s->emmc_total_blocks : 0U, out512);
}

void nrf_attach_emmc(nrf52840_t *s, nrf_emmc_read512_cb_t cb, void *ctx, uint32_t total_blocks_512) {
    s->emmc_read_cb = cb;
    s->emmc_write_cb = NULL;
    s->emmc_ctx = ctx;
    s->emmc_total_blocks = total_blocks_512;
    s->emmc_data_mode = 0U;
    s->emmc_blk_cnt = 0U;
    s->emmc_cmd_bits = 0U;
    s->emmc_resp_bit_pos = 0U;
    s->emmc_resp_bit_len = 0U;
    s->emmc_dat0_start_sent = 0U;
    s->emmc_dat0_bit_pos = 0U;
    s->emmc_dat0_bit_len = 0U;
    s->emmc_wr_bit_pos = 0U;
    s->emmc_wr_state = 0U;
    s->emmc_wr_status_pos = 0U;
    s->emmc_blocks_read = 0U;
    s->emmc_blocks_written = 0U;
    s->emmc_ovl_next = 0U;
    for (uint32_t i = 0; i < 128U; i++) s->emmc_ovl_valid[i] = 0U;
    nrf_set_ext_pin(s, 0U, 7U, true); /* DAT0 idle HIGH */
    nrf_set_ext_pin(s, 0U, 8U, true); /* CMD idle HIGH */
}

void nrf_attach_emmc_rw(nrf52840_t *s,
                        nrf_emmc_read512_cb_t rcb,
                        nrf_emmc_write512_cb_t wcb,
                        void *ctx,
                        uint32_t total_blocks_512) {
    nrf_attach_emmc(s, rcb, ctx, total_blocks_512);
    s->emmc_write_cb = wcb;
}

/* =========================================================================
 * Virtual 1-bit eMMC (THGBMNG5D1LBAIL) Protocol Engine
 * ========================================================================= */
static uint8_t emmc_crc7_calc(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0U;
    for (uint32_t i = 0; i < len; i++) {
        uint8_t d = data[i];
        for (int b = 0; b < 8; b++) {
            crc <<= 1;
            if (((d & 0x80U) ^ (crc & 0x80U)) != 0U) crc ^= 0x09U;
            d <<= 1;
        }
    }
    return (uint8_t)((crc << 1) | 1U);
}

static uint16_t emmc_crc16_calc(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0U;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void emmc_prep_r1(nrf52840_t *s, uint8_t cmd, uint32_t status) {
    s->emmc_resp_buf[0] = cmd & 0x3FU;
    s->emmc_resp_buf[1] = (uint8_t)((status >> 24) & 0xFFU);
    s->emmc_resp_buf[2] = (uint8_t)((status >> 16) & 0xFFU);
    s->emmc_resp_buf[3] = (uint8_t)((status >> 8)  & 0xFFU);
    s->emmc_resp_buf[4] = (uint8_t)(status & 0xFFU);
    s->emmc_resp_buf[5] = emmc_crc7_calc(s->emmc_resp_buf, 5U);
    s->emmc_resp_bit_pos = 0U;
    s->emmc_resp_bit_len = 48U;
    s->emmc_resp_lead_clks = 2U;
}

static void emmc_fill_ext_csd(nrf52840_t *s, uint8_t out512[512]) {
    for (uint32_t i = 0; i < 512U; i++) out512[i] = 0U;
    uint32_t sec_cnt = s->emmc_total_blocks ? s->emmc_total_blocks : 7733248U;
    out512[33]  = s->emmc_write_cache; /* CACHE_CTRL (volatile) */
    out512[192] = 7U;    /* EXT_CSD_REV = 1.7 (eMMC 5.0) */
    out512[196] = 0x07U; /* DEVICE_TYPE: HS 52 MHz + 26 MHz */
    out512[212] = (uint8_t)(sec_cnt & 0xFFU);
    out512[213] = (uint8_t)((sec_cnt >> 8) & 0xFFU);
    out512[214] = (uint8_t)((sec_cnt >> 16) & 0xFFU);
    out512[215] = (uint8_t)((sec_cnt >> 24) & 0xFFU);
    out512[241] = 1U;    /* GENERIC_CMD6_TIME (10 ms) */
    out512[183] = 0U;    /* BUS_WIDTH = 1-bit */
    out512[185] = s->emmc_hs_timing; /* HS_TIMING */
}

static bool emmc_read_block(nrf52840_t *s, uint32_t lba, uint8_t out512[512]) {
    if (!s->emmc_write_cb) {
        for (uint32_t i = 0; i < 128U; i++) {
            if (s->emmc_ovl_valid[i] && s->emmc_ovl_lba[i] == lba) {
                for (uint32_t j = 0; j < 512U; j++) out512[j] = s->emmc_ovl_data[i][j];
                return true;
            }
        }
    }
    if (s->emmc_read_cb) return s->emmc_read_cb(s->emmc_ctx, lba, out512);
    return nrf_emmc_default_read512(lba, s->emmc_total_blocks, out512);
}

static void emmc_write_block(nrf52840_t *s, uint32_t lba, const uint8_t in512[512]) {
    if (s->emmc_write_cb) {
        (void)s->emmc_write_cb(s->emmc_ctx, lba, in512);
        s->emmc_blocks_written++;
        return;
    }
    uint32_t slot = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < 128U; i++) {
        if (s->emmc_ovl_valid[i] && s->emmc_ovl_lba[i] == lba) { slot = i; break; }
    }
    if (slot == 0xFFFFFFFFU) {
        for (uint32_t i = 0; i < 128U; i++) {
            if (!s->emmc_ovl_valid[i]) { slot = i; break; }
        }
    }
    if (slot == 0xFFFFFFFFU) {
        slot = s->emmc_ovl_next & 127U;
        s->emmc_ovl_next = (s->emmc_ovl_next + 1U) & 127U;
    }
    s->emmc_ovl_lba[slot] = lba;
    s->emmc_ovl_valid[slot] = 1U;
    for (uint32_t j = 0; j < 512U; j++) s->emmc_ovl_data[slot][j] = in512[j];
    s->emmc_blocks_written++;
}

static void emmc_dispatch_cmd(nrf52840_t *s, uint8_t cmd, uint32_t arg) {
    switch (cmd) {
        case 0U: /* GO_IDLE_STATE */
            s->emmc_data_mode = 0U;
            s->emmc_blk_cnt = 0U;
            s->emmc_dat0_start_sent = 0U;
            s->emmc_dat0_bit_pos = 0U;
            s->emmc_dat0_bit_len = 0U;
            s->emmc_wr_state = 0U;
            s->emmc_wr_bit_pos = 0U;
            s->emmc_wr_status_pos = 0U;
            s->emmc_resp_bit_len = 0U;
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 1U: /* SEND_OP_COND -> R3: ready + High Capacity */
            s->emmc_resp_buf[0] = 0x3FU;
            s->emmc_resp_buf[1] = 0xC0U;
            s->emmc_resp_buf[2] = 0xFFU;
            s->emmc_resp_buf[3] = 0x80U;
            s->emmc_resp_buf[4] = 0x80U;
            s->emmc_resp_buf[5] = 0xFFU;
            s->emmc_resp_bit_pos = 0U;
            s->emmc_resp_bit_len = 48U;
            s->emmc_resp_lead_clks = 2U;
            break;
        case 2U: { /* ALL_SEND_CID -> 136-bit R2 */
            for (int i = 0; i < 17; i++) s->emmc_resp_buf[i] = 0U;
            s->emmc_resp_buf[0] = 0x3FU;
            s->emmc_resp_buf[1] = 0x11U; /* Toshiba MID */
            s->emmc_resp_buf[4] = '0'; s->emmc_resp_buf[5] = '0';
            s->emmc_resp_buf[6] = '4'; s->emmc_resp_buf[7] = 'G';
            s->emmc_resp_buf[16] = emmc_crc7_calc(&s->emmc_resp_buf[1], 15U);
            s->emmc_resp_bit_pos = 0U;
            s->emmc_resp_bit_len = 136U;
            s->emmc_resp_lead_clks = 2U;
            break;
        }
        case 9U: { /* SEND_CSD -> 136-bit R2 (CSD v1.2, 512B blocks) */
            for (int i = 0; i < 17; i++) s->emmc_resp_buf[i] = 0U;
            s->emmc_resp_buf[0] = 0x3FU;
            s->emmc_resp_buf[1] = 0xD0U; /* CSD_STRUCTURE=3 (ext_csd), SPEC_VERS=4 */
            s->emmc_resp_buf[2] = 0x26U; /* TAAC */
            s->emmc_resp_buf[3] = 0x00U; /* NSAC */
            s->emmc_resp_buf[4] = 0x32U; /* TRAN_SPEED 26 MHz */
            s->emmc_resp_buf[5] = 0x0FU; /* CCC */
            s->emmc_resp_buf[6] = 0x59U; /* READ_BL_LEN = 9 (512B) */
            s->emmc_resp_buf[7] = 0x03U;
            s->emmc_resp_buf[8] = 0xFFU; /* C_SIZE=0xFFF (sector-addressed >2GB) */
            s->emmc_resp_buf[9] = 0xF0U;
            s->emmc_resp_buf[16] = emmc_crc7_calc(&s->emmc_resp_buf[1], 15U);
            s->emmc_resp_bit_pos = 0U;
            s->emmc_resp_bit_len = 136U;
            s->emmc_resp_lead_clks = 2U;
            break;
        }
        case 6U: { /* SWITCH: hard-reject OTP-capable EXT_CSD[167], allow volatile cache [33]/[32] */
            uint8_t idx = (uint8_t)((arg >> 16) & 0xFFU);
            uint8_t val = (uint8_t)((arg >> 8) & 0xFFU);
            if (idx == 167U) {
                emmc_prep_r1(s, cmd, 0x00000980UL); /* SWITCH_ERROR (bit 7) */
                nrf_set_ext_pin(s, 0U, 7U, true);
                break;
            }
            if (idx == 33U) {
                s->emmc_write_cache = (uint8_t)(val & 1U);
            } else if (idx == 32U && val != 0U) {
                s->emmc_cache_flushes++;
            } else if (idx == 185U) {
                s->emmc_hs_timing = val;
            }
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        }
        case 3U:  /* SET_RELATIVE_ADDR */
        case 7U:  /* SELECT_CARD */
        case 13U: /* SEND_STATUS */
        case 16U: /* SET_BLOCKLEN */
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 8U: { /* SEND_EXT_CSD -> R1 + 512 B data block */
            emmc_fill_ext_csd(s, s->emmc_extcsd_buf);
            uint16_t crc = emmc_crc16_calc(s->emmc_extcsd_buf, 512U);
            s->emmc_extcsd_buf[512] = (uint8_t)(crc >> 8);
            s->emmc_extcsd_buf[513] = (uint8_t)(crc & 0xFFU);
            s->emmc_data_mode = 3U;
            s->emmc_dat0_nac = 2U;
            s->emmc_dat0_start_sent = 0U;
            s->emmc_dat0_bit_pos = 0U;
            s->emmc_dat0_bit_len = 514U * 8U;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        }
        case 12U: /* STOP_TRANSMISSION */
            s->emmc_data_mode = 0U;
            s->emmc_blk_cnt = 0U;
            s->emmc_dat0_start_sent = 0U;
            s->emmc_dat0_bit_pos = 0U;
            s->emmc_dat0_bit_len = 0U;
            s->emmc_wr_state = 0U;
            s->emmc_wr_bit_pos = 0U;
            s->emmc_wr_status_pos = 0U;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 17U: /* READ_SINGLE_BLOCK */
            s->emmc_data_mode = 1U;
            s->emmc_blk_cnt = 0U;
            s->emmc_cur_lba = arg;
            s->emmc_dat0_nac = 2U;
            s->emmc_dat0_start_sent = 0U;
            s->emmc_dat0_bit_pos = 0U;
            s->emmc_dat0_bit_len = 0U;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 18U: /* READ_MULTIPLE_BLOCK */
            s->emmc_data_mode = 2U;
            s->emmc_blk_cnt = 0U;
            s->emmc_cur_lba = arg;
            s->emmc_dat0_nac = 2U;
            s->emmc_dat0_start_sent = 0U;
            s->emmc_dat0_bit_pos = 0U;
            s->emmc_dat0_bit_len = 0U;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 23U: /* SET_BLOCK_COUNT */
            s->emmc_blk_cnt = arg & 0xFFFFUL;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        case 24U: /* WRITE_SINGLE_BLOCK */
        case 25U: /* WRITE_MULTIPLE_BLOCK */
            s->emmc_data_mode = (cmd == 24U) ? 4U : 5U;
            if (cmd == 24U) s->emmc_blk_cnt = 0U;
            s->emmc_cur_lba = arg;
            s->emmc_wr_bit_pos = 0U;
            s->emmc_wr_state = 0U;
            s->emmc_wr_status_pos = 0U;
            emmc_prep_r1(s, cmd, 0x00000900UL);
            nrf_set_ext_pin(s, 0U, 7U, true);
            break;
        default:
            emmc_prep_r1(s, cmd, 0x00000900UL);
            break;
    }
}

static void emmc_on_gpio_update(nrf52840_t *s) {
    uint8_t clk = (uint8_t)((s->gpio_out[0] >> 6) & 1U);
    uint8_t prev = s->emmc_prev_clk;
    s->emmc_prev_clk = clk;
    if (!(prev == 0U && clk == 1U)) return;
    /* Require VCCQ_EN (P0.14) and RST (P1.08) high */
    if (!((s->gpio_out[0] & (1U << 14)) && (s->gpio_out[1] & (1U << 8)))) return;

    bool cmd_is_out = (s->gpio_dir[0] & (1U << 8)) != 0U;
    if (cmd_is_out) {
        uint8_t bit = (uint8_t)((s->gpio_out[0] >> 8) & 1U);
        if (s->emmc_cmd_bits == 0U && bit == 1U) {
            /* Idle HIGH */
        } else {
            uint32_t idx = s->emmc_cmd_bits >> 3;
            uint32_t sh  = 7U - (s->emmc_cmd_bits & 7U);
            if (sh == 7U) s->emmc_cmd_buf[idx] = 0U;
            if (bit) s->emmc_cmd_buf[idx] |= (uint8_t)(1U << sh);
            s->emmc_cmd_bits++;
            if (s->emmc_cmd_bits == 48U) {
                s->emmc_cmd_bits = 0U;
                if ((s->emmc_cmd_buf[0] & 0xC0U) == 0x40U && (s->emmc_cmd_buf[5] & 1U)) {
                    uint8_t cmd = s->emmc_cmd_buf[0] & 0x3FU;
                    uint32_t arg = ((uint32_t)s->emmc_cmd_buf[1] << 24) |
                                   ((uint32_t)s->emmc_cmd_buf[2] << 16) |
                                   ((uint32_t)s->emmc_cmd_buf[3] << 8)  |
                                   ((uint32_t)s->emmc_cmd_buf[4]);
                    emmc_dispatch_cmd(s, cmd, arg);
                }
            }
        }
    } else {
        /* Host clocking CMD input (response readout or idle gap) */
        if (s->emmc_resp_bit_pos < s->emmc_resp_bit_len) {
            if (s->emmc_resp_lead_clks > 0U) {
                s->emmc_resp_lead_clks--;
                nrf_set_ext_pin(s, 0U, 8U, true);
            } else {
                uint32_t p = s->emmc_resp_bit_pos++;
                bool b = ((s->emmc_resp_buf[p >> 3] >> (7U - (p & 7U))) & 1U) != 0U;
                nrf_set_ext_pin(s, 0U, 8U, b);
            }
        } else {
            nrf_set_ext_pin(s, 0U, 8U, true);
        }
    }

    /* DAT0 start-bit & bit-banged data readout/write when SPIM3 is not actively clocking */
    bool dat0_is_in = (s->gpio_dir[0] & (1U << 7)) == 0U;
    if (s->spim3_enable == 0U && (s->emmc_data_mode == 4U || s->emmc_data_mode == 5U || s->emmc_wr_state == 2U)) {
        if (s->emmc_wr_state == 2U) {
            if (dat0_is_in) {
                uint8_t p = s->emmc_wr_status_pos++;
                /* CRC status token: start(0), 010 (accepted), end(1) */
                bool b = (p == 2U || p == 4U || p >= 5U);
                nrf_set_ext_pin(s, 0U, 7U, b);
                if (s->emmc_wr_status_pos >= 6U) {
                    s->emmc_wr_state = 0U;
                    s->emmc_wr_status_pos = 0U;
                    nrf_set_ext_pin(s, 0U, 7U, true);
                }
            }
            return;
        }
        if (!dat0_is_in && s->emmc_resp_bit_pos >= s->emmc_resp_bit_len) {
            uint8_t bit = (uint8_t)((s->gpio_out[0] >> 7) & 1U);
            if (s->emmc_wr_state == 0U) {
                if (bit == 0U) {
                    s->emmc_wr_state = 1U;
                    s->emmc_wr_bit_pos = 0U;
                }
            } else if (s->emmc_wr_state == 1U) {
                uint16_t bp = s->emmc_wr_bit_pos++;
                if (bp < 4096U) {
                    uint32_t idx = bp >> 3;
                    uint32_t sh  = 7U - (bp & 7U);
                    if (sh == 7U) s->emmc_wr_buf[idx] = 0U;
                    if (bit) s->emmc_wr_buf[idx] |= (uint8_t)(1U << sh);
                }
                if (s->emmc_wr_bit_pos >= 4113U) {
                    emmc_write_block(s, s->emmc_cur_lba, s->emmc_wr_buf);
                    if (s->emmc_data_mode == 5U) {
                        s->emmc_cur_lba++;
                        if (s->emmc_blk_cnt > 0U) {
                            s->emmc_blk_cnt--;
                            if (s->emmc_blk_cnt == 0U) s->emmc_data_mode = 0U;
                        }
                    } else {
                        s->emmc_data_mode = 0U;
                    }
                    s->emmc_wr_bit_pos = 0U;
                    s->emmc_wr_state = 2U;
                    s->emmc_wr_status_pos = 0U;
                }
            }
            return;
        }
    }
    if (dat0_is_in && s->spim3_enable == 0U) {
        if (s->emmc_data_mode >= 1U && s->emmc_data_mode <= 3U && s->emmc_resp_bit_pos >= s->emmc_resp_bit_len) {
            if (!s->emmc_dat0_start_sent) {
                if (s->emmc_dat0_nac > 0U) {
                    s->emmc_dat0_nac--;
                    nrf_set_ext_pin(s, 0U, 7U, true);
                } else {
                    nrf_set_ext_pin(s, 0U, 7U, false); /* DAT0 start bit (0) */
                    s->emmc_dat0_start_sent = 1U;
                    /* For bit-banged CMD17/CMD18, prepare 512B + CRC16 on start bit */
                    if ((s->emmc_data_mode == 1U || s->emmc_data_mode == 2U) && s->emmc_dat0_bit_len == 0U) {
                        emmc_read_block(s, s->emmc_cur_lba, s->emmc_extcsd_buf);
                        uint16_t crc = emmc_crc16_calc(s->emmc_extcsd_buf, 512U);
                        s->emmc_extcsd_buf[512] = (uint8_t)(crc >> 8);
                        s->emmc_extcsd_buf[513] = (uint8_t)(crc & 0xFFU);
                        s->emmc_dat0_bit_pos = 0U;
                        s->emmc_dat0_bit_len = 514U * 8U;
                    }
                }
            } else if (s->emmc_dat0_bit_pos < s->emmc_dat0_bit_len) {
                uint32_t bp = s->emmc_dat0_bit_pos++;
                bool b = ((s->emmc_extcsd_buf[bp >> 3] >> (7U - (bp & 7U))) & 1U) != 0U;
                nrf_set_ext_pin(s, 0U, 7U, b);
                if (s->emmc_dat0_bit_pos >= s->emmc_dat0_bit_len) {
                    s->emmc_dat0_bit_len = 0U;
                    if (s->emmc_data_mode == 2U) {
                        s->emmc_cur_lba++;
                        s->emmc_blocks_read++;
                        s->emmc_dat0_start_sent = 0U;
                        s->emmc_dat0_nac = 2U;
                    } else if (s->emmc_data_mode == 1U) {
                        s->emmc_blocks_read++;
                        s->emmc_data_mode = 0U;
                    } else {
                        s->emmc_data_mode = 0U;
                    }
                }
            } else {
                nrf_set_ext_pin(s, 0U, 7U, true);
            }
        } else {
            nrf_set_ext_pin(s, 0U, 7U, true);
        }
    }
}

/* =========================================================================
 * Virtual Full-Speed USB Host FSM (enumerates UAC1, USB-MIDI, WebHID)
 * ========================================================================= */
static void usbd_sync_irq(nrf52840_t *s) {
    bool pend = false;
    if ((s->usbd_inten & (1U << 0))  && s->usbd_ev_usbreset)    pend = true;
    if ((s->usbd_inten & (1U << 1))  && s->usbd_ev_started)     pend = true;
    for (uint32_t i = 0; i < 8U; i++) {
        if ((s->usbd_inten & (1U << (2U + i)))  && s->usbd_ev_endepin[i])  pend = true;
        if ((s->usbd_inten & (1U << (12U + i))) && s->usbd_ev_endepout[i]) pend = true;
    }
    if ((s->usbd_inten & (1U << 10)) && s->usbd_ev_ep0datadone) pend = true;
    if ((s->usbd_inten & (1U << 11)) && s->usbd_ev_endisoin)    pend = true;
    if ((s->usbd_inten & (1U << 20)) && s->usbd_ev_endisoout)   pend = true;
    if ((s->usbd_inten & (1U << 21)) && s->usbd_ev_sof)         pend = true;
    if ((s->usbd_inten & (1U << 22)) && s->usbd_ev_usbevent)    pend = true;
    if ((s->usbd_inten & (1U << 23)) && s->usbd_ev_ep0setup)    pend = true;
    if ((s->usbd_inten & (1U << 24)) && s->usbd_ev_epdata)      pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, IRQ_USBD);
}

static void usbh_send_setup(nrf52840_t *s, uint8_t bmReq, uint8_t bReq,
                            uint16_t wVal, uint16_t wIdx, uint16_t wLen) {
    s->usbd_bmreqtype = bmReq;
    s->usbd_breq      = bReq;
    s->usbd_wval_l    = wVal & 0xFFU;
    s->usbd_wval_h    = (wVal >> 8) & 0xFFU;
    s->usbd_widx_l    = wIdx & 0xFFU;
    s->usbd_widx_h    = (wIdx >> 8) & 0xFFU;
    s->usbd_wlen_l    = wLen & 0xFFU;
    s->usbd_wlen_h    = (wLen >> 8) & 0xFFU;
    s->usbh_ep0_len   = 0U;
    s->usbh_ep0_want  = wLen;
    s->usbh_ep0_in_active = (bmReq & 0x80U) ? 1U : 0U;
    s->usbh_wait_status = 1U;
    s->usbd_ev_ep0setup = 1U;
    usbd_sync_irq(s);
}

static void usbh_parse_cfg_desc(nrf52840_t *s, uint16_t total) {
    s->usbh_max_power_ma = 0U;
    s->usbh_has_uac1 = 0U;
    s->usbh_has_uac_out = 0U;
    s->usbh_has_uac_in = 0U;
    s->usbh_uac_out_ch = 2U;
    s->usbh_uac_out_subslot = 2U;
    s->usbh_uac_in_ch = 2U;
    s->usbh_uac_in_subslot = 2U;
    s->usbh_uac_is_uac2 = 0U;
    s->usbh_uac2_clk_id = 0U;
    s->usbh_has_midi = 0U;
    s->usbh_has_hid  = 0U;
    s->usbh_has_cdc  = 0U;
    s->usbh_cdc_ctrl_if = 0U;
    s->usbh_cdc_in_ep = 0U;
    s->usbh_cdc_out_ep = 0U;
    s->usbh_has_msc = 0U;
    s->usbh_msc_in_ep = 0U;
    s->usbh_msc_out_ep = 0U;
    uint8_t cur_if = 0U, cur_alt = 0U, cur_cls = 0U, cur_sub = 0U, cur_proto = 0U;
    bool in_as_alt = false, as_is_uac2 = false;
    uint8_t as_ch = 2U, as_subslot = 2U;
    uint16_t pos = 0U;
    while (pos + 2U <= total) {
        uint8_t len = s->usbh_cfg_desc[pos];
        uint8_t dt  = s->usbh_cfg_desc[pos + 1U];
        if (len < 2U || pos + len > total) break;
        if (dt == 0x02U && len >= 9U) {
            s->usbh_max_power_ma = (uint16_t)s->usbh_cfg_desc[pos + 8U] * 2U;
        } else if (dt == 0x04U && len >= 9U) {
            cur_if    = s->usbh_cfg_desc[pos + 2U];
            cur_alt   = s->usbh_cfg_desc[pos + 3U];
            uint8_t nep = s->usbh_cfg_desc[pos + 4U];
            cur_cls   = s->usbh_cfg_desc[pos + 5U];
            cur_sub   = s->usbh_cfg_desc[pos + 6U];
            cur_proto = s->usbh_cfg_desc[pos + 7U];
            in_as_alt = (cur_cls == 0x01U && cur_sub == 0x02U && cur_alt >= 1U && nep >= 1U);
            if (in_as_alt) {
                as_ch = 2U;
                as_subslot = 2U;
                as_is_uac2 = (cur_proto == 0x20U);
            }
            if (cur_cls == 0x01U && cur_sub == 0x01U && cur_proto == 0x20U) {
                s->usbh_uac_is_uac2 = 1U;
            } else if (cur_cls == 0x01U && cur_sub == 0x03U) {
                s->usbh_has_midi = 1U;
            } else if (cur_cls == 0x03U) {
                s->usbh_has_hid = 1U;
            } else if (cur_cls == 0x02U && cur_sub == 0x02U) {
                s->usbh_has_cdc = 1U;
                s->usbh_cdc_ctrl_if = cur_if;
            } else if (cur_cls == 0x08U && cur_sub == 0x06U && cur_proto == 0x50U) {
                s->usbh_has_msc = 1U;
            }
        } else if (dt == 0x24U && len >= 3U) {
            uint8_t sub_type = s->usbh_cfg_desc[pos + 2U];
            if (cur_cls == 0x01U && cur_sub == 0x01U && cur_proto == 0x20U && sub_type == 0x0AU && len >= 8U) {
                if (s->usbh_uac2_clk_id == 0U) s->usbh_uac2_clk_id = s->usbh_cfg_desc[pos + 3U];
            } else if (in_as_alt) {
                if (as_is_uac2) {
                    if (sub_type == 0x01U && len >= 16U) {
                        uint8_t ch = s->usbh_cfg_desc[pos + 10U];
                        if (ch > 0U) as_ch = ch;
                    } else if (sub_type == 0x02U && len >= 6U) {
                        uint8_t ss = s->usbh_cfg_desc[pos + 4U];
                        if (ss > 0U) as_subslot = ss;
                    }
                } else {
                    if (sub_type == 0x02U && len >= 8U) {
                        uint8_t ch = s->usbh_cfg_desc[pos + 4U];
                        uint8_t ss = s->usbh_cfg_desc[pos + 5U];
                        if (ch > 0U) as_ch = ch;
                        if (ss > 0U) as_subslot = ss;
                    }
                }
            }
        } else if (dt == 0x05U && len >= 7U) {
            uint8_t ep = s->usbh_cfg_desc[pos + 2U];
            uint8_t ep_num = ep & 0x0FU;
            bool is_in = (ep & 0x80U) != 0U;
            uint8_t bm_attr = s->usbh_cfg_desc[pos + 3U] & 0x03U;
            uint16_t wmax = (uint16_t)s->usbh_cfg_desc[pos + 4U] | ((uint16_t)s->usbh_cfg_desc[pos + 5U] << 8);
            if (in_as_alt && bm_attr == 1U) {
                if (!is_in) {
                    s->usbh_has_uac_out = 1U;
                    s->usbh_uac_out_if = cur_if;
                    s->usbh_uac_out_alt = cur_alt;
                    s->usbh_uac_out_ch = as_ch;
                    s->usbh_uac_out_subslot = as_subslot;
                    if (as_is_uac2) s->usbh_uac_is_uac2 = 1U;
                    /* Compat mirror for callers checking usbh_has_uac1 */
                    s->usbh_has_uac1 = 1U;
                    s->usbh_uac1_if = cur_if;
                    s->usbh_uac1_alt = cur_alt;
                } else if (wmax >= 16U) {
                    s->usbh_has_uac_in = 1U;
                    s->usbh_uac_in_if = cur_if;
                    s->usbh_uac_in_alt = cur_alt;
                    s->usbh_uac_in_ch = as_ch;
                    s->usbh_uac_in_subslot = as_subslot;
                    if (as_is_uac2) s->usbh_uac_is_uac2 = 1U;
                }
            } else if (cur_cls == 0x01U && cur_sub == 0x03U) {
                if (is_in) s->usbh_midi_in_ep = ep_num;
                else       s->usbh_midi_out_ep = ep_num;
            } else if (cur_cls == 0x03U) {
                if (is_in) s->usbh_hid_in_ep = ep_num;
                else       s->usbh_hid_out_ep = ep_num;
            } else if (cur_cls == 0x0AU && bm_attr == 2U) {
                s->usbh_has_cdc = 1U;
                if (is_in) s->usbh_cdc_in_ep = ep_num;
                else       s->usbh_cdc_out_ep = ep_num;
            } else if (cur_cls == 0x08U && cur_sub == 0x06U && cur_proto == 0x50U && bm_attr == 2U) {
                if (is_in) s->usbh_msc_in_ep = ep_num;
                else       s->usbh_msc_out_ep = ep_num;
            }
        }
        pos += len;
    }
}

static void usbh_msc_send_cbw(nrf52840_t *s, uint32_t dlen, uint8_t flags, uint8_t cblen,
                              const uint8_t *cdb, uint16_t in_want) {
    uint32_t ep = s->usbh_msc_out_ep;
    uint8_t *p = s->usbh_msc_rx_pkt;
    for (uint32_t i = 0U; i < 31U; i++) p[i] = 0U;
    s->usbh_msc_tag++;
    le32_put(&p[0], 0x43425355UL);
    le32_put(&p[4], s->usbh_msc_tag);
    le32_put(&p[8], dlen);
    p[12] = flags;
    p[13] = 0U;
    p[14] = cblen;
    for (uint8_t i = 0U; i < cblen && i < 16U; i++) p[15U + i] = cdb[i];
    s->usbh_msc_in_len = 0U;
    s->usbh_msc_in_want = in_want;
    s->usbh_msc_csw_len = 0U;
    s->usbh_msc_sub = 1U;
    s->usbh_msc_rx_len = 31U;
    s->usbd_size_epout[ep] = 31U;
    s->usbd_epdatastatus |= (1U << (16U + ep));
    s->usbd_ev_epdata = 1U;
    usbd_sync_irq(s);
}

static void usbh_msc_tick(nrf52840_t *s) {
    if (!s->usbh_has_msc || s->usbh_msc_out_ep == 0U || s->usbh_msc_out_ep >= 8U ||
        s->usbh_msc_in_ep == 0U || s->usbh_msc_in_ep >= 8U) {
        return;
    }
    if (s->usbh_msc_sub != 0U || s->usbh_msc_step >= 8U) {
        return;
    }
    uint32_t ep = s->usbh_msc_out_ep;
    if ((s->usbd_epouten & (1U << ep)) == 0U || s->usbd_size_epout[ep] != 0U || s->usbh_msc_rx_len != 0U) {
        return;
    }
    if (s->usbh_msc_step == 0U) {
        const uint8_t cdb[6] = { 0x00U, 0U, 0U, 0U, 0U, 0U }; /* TEST UNIT READY */
        usbh_msc_send_cbw(s, 0U, 0x00U, 6U, cdb, 0U);
    } else if (s->usbh_msc_step == 1U) {
        const uint8_t cdb[6] = { 0x12U, 0U, 0U, 0U, 36U, 0U }; /* INQUIRY */
        usbh_msc_send_cbw(s, 36U, 0x80U, 6U, cdb, 36U);
    } else if (s->usbh_msc_step == 2U) {
        const uint8_t cdb[10] = { 0x25U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U }; /* READ CAPACITY(10) */
        usbh_msc_send_cbw(s, 8U, 0x80U, 10U, cdb, 8U);
    } else if (s->usbh_msc_step == 3U) {
        const uint8_t cdb[10] = { 0x28U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U, 0U }; /* READ(10) LBA 0 */
        usbh_msc_send_cbw(s, 512U, 0x80U, 10U, cdb, 512U);
    } else if (s->usbh_msc_step == 4U) {
        uint32_t lba = s->usbh_msc_part_lba;
        const uint8_t cdb[10] = {
            0x28U, 0U,
            (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba,
            0U, 0U, 1U, 0U
        };
        usbh_msc_send_cbw(s, 512U, 0x80U, 10U, cdb, 512U);
    } else if (s->usbh_msc_step == 5U) {
        uint32_t lba = s->usbh_msc_root_lba;
        const uint8_t cdb[10] = {
            0x28U, 0U,
            (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba,
            0U, 0U, 1U, 0U
        };
        usbh_msc_send_cbw(s, 512U, 0x80U, 10U, cdb, 512U);
    } else if (s->usbh_msc_step == 6U) {
        uint32_t lba = s->usbh_msc_file_lba;
        const uint8_t cdb[10] = {
            0x28U, 0U,
            (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba,
            0U, 0U, 1U, 0U
        };
        usbh_msc_send_cbw(s, 512U, 0x80U, 10U, cdb, 512U);
    }
}

static void usbh_msc_on_csw(nrf52840_t *s) {
    uint32_t sig = (uint32_t)s->usbh_msc_csw[0] |
                   ((uint32_t)s->usbh_msc_csw[1] << 8) |
                   ((uint32_t)s->usbh_msc_csw[2] << 16) |
                   ((uint32_t)s->usbh_msc_csw[3] << 24);
    uint8_t status = s->usbh_msc_csw[12];
    if (sig != 0x53425355UL) {
        s->usbh_msc_csw_err++;
        s->usbh_msc_step = 8U;
        s->usbh_msc_sub = 0U;
        return;
    }
    if (s->usbh_msc_step == 0U) {
        if (status == 0U) {
            s->usbh_msc_tur_ok = 1U;
            s->usbh_msc_step = 1U;
        } else if (s->usbh_msc_csw_err < 2U) {
            /* Clear UNIT ATTENTION and retry TEST UNIT READY */
            s->usbh_msc_csw_err++;
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 1U) {
        if (status == 0U && s->usbh_msc_in_len >= 36U) {
            for (uint32_t i = 0U; i < 36U; i++) s->usbh_msc_inquiry[i] = s->usbh_msc_in_buf[i];
            s->usbh_msc_step = 2U;
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 2U) {
        if (status == 0U && s->usbh_msc_in_len >= 8U) {
            s->usbh_msc_last_lba = ((uint32_t)s->usbh_msc_in_buf[0] << 24) |
                                   ((uint32_t)s->usbh_msc_in_buf[1] << 16) |
                                   ((uint32_t)s->usbh_msc_in_buf[2] << 8) |
                                   (uint32_t)s->usbh_msc_in_buf[3];
            s->usbh_msc_blk_bytes = ((uint32_t)s->usbh_msc_in_buf[4] << 24) |
                                    ((uint32_t)s->usbh_msc_in_buf[5] << 16) |
                                    ((uint32_t)s->usbh_msc_in_buf[6] << 8) |
                                    (uint32_t)s->usbh_msc_in_buf[7];
            s->usbh_msc_step = 3U;
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 3U) {
        if (status == 0U && s->usbh_msc_in_len >= 512U &&
            s->usbh_msc_in_buf[510] == 0x55U && s->usbh_msc_in_buf[511] == 0xAAU) {
            uint32_t plba = (uint32_t)s->usbh_msc_in_buf[446U + 8U] |
                            ((uint32_t)s->usbh_msc_in_buf[446U + 9U] << 8) |
                            ((uint32_t)s->usbh_msc_in_buf[446U + 10U] << 16) |
                            ((uint32_t)s->usbh_msc_in_buf[446U + 11U] << 24);
            if (plba > 0U && plba <= s->usbh_msc_last_lba) {
                s->usbh_msc_part_lba = plba;
                s->usbh_msc_step = 4U;
            } else {
                s->usbh_msc_read_ok = 1U;
                s->usbh_msc_step = 8U;
            }
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 4U) {
        if (status == 0U && s->usbh_msc_in_len >= 512U &&
            s->usbh_msc_in_buf[510] == 0x55U && s->usbh_msc_in_buf[511] == 0xAAU) {
            uint8_t  spc   = s->usbh_msc_in_buf[13];
            uint16_t rsvd  = (uint16_t)s->usbh_msc_in_buf[14] | ((uint16_t)s->usbh_msc_in_buf[15] << 8);
            uint8_t  nfats = s->usbh_msc_in_buf[16];
            uint16_t rent  = (uint16_t)s->usbh_msc_in_buf[17] | ((uint16_t)s->usbh_msc_in_buf[18] << 8);
            uint16_t fsz16 = (uint16_t)s->usbh_msc_in_buf[22] | ((uint16_t)s->usbh_msc_in_buf[23] << 8);
            if (fsz16 > 0U && rent > 0U && spc > 0U) {
                s->usbh_msc_spc = spc;
                s->usbh_msc_root_lba = s->usbh_msc_part_lba + rsvd + (uint32_t)nfats * fsz16;
                s->usbh_msc_data_lba = s->usbh_msc_root_lba + (((uint32_t)rent * 32U + 511U) / 512U);
                s->usbh_msc_step = 5U;
            } else {
                /* RW FAT32 partition verified */
                s->usbh_msc_read_ok = 1U;
                s->usbh_msc_step = 8U;
            }
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 5U) {
        if (status == 0U && s->usbh_msc_in_len >= 512U) {
            uint32_t fc = 0U;
            for (uint32_t e = 0U; e < 16U; e++) {
                const uint8_t *de = &s->usbh_msc_in_buf[e * 32U];
                if (de[0] == 0x00U) break;
                if (de[11] == 0x0FU || de[0] == 0xE5U) continue;
                if (de[0] == 'H' && de[1] == 'O' && de[2] == 'W' && de[8] == 'T' && de[9] == 'X' && de[10] == 'T') {
                    fc = (uint32_t)de[26] | ((uint32_t)de[27] << 8);
                    break;
                }
            }
            if (fc >= 2U) {
                s->usbh_msc_file_lba = s->usbh_msc_data_lba + (fc - 2U) * s->usbh_msc_spc;
                s->usbh_msc_step = 6U;
            } else {
                s->usbh_msc_step = 8U;
            }
        } else {
            s->usbh_msc_step = 8U;
        }
    } else if (s->usbh_msc_step == 6U) {
        if (status == 0U && s->usbh_msc_in_len >= 512U) {
            for (uint32_t i = 0U; i < 512U; i++) {
                s->usbh_msc_sample_buf[i] = s->usbh_msc_in_buf[i];
            }
            s->usbh_msc_read_ok = 1U;
        }
        s->usbh_msc_step = 8U;
    }
    s->usbh_msc_sub = 0U;
}

static void usbh_handle_ep0_status(nrf52840_t *s) {
    if (s->usbh_state == 4U && s->usbh_ep0_len >= 9U) {
        usbh_parse_cfg_desc(s, s->usbh_ep0_len);
    }
    s->usbh_wait_status = 0U;
    s->usbh_ep0_in_active = 0U;
    s->usbh_delay_cyc = 32000U; /* 0.5 ms between setup transactions */
    if (s->usbh_state == 2U) s->usbh_state = 3U;
    else if (s->usbh_state == 4U) s->usbh_state = 5U;
    else if (s->usbh_state == 5U) {
        if (s->usbh_has_uac_out || s->usbh_has_uac_in || (s->usbh_uac_is_uac2 && s->usbh_uac2_clk_id) || s->usbh_has_cdc) {
            s->usbh_state = 6U;
            s->usbh_set_if_step = 0U;
        } else {
            s->usbh_state = 7U;
        }
    } else if (s->usbh_state == 6U) {
        s->usbh_set_if_step++;
        if (s->usbh_set_if_step >= 4U) s->usbh_state = 7U;
    }
}

static void usbh_tick(nrf52840_t *s, uint32_t cyc) {
    if (!s->usbd_enable || !s->usbd_pullup || !s->usb_vbus) {
        s->usbh_state = 0U;
        s->usbh_wait_status = 0U;
        s->usbh_msc_step = 0U;
        s->usbh_msc_sub = 0U;
        s->usbh_msc_rx_len = 0U;
        s->usbh_msc_in_len = 0U;
        s->usbh_msc_csw_len = 0U;
        return;
    }
    if (s->usbh_state == 0U) {
        s->usbh_state = 1U;
        s->usbh_delay_cyc = 64000U; /* 1 ms settle before USBRESET */
        s->usbh_sof_acc = 0U;
        return;
    }
    if (s->usbh_state < 7U) {
        if (s->usbh_wait_status) return;
        if (cyc < s->usbh_delay_cyc) { s->usbh_delay_cyc -= cyc; return; }
        s->usbh_delay_cyc = 0U;
        if (s->usbh_state == 1U) {
            s->usbd_usbaddr = 0U;
            s->usbd_ev_usbreset = 1U;
            s->usbh_state = 2U;
            s->usbh_delay_cyc = 64000U;
            usbd_sync_irq(s);
        } else if (s->usbh_state == 2U) {
            usbh_send_setup(s, 0x80U, 0x06U, 0x0100U, 0U, 18U);
        } else if (s->usbh_state == 3U) {
            /* SET_ADDRESS is hardware-handled on nRF52840 */
            s->usbd_usbaddr = 1U;
            s->usbh_state = 4U;
            s->usbh_delay_cyc = 32000U;
        } else if (s->usbh_state == 4U) {
            usbh_send_setup(s, 0x80U, 0x06U, 0x0200U, 0U, 512U);
        } else if (s->usbh_state == 5U) {
            usbh_send_setup(s, 0x00U, 0x09U, 1U, 0U, 0U);
        } else if (s->usbh_state == 6U) {
            if (s->usbh_set_if_step == 0U) {
                if (s->usbh_has_uac_out) {
                    usbh_send_setup(s, 0x01U, 0x0BU, s->usbh_uac_out_alt, s->usbh_uac_out_if, 0U);
                    return;
                }
                s->usbh_set_if_step = 1U;
            }
            if (s->usbh_set_if_step == 1U) {
                if (s->usbh_has_uac_in) {
                    usbh_send_setup(s, 0x01U, 0x0BU, s->usbh_uac_in_alt, s->usbh_uac_in_if, 0U);
                    return;
                }
                s->usbh_set_if_step = 2U;
            }
            if (s->usbh_set_if_step == 2U) {
                if (s->usbh_uac_is_uac2 && s->usbh_uac2_clk_id != 0U) {
                    s->usbh_ep0_out_buf[0] = 0x80U; /* 48000 Hz LE */
                    s->usbh_ep0_out_buf[1] = 0xBBU;
                    s->usbh_ep0_out_buf[2] = 0x00U;
                    s->usbh_ep0_out_buf[3] = 0x00U;
                    usbh_send_setup(s, 0x21U, 0x01U, 0x0100U, (uint16_t)s->usbh_uac2_clk_id << 8, 4U);
                    return;
                }
                s->usbh_set_if_step = 3U;
            }
            if (s->usbh_set_if_step == 3U) {
                if (s->usbh_has_cdc) {
                    /* CDC SET_CONTROL_LINE_STATE (DTR=1 | RTS=1) wakes Tape Looper / Feldd serial tasks */
                    usbh_send_setup(s, 0x21U, 0x22U, 0x0003U, (uint16_t)s->usbh_cdc_ctrl_if, 0U);
                    return;
                }
                s->usbh_state = 7U;
            }
        }
        return;
    }

    /* State 7: Configured & Ready -> drive MSC BOT+SCSI host, CDC RX, & 1 ms SOF ticks */
    if (s->usbh_has_msc) {
        usbh_msc_tick(s);
    }
    if (s->usbh_has_cdc && s->usbh_cdc_out_ep && s->usbh_cdc_out_ep < 8U &&
        s->usbd_cdc_out_len == 0U && s->usbd_cdc_rx_head != s->usbd_cdc_rx_tail) {
        uint32_t ep = s->usbh_cdc_out_ep;
        if ((s->usbd_epouten & (1U << ep)) && s->usbd_size_epout[ep] == 0U) {
            uint32_t mask = SP1_EMU_CDC_RING - 1U;
            uint32_t n = 0U;
            while (n < 64U && s->usbd_cdc_rx_tail != s->usbd_cdc_rx_head) {
                s->usbd_cdc_out_pkt[n++] = s->usbd_cdc_rx_ring[s->usbd_cdc_rx_tail];
                s->usbd_cdc_rx_tail = (s->usbd_cdc_rx_tail + 1U) & mask;
            }
            if (n > 0U) {
                s->usbd_cdc_out_len = n;
                s->usbd_size_epout[ep] = n;
                s->usbd_epdatastatus |= (1U << (16U + ep));
                s->usbd_ev_epdata = 1U;
                usbd_sync_irq(s);
            }
        }
    }
    s->usbh_sof_acc += cyc;
    if (s->usbh_sof_acc >= 64000U) {
        s->usbh_sof_acc -= 64000U;
        s->usbd_framecntr = (s->usbd_framecntr + 1U) & 0x7FFU;
        if (s->usbd_epouten & (1U << 8)) {
            uint32_t ch = s->usbh_uac_out_ch ? s->usbh_uac_out_ch : 2U;
            uint32_t sub = s->usbh_uac_out_subslot ? s->usbh_uac_out_subslot : 2U;
            if (ch > 8U) ch = 8U;
            if (sub != 2U && sub != 3U && sub != 4U) sub = 2U;
            uint32_t pkt_bytes = 48U * ch * sub;
            if (pkt_bytes > sizeof(s->usbh_isoout_buf)) pkt_bytes = (uint32_t)sizeof(s->usbh_isoout_buf);
            uint32_t mask = SP1_EMU_USB_AUDIO_RING - 1U;
            uint32_t rd = s->usbd_audio_rd;
            uint32_t wr = s->usbd_audio_wr;
            uint32_t pos = 0U;
            for (uint32_t i = 0U; i < 48U; i++) {
                int16_t l = 0, r = 0;
                if (rd != wr) {
                    l = s->usbd_audio_l[rd];
                    r = s->usbd_audio_r[rd];
                    rd = (rd + 1U) & mask;
                }
                for (uint32_t c = 0U; c < ch && pos + sub <= pkt_bytes; c++) {
                    int16_t smp = (c == 0U) ? l : ((c == 1U) ? r : 0);
                    if (sub == 2U) {
                        s->usbh_isoout_buf[pos + 0U] = (uint8_t)(smp & 0xFF);
                        s->usbh_isoout_buf[pos + 1U] = (uint8_t)((smp >> 8) & 0xFF);
                    } else if (sub == 3U) {
                        s->usbh_isoout_buf[pos + 0U] = 0U;
                        s->usbh_isoout_buf[pos + 1U] = (uint8_t)(smp & 0xFF);
                        s->usbh_isoout_buf[pos + 2U] = (uint8_t)((smp >> 8) & 0xFF);
                    } else {
                        s->usbh_isoout_buf[pos + 0U] = 0U;
                        s->usbh_isoout_buf[pos + 1U] = 0U;
                        s->usbh_isoout_buf[pos + 2U] = (uint8_t)(smp & 0xFF);
                        s->usbh_isoout_buf[pos + 3U] = (uint8_t)((smp >> 8) & 0xFF);
                    }
                    pos += sub;
                }
            }
            s->usbd_audio_rd = rd;
            s->usbd_size_isoout = pkt_bytes; /* bit 16 = 0 (valid) */
            s->usbh_iso_packets++;
            s->usbd_ev_sof = 1U;
            usbd_sync_irq(s);
        } else if (s->usbd_inten & (1U << 21)) {
            s->usbd_ev_sof = 1U;
            usbd_sync_irq(s);
        }
    }
}

static void usbh_handle_epin_start(nrf52840_t *s, uint32_t ep) {
    uint32_t ptr = s->usbd_epin_ptr[ep];
    uint32_t cnt = s->usbd_epin_maxcnt[ep];
    s->usbd_epin_amount[ep] = cnt;
    s->usbd_ev_endepin[ep] = 1U;
    if (ep == 0U) {
        if (s->usbh_state == 2U) {
            for (uint32_t i = 0; i < cnt && s->usbh_ep0_len + i < 18U; i++) {
                s->usbh_dev_desc[s->usbh_ep0_len + i] = dma_rd8(s, ptr + i);
            }
            s->usbh_ep0_len += (uint16_t)cnt;
            if (s->usbh_ep0_len >= 12U) {
                s->usbh_vid = (uint16_t)(s->usbh_dev_desc[8] | (s->usbh_dev_desc[9] << 8));
                s->usbh_pid = (uint16_t)(s->usbh_dev_desc[10] | (s->usbh_dev_desc[11] << 8));
            }
            if (s->usbh_ep0_len >= 14U) {
                s->usbh_bcd = (uint16_t)(s->usbh_dev_desc[12] | (s->usbh_dev_desc[13] << 8));
            }
        } else if (s->usbh_state == 4U) {
            for (uint32_t i = 0; i < cnt && s->usbh_ep0_len + i < sizeof(s->usbh_cfg_desc); i++) {
                s->usbh_cfg_desc[s->usbh_ep0_len + i] = dma_rd8(s, ptr + i);
            }
            s->usbh_ep0_len += (uint16_t)cnt;
        }
        s->usbd_ev_ep0datadone = 1U;
    } else {
        if (s->usbh_has_midi && ep == s->usbh_midi_in_ep) {
            for (uint32_t i = 0; i + 4U <= cnt; i += 4U) {
                uint8_t cin = dma_rd8(s, ptr + i) & 0x0FU;
                uint32_t n = 0U;
                if (cin == 0x5U || cin == 0xFU) n = 1U;
                else if (cin == 0x2U || cin == 0x6U || cin == 0xCU || cin == 0xDU) n = 2U;
                else if (cin >= 0x3U && cin <= 0xEU) n = 3U;
                for (uint32_t k = 0; k < n; k++) usbd_midi_push(s, dma_rd8(s, ptr + i + 1U + k));
            }
        } else if (s->usbh_has_hid && ep == s->usbh_hid_in_ep && cnt == 32U) {
            for (uint32_t i = 0; i < 32U; i++) s->usbd_hid_last_in[i] = dma_rd8(s, ptr + i);
            s->usbd_hid_in_count++;
        } else if (s->usbh_has_cdc && ep == s->usbh_cdc_in_ep && cnt > 0U) {
            for (uint32_t i = 0; i < cnt; i++) usbd_cdc_tx_push(s, dma_rd8(s, ptr + i));
        } else if (s->usbh_has_msc && ep == s->usbh_msc_in_ep) {
            for (uint32_t i = 0; i < cnt; i++) {
                uint8_t b = dma_rd8(s, ptr + i);
                if (s->usbh_msc_in_len < s->usbh_msc_in_want) {
                    if (s->usbh_msc_in_len < sizeof(s->usbh_msc_in_buf)) {
                        s->usbh_msc_in_buf[s->usbh_msc_in_len++] = b;
                    }
                } else if (s->usbh_msc_csw_len < sizeof(s->usbh_msc_csw)) {
                    s->usbh_msc_csw[s->usbh_msc_csw_len++] = b;
                }
            }
            if (s->usbh_msc_sub == 1U && s->usbh_msc_csw_len == 13U) {
                usbh_msc_on_csw(s);
            }
        }
        s->usbd_epdatastatus |= (1U << ep);
        s->usbd_ev_epdata = 1U;
    }
    usbd_sync_irq(s);
}

static void uarte_rx_push(nrf_uarte_t *u, uint8_t b) {
    uint32_t next = (u->rx_head + 1U) & 63U;
    if (next != u->rx_tail) {
        u->rx_fifo[u->rx_head] = b;
        u->rx_head = next;
    }
}

/* =========================================================================
 * CS42L42 (0x48) & TAS2505 (0x18) Virtual I2C Audio Codecs
 * ========================================================================= */
static void cs42_write(nrf52840_t *s, uint8_t reg, uint8_t val) {
    s->cs42.write_count++;
    if (reg == 0x00U) {
        s->cs42.page = val;
        return;
    }
    uint8_t p = s->cs42.page;
    if (reg < 128U) s->cs42.regs[p][reg] = val;
    if (p == 0x11U && reg == 0x07U && (val & 1U)) {
        /* Switch internal MCLK -> SCLK: instant PLL lock */
        s->cs42.pll_locked = 1U;
        s->cs42.regs[0x11U][0x09U] = 0x02U;
    } else if (p == 0x20U && reg == 0x01U) {
        s->cs42.hp_muted = (val == 0x0DU) ? 1U : 0U;
    }
}

static uint8_t cs42_read(const nrf52840_t *s, uint8_t reg) {
    if (reg == 0x00U) return s->cs42.page;
    uint8_t p = s->cs42.page;
    if (p == 0x10U) {
        if (reg == 0x01U) return 0x42U; /* DEVID_AB */
        if (reg == 0x02U) return 0xA0U; /* DEVID_CD */
        if (reg == 0x04U) return 0x04U; /* REVID */
    }
    if (p == 0x11U && reg == 0x09U) {
        return s->cs42.pll_locked ? 0x02U : 0x00U;
    }
    if (p == 0x1BU && reg == 0x77U) {
        return s->cs42.hp_plugged ? 0x80U : 0x00U;
    }
    if (p == 0x03U && reg == 0x01U) return 0x42U; /* Page 0x03 DEVID compat */
    if (reg < 128U) return s->cs42.regs[p][reg];
    return 0U;
}

static void tas_write(nrf52840_t *s, uint8_t reg, uint8_t val) {
    s->tas.write_count++;
    if (reg == 0x00U) {
        s->tas.page = val & 15U;
        return;
    }
    uint8_t p = s->tas.page;
    if (reg < 128U) s->tas.regs[p][reg] = val;
    if (p == 0U && reg == 0x40U) {
        s->tas.dac_muted = (val & 0x0CU) ? 1U : 0U;
    } else if (p == 1U && reg == 0x2DU) {
        s->tas.spk_on = (val & 0x02U) ? 1U : 0U;
    } else if (p == 1U && reg == 0x2EU) {
        s->tas.spk_atten = val & 0x7FU;
    }
}

static uint8_t tas_read(const nrf52840_t *s, uint8_t reg) {
    if (reg == 0x00U) return s->tas.page;
    if (reg < 128U) return s->tas.regs[s->tas.page][reg];
    return 0U;
}

static void mmio_write32(nrf52840_t *s, uint32_t addr, uint32_t val);

static void ppi_fire(nrf52840_t *s, uint32_t ev_addr) {
    if (!s->ppi_chen || s->ppi_depth >= 4U) return;
    s->ppi_depth++;
    for (uint32_t i = 0; i < 20U; i++) {
        if ((s->ppi_chen & (1U << i)) && s->ppi_ch[i][0] == ev_addr && s->ppi_ch[i][1] != 0U) {
            mmio_write32(s, s->ppi_ch[i][1], 1U);
        }
    }
    s->ppi_depth--;
}

static void twim_sync_irq(nrf52840_t *s, int idx) {
    nrf_twim_t *t = &s->twim[idx];
    bool pend = false;
    if ((t->inten & (1U << 1))  && t->ev_stopped)   pend = true;
    if ((t->inten & (1U << 9))  && t->ev_error)     pend = true;
    if ((t->inten & (1U << 18)) && t->ev_suspended) pend = true;
    if ((t->inten & (1U << 19)) && t->ev_rxstarted) pend = true;
    if ((t->inten & (1U << 20)) && t->ev_txstarted) pend = true;
    if ((t->inten & (1U << 23)) && t->ev_lastrx)    pend = true;
    if ((t->inten & (1U << 24)) && t->ev_lasttx)    pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, idx == 0 ? IRQ_TWIM0 : IRQ_TWIM1);
}

static void twim_exec_tx(nrf52840_t *s, int idx) {
    nrf_twim_t *t = &s->twim[idx];
    uint8_t addr = (uint8_t)(t->address & 0x7FU);
    if (addr == 0x48U) {
        if (t->txd_maxcnt >= 2U) {
            uint8_t reg = dma_rd8(s, t->txd_ptr);
            for (uint32_t i = 1; i < t->txd_maxcnt; i++) {
                cs42_write(s, (uint8_t)(reg + (i - 1U)), dma_rd8(s, t->txd_ptr + i));
            }
        } else if (t->txd_maxcnt == 1U) {
            /* Register pointer latch for subsequent write_read */
            s->cs42.reg_ptr = dma_rd8(s, t->txd_ptr);
        }
        t->txd_amount = t->txd_maxcnt;
        t->ev_txstarted = 1U;
        t->ev_lasttx = 1U;
        if (t->shorts & (1U << 7)) { /* LASTTX_STARTRX */
            uint8_t reg = s->cs42.reg_ptr;
            for (uint32_t i = 0; i < t->rxd_maxcnt; i++) {
                dma_wr8(s, t->rxd_ptr + i, cs42_read(s, (uint8_t)(reg + i)));
            }
            t->rxd_amount = t->rxd_maxcnt;
            t->ev_rxstarted = 1U;
            t->ev_lastrx = 1U;
            if (t->shorts & (1U << 12)) t->ev_stopped = 1U;
        } else if (t->shorts & (1U << 9)) { /* LASTTX_STOP */
            t->ev_stopped = 1U;
        }
    } else if (addr == 0x18U) {
        if (t->txd_maxcnt >= 2U) {
            uint8_t reg = dma_rd8(s, t->txd_ptr);
            for (uint32_t i = 1; i < t->txd_maxcnt; i++) {
                tas_write(s, (uint8_t)(reg + (i - 1U)), dma_rd8(s, t->txd_ptr + i));
            }
        } else if (t->txd_maxcnt == 1U) {
            s->tas.regs[0][127] = dma_rd8(s, t->txd_ptr);
        }
        t->txd_amount = t->txd_maxcnt;
        t->ev_txstarted = 1U;
        t->ev_lasttx = 1U;
        if (t->shorts & (1U << 7)) {
            uint8_t reg = s->tas.regs[0][127];
            for (uint32_t i = 0; i < t->rxd_maxcnt; i++) {
                dma_wr8(s, t->rxd_ptr + i, tas_read(s, (uint8_t)(reg + i)));
            }
            t->rxd_amount = t->rxd_maxcnt;
            t->ev_rxstarted = 1U;
            t->ev_lastrx = 1U;
            if (t->shorts & (1U << 12)) t->ev_stopped = 1U;
        } else if (t->shorts & (1U << 9)) {
            t->ev_stopped = 1U;
        }
    } else {
        t->errorsrc |= 2U; /* ANACK */
        t->ev_error = 1U;
        t->ev_stopped = 1U;
    }
    if ((t->shorts & (1U << 8)) && !t->ev_stopped) t->ev_suspended = 1U;
    twim_sync_irq(s, idx);
}

static void twim_exec_rx(nrf52840_t *s, int idx) {
    nrf_twim_t *t = &s->twim[idx];
    uint8_t addr = (uint8_t)(t->address & 0x7FU);
    if (addr == 0x48U) {
        uint8_t reg = s->cs42.reg_ptr;
        for (uint32_t i = 0; i < t->rxd_maxcnt; i++) dma_wr8(s, t->rxd_ptr + i, cs42_read(s, (uint8_t)(reg + i)));
        t->rxd_amount = t->rxd_maxcnt;
        t->ev_rxstarted = 1U;
        t->ev_lastrx = 1U;
        if (t->shorts & (1U << 12)) t->ev_stopped = 1U;
    } else if (addr == 0x18U) {
        uint8_t reg = s->tas.regs[0][127];
        for (uint32_t i = 0; i < t->rxd_maxcnt; i++) dma_wr8(s, t->rxd_ptr + i, tas_read(s, (uint8_t)(reg + i)));
        t->rxd_amount = t->rxd_maxcnt;
        t->ev_rxstarted = 1U;
        t->ev_lastrx = 1U;
        if (t->shorts & (1U << 12)) t->ev_stopped = 1U;
    } else {
        t->errorsrc |= 2U;
        t->ev_error = 1U;
        t->ev_stopped = 1U;
    }
    twim_sync_irq(s, idx);
}

/* =========================================================================
 * PWM -> 8 SP-1 LEDs extractor
 * ========================================================================= */
static void pwm_update_leds(nrf52840_t *s, int idx);

void nrf_refresh_pwm_leds(nrf52840_t *s) {
    for (int i = 0; i < 4; i++) {
        const nrf_pwm_t *p = &s->pwm[i];
        if (p->enable && p->running && p->seq_ptr[p->active_seq & 1U]) {
            pwm_update_leds(s, i);
        }
    }
}

void nrf_update_gpio_leds(nrf52840_t *s) {
    static const uint8_t led_pins[8] = { 29U, 26U, 47U, 46U, 1U, 44U, 0U, 45U };
    for (uint32_t i = 0U; i < 8U; i++) {
        uint8_t pn = led_pins[i];
        bool pwm_driven = false;
        uint8_t br = 0U;
        for (int pi = 0; pi < 4 && !pwm_driven; pi++) {
            const nrf_pwm_t *p = &s->pwm[pi];
            if (!p->enable) continue;
            for (uint32_t ch = 0U; ch < 4U; ch++) {
                uint32_t psel = p->psel_out[ch];
                if (psel == 0xFFFFFFFFU || (psel & 0x80000000U)) continue;
                if ((psel & 0x3FU) == pn) {
                    br = p->duty[ch];
                    pwm_driven = true;
                    break;
                }
            }
        }
        if (!pwm_driven) {
            uint32_t port = (pn >= 32U) ? 1U : 0U;
            uint32_t bit = 1U << (pn & 31U);
            if (s->gpio_dir[port] & bit) {
                br = (s->gpio_out[port] & bit) ? 255U : 0U;
            } else {
                br = 0U;
            }
        }
        s->led_levels[i] = br;
    }
}

static void pwm_sync_irq(nrf52840_t *s, int idx) {
    static const uint32_t pwm_irqs[4] = { IRQ_PWM0, IRQ_PWM1, IRQ_PWM2, IRQ_PWM3 };
    const nrf_pwm_t *p = &s->pwm[idx];
    bool pend = false;
    if ((p->inten & (1U << 1)) && p->ev_stopped)       pend = true;
    if ((p->inten & (1U << 2)) && p->ev_seqstarted[0]) pend = true;
    if ((p->inten & (1U << 3)) && p->ev_seqstarted[1]) pend = true;
    if ((p->inten & (1U << 4)) && p->ev_seqend[0])     pend = true;
    if ((p->inten & (1U << 5)) && p->ev_seqend[1])     pend = true;
    if ((p->inten & (1U << 6)) && p->ev_pwmperiodend)  pend = true;
    if ((p->inten & (1U << 7)) && p->ev_loopsdone)     pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, pwm_irqs[idx]);
}

static uint32_t pwm_calc_seq_cycles(const nrf_pwm_t *p, uint32_t sq) {
    uint32_t top = p->countertop ? p->countertop : 255U;
    uint32_t pre = p->prescaler & 7U;
    uint32_t dec = p->decoder & 3U;
    uint32_t cnt = p->seq_cnt[sq];
    uint32_t steps = (cnt > 0U) ? ((dec == 2U) ? ((cnt + 3U) >> 2) : cnt) : 1U;
    if (steps == 0U) steps = 1U;
    uint64_t cyc = (uint64_t)top * (uint64_t)(1U << (pre + 2U)) * (uint64_t)steps;
    if (cyc < 256ULL) cyc = 256ULL;
    if (cyc > 64000ULL) cyc = 64000ULL;
    return (uint32_t)cyc;
}

static void pwm_update_leds(nrf52840_t *s, int idx) {
    nrf_pwm_t *p = &s->pwm[idx];
    if (!p->enable) {
        for (uint32_t ch = 0U; ch < 4U; ch++) p->duty[ch] = 0U;
        nrf_update_gpio_leds(s);
        return;
    }
    uint32_t sq = p->active_seq & 1U;
    if (!p->seq_ptr[sq] || !p->seq_cnt[sq]) sq = 0U;
    if (p->seq_ptr[sq] && p->seq_cnt[sq]) {
        uint32_t top = p->countertop ? p->countertop : 255U;
        uint32_t dec = p->decoder & 3U;
        for (uint32_t ch = 0; ch < 4U; ch++) {
            uint32_t word_idx = (dec == 2U) ? ch : ((dec == 1U) ? (ch >> 1) : ((dec == 3U && ch < 3U) ? ch : 0U));
            if (word_idx >= p->seq_cnt[sq]) word_idx = 0U;
            uint16_t raw = dma_rd16(s, p->seq_ptr[sq] + word_idx * 2U);
            uint32_t cmp = raw & 0x7FFFU;
            bool falling = (raw & 0x8000U) != 0U;
            uint32_t on_ticks = falling ? cmp : (top > cmp ? top - cmp : 0U);
            if (on_ticks > top) on_ticks = top;
            p->duty[ch] = (uint8_t)((on_ticks * 255U) / top);
        }
    }
    nrf_update_gpio_leds(s);
}

/* =========================================================================
 * SAADC Instant DMA Conversion + IRQ Sync
 * ========================================================================= */
static void saadc_sync_irq(nrf52840_t *s) {
    bool pend = false;
    if ((s->saadc_inten & (1U << 0)) && s->saadc_ev_started) pend = true;
    if ((s->saadc_inten & (1U << 1)) && s->saadc_ev_end)     pend = true;
    if ((s->saadc_inten & (1U << 2)) && s->saadc_ev_done)    pend = true;
    if ((s->saadc_inten & (1U << 3)) && s->saadc_ev_resdone) pend = true;
    if ((s->saadc_inten & (1U << 4)) && s->saadc_ev_caldone) pend = true;
    if ((s->saadc_inten & (1U << 5)) && s->saadc_ev_stopped) pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, IRQ_SAADC);
}

static uint16_t saadc_scale_sample(uint16_t ain_raw, uint32_t ch_cfg, uint32_t res_reg) {
    static const uint32_t gain_num_tab[8] = { 1U, 1U, 1U, 1U, 1U, 1U, 2U, 4U };
    static const uint32_t gain_den_tab[8] = { 6U, 5U, 4U, 3U, 2U, 1U, 1U, 1U };
    uint32_t gain = (ch_cfg >> 8) & 7U;
    uint32_t refsel = (ch_cfg >> 12) & 1U;
    uint32_t ref_mv = refsel ? 825U : 600U;
    uint32_t rbits = 8U + ((res_reg & 3U) * 2U); /* 8, 10, 12, 14 */
    uint32_t max_code = (1U << rbits) - 1U;
    uint64_t num = (uint64_t)ain_raw * 3300ULL * (uint64_t)max_code * (uint64_t)gain_num_tab[gain];
    uint64_t den = 4095ULL * (uint64_t)ref_mv * (uint64_t)gain_den_tab[gain];
    uint64_t scaled = (num + (den >> 1)) / den;
    if (scaled > max_code) scaled = max_code;
    return (uint16_t)scaled;
}

static void saadc_sample_all(nrf52840_t *s) {
    if (!s->saadc_enable || !s->saadc_res_ptr || !s->saadc_res_maxcnt) return;
    uint32_t count = 0U;
    for (uint32_t i = 0; i < 8U && count < s->saadc_res_maxcnt; i++) {
        uint32_t psel = s->saadc_ch_pselp[i] & 0x1FU;
        if (psel == 0U) continue;
        uint16_t ain = (psel <= 8U) ? s->ain_raw[psel] : 0U;
        uint16_t raw = saadc_scale_sample(ain, s->saadc_ch_cfg[i], s->saadc_res);
        dma_wr16(s, s->saadc_res_ptr + count * 2U, raw);
        count++;
    }
    s->saadc_res_amount = count;
    s->saadc_ev_done = 1U;
    s->saadc_ev_resdone = 1U;
    s->saadc_ev_end = 1U;
    saadc_sync_irq(s);
}

static void gpiote_sync_irq(nrf52840_t *s) {
    bool pend = false;
    for (uint32_t i = 0U; i < 8U; i++) {
        if ((s->gpiote_inten & (1U << i)) && s->gpiote_ev_in[i]) pend = true;
    }
    if ((s->gpiote_inten & (1U << 31)) && s->gpiote_ev_port) pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, IRQ_GPIOTE);
}

static void i2s_sync_irq(nrf52840_t *s) {
    bool pend = false;
    if ((s->i2s_inten & (1U << 1)) && s->i2s_ev_rxptrupd) pend = true;
    if ((s->i2s_inten & (1U << 2)) && s->i2s_ev_stopped)  pend = true;
    if ((s->i2s_inten & (1U << 5)) && s->i2s_ev_txptrupd) pend = true;
    if (pend) cm4_set_irq_pending(&s->cpu, IRQ_I2S);
}

/* =========================================================================
 * Generic MMIO Read / Write
 * ========================================================================= */
static uint32_t mmio_read32(nrf52840_t *s, uint32_t addr) {
    uint32_t base = addr & 0xFFFFF000U;
    uint32_t off  = addr & 0x00000FFFU;

    /* FICR (0x10000000) */
    if (base == 0x10000000U) {
        if (off == 0x010U) return 4096U;
        if (off == 0x014U) return 256U;
        if (off == 0x060U) return 0xD0B50001U;
        if (off == 0x064U) return 0x53503130U;
        if (off == 0x0A0U) return 1U;
        if (off == 0x0A4U) return 0x53503101U;
        if (off == 0x0A8U) return 0x0000B8D0U;
        return 0U;
    }
    /* UICR (0x10001000) */
    if (base == 0x10001000U) {
        if (off == 0x20CU) return s->uicr_nfcpins;
        if (off == 0x304U) return s->uicr_regout0;
        return 0xFFFFFFFFU;
    }
    /* GPIO P0 (0x50000504..0x5000077F), P1 (0x50000804..0x50000A7F) */
    if (base == 0x50000000U) {
        int p = (addr >= 0x50000800U) ? 1 : 0;
        uint32_t ro = p ? (off - 0x300U) : off;
        if (ro == 0x504U || ro == 0x508U || ro == 0x50CU) return s->gpio_out[p];
        if (ro == 0x510U) {
            uint32_t ext = s->gpio_ext_in[p] & s->gpio_ext_mask[p];
            uint32_t out_part = s->gpio_out[p] & s->gpio_dir[p];
            uint32_t pull_hi = 0U;
            for (uint32_t b = 0; b < 32U; b++) {
                if (!((s->gpio_dir[p] | s->gpio_ext_mask[p]) & (1U << b))) {
                    if (((s->gpio_cnf[p][b] >> 2) & 3U) == 3U) pull_hi |= (1U << b);
                }
            }
            return out_part | ext | pull_hi;
        }
        if (ro == 0x514U || ro == 0x518U || ro == 0x51CU) return s->gpio_dir[p];
        if (ro == 0x520U) return s->gpio_latch[p];
        if (ro >= 0x700U && ro < 0x780U) return s->gpio_cnf[p][(ro - 0x700U) >> 2];
        return 0U;
    }
    /* CLOCK / POWER (0x40000000) */
    if (base == 0x40000000U) {
        if (off == 0x100U) return s->ev_hfclkstarted;
        if (off == 0x104U) return s->ev_lfclkstarted;
        if (off == 0x11CU) return s->ev_usbdetected;
        if (off == 0x120U) return s->ev_usbremoved;
        if (off == 0x124U) return s->ev_usbpwrrdy;
        if (off == 0x304U || off == 0x308U) return s->clock_inten;
        if (off == 0x400U) return s->resetreas;
        if (off == 0x408U) return s->hfclk_run;
        if (off == 0x40CU) return (s->hfclk_run ? ((1U << 16) | 1U) : 0U);
        if (off == 0x414U) return s->lfclk_run;
        if (off == 0x418U) return (s->lfclk_run ? ((1U << 16) | (s->lfclk_src & 3U)) : 0U);
        if (off == 0x41CU) return s->lfclk_src;
        if (off == 0x438U) return s->usb_vbus ? 3U : 0U; /* VBUSDETECT | OUTPUTRDY */
        if (off == 0x518U) return s->lfclk_src;
        if (off == 0x51CU) return s->gpregret;
        if (off == 0x520U) return s->gpregret2;
        if (off == 0x578U) return s->dcdcen;
        if (off == 0x580U) return s->dcdcen0;
        return 0U;
    }
    /* UARTE0 (0x40002000) / UARTE1 (0x40028000) */
    if (base == 0x40002000U || base == 0x40028000U) {
        nrf_uarte_t *u = &s->uarte[base == 0x40028000U ? 1 : 0];
        if (off == 0x108U) return u->ev_rxdrdy;
        if (off == 0x110U) return u->ev_endrx;
        if (off == 0x11CU) return u->ev_txdrdy;
        if (off == 0x120U) return u->ev_endtx;
        if (off == 0x124U) return u->ev_error;
        if (off == 0x144U) return u->ev_rxto;
        if (off == 0x14CU) return u->ev_rxstarted;
        if (off == 0x150U) return u->ev_txstarted;
        if (off == 0x158U) return u->ev_txstopped;
        if (off == 0x200U) return u->shorts;
        if (off == 0x304U || off == 0x308U) return u->inten;
        if (off == 0x480U) return u->errorsrc;
        if (off == 0x500U) return u->enable;
        if (off == 0x508U) return u->psel_rts;
        if (off == 0x50CU) return u->psel_txd;
        if (off == 0x510U) return u->psel_cts;
        if (off == 0x514U) return u->psel_rxd;
        if (off == 0x524U) return u->baudrate;
        if (off == 0x534U) return u->rxd_ptr;
        if (off == 0x538U) return u->rxd_maxcnt;
        if (off == 0x53CU) return u->rxd_amount;
        if (off == 0x544U) return u->txd_ptr;
        if (off == 0x548U) return u->txd_maxcnt;
        if (off == 0x54CU) return u->txd_amount;
        if (off == 0x56CU) return u->config;
        return 0U;
    }
    /* TWIM0 (0x40003000) / TWIM1 (0x40004000) */
    if (base == 0x40003000U || base == 0x40004000U) {
        nrf_twim_t *t = &s->twim[base == 0x40004000U ? 1 : 0];
        if (off == 0x104U) return t->ev_stopped;
        if (off == 0x124U) return t->ev_error;
        if (off == 0x148U) return t->ev_suspended;
        if (off == 0x14CU) return t->ev_rxstarted;
        if (off == 0x150U) return t->ev_txstarted;
        if (off == 0x15CU) return t->ev_lastrx;
        if (off == 0x160U) return t->ev_lasttx;
        if (off == 0x200U) return t->shorts;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return t->inten;
        if (off == 0x4C4U) return t->errorsrc;
        if (off == 0x500U) return t->enable;
        if (off == 0x508U) return t->psel_scl;
        if (off == 0x50CU) return t->psel_sda;
        if (off == 0x524U) return t->frequency;
        if (off == 0x534U) return t->rxd_ptr;
        if (off == 0x538U) return t->rxd_maxcnt;
        if (off == 0x53CU) return t->rxd_amount;
        if (off == 0x544U) return t->txd_ptr;
        if (off == 0x548U) return t->txd_maxcnt;
        if (off == 0x54CU) return t->txd_amount;
        if (off == 0x588U) return t->address;
        return 0U;
    }
    /* GPIOTE (0x40006000) */
    if (base == 0x40006000U) {
        if (off >= 0x100U && off < 0x120U) return s->gpiote_ev_in[(off - 0x100U) >> 2];
        if (off == 0x17CU) return s->gpiote_ev_port;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return s->gpiote_inten;
        if (off >= 0x510U && off < 0x530U) return s->gpiote_config[(off - 0x510U) >> 2];
        return 0U;
    }
    /* SAADC (0x40007000) */
    if (base == 0x40007000U) {
        if (off == 0x100U) return s->saadc_ev_started;
        if (off == 0x104U) return s->saadc_ev_end;
        if (off == 0x108U) return s->saadc_ev_done;
        if (off == 0x10CU) return s->saadc_ev_resdone;
        if (off == 0x110U) return s->saadc_ev_caldone;
        if (off == 0x114U) return s->saadc_ev_stopped;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return s->saadc_inten;
        if (off == 0x400U) return 0U; /* READY */
        if (off == 0x500U) return s->saadc_enable;
        if (off >= 0x510U && off < 0x590U) {
            uint32_t ch = (off - 0x510U) >> 4;
            uint32_t ro = off & 0xFU;
            if (ro == 0U) return s->saadc_ch_pselp[ch];
            if (ro == 4U) return s->saadc_ch_pseln[ch];
            if (ro == 8U) return s->saadc_ch_cfg[ch];
            return s->saadc_ch_limit[ch];
        }
        if (off == 0x5F0U) return s->saadc_res;
        if (off == 0x5F4U) return s->saadc_oversample;
        if (off == 0x5F8U) return s->saadc_samplerate;
        if (off == 0x62CU) return s->saadc_res_ptr;
        if (off == 0x630U) return s->saadc_res_maxcnt;
        if (off == 0x634U) return s->saadc_res_amount;
        return 0U;
    }
    /* TIMER0..4 */
    int ti = -1;
    if (base == 0x40008000U) ti = 0;
    else if (base == 0x40009000U) ti = 1;
    else if (base == 0x4000A000U) ti = 2;
    else if (base == 0x4001A000U) ti = 3;
    else if (base == 0x4001B000U) ti = 4;
    if (ti >= 0) {
        nrf_timer_t *tm = &s->timer[ti];
        if (off >= 0x140U && off < 0x158U) return tm->ev_cc[(off - 0x140U) >> 2];
        if (off == 0x200U) return tm->shorts;
        if (off == 0x304U || off == 0x308U) return tm->inten;
        if (off == 0x504U) return tm->mode;
        if (off == 0x508U) return tm->bitmode;
        if (off == 0x510U) return tm->prescaler;
        if (off >= 0x540U && off < 0x558U) return tm->cc[(off - 0x540U) >> 2];
        return 0U;
    }
    /* RTC0..2 */
    int ri = -1;
    if (base == 0x4000B000U) ri = 0;
    else if (base == 0x40011000U) ri = 1;
    else if (base == 0x40024000U) ri = 2;
    if (ri >= 0) {
        nrf_rtc_t *rt = &s->rtc[ri];
        if (off == 0x100U) return rt->ev_tick;
        if (off == 0x104U) return rt->ev_ovrflw;
        if (off >= 0x140U && off < 0x150U) return rt->ev_cc[(off - 0x140U) >> 2];
        if (off == 0x304U || off == 0x308U) return rt->inten;
        if (off == 0x344U || off == 0x348U) return rt->evten;
        if (off == 0x504U) return rt->counter & 0x00FFFFFFU;
        if (off == 0x508U) return rt->prescaler;
        if (off >= 0x540U && off < 0x550U) return rt->cc[(off - 0x540U) >> 2];
        return 0U;
    }
    /* RNG (0x4000D000) */
    if (base == 0x4000D000U) {
        if (off == 0x100U) return s->rng_ev_valrdy;
        if (off == 0x508U) {
            uint32_t x = s->rng_state ? s->rng_state : 0xA5A55A5AU;
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            s->rng_state = x;
            return x & 0xFFU;
        }
        return 0U;
    }
    /* WDT (0x40010000) */
    if (base == 0x40010000U) {
        if (off == 0x400U) return s->wdt_run;
        if (off == 0x504U) return s->wdt_crv;
        if (off == 0x508U) return s->wdt_rren;
        if (off == 0x50CU) return s->wdt_config;
        return 0U;
    }
    /* NVMC (0x4001E000) */
    if (base == 0x4001E000U) {
        if (off == 0x400U || off == 0x408U) return 1U; /* always READY */
        if (off == 0x504U) return s->nvmc_config;
        if (off == 0x540U) return s->nvmc_icachecnf;
        return 0U;
    }
    /* PPI (0x4001F000) */
    if (base == 0x4001F000U) {
        if (off == 0x500U || off == 0x504U || off == 0x508U) return s->ppi_chen;
        if (off >= 0x510U && off < 0x5B0U) {
            uint32_t i = (off - 0x510U) >> 3;
            return s->ppi_ch[i][(off >> 2) & 1U];
        }
        return 0U;
    }
    /* PWM0..3 */
    int pi = -1;
    if (base == 0x4001C000U) pi = 0;
    else if (base == 0x40021000U) pi = 1;
    else if (base == 0x40022000U) pi = 2;
    else if (base == 0x4002D000U) pi = 3;
    if (pi >= 0) {
        nrf_pwm_t *p = &s->pwm[pi];
        if (off == 0x104U) return p->ev_stopped;
        if (off == 0x108U) return p->ev_seqstarted[0];
        if (off == 0x10CU) return p->ev_seqstarted[1];
        if (off == 0x110U) return p->ev_seqend[0];
        if (off == 0x114U) return p->ev_seqend[1];
        if (off == 0x118U) return p->ev_pwmperiodend;
        if (off == 0x11CU) return p->ev_loopsdone;
        if (off == 0x200U) return p->shorts;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return p->inten;
        if (off == 0x500U) return p->enable;
        if (off == 0x504U) return p->mode;
        if (off == 0x508U) return p->countertop;
        if (off == 0x50CU) return p->prescaler;
        if (off == 0x510U) return p->decoder;
        if (off == 0x514U) return p->loop;
        if (off == 0x520U) return p->seq_ptr[0];
        if (off == 0x524U) return p->seq_cnt[0];
        if (off == 0x528U) return p->seq_refresh[0];
        if (off == 0x52CU) return p->seq_enddelay[0];
        if (off == 0x540U) return p->seq_ptr[1];
        if (off == 0x544U) return p->seq_cnt[1];
        if (off == 0x548U) return p->seq_refresh[1];
        if (off == 0x54CU) return p->seq_enddelay[1];
        if (off >= 0x560U && off < 0x570U) return p->psel_out[(off - 0x560U) >> 2];
        return 0U;
    }
    /* I2S (0x40025000) */
    if (base == 0x40025000U) {
        if (off == 0x104U) return s->i2s_ev_rxptrupd;
        if (off == 0x108U) return s->i2s_ev_stopped;
        if (off == 0x114U) return s->i2s_ev_txptrupd;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return s->i2s_inten;
        if (off == 0x500U) return s->i2s_enable;
        if (off == 0x504U) return s->i2s_cfg_mode;
        if (off == 0x508U) return s->i2s_cfg_rxen;
        if (off == 0x50CU) return s->i2s_cfg_txen;
        if (off == 0x510U) return s->i2s_cfg_mcken;
        if (off == 0x514U) return s->i2s_cfg_mckfreq;
        if (off == 0x518U) return s->i2s_cfg_ratio;
        if (off == 0x51CU) return s->i2s_cfg_swidth;
        if (off == 0x520U) return s->i2s_cfg_align;
        if (off == 0x524U) return s->i2s_cfg_format;
        if (off == 0x528U) return s->i2s_cfg_channels;
        if (off == 0x538U) return s->i2s_rxd_ptr;
        if (off == 0x540U) return s->i2s_txd_ptr;
        if (off == 0x550U) return s->i2s_maxcnt;
        if (off >= 0x560U && off < 0x574U) return s->i2s_psel[(off - 0x560U) >> 2];
        return 0U;
    }
    /* USBD (0x40027000) */
    if (base == 0x40027000U) {
        if (off == 0x100U) return s->usbd_ev_usbreset;
        if (off == 0x104U) return s->usbd_ev_started;
        if (off >= 0x108U && off < 0x128U) return s->usbd_ev_endepin[(off - 0x108U) >> 2];
        if (off == 0x128U) return s->usbd_ev_ep0datadone;
        if (off == 0x12CU) return s->usbd_ev_endisoin;
        if (off >= 0x130U && off < 0x150U) return s->usbd_ev_endepout[(off - 0x130U) >> 2];
        if (off == 0x150U) return s->usbd_ev_endisoout;
        if (off == 0x154U) return s->usbd_ev_sof;
        if (off == 0x158U) return s->usbd_ev_usbevent;
        if (off == 0x15CU) return s->usbd_ev_ep0setup;
        if (off == 0x160U) return s->usbd_ev_epdata;
        if (off == 0x300U || off == 0x304U || off == 0x308U) return s->usbd_inten;
        if (off == 0x400U) return s->usbd_eventcause;
        if (off == 0x468U) return s->usbd_epstatus;
        if (off == 0x46CU) return s->usbd_epdatastatus;
        if (off == 0x470U) return s->usbd_usbaddr;
        if (off == 0x480U) return s->usbd_bmreqtype;
        if (off == 0x484U) return s->usbd_breq;
        if (off == 0x488U) return s->usbd_wval_l;
        if (off == 0x48CU) return s->usbd_wval_h;
        if (off == 0x490U) return s->usbd_widx_l;
        if (off == 0x494U) return s->usbd_widx_h;
        if (off == 0x498U) return s->usbd_wlen_l;
        if (off == 0x49CU) return s->usbd_wlen_h;
        if (off >= 0x4A0U && off < 0x4C0U) return s->usbd_size_epout[(off - 0x4A0U) >> 2];
        if (off == 0x4C0U) return s->usbd_size_isoout;
        if (off == 0x500U) return s->usbd_enable;
        if (off == 0x504U) return s->usbd_pullup;
        if (off == 0x50CU) return s->usbd_dtoggle;
        if (off == 0x510U) return s->usbd_epinen;
        if (off == 0x514U) return s->usbd_epouten;
        if (off == 0x518U) return s->usbd_epstall;
        if (off == 0x51CU) return s->usbd_isosplit;
        if (off == 0x520U) return s->usbd_framecntr;
        if (off == 0x52CU) return s->usbd_lowpower;
        if (off == 0x530U) return s->usbd_isoinconfig;
        if (off >= 0x600U && off < 0x6A0U) {
            uint32_t ep = (off - 0x600U) / 0x14U;
            uint32_t ro = (off - 0x600U) % 0x14U;
            if (ro == 0U) return s->usbd_epin_ptr[ep];
            if (ro == 4U) return s->usbd_epin_maxcnt[ep];
            if (ro == 8U) return s->usbd_epin_amount[ep];
        }
        if (off == 0x6A0U) return s->usbd_isoin_ptr;
        if (off == 0x6A4U) return s->usbd_isoin_maxcnt;
        if (off == 0x6A8U) return s->usbd_isoin_amount;
        if (off >= 0x700U && off < 0x7A0U) {
            uint32_t ep = (off - 0x700U) / 0x14U;
            uint32_t ro = (off - 0x700U) % 0x14U;
            if (ro == 0U) return s->usbd_epout_ptr[ep];
            if (ro == 4U) return s->usbd_epout_maxcnt[ep];
            if (ro == 8U) return s->usbd_epout_amount[ep];
        }
        if (off == 0x7A0U) return s->usbd_isoout_ptr;
        if (off == 0x7A4U) return s->usbd_isoout_maxcnt;
        if (off == 0x7A8U) return s->usbd_isoout_amount;
        if (off == 0xC1CU) return 0U; /* Errata 199 */
        return 0U;
    }
    /* Errata 171/187 undocumented registers (0x4006E000..0x4006EFFF) */
    if (base == 0x4006E000U) {
        return 0U;
    }
    /* SPIM3 (0x4002F000) */
    if (base == 0x4002F000U) {
        if (off == 0x104U) return s->spim3_ev_stopped;
        if (off == 0x110U) return s->spim3_ev_endrx;
        if (off == 0x118U) return s->spim3_ev_end;
        if (off == 0x120U) return s->spim3_ev_endtx;
        if (off == 0x14CU) return s->spim3_ev_started;
        if (off == 0x304U || off == 0x308U) return s->spim3_inten;
        if (off == 0x500U) return s->spim3_enable;
        if (off == 0x508U) return s->spim3_psel_sck;
        if (off == 0x50CU) return s->spim3_psel_mosi;
        if (off == 0x510U) return s->spim3_psel_miso;
        if (off == 0x514U) return s->spim3_psel_csn;
        if (off == 0x524U) return s->spim3_freq;
        if (off == 0x534U) return s->spim3_rxd_ptr;
        if (off == 0x538U) return s->spim3_rxd_maxcnt;
        if (off == 0x53CU) return s->spim3_rxd_amount;
        if (off == 0x544U) return s->spim3_txd_ptr;
        if (off == 0x548U) return s->spim3_txd_maxcnt;
        if (off == 0x54CU) return s->spim3_txd_amount;
        if (off == 0x554U) return s->spim3_cfg;
        if (off == 0x5C0U) return s->spim3_orc;
        return 0U;
    }

    /* CRYPTOCELL (0x5002A000..0x5002BFFF) */
    if (base == 0x5002A000U) {
        if (off == 0x500U) return s->cryptocell_enable;
        return 0U;
    }
    if (base == 0x5002B000U) {
        return 0U;
    }

    s->unmapped_reads++;
    s->last_unmapped_addr = addr;
    return 0U;
}

static void mmio_write32(nrf52840_t *s, uint32_t addr, uint32_t val) {
    uint32_t base = addr & 0xFFFFF000U;
    uint32_t off  = addr & 0x00000FFFU;

    /* UICR (0x10001000) */
    if (base == 0x10001000U) {
        if (off == 0x20CU && (s->nvmc_config & 3U) == 1U) s->uicr_nfcpins &= val;
        if (off == 0x304U && (s->nvmc_config & 3U) == 1U) s->uicr_regout0 &= val;
        return;
    }
    /* GPIO P0 (0x50000504..0x5000077F), P1 (0x50000804..0x50000A7F) */
    if (base == 0x50000000U) {
        int p = (addr >= 0x50000800U) ? 1 : 0;
        uint32_t ro = p ? (off - 0x300U) : off;
        if (ro == 0x504U) { s->gpio_out[p] = val; if (p == 0) emmc_on_gpio_update(s); nrf_update_gpio_leds(s); }
        else if (ro == 0x508U) { s->gpio_out[p] |= val; if (p == 0) emmc_on_gpio_update(s); nrf_update_gpio_leds(s); }
        else if (ro == 0x50CU) { s->gpio_out[p] &= ~val; if (p == 0) emmc_on_gpio_update(s); nrf_update_gpio_leds(s); }
        else if (ro == 0x514U) { s->gpio_dir[p] = val; nrf_update_gpio_leds(s); }
        else if (ro == 0x518U) { s->gpio_dir[p] |= val; nrf_update_gpio_leds(s); }
        else if (ro == 0x51CU) { s->gpio_dir[p] &= ~val; nrf_update_gpio_leds(s); }
        else if (ro == 0x520U) s->gpio_latch[p] &= ~val;
        else if (ro >= 0x700U && ro < 0x780U) {
            uint32_t pin = (ro - 0x700U) >> 2;
            s->gpio_cnf[p][pin] = val;
            if (val & 1U) s->gpio_dir[p] |= (1U << pin);
            else          s->gpio_dir[p] &= ~(1U << pin);
            nrf_update_gpio_leds(s);
        }
        return;
    }
    /* CLOCK / POWER (0x40000000) */
    if (base == 0x40000000U) {
        if (off == 0x000U && val) { s->hfclk_run = 1U; s->ev_hfclkstarted = 1U; if (s->clock_inten & 1U) cm4_set_irq_pending(&s->cpu, IRQ_POWER_CLOCK); }
        else if (off == 0x004U && val) s->hfclk_run = 0U;
        else if (off == 0x008U && val) { s->lfclk_run = 1U; s->ev_lfclkstarted = 1U; if (s->clock_inten & 2U) cm4_set_irq_pending(&s->cpu, IRQ_POWER_CLOCK); }
        else if (off == 0x00CU && val) s->lfclk_run = 0U;
        else if (off == 0x100U) s->ev_hfclkstarted = val ? 1U : 0U;
        else if (off == 0x104U) s->ev_lfclkstarted = val ? 1U : 0U;
        else if (off == 0x11CU) s->ev_usbdetected = val ? 1U : 0U;
        else if (off == 0x120U) s->ev_usbremoved = val ? 1U : 0U;
        else if (off == 0x124U) s->ev_usbpwrrdy = val ? 1U : 0U;
        else if (off == 0x304U) {
            s->clock_inten |= val;
            if (((s->clock_inten & (1U << 7)) && s->ev_usbdetected) ||
                ((s->clock_inten & (1U << 8)) && s->ev_usbremoved) ||
                ((s->clock_inten & (1U << 9)) && s->ev_usbpwrrdy)) {
                cm4_set_irq_pending(&s->cpu, IRQ_POWER_CLOCK);
            }
        }
        else if (off == 0x308U) s->clock_inten &= ~val;
        else if (off == 0x400U) s->resetreas &= ~val;
        else if (off == 0x500U && (val & 1U)) {
            s->system_off = 1U;
            s->cpu.halt_reason = CM4_HALT_SYSTEMOFF;
        }
        else if (off == 0x518U) s->lfclk_src = val & 3U;
        else if (off == 0x51CU) s->gpregret = val & 0xFFU;
        else if (off == 0x520U) s->gpregret2 = val & 0xFFU;
        else if (off == 0x578U) s->dcdcen = val & 1U;
        else if (off == 0x580U) s->dcdcen0 = val & 1U;
        return;
    }
    /* UARTE0 (CYBT stub) / UARTE1 (TRS MIDI) */
    if (base == 0x40002000U || base == 0x40028000U) {
        int idx = (base == 0x40028000U) ? 1 : 0;
        uint32_t u_base = base;
        nrf_uarte_t *u = &s->uarte[idx];
        if (off == 0x000U && val) {
            u->ev_rxstarted = 1U;
            ppi_fire(s, u_base + 0x14CU);
            uint32_t cnt = 0U;
            while (cnt < u->rxd_maxcnt && u->rx_tail != u->rx_head) {
                dma_wr8(s, u->rxd_ptr + cnt, u->rx_fifo[u->rx_tail]);
                u->rx_tail = (u->rx_tail + 1U) & 63U;
                cnt++;
            }
            u->rxd_amount = cnt;
            if (cnt > 0U) {
                u->ev_rxdrdy = 1U;
                if (cnt == u->rxd_maxcnt) { u->ev_endrx = 1U; ppi_fire(s, u_base + 0x110U); }
            }
        } else if (off == 0x004U && val) {
            u->ev_rxto = 1U;
            ppi_fire(s, u_base + 0x144U);
        } else if (off == 0x008U && val) {
            u->ev_txstarted = 1U;
            u->ev_txdrdy = 1U;
            u->txd_amount = u->txd_maxcnt;
            if (idx == 1) {
                /* TRS Type-A MIDI Out */
                for (uint32_t i = 0; i < u->txd_maxcnt; i++) {
                    midi_push(s, dma_rd8(s, u->txd_ptr + i));
                }
            } else {
                /* UARTE0 WICED-HCI minimal reply if firmware probes READ_LOCAL_BDA (0x19 0x0F 0x00 0x00 0x00) */
                if (u->txd_maxcnt >= 5U && dma_rd8(s, u->txd_ptr) == 0x19U) {
                    uint8_t cmd_lo = dma_rd8(s, u->txd_ptr + 1U);
                    uint8_t cmd_hi = dma_rd8(s, u->txd_ptr + 2U);
                    if (cmd_lo == 0x0FU && cmd_hi == 0x00U) {
                        const uint8_t rep[] = { 0x19, 0x0F, 0x00, 0x07, 0x00, 0x00, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 };
                        for (uint32_t i = 0; i < sizeof(rep); i++) uarte_rx_push(u, rep[i]);
                    }
                }
            }
            /* Schedule brief ENDTX delay so firmware IRQs/timers behave realistically */
            u->tx_pending_cycles = (idx == 1) ? (2048U * (u->txd_maxcnt ? u->txd_maxcnt : 1U)) : 512U;
            ppi_fire(s, u_base + 0x150U); /* EVENTS_TXSTARTED */
        } else if (off == 0x00CU && val) {
            u->ev_txstopped = 1U;
            u->tx_pending_cycles = 0U;
            ppi_fire(s, u_base + 0x158U); /* EVENTS_TXSTOPPED */
            if (u->inten & (1U << 22)) cm4_set_irq_pending(&s->cpu, idx == 0 ? IRQ_UARTE0 : IRQ_UARTE1);
        } else if (off == 0x108U) u->ev_rxdrdy = val ? 1U : 0U;
        else if (off == 0x110U) u->ev_endrx = val ? 1U : 0U;
        else if (off == 0x11CU) u->ev_txdrdy = val ? 1U : 0U;
        else if (off == 0x120U) u->ev_endtx = val ? 1U : 0U;
        else if (off == 0x124U) u->ev_error = val ? 1U : 0U;
        else if (off == 0x144U) u->ev_rxto = val ? 1U : 0U;
        else if (off == 0x14CU) u->ev_rxstarted = val ? 1U : 0U;
        else if (off == 0x150U) u->ev_txstarted = val ? 1U : 0U;
        else if (off == 0x158U) u->ev_txstopped = val ? 1U : 0U;
        else if (off == 0x200U) u->shorts = val;
        else if (off == 0x304U) u->inten |= val;
        else if (off == 0x308U) u->inten &= ~val;
        else if (off == 0x480U) u->errorsrc &= ~val;
        else if (off == 0x500U) u->enable = val;
        else if (off == 0x508U) u->psel_rts = val;
        else if (off == 0x50CU) u->psel_txd = val;
        else if (off == 0x510U) u->psel_cts = val;
        else if (off == 0x514U) u->psel_rxd = val;
        else if (off == 0x524U) u->baudrate = val;
        else if (off == 0x534U) u->rxd_ptr = val;
        else if (off == 0x538U) u->rxd_maxcnt = val;
        else if (off == 0x544U) u->txd_ptr = val;
        else if (off == 0x548U) u->txd_maxcnt = val;
        else if (off == 0x56CU) u->config = val;
        return;
    }
    /* TWIM0 / TWIM1 */
    if (base == 0x40003000U || base == 0x40004000U) {
        int idx = (base == 0x40004000U) ? 1 : 0;
        nrf_twim_t *t = &s->twim[idx];
        if (off == 0x000U && val) twim_exec_rx(s, idx);
        else if (off == 0x008U && val) twim_exec_tx(s, idx);
        else if (off == 0x014U && val) { t->ev_stopped = 1U; twim_sync_irq(s, idx); }
        else if (off == 0x104U) t->ev_stopped = val ? 1U : 0U;
        else if (off == 0x124U) t->ev_error = val ? 1U : 0U;
        else if (off == 0x148U) t->ev_suspended = val ? 1U : 0U;
        else if (off == 0x14CU) t->ev_rxstarted = val ? 1U : 0U;
        else if (off == 0x150U) t->ev_txstarted = val ? 1U : 0U;
        else if (off == 0x15CU) t->ev_lastrx = val ? 1U : 0U;
        else if (off == 0x160U) t->ev_lasttx = val ? 1U : 0U;
        else if (off == 0x200U) t->shorts = val;
        else if (off == 0x300U) { t->inten = val; twim_sync_irq(s, idx); }
        else if (off == 0x304U) { t->inten |= val; twim_sync_irq(s, idx); }
        else if (off == 0x308U) t->inten &= ~val;
        else if (off == 0x4C4U) t->errorsrc &= ~val;
        else if (off == 0x500U) t->enable = val;
        else if (off == 0x508U) t->psel_scl = val;
        else if (off == 0x50CU) t->psel_sda = val;
        else if (off == 0x524U) t->frequency = val;
        else if (off == 0x534U) t->rxd_ptr = val;
        else if (off == 0x538U) t->rxd_maxcnt = val;
        else if (off == 0x544U) t->txd_ptr = val;
        else if (off == 0x548U) t->txd_maxcnt = val;
        else if (off == 0x588U) t->address = val;
        return;
    }
    /* GPIOTE */
    if (base == 0x40006000U) {
        if (off >= 0x100U && off < 0x120U) s->gpiote_ev_in[(off - 0x100U) >> 2] = val ? 1U : 0U;
        else if (off == 0x17CU) s->gpiote_ev_port = val ? 1U : 0U;
        else if (off == 0x300U) { s->gpiote_inten = val; gpiote_sync_irq(s); }
        else if (off == 0x304U) { s->gpiote_inten |= val; gpiote_sync_irq(s); }
        else if (off == 0x308U) s->gpiote_inten &= ~val;
        else if (off >= 0x510U && off < 0x530U) s->gpiote_config[(off - 0x510U) >> 2] = val;
        return;
    }
    /* SAADC */
    if (base == 0x40007000U) {
        if (off == 0x000U && val) { s->saadc_ev_started = 1U; saadc_sync_irq(s); }
        else if (off == 0x004U && val) saadc_sample_all(s);
        else if (off == 0x008U && val) { s->saadc_ev_stopped = 1U; saadc_sync_irq(s); }
        else if (off == 0x00CU && val) { s->saadc_ev_caldone = 1U; saadc_sync_irq(s); }
        else if (off == 0x100U) s->saadc_ev_started = val ? 1U : 0U;
        else if (off == 0x104U) s->saadc_ev_end = val ? 1U : 0U;
        else if (off == 0x108U) s->saadc_ev_done = val ? 1U : 0U;
        else if (off == 0x10CU) s->saadc_ev_resdone = val ? 1U : 0U;
        else if (off == 0x110U) s->saadc_ev_caldone = val ? 1U : 0U;
        else if (off == 0x114U) s->saadc_ev_stopped = val ? 1U : 0U;
        else if (off == 0x300U) { s->saadc_inten = val; saadc_sync_irq(s); }
        else if (off == 0x304U) { s->saadc_inten |= val; saadc_sync_irq(s); }
        else if (off == 0x308U) s->saadc_inten &= ~val;
        else if (off == 0x500U) s->saadc_enable = val;
        else if (off >= 0x510U && off < 0x590U) {
            uint32_t ch = (off - 0x510U) >> 4;
            uint32_t ro = off & 0xFU;
            if (ro == 0U) s->saadc_ch_pselp[ch] = val;
            else if (ro == 4U) s->saadc_ch_pseln[ch] = val;
            else if (ro == 8U) s->saadc_ch_cfg[ch] = val;
            else s->saadc_ch_limit[ch] = val;
        }
        else if (off == 0x5F0U) s->saadc_res = val;
        else if (off == 0x5F4U) s->saadc_oversample = val;
        else if (off == 0x5F8U) s->saadc_samplerate = val;
        else if (off == 0x62CU) s->saadc_res_ptr = val;
        else if (off == 0x630U) s->saadc_res_maxcnt = val;
        return;
    }
    /* TIMER0..4 */
    int ti = -1;
    if (base == 0x40008000U) ti = 0;
    else if (base == 0x40009000U) ti = 1;
    else if (base == 0x4000A000U) ti = 2;
    else if (base == 0x4001A000U) ti = 3;
    else if (base == 0x4001B000U) ti = 4;
    if (ti >= 0) {
        nrf_timer_t *tm = &s->timer[ti];
        if (off == 0x000U && val) tm->running = 1U;
        else if ((off == 0x004U || off == 0x010U) && val) tm->running = 0U;
        else if (off == 0x00CU && val) { tm->counter = 0U; tm->cycle_acc = 0ULL; }
        else if (off >= 0x040U && off < 0x058U && val) tm->cc[(off - 0x040U) >> 2] = tm->counter;
        else if (off >= 0x140U && off < 0x158U) tm->ev_cc[(off - 0x140U) >> 2] = val ? 1U : 0U;
        else if (off == 0x200U) tm->shorts = val;
        else if (off == 0x304U) tm->inten |= val;
        else if (off == 0x308U) tm->inten &= ~val;
        else if (off == 0x504U) tm->mode = val;
        else if (off == 0x508U) tm->bitmode = val;
        else if (off == 0x510U) tm->prescaler = val & 0xFU;
        else if (off >= 0x540U && off < 0x558U) tm->cc[(off - 0x540U) >> 2] = val;
        return;
    }
    /* RTC0..2 */
    int ri = -1;
    if (base == 0x4000B000U) ri = 0;
    else if (base == 0x40011000U) ri = 1;
    else if (base == 0x40024000U) ri = 2;
    if (ri >= 0) {
        nrf_rtc_t *rt = &s->rtc[ri];
        if (off == 0x000U && val) rt->running = 1U;
        else if (off == 0x004U && val) rt->running = 0U;
        else if (off == 0x008U && val) { rt->counter = 0U; rt->cycle_acc = 0ULL; }
        else if (off == 0x100U) rt->ev_tick = val ? 1U : 0U;
        else if (off == 0x104U) rt->ev_ovrflw = val ? 1U : 0U;
        else if (off >= 0x140U && off < 0x150U) rt->ev_cc[(off - 0x140U) >> 2] = val ? 1U : 0U;
        else if (off == 0x304U) rt->inten |= val;
        else if (off == 0x308U) rt->inten &= ~val;
        else if (off == 0x344U) rt->evten |= val;
        else if (off == 0x348U) rt->evten &= ~val;
        else if (off == 0x508U) rt->prescaler = val & 0xFFFU;
        else if (off >= 0x540U && off < 0x550U) rt->cc[(off - 0x540U) >> 2] = val & 0x00FFFFFFU;
        return;
    }
    /* RNG */
    if (base == 0x4000D000U) {
        if (off == 0x000U && val) { s->rng_run = 1U; s->rng_ev_valrdy = 1U; }
        else if (off == 0x004U && val) s->rng_run = 0U;
        else if (off == 0x100U) s->rng_ev_valrdy = val ? 1U : 0U;
        return;
    }
    /* WDT */
    if (base == 0x40010000U) {
        if (off == 0x000U && val) s->wdt_run = 1U;
        else if (off == 0x504U) s->wdt_crv = val;
        else if (off == 0x508U) s->wdt_rren = val;
        else if (off == 0x50CU) s->wdt_config = val;
        else if (off >= 0x600U && off < 0x620U && val == 0x6E524635UL) s->wdt_feeds++;
        return;
    }
    /* NVMC */
    if (base == 0x4001E000U) {
        if (off == 0x504U) s->nvmc_config = val;
        else if (off == 0x508U && (s->nvmc_config & 3U) == 2U) {
            uint32_t page = val & ~0xFFFU;
            if (page + 4096U <= NRF_FLASH_SIZE) {
                for (uint32_t i = 0; i < 4096U; i++) s->flash[page + i] = 0xFFU;
            }
        }
        else if (off == 0x540U) s->nvmc_icachecnf = val;
        return;
    }
    /* PPI */
    if (base == 0x4001F000U) {
        if (off == 0x500U) s->ppi_chen = val;
        else if (off == 0x504U) s->ppi_chen |= val;
        else if (off == 0x508U) s->ppi_chen &= ~val;
        else if (off >= 0x510U && off < 0x5B0U) {
            uint32_t i = (off - 0x510U) >> 3;
            s->ppi_ch[i][(off >> 2) & 1U] = val;
        }
        return;
    }
    /* PWM0..3 */
    int pi = -1;
    if (base == 0x4001C000U) pi = 0;
    else if (base == 0x40021000U) pi = 1;
    else if (base == 0x40022000U) pi = 2;
    else if (base == 0x4002D000U) pi = 3;
    if (pi >= 0) {
        nrf_pwm_t *p = &s->pwm[pi];
        if (off == 0x004U && val) {
            p->running = 0U;
            p->seq_pending_cycles = 0U;
            p->ev_stopped = 1U;
            pwm_sync_irq(s, pi);
        } else if ((off == 0x008U || off == 0x00CU) && val) {
            uint32_t sq = (off == 0x00CU) ? 1U : 0U;
            p->ev_seqstarted[sq] = 1U;
            p->active_seq = (uint8_t)sq;
            p->running = 1U;
            p->loop_rem = p->loop;
            p->seq_pending_cycles = pwm_calc_seq_cycles(p, sq);
            pwm_update_leds(s, pi);
            pwm_sync_irq(s, pi);
        } else if (off == 0x010U && val) {
            pwm_update_leds(s, pi);
            pwm_sync_irq(s, pi);
        }
        else if (off == 0x104U) p->ev_stopped = val ? 1U : 0U;
        else if (off == 0x108U) p->ev_seqstarted[0] = val ? 1U : 0U;
        else if (off == 0x10CU) p->ev_seqstarted[1] = val ? 1U : 0U;
        else if (off == 0x110U) p->ev_seqend[0] = val ? 1U : 0U;
        else if (off == 0x114U) p->ev_seqend[1] = val ? 1U : 0U;
        else if (off == 0x118U) p->ev_pwmperiodend = val ? 1U : 0U;
        else if (off == 0x11CU) p->ev_loopsdone = val ? 1U : 0U;
        else if (off == 0x200U) p->shorts = val;
        else if (off == 0x300U) { p->inten = val; pwm_sync_irq(s, pi); }
        else if (off == 0x304U) { p->inten |= val; pwm_sync_irq(s, pi); }
        else if (off == 0x308U) p->inten &= ~val;
        else if (off == 0x500U) {
            p->enable = val;
            if (!val) { p->running = 0U; p->seq_pending_cycles = 0U; }
            pwm_update_leds(s, pi);
        }
        else if (off == 0x504U) p->mode = val;
        else if (off == 0x508U) p->countertop = val;
        else if (off == 0x50CU) p->prescaler = val;
        else if (off == 0x510U) p->decoder = val;
        else if (off == 0x514U) p->loop = val;
        else if (off == 0x520U) p->seq_ptr[0] = val;
        else if (off == 0x524U) p->seq_cnt[0] = val;
        else if (off == 0x528U) p->seq_refresh[0] = val;
        else if (off == 0x52CU) p->seq_enddelay[0] = val;
        else if (off == 0x540U) p->seq_ptr[1] = val;
        else if (off == 0x544U) p->seq_cnt[1] = val;
        else if (off == 0x548U) p->seq_refresh[1] = val;
        else if (off == 0x54CU) p->seq_enddelay[1] = val;
        else if (off >= 0x560U && off < 0x570U) p->psel_out[(off - 0x560U) >> 2] = val;
        return;
    }
    /* I2S */
    if (base == 0x40025000U) {
        if (off == 0x000U && val) {
            s->i2s_running = 1U;
            s->i2s_cycle_acc = 0ULL;
            s->i2s_sample_pos = 0U;
            s->i2s_next_tx_ptr = s->i2s_txd_ptr;
            if (s->i2s_cfg_txen) s->i2s_ev_txptrupd = 1U;
            if (s->i2s_cfg_rxen) s->i2s_ev_rxptrupd = 1U;
            i2s_sync_irq(s);
        } else if (off == 0x004U && val) {
            s->i2s_running = 0U;
            s->i2s_ev_stopped = 1U;
            i2s_sync_irq(s);
        }
        else if (off == 0x104U) s->i2s_ev_rxptrupd = val ? 1U : 0U;
        else if (off == 0x108U) s->i2s_ev_stopped = val ? 1U : 0U;
        else if (off == 0x114U) s->i2s_ev_txptrupd = val ? 1U : 0U;
        else if (off == 0x300U) { s->i2s_inten = val; i2s_sync_irq(s); }
        else if (off == 0x304U) { s->i2s_inten |= val; i2s_sync_irq(s); }
        else if (off == 0x308U) s->i2s_inten &= ~val;
        else if (off == 0x500U) s->i2s_enable = val;
        else if (off == 0x504U) s->i2s_cfg_mode = val;
        else if (off == 0x508U) s->i2s_cfg_rxen = val;
        else if (off == 0x50CU) s->i2s_cfg_txen = val;
        else if (off == 0x510U) s->i2s_cfg_mcken = val;
        else if (off == 0x514U) s->i2s_cfg_mckfreq = val;
        else if (off == 0x518U) s->i2s_cfg_ratio = val;
        else if (off == 0x51CU) s->i2s_cfg_swidth = val;
        else if (off == 0x520U) s->i2s_cfg_align = val;
        else if (off == 0x524U) s->i2s_cfg_format = val;
        else if (off == 0x528U) s->i2s_cfg_channels = val;
        else if (off == 0x538U) s->i2s_rxd_ptr = val;
        else if (off == 0x540U) {
            s->i2s_next_tx_ptr = val;
            if (!s->i2s_running) s->i2s_txd_ptr = val;
        }
        else if (off == 0x550U) s->i2s_maxcnt = val;
        else if (off >= 0x560U && off < 0x574U) s->i2s_psel[(off - 0x560U) >> 2] = val;
        return;
    }
    /* USBD (0x40027000) */
    if (base == 0x40027000U) {
        if (off >= 0x004U && off < 0x024U && val) {
            usbh_handle_epin_start(s, (off - 0x004U) >> 2);
        } else if (off == 0x024U && val) {
            /* TASKS_STARTISOIN (UAC1 10.14 feedback OR UAC IN audio packet) */
            if ((s->usbd_isoin_maxcnt == 3U || s->usbd_isoin_maxcnt == 4U) && s->usbd_isoin_maxcnt >= 3U) {
                s->usbh_last_fb_10_14 = (uint32_t)dma_rd8(s, s->usbd_isoin_ptr) |
                                        ((uint32_t)dma_rd8(s, s->usbd_isoin_ptr + 1U) << 8) |
                                        ((uint32_t)dma_rd8(s, s->usbd_isoin_ptr + 2U) << 16);
            } else if (s->usbh_has_uac_in && s->usbd_isoin_maxcnt >= 16U) {
                s->usbh_isoin_packets++;
                if (s->audio_cb && (!s->i2s_running || s->i2s_blocks_sent == 0U)) {
                    uint32_t frames = s->usbd_isoin_maxcnt / 4U;
                    for (uint32_t f = 0U; f < frames; f++) {
                        uint16_t ul = dma_rd16(s, s->usbd_isoin_ptr + f * 4U);
                        uint16_t ur = dma_rd16(s, s->usbd_isoin_ptr + f * 4U + 2U);
                        float fl = (float)(int16_t)ul * (1.0f / 32768.0f);
                        float fr = (float)(int16_t)ur * (1.0f / 32768.0f);
                        s->audio_cb(s->audio_ctx, fl, fr);
                    }
                }
            }
            s->usbd_isoin_amount = s->usbd_isoin_maxcnt;
            s->usbd_ev_endisoin = 1U;
            usbd_sync_irq(s);
        } else if (off >= 0x028U && off < 0x048U && val) {
            uint32_t ep = (off - 0x028U) >> 2;
            if (ep == 0U) {
                uint32_t n = s->usbd_epout_maxcnt[0];
                if (s->usbh_ep0_want < n) n = s->usbh_ep0_want;
                if (n > sizeof(s->usbh_ep0_out_buf)) n = (uint32_t)sizeof(s->usbh_ep0_out_buf);
                for (uint32_t i = 0U; i < n; i++) {
                    dma_wr8(s, s->usbd_epout_ptr[0] + i, s->usbh_ep0_out_buf[i]);
                }
                s->usbd_epout_amount[0] = n;
                s->usbd_ev_endepout[0] = 1U;
                s->usbd_ev_ep0datadone = 1U;
            } else {
                if (s->usbh_has_cdc && ep == s->usbh_cdc_out_ep) {
                    uint32_t n = s->usbd_epout_maxcnt[ep];
                    if (s->usbd_cdc_out_len < n) n = s->usbd_cdc_out_len;
                    for (uint32_t i = 0U; i < n; i++) {
                        dma_wr8(s, s->usbd_epout_ptr[ep] + i, s->usbd_cdc_out_pkt[i]);
                    }
                    s->usbd_epout_amount[ep] = n;
                    s->usbd_cdc_out_len = 0U;
                    s->usbd_size_epout[ep] = 0U;
                } else if (s->usbh_has_msc && ep == s->usbh_msc_out_ep) {
                    uint32_t n = s->usbd_epout_maxcnt[ep];
                    if (s->usbh_msc_rx_len < n) n = s->usbh_msc_rx_len;
                    for (uint32_t i = 0U; i < n; i++) {
                        dma_wr8(s, s->usbd_epout_ptr[ep] + i, s->usbh_msc_rx_pkt[i]);
                    }
                    s->usbd_epout_amount[ep] = n;
                    s->usbh_msc_rx_len = 0U;
                    s->usbd_size_epout[ep] = 0U;
                } else {
                    s->usbd_epout_amount[ep] = s->usbd_epout_maxcnt[ep];
                }
                s->usbd_ev_endepout[ep] = 1U;
            }
            usbd_sync_irq(s);
        } else if (off == 0x048U && val) {
            /* TASKS_STARTISOOUT (UAC1/UAC2 1 ms PCM audio packet) */
            uint32_t sz = s->usbd_size_isoout & 0xFFFFU;
            uint32_t n = (s->usbd_isoout_maxcnt < sz) ? s->usbd_isoout_maxcnt : sz;
            for (uint32_t i = 0; i < n && i < sizeof(s->usbh_isoout_buf); i++) {
                dma_wr8(s, s->usbd_isoout_ptr + i, s->usbh_isoout_buf[i]);
            }
            s->usbd_isoout_amount = n;
            s->usbd_ev_endisoout = 1U;
            usbd_sync_irq(s);
        } else if (off == 0x04CU && val) {
            s->usbd_ev_ep0datadone = 1U;
            usbd_sync_irq(s);
        } else if (off == 0x050U && val) {
            /* TASKS_EP0STATUS */
            usbh_handle_ep0_status(s);
        } else if (off == 0x054U && val) {
            /* TASKS_EP0STALL */
            s->usbh_wait_status = 0U;
            s->usbh_ep0_in_active = 0U;
            if (s->usbh_state == 6U) {
                s->usbh_set_if_step++;
                if (s->usbh_set_if_step >= 4U) s->usbh_state = 7U;
            }
        }
        else if (off == 0x100U) s->usbd_ev_usbreset = val ? 1U : 0U;
        else if (off == 0x104U) s->usbd_ev_started = val ? 1U : 0U;
        else if (off >= 0x108U && off < 0x128U) s->usbd_ev_endepin[(off - 0x108U) >> 2] = val ? 1U : 0U;
        else if (off == 0x128U) s->usbd_ev_ep0datadone = val ? 1U : 0U;
        else if (off == 0x12CU) s->usbd_ev_endisoin = val ? 1U : 0U;
        else if (off >= 0x130U && off < 0x150U) s->usbd_ev_endepout[(off - 0x130U) >> 2] = val ? 1U : 0U;
        else if (off == 0x150U) s->usbd_ev_endisoout = val ? 1U : 0U;
        else if (off == 0x154U) s->usbd_ev_sof = val ? 1U : 0U;
        else if (off == 0x158U) s->usbd_ev_usbevent = val ? 1U : 0U;
        else if (off == 0x15CU) s->usbd_ev_ep0setup = val ? 1U : 0U;
        else if (off == 0x160U) s->usbd_ev_epdata = val ? 1U : 0U;
        else if (off == 0x300U) s->usbd_inten = val;
        else if (off == 0x304U) s->usbd_inten |= val;
        else if (off == 0x308U) s->usbd_inten &= ~val;
        else if (off == 0x400U) s->usbd_eventcause &= ~val;
        else if (off == 0x468U) s->usbd_epstatus &= ~val;
        else if (off == 0x46CU) s->usbd_epdatastatus &= ~val;
        else if (off >= 0x4A0U && off < 0x4C0U) s->usbd_size_epout[(off - 0x4A0U) >> 2] = val;
        else if (off == 0x500U) {
            s->usbd_enable = val;
            if (val & 1U) {
                s->usbd_eventcause |= (1U << 11); /* READY */
                s->usbd_ev_usbevent = 1U;
                usbd_sync_irq(s);
            } else {
                s->usbh_state = 0U;
                s->usbh_wait_status = 0U;
            }
        }
        else if (off == 0x504U) {
            s->usbd_pullup = val;
            if (!val) { s->usbh_state = 0U; s->usbh_wait_status = 0U; }
        }
        else if (off == 0x50CU) s->usbd_dtoggle = val;
        else if (off == 0x510U) s->usbd_epinen = val;
        else if (off == 0x514U) s->usbd_epouten = val;
        else if (off == 0x518U) s->usbd_epstall = val;
        else if (off == 0x51CU) s->usbd_isosplit = val;
        else if (off == 0x52CU) s->usbd_lowpower = val;
        else if (off == 0x530U) s->usbd_isoinconfig = val;
        else if (off >= 0x600U && off < 0x6A0U) {
            uint32_t ep = (off - 0x600U) / 0x14U;
            uint32_t ro = (off - 0x600U) % 0x14U;
            if (ro == 0U) s->usbd_epin_ptr[ep] = val;
            else if (ro == 4U) s->usbd_epin_maxcnt[ep] = val;
        }
        else if (off == 0x6A0U) s->usbd_isoin_ptr = val;
        else if (off == 0x6A4U) s->usbd_isoin_maxcnt = val;
        else if (off >= 0x700U && off < 0x7A0U) {
            uint32_t ep = (off - 0x700U) / 0x14U;
            uint32_t ro = (off - 0x700U) % 0x14U;
            if (ro == 0U) s->usbd_epout_ptr[ep] = val;
            else if (ro == 4U) s->usbd_epout_maxcnt[ep] = val;
        }
        else if (off == 0x7A0U) s->usbd_isoout_ptr = val;
        else if (off == 0x7A4U) s->usbd_isoout_maxcnt = val;
        /* Ignore Errata 199 (0xC1C) cleanly */
        return;
    }
    /* Errata 171/187 undocumented registers (0x4006E000..0x4006EFFF) */
    if (base == 0x4006E000U) {
        return;
    }
    /* SPIM3 */
    if (base == 0x4002F000U) {
        if (off == 0x010U && val) {
            if (s->emmc_data_mode >= 1U && s->emmc_data_mode <= 3U && s->spim3_rxd_maxcnt >= 514U) {
                uint8_t blk[512];
                if (s->emmc_data_mode == 3U) {
                    emmc_fill_ext_csd(s, blk);
                } else {
                    emmc_read_block(s, s->emmc_cur_lba, blk);
                }
                uint16_t crc = emmc_crc16_calc(blk, 512U);
                for (uint32_t i = 0; i < 512U; i++) dma_wr8(s, s->spim3_rxd_ptr + i, blk[i]);
                dma_wr8(s, s->spim3_rxd_ptr + 512U, (uint8_t)(crc >> 8));
                dma_wr8(s, s->spim3_rxd_ptr + 513U, (uint8_t)(crc & 0xFFU));
                for (uint32_t i = 514U; i < s->spim3_rxd_maxcnt; i++) dma_wr8(s, s->spim3_rxd_ptr + i, 0xFFU);
                if (s->emmc_data_mode == 2U) {
                    s->emmc_cur_lba++;
                    s->emmc_blocks_read++;
                    s->emmc_dat0_start_sent = 0U;
                    s->emmc_dat0_nac = 2U;
                    s->emmc_dat0_bit_len = 0U;
                    nrf_set_ext_pin(s, 0U, 7U, true);
                } else {
                    if (s->emmc_data_mode == 1U) s->emmc_blocks_read++;
                    s->emmc_data_mode = 0U;
                    s->emmc_dat0_start_sent = 0U;
                    s->emmc_dat0_bit_len = 0U;
                    nrf_set_ext_pin(s, 0U, 7U, true);
                }
            } else if ((s->emmc_data_mode == 4U || s->emmc_data_mode == 5U) && s->spim3_txd_maxcnt >= 513U) {
                uint8_t blk[512];
                for (uint32_t i = 0; i < 512U; i++) blk[i] = dma_rd8(s, s->spim3_txd_ptr + 1U + i);
                emmc_write_block(s, s->emmc_cur_lba, blk);
                s->emmc_wr_state = 2U;
                s->emmc_wr_status_pos = 0U;
                if (s->emmc_data_mode == 5U) {
                    s->emmc_cur_lba++;
                    if (s->emmc_blk_cnt > 0U) {
                        s->emmc_blk_cnt--;
                        if (s->emmc_blk_cnt == 0U) s->emmc_data_mode = 0U;
                    }
                } else {
                    s->emmc_data_mode = 0U;
                }
                for (uint32_t i = 0; i < s->spim3_rxd_maxcnt; i++) dma_wr8(s, s->spim3_rxd_ptr + i, 0xE5U);
            } else {
                for (uint32_t i = 0; i < s->spim3_rxd_maxcnt; i++) dma_wr8(s, s->spim3_rxd_ptr + i, 0xFFU);
            }
            s->spim3_rxd_amount = s->spim3_rxd_maxcnt;
            s->spim3_txd_amount = s->spim3_txd_maxcnt;
            s->spim3_ev_started = 1U;
            s->spim3_pending_cycles = 128U; /* ~2 us realistic EasyDMA completion */
        } else if (off == 0x014U && val) {
            s->spim3_ev_stopped = 1U;
            s->spim3_pending_cycles = 0U;
        }
        else if (off == 0x104U) s->spim3_ev_stopped = val ? 1U : 0U;
        else if (off == 0x110U) s->spim3_ev_endrx = val ? 1U : 0U;
        else if (off == 0x118U) s->spim3_ev_end = val ? 1U : 0U;
        else if (off == 0x120U) s->spim3_ev_endtx = val ? 1U : 0U;
        else if (off == 0x14CU) s->spim3_ev_started = val ? 1U : 0U;
        else if (off == 0x304U) s->spim3_inten |= val;
        else if (off == 0x308U) s->spim3_inten &= ~val;
        else if (off == 0x500U) s->spim3_enable = val;
        else if (off == 0x508U) s->spim3_psel_sck = val;
        else if (off == 0x50CU) s->spim3_psel_mosi = val;
        else if (off == 0x510U) s->spim3_psel_miso = val;
        else if (off == 0x514U) s->spim3_psel_csn = val;
        else if (off == 0x524U) s->spim3_freq = val;
        else if (off == 0x534U) s->spim3_rxd_ptr = val;
        else if (off == 0x538U) s->spim3_rxd_maxcnt = val;
        else if (off == 0x544U) s->spim3_txd_ptr = val;
        else if (off == 0x548U) s->spim3_txd_maxcnt = val;
        else if (off == 0x554U) s->spim3_cfg = val;
        else if (off == 0x5C0U) s->spim3_orc = val;
        return;
    }

    /* CRYPTOCELL (0x5002A000..0x5002BFFF) */
    if (base == 0x5002A000U) {
        if (off == 0x500U) s->cryptocell_enable = val;
        return;
    }
    if (base == 0x5002B000U) {
        return;
    }

    s->unmapped_writes++;
    s->last_unmapped_addr = addr;
}

static uint32_t bus_read(void *ctx, uint32_t addr, uint32_t size) {
    nrf52840_t *s = (nrf52840_t *)ctx;
    if (addr >= 0xE0000000U) return cm4_ppb_read(&s->cpu, addr, size);
    if (addr < NRF_FLASH_SIZE) {
        uint32_t v = 0U;
        for (uint32_t i = 0; i < size && addr + i < NRF_FLASH_SIZE; i++) v |= ((uint32_t)s->flash[addr + i] << (i * 8U));
        return v;
    }
    if (addr >= NRF_SRAM_BASE && addr < NRF_SRAM_BASE + NRF_SRAM_SIZE) {
        uint32_t o = addr - NRF_SRAM_BASE;
        uint32_t v = 0U;
        for (uint32_t i = 0; i < size && o + i < NRF_SRAM_SIZE; i++) v |= ((uint32_t)s->sram[o + i] << (i * 8U));
        return v;
    }
    uint32_t w = mmio_read32(s, addr & ~3U);
    uint32_t sh = (addr & 3U) * 8U;
    if (size == 1U) return (w >> sh) & 0xFFU;
    if (size == 2U) return (w >> sh) & 0xFFFFU;
    return w;
}

static void bus_write(void *ctx, uint32_t addr, uint32_t val, uint32_t size) {
    nrf52840_t *s = (nrf52840_t *)ctx;
    if (addr >= 0xE0000000U) { cm4_ppb_write(&s->cpu, addr, val, size); return; }
    if (addr >= NRF_SRAM_BASE && addr < NRF_SRAM_BASE + NRF_SRAM_SIZE) {
        uint32_t o = addr - NRF_SRAM_BASE;
        for (uint32_t i = 0; i < size && o + i < NRF_SRAM_SIZE; i++) {
            s->sram[o + i] = (uint8_t)((val >> (i * 8U)) & 0xFFU);
            cm4_mark_sram_page(&s->cpu, o + i);
        }
        return;
    }
    if (addr < NRF_FLASH_SIZE) {
        if ((s->nvmc_config & 3U) == 1U) {
            for (uint32_t i = 0; i < size && addr + i < NRF_FLASH_SIZE; i++) s->flash[addr + i] &= (uint8_t)((val >> (i * 8U)) & 0xFFU);
        }
        return;
    }
    mmio_write32(s, addr & ~3U, val);
}

/* =========================================================================
 * Peripheral Ticking (batched every ~64 CPU cycles for speed)
 * ========================================================================= */
static void tick_peripherals(nrf52840_t *s, uint32_t cyc) {
    /* SPIM3 EasyDMA completion */
    if (s->spim3_pending_cycles > 0U) {
        if (cyc >= s->spim3_pending_cycles) {
            s->spim3_pending_cycles = 0U;
            s->spim3_ev_endrx = 1U;
            s->spim3_ev_endtx = 1U;
            s->spim3_ev_end   = 1U;
            if (s->spim3_inten & (1U << 6)) cm4_set_irq_pending(&s->cpu, IRQ_SPIM3);
        } else {
            s->spim3_pending_cycles -= cyc;
        }
    }

    /* Virtual USB Host enumeration & 1 ms SOF */
    usbh_tick(s, cyc);

    /* UARTE TX completion timers */
    for (int i = 0; i < 2; i++) {
        nrf_uarte_t *u = &s->uarte[i];
        if (u->tx_pending_cycles > 0U) {
            if (cyc >= u->tx_pending_cycles) {
                u->tx_pending_cycles = 0U;
                u->ev_endtx = 1U;
                ppi_fire(s, (i == 0 ? 0x40002000U : 0x40028000U) + 0x120U);
                if (u->inten & (1U << 8)) cm4_set_irq_pending(&s->cpu, i == 0 ? IRQ_UARTE0 : IRQ_UARTE1);
            } else {
                u->tx_pending_cycles -= cyc;
            }
        }
    }

    /* TIMER0..4 */
    static const uint32_t t_irqs[5] = { IRQ_TIMER0, IRQ_TIMER1, IRQ_TIMER2, IRQ_TIMER3, IRQ_TIMER4 };
    static const uint32_t t_bases[5] = { 0x40008000U, 0x40009000U, 0x4000A000U, 0x4001A000U, 0x4001B000U };
    for (int i = 0; i < 5; i++) {
        nrf_timer_t *tm = &s->timer[i];
        if (!tm->running) continue;
        /* Base timer clock 16 MHz = 64 MHz / 4 -> shift = prescaler + 2 */
        uint32_t div = 1U << (tm->prescaler + 2U);
        tm->cycle_acc += cyc;
        uint32_t ticks = (uint32_t)(tm->cycle_acc / div);
        if (ticks == 0U) continue;
        tm->cycle_acc -= (uint64_t)ticks * div;
        uint32_t old = tm->counter;
        uint32_t mask = (tm->bitmode == 0U) ? 0xFFFFU : (tm->bitmode == 1U ? 0xFFU : (tm->bitmode == 2U ? 0xFFFFFFU : 0xFFFFFFFFU));
        uint32_t nw = (old + ticks) & mask;
        for (int cc = 0; cc < 6; cc++) {
            uint32_t target = tm->cc[cc] & mask;
            bool hit = (old < nw) ? (target > old && target <= nw) : (target > old || target <= nw);
            if (hit) {
                tm->ev_cc[cc] = 1U;
                ppi_fire(s, t_bases[i] + 0x140U + (uint32_t)(cc * 4));
                if (tm->shorts & (1U << cc)) nw = 0U;
                if (tm->shorts & (1U << (cc + 8))) tm->running = 0U;
                if (tm->inten & (1U << (16 + cc))) cm4_set_irq_pending(&s->cpu, t_irqs[i]);
            }
        }
        tm->counter = nw;
    }

    /* RTC0..2 (32.768 kHz LFCLK -> 64 MHz / 32768 ≈ 1953.125 cycles/tick) */
    static const uint32_t r_irqs[3] = { IRQ_RTC0, IRQ_RTC1, IRQ_RTC2 };
    static const uint32_t r_bases[3] = { 0x4000B000U, 0x40011000U, 0x40024000U };
    for (int i = 0; i < 3; i++) {
        nrf_rtc_t *rt = &s->rtc[i];
        if (!rt->running) continue;
        uint32_t div = (rt->prescaler + 1U) * 1953U;
        rt->cycle_acc += cyc;
        if (rt->cycle_acc < div) continue;
        uint32_t ticks = (uint32_t)(rt->cycle_acc / div);
        rt->cycle_acc -= (uint64_t)ticks * div;
        uint32_t old = rt->counter;
        uint32_t nw = (old + ticks) & 0x00FFFFFFU;
        rt->counter = nw;
        rt->ev_tick = 1U;
        if (rt->evten & 1U) ppi_fire(s, r_bases[i] + 0x100U);
        if (rt->inten & 1U) cm4_set_irq_pending(&s->cpu, r_irqs[i]);
        for (int cc = 0; cc < 4; cc++) {
            uint32_t tgt = rt->cc[cc] & 0x00FFFFFFU;
            bool hit = (old < nw) ? (tgt > old && tgt <= nw) : (tgt > old || tgt <= nw);
            if (hit) {
                rt->ev_cc[cc] = 1U;
                if (rt->evten & (1U << (16 + cc))) ppi_fire(s, r_bases[i] + 0x140U + (uint32_t)(cc * 4));
                if (rt->inten & (1U << (16 + cc))) cm4_set_irq_pending(&s->cpu, r_irqs[i]);
            }
        }
    }

    /* PWM0..3 sequence & SHORTS completion timers */
    for (int i = 0; i < 4; i++) {
        nrf_pwm_t *p = &s->pwm[i];
        if (!p->enable || !p->running || p->seq_pending_cycles == 0U) continue;
        if (cyc >= p->seq_pending_cycles) {
            p->seq_pending_cycles = 0U;
            uint32_t sq = p->active_seq & 1U;
            p->ev_seqend[sq] = 1U;
            p->ev_pwmperiodend = 1U;
            pwm_update_leds(s, i);
            if (p->loop > 0U) {
                if (p->loop_rem > 1U) {
                    p->loop_rem--;
                    if (p->seq_ptr[sq ^ 1U] && p->seq_cnt[sq ^ 1U]) p->active_seq = (uint8_t)(sq ^ 1U);
                    p->ev_seqstarted[p->active_seq] = 1U;
                    p->seq_pending_cycles = pwm_calc_seq_cycles(p, p->active_seq);
                } else {
                    p->ev_loopsdone = 1U;
                    if (p->shorts & (1U << 4)) { /* LOOPSDONE_STOP */
                        p->running = 0U;
                        p->ev_stopped = 1U;
                    } else if (p->shorts & (1U << 2)) { /* LOOPSDONE_SEQSTART0 */
                        p->active_seq = 0U;
                        p->loop_rem = p->loop;
                        p->ev_seqstarted[0] = 1U;
                        p->seq_pending_cycles = pwm_calc_seq_cycles(p, 0U);
                    } else if (p->shorts & (1U << 3)) { /* LOOPSDONE_SEQSTART1 */
                        p->active_seq = 1U;
                        p->loop_rem = p->loop;
                        p->ev_seqstarted[1] = 1U;
                        p->seq_pending_cycles = pwm_calc_seq_cycles(p, 1U);
                    }
                }
            } else if (p->shorts & (1U << sq)) { /* SEQENDn_STOP */
                p->running = 0U;
                p->ev_stopped = 1U;
            }
            pwm_sync_irq(s, i);
        } else {
            p->seq_pending_cycles -= cyc;
        }
    }

    /* I2S EasyDMA (48,000 Hz stereo -> 4000 / 3 ≈ 1333.333 CPU cycles per stereo frame) */
    uint32_t min_cnt = (s->i2s_cfg_swidth == 2U) ? 2U : 1U;
    if (s->i2s_running && s->i2s_enable && s->i2s_cfg_txen && s->i2s_maxcnt >= min_cnt) {
        s->i2s_cycle_acc += (uint64_t)cyc * 3ULL;
        uint32_t frames_per_blk = (s->i2s_cfg_swidth == 2U) ? (s->i2s_maxcnt >> 1) : s->i2s_maxcnt;
        if (frames_per_blk == 0U) frames_per_blk = 1U;
        while (s->i2s_cycle_acc >= 4000ULL) {
            s->i2s_cycle_acc -= 4000ULL;
            if (s->audio_cb && s->i2s_txd_ptr) {
                float fl, fr;
                if (s->i2s_cfg_swidth == 2U) {
                    /* nRF52840 PS 6.13.4.2: 24-bit signed in bits[23:0] of 32-bit word */
                    uint32_t widx = s->i2s_sample_pos * 2U;
                    uint32_t wl = sram_rd32(s, s->i2s_txd_ptr + widx * 4U);
                    uint32_t wr = sram_rd32(s, s->i2s_txd_ptr + (widx + 1U) * 4U);
                    int32_t sl = ((int32_t)(wl << 8)) >> 8;
                    int32_t sr = ((int32_t)(wr << 8)) >> 8;
                    fl = (float)sl * (1.0f / 8388608.0f);
                    fr = (float)sr * (1.0f / 8388608.0f);
                } else {
                    /* 16-bit packed stereo (2 samples per 32-bit word) */
                    uint32_t pw = sram_rd32(s, s->i2s_txd_ptr + s->i2s_sample_pos * 4U);
                    fl = (float)(int16_t)(pw & 0xFFFFU) * (1.0f / 32768.0f);
                    fr = (float)(int16_t)(pw >> 16) * (1.0f / 32768.0f);
                }
                s->audio_cb(s->audio_ctx, fl, fr);
            }
            s->i2s_sample_pos++;
            if (s->i2s_sample_pos >= frames_per_blk) {
                s->i2s_sample_pos = 0U;
                s->i2s_txd_ptr = s->i2s_next_tx_ptr;
                s->i2s_blocks_sent++;
                s->i2s_ev_txptrupd = 1U;
                if (s->i2s_cfg_rxen) s->i2s_ev_rxptrupd = 1U;
                i2s_sync_irq(s);
            }
        }
    }
}

void nrf_init(nrf52840_t *s) {
    nrf_zero(s, sizeof(*s));
    for (uint32_t i = 0; i < NRF_FLASH_SIZE; i++) s->flash[i] = 0xFFU;
    s->uicr_nfcpins = 0xFFFFFFFEU;
    s->uicr_regout0 = 0xFFFFFFFFU;
    s->rng_state = 0x12345678U;
    s->cpu.bus_ctx = s;
    s->cpu.mem_read = bus_read;
    s->cpu.mem_write = bus_write;
    s->cpu.flash = s->flash;
    s->cpu.flash_size = NRF_FLASH_SIZE;
    s->cpu.sram = s->sram;
    s->cpu.sram_base = NRF_SRAM_BASE;
    s->cpu.sram_size = NRF_SRAM_SIZE;
    /* External active-HIGH idle pull-up defaults for FN (P0.27), NCHG (P0.22), NPGOOD (P0.24) */
    s->gpio_ext_mask[0] = (1U << 27) | (1U << 22) | (1U << 24);
    s->gpio_ext_in[0]   = (1U << 27) | (1U << 22) | (1U << 24);
}

void nrf_clear_flash(nrf52840_t *s) {
    for (uint32_t i = 0; i < NRF_FLASH_SIZE; i++) s->flash[i] = 0xFFU;
}

bool nrf_load_bin(nrf52840_t *s, uint32_t addr, const uint8_t *data, uint32_t len) {
    if (addr + len > NRF_FLASH_SIZE) return false;
    for (uint32_t i = 0; i < len; i++) s->flash[addr + i] = data[i];
    return true;
}

void nrf_reset(nrf52840_t *s, uint32_t vtor, uint32_t resetreas) {
    uint8_t hp = s->cs42.hp_plugged;

    /* Zero peripheral runtime state while preserving flash, sram, uicr, gpregret/2,
       usb_vbus, ain_raw, gpio_ext_*, cs42.hp_plugged, audio_cb/ctx, and emmc_* */
    s->boot_vtor = vtor;
    s->hfclk_run = 1U;
    s->lfclk_run = 1U;
    s->lfclk_src = 0U;
    s->ev_hfclkstarted = 1U;
    s->ev_lfclkstarted = 1U;
    s->clock_inten = 0U;
    s->resetreas = resetreas;
    s->dcdcen = 0U;
    s->dcdcen0 = 0U;
    s->system_off = 0U;
    s->nvmc_config = 0U;
    s->nvmc_icachecnf = 0U;
    s->wdt_run = 0U;
    s->wdt_crv = 0U;
    s->wdt_rren = 0U;
    s->wdt_config = 0U;
    s->wdt_feeds = 0U;

    nrf_zero(s->gpio_out, sizeof(s->gpio_out));
    nrf_zero(s->gpio_dir, sizeof(s->gpio_dir));
    nrf_zero(s->gpio_latch, sizeof(s->gpio_latch));
    nrf_zero(s->gpio_cnf, sizeof(s->gpio_cnf));

    nrf_zero(s->gpiote_config, sizeof(s->gpiote_config));
    nrf_zero(s->gpiote_ev_in, sizeof(s->gpiote_ev_in));
    s->gpiote_ev_port = 0U;
    s->gpiote_inten = 0U;
    s->ppi_chen = 0U;
    nrf_zero(s->ppi_ch, sizeof(s->ppi_ch));
    s->ppi_depth = 0U;
    s->cryptocell_enable = 0U;

    nrf_zero(s->timer, sizeof(s->timer));
    nrf_zero(s->rtc, sizeof(s->rtc));

    s->saadc_enable = 0U;
    s->saadc_res = 0U;
    s->saadc_oversample = 0U;
    s->saadc_samplerate = 0U;
    nrf_zero(s->saadc_ch_pselp, sizeof(s->saadc_ch_pselp));
    nrf_zero(s->saadc_ch_pseln, sizeof(s->saadc_ch_pseln));
    nrf_zero(s->saadc_ch_cfg, sizeof(s->saadc_ch_cfg));
    nrf_zero(s->saadc_ch_limit, sizeof(s->saadc_ch_limit));
    s->saadc_res_ptr = 0U;
    s->saadc_res_maxcnt = 0U;
    s->saadc_res_amount = 0U;
    s->saadc_ev_started = 0U;
    s->saadc_ev_end = 0U;
    s->saadc_ev_done = 0U;
    s->saadc_ev_resdone = 0U;
    s->saadc_ev_caldone = 0U;
    s->saadc_ev_stopped = 0U;
    s->saadc_inten = 0U;

    nrf_zero(s->pwm, sizeof(s->pwm));
    nrf_zero(s->led_levels, sizeof(s->led_levels));

    nrf_zero(s->twim, sizeof(s->twim));
    nrf_zero(&s->cs42, sizeof(s->cs42));
    s->cs42.hp_plugged = hp;
    nrf_zero(&s->tas, sizeof(s->tas));

    s->i2s_enable = 0U;
    s->i2s_running = 0U;
    s->i2s_cfg_mode = 0U;
    s->i2s_cfg_rxen = 0U;
    s->i2s_cfg_txen = 0U;
    s->i2s_cfg_mcken = 0U;
    s->i2s_cfg_mckfreq = 0U;
    s->i2s_cfg_ratio = 0U;
    s->i2s_cfg_swidth = 0U;
    s->i2s_cfg_align = 0U;
    s->i2s_cfg_format = 0U;
    s->i2s_cfg_channels = 0U;
    s->i2s_rxd_ptr = 0U;
    s->i2s_txd_ptr = 0U;
    s->i2s_maxcnt = 0U;
    nrf_zero(s->i2s_psel, sizeof(s->i2s_psel));
    s->i2s_ev_rxptrupd = 0U;
    s->i2s_ev_stopped = 0U;
    s->i2s_ev_txptrupd = 0U;
    s->i2s_inten = 0U;
    s->i2s_cycle_acc = 0ULL;
    s->i2s_blocks_sent = 0U;
    s->i2s_sample_pos = 0U;
    s->i2s_next_tx_ptr = 0U;

    nrf_zero(s->uarte, sizeof(s->uarte));
    nrf_zero(s->midi_ring, sizeof(s->midi_ring));
    s->midi_head = 0U;
    s->midi_tail = 0U;
    s->midi_tx_total = 0U;

    /* Clear USBD & USB host FSM runtime state */
    nrf_zero(&s->usbd_enable,
             (size_t)((const uint8_t *)&s->spim3_enable - (const uint8_t *)&s->usbd_enable));

    /* Clear SPIM3 & eMMC transfer FSM while keeping callback/overlay/geometry */
    s->spim3_enable = 0U;
    s->spim3_freq = 0U;
    s->spim3_cfg = 0U;
    s->spim3_orc = 0U;
    s->spim3_inten = 0U;
    s->spim3_psel_sck = 0U;
    s->spim3_psel_mosi = 0U;
    s->spim3_psel_miso = 0U;
    s->spim3_psel_csn = 0U;
    s->spim3_rxd_ptr = 0U;
    s->spim3_rxd_maxcnt = 0U;
    s->spim3_rxd_amount = 0U;
    s->spim3_txd_ptr = 0U;
    s->spim3_txd_maxcnt = 0U;
    s->spim3_txd_amount = 0U;
    s->spim3_ev_stopped = 0U;
    s->spim3_ev_endrx = 0U;
    s->spim3_ev_end = 0U;
    s->spim3_ev_endtx = 0U;
    s->spim3_ev_started = 0U;
    s->spim3_pending_cycles = 0U;
    s->emmc_prev_clk = 0U;
    s->emmc_cmd_bits = 0U;
    s->emmc_resp_bit_pos = 0U;
    s->emmc_resp_bit_len = 0U;
    s->emmc_resp_lead_clks = 0U;
    s->emmc_data_mode = 0U;
    s->emmc_cur_lba = 0U;
    s->emmc_blk_cnt = 0U;
    s->emmc_dat0_nac = 0U;
    s->emmc_dat0_start_sent = 0U;
    s->emmc_dat0_bit_pos = 0U;
    s->emmc_dat0_bit_len = 0U;
    s->emmc_wr_bit_pos = 0U;
    s->emmc_wr_state = 0U;
    s->emmc_wr_status_pos = 0U;

    s->rng_run = 0U;
    s->rng_ev_valrdy = 0U;
    s->rng_inten = 0U;
    s->rng_state = 0x12345678U;
    s->unmapped_reads = 0U;
    s->unmapped_writes = 0U;
    s->last_unmapped_addr = 0U;
    s->tick_acc = 0U;
    s->sleep_cycles = 0ULL;

    if (s->usb_vbus) {
        s->ev_usbdetected = 1U;
        s->ev_usbpwrrdy = 1U;
        s->ev_usbremoved = 0U;
    } else {
        s->ev_usbdetected = 0U;
        s->ev_usbpwrrdy = 0U;
        s->ev_usbremoved = 0U;
    }
    cm4_reset(&s->cpu, vtor);
}

void nrf_set_ext_pin(nrf52840_t *s, uint32_t port, uint32_t pin, bool high) {
    if (port > 1U || pin > 31U) return;
    uint32_t bit = 1U << pin;
    bool prev_high;
    if (s->gpio_ext_mask[port] & bit) {
        prev_high = (s->gpio_ext_in[port] & bit) != 0U;
    } else {
        prev_high = (((s->gpio_cnf[port][pin] >> 2) & 3U) == 3U);
    }
    s->gpio_ext_mask[port] |= bit;
    if (high) s->gpio_ext_in[port] |= bit;
    else      s->gpio_ext_in[port] &= ~bit;
    /* Real nRF52840 GPIO SENSE wake from SYSTEMOFF */
    if (s->system_off) {
        uint32_t sense = (s->gpio_cnf[port][pin] >> 16) & 3U;
        if ((sense == 2U && high) || (sense == 3U && !high)) {
            s->gpio_latch[port] |= bit;
            nrf_wake_from_systemoff(s, s->usb_vbus != 0U);
        }
        return;
    }
    /* Active-mode GPIOTE IN[0..7] edge events & GPIO SENSE -> PORT event */
    if (prev_high != high) {
        for (uint32_t ch = 0U; ch < 8U; ch++) {
            uint32_t cfg = s->gpiote_config[ch];
            if ((cfg & 3U) != 1U) continue; /* Event mode only */
            uint32_t c_pin = (cfg >> 8) & 0x1FU;
            uint32_t c_port = (cfg >> 13) & 1U;
            if (c_port != port || c_pin != pin) continue;
            uint32_t pol = (cfg >> 16) & 3U;
            bool hit = (pol == 1U && !prev_high && high) ||
                       (pol == 2U && prev_high && !high) ||
                       (pol == 3U);
            if (hit) {
                s->gpiote_ev_in[ch] = 1U;
                if (s->gpiote_inten & (1U << ch)) {
                    cm4_set_irq_pending(&s->cpu, IRQ_GPIOTE);
                }
            }
        }
    }
    uint32_t sense = (s->gpio_cnf[port][pin] >> 16) & 3U;
    if ((sense == 2U && high) || (sense == 3U && !high)) {
        s->gpio_latch[port] |= bit;
        s->gpiote_ev_port = 1U;
        if (s->gpiote_inten & (1U << 31)) {
            cm4_set_irq_pending(&s->cpu, IRQ_GPIOTE);
        }
    }
}

void nrf_set_vbus(nrf52840_t *s, bool vbus) {
    bool prev = s->usb_vbus != 0U;
    s->usb_vbus = vbus ? 1U : 0U;
    if (vbus && !prev) {
        s->ev_usbdetected = 1U;
        s->ev_usbpwrrdy = 1U;
        s->ev_usbremoved = 0U;
        if (s->system_off) {
            nrf_wake_from_systemoff(s, true);
        } else if (s->clock_inten & ((1U << 7) | (1U << 9))) {
            cm4_set_irq_pending(&s->cpu, IRQ_POWER_CLOCK);
        }
    } else if (!vbus && prev) {
        s->ev_usbremoved = 1U;
        s->ev_usbpwrrdy = 0U;
        s->ev_usbdetected = 0U;
        if (s->clock_inten & (1U << 8)) {
            cm4_set_irq_pending(&s->cpu, IRQ_POWER_CLOCK);
        }
    }
}

void nrf_wake_from_systemoff(nrf52840_t *s, bool vbus) {
    s->usb_vbus = vbus ? 1U : 0U;
    uint32_t reas = (1U << 16); /* OFF */
    if (vbus) reas |= (1U << 20); /* VBUS */
    nrf_reset(s, s->boot_vtor, reas);
}

uint32_t nrf_run_cycles(nrf52840_t *s, uint32_t target_cycles) {
    uint32_t done = 0U;
    while (done < target_cycles && s->cpu.halt_reason == CM4_HALT_NONE) {
        uint32_t d = cm4_step(&s->cpu);
        if (s->cpu.sleeping) s->sleep_cycles += d;
        done += d;
        s->tick_acc += d;
        if (s->tick_acc >= 32U || s->cpu.sleeping) {
            tick_peripherals(s, s->tick_acc);
            s->tick_acc = 0U;
        }
    }
    if (s->tick_acc > 0U) {
        tick_peripherals(s, s->tick_acc);
        s->tick_acc = 0U;
    }
    if (s->cpu.halt_reason == CM4_HALT_RESET) {
        s->cpu.sys_reset_req = 0U;
        nrf_reset(s, s->boot_vtor, (1U << 2)); /* SREQ */
    }
    return done;
}
