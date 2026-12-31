/*
 * (   (  ( dub+special )  )   ) — USB Mass Storage Class (MSC / BOT 1.0 + SCSI)
 *
 * Replaces custom WebUSB R1TX with a universal class-compliant USB Mass Storage
 * drive (VID 0x1209 / PID 0x5352 / bcdDevice 0x0103, bMaxPower = 50 = 100 mA).
 *
 * - If eMMC contains a valid FAT32 volume: mounts as RW DUBSPECIAL drive with
 *   16 KB write coalescing in s_mode.xfer (staging_16k, 0 B extra SRAM).
 * - Otherwise: mounts as a safe 16 MiB Virtual RO FAT16 drive ("SP1 SETUP")
 *   containing HOW_TO_FORMAT.TXT; holding T1 + T2 for 2,000 ms executes
 *   mkfs_fat32() and re-enumerates as RW DUBSPECIAL.
 *
 * Hard silicon rule: EXT_CSD[167] (WR_REL_SET) is NEVER modified.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_USBD_MSC_H
#define HAL_USBD_MSC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_MSC_VID                  0x1209U
#define HAL_MSC_PID                  0x5352U
#define HAL_MSC_BCD_DEVICE           0x0103U
#define HAL_MSC_MAX_POWER_2MA        50U /* 100 mA (iPhone/iPad USB adapter safe) */

#define MSC_CBW_SIGNATURE            0x43425355UL
#define MSC_CSW_SIGNATURE            0x53425355UL
#define MSC_CBW_LEN                  31U
#define MSC_CSW_LEN                  13U

#define MSC_CSW_PASSED               0x00U
#define MSC_CSW_FAILED               0x01U
#define MSC_CSW_PHASE_ERROR          0x02U

#define MSC_VIRTUAL_TOTAL_BLOCKS     32768U /* 16 MiB FAT16 Virtual RO drive */
#define MSC_WRITE_COALESCE_MAX_BLKS  128U   /* Up to 65,536 B in s_mode.xfer (capped by staging_cap) */
#define MSC_WRITE_IDLE_FLUSH_MS      250U
#define MSC_PP_SLOT_BLKS             64U
#define MSC_PP_SLOT_BYTES            (MSC_PP_SLOT_BLKS * 512U) /* 32,768 B per ping-pong slot */

typedef enum {
    MSC_PP_FREE = 0,
    MSC_PP_FILLING,
    MSC_PP_READY,
    MSC_PP_WRITING
} msc_pp_slot_state_t;

typedef struct {
    uint8_t          *buf[2];
    volatile uint8_t  state[2];
    uint32_t          lba[2];
    volatile uint32_t bytes[2];
    volatile bool     active;
    volatile bool     paused;
    volatile bool     fallback;
    volatile uint8_t  fill_slot;
    volatile uint8_t  flush_head;
    volatile uint32_t cur_lba;
    volatile uint32_t rem_bytes;
    volatile uint32_t done_bytes;
    uint32_t          last_rx_ms;
    bool              deferred_err;
} msc_pp_wr_t;

typedef struct {
    volatile bool               active;
    const uint8_t * volatile    cur_ptr;
    volatile uint32_t           cur_off;
    volatile uint32_t           cur_len;
    volatile bool               next_ready;
    const uint8_t * volatile    next_ptr;
    volatile uint32_t           next_len;
} msc_pp_rd_t;

typedef enum {
    MSC_PHASE_CBW = 0,
    MSC_PHASE_DATA_OUT,
    MSC_PHASE_DATA_IN,
    MSC_PHASE_CSW,
    MSC_PHASE_STALL_IN,
    MSC_PHASE_STALL_OUT,
    MSC_PHASE_RESET_RECOVERY
} msc_bot_phase_t;

typedef struct {
    uint8_t        *staging;
    size_t          staging_cap;
    bool            virtual_ro;
    uint32_t        total_blocks_512;
    char            serial[20];

    /* SCSI Sense & Media State */
    uint8_t         sense_key;
    uint8_t         asc;
    uint8_t         ascq;
    bool            unit_attention_media_changed;
    bool            prevent_removal;
    bool            eject_requested;

    /* 16 KB Write Coalescing Cache (uses staging) */
    bool            wr_dirty;
    uint32_t        wr_start_lba;
    uint32_t        wr_blk_cnt;
    uint32_t        wr_last_ms;

    /* BOT 1.0 Transfer State */
    msc_bot_phase_t phase;
    uint32_t        cbw_tag;
    uint32_t        cbw_data_len;
    uint8_t         cbw_flags;
    uint8_t         active_opcode;

    uint32_t        xfer_lba;
    uint32_t        xfer_blocks_rem;
    uint32_t        xfer_bytes_done;
    uint32_t        xfer_dev_len;

    uint32_t        out_blk_lba;
    uint16_t        out_blk_off;

    uint32_t        in_buf_off;
    uint32_t        in_buf_len;
    bool            in_from_staging;
    uint32_t        in_next_lba;
    uint32_t        in_blocks_left;
    bool            need_zlp;

    uint8_t         csw_status;
    uint32_t        csw_residue;
    bool            need_reset_recovery;
    bool            ep_in_halted;
    bool            ep_out_halted;

    uint8_t         csw_buf[MSC_CSW_LEN];
    uint8_t         data_buf[64];
} msc_scsi_t;

/* Descriptor inspection (used by EP0 & host unit tests) */
const uint8_t *hal_usbd_msc_device_desc(size_t *out_len);
const uint8_t *hal_usbd_msc_config_desc(size_t *out_len);

/* Hardware USB Drive Mode lifecycle (paused audio, NRF_I2S->ENABLE == 0 required) */
bool hal_usbd_msc_is_active(void);
void hal_usbd_msc_run(uint8_t *staging_16k, size_t staging_cap);

#ifndef DUBSPECIAL_HOST_TEST
void hal_usbd_msc_irq_handler(void);
#endif

/* FAT32 Volume Probe & Safe On-Device Formatter (exported for Host C tests) */
bool msc_probe_fat32_volume(uint8_t scratch512[512]);
bool msc_mkfs_fat32(uint8_t *staging_16k,
                    size_t staging_cap,
                    void (*progress_cb)(uint8_t pct, void *ctx),
                    void *progress_ctx);
bool mkfs_fat32(uint8_t *staging_16k, size_t staging_cap);

/* Platform-agnostic BOT 1.0 + SCSI state machine (exported for Host C tests) */
void msc_scsi_init(msc_scsi_t *st,
                   uint8_t *staging_16k,
                   size_t staging_cap,
                   bool virtual_ro,
                   const char *serial);
void msc_scsi_set_rw_fat32(msc_scsi_t *st, uint32_t total_blocks_512, bool unit_attention);
bool msc_scsi_flush_write_cache(msc_scsi_t *st);
void msc_scsi_tick_idle(msc_scsi_t *st, uint32_t now_ms);

void msc_scsi_handle_cbw(msc_scsi_t *st,
                         const uint8_t *pkt,
                         size_t pkt_len,
                         uint32_t now_ms);
bool msc_scsi_feed_data_out(msc_scsi_t *st,
                            const uint8_t *pkt,
                            size_t pkt_len,
                            uint32_t now_ms);
size_t msc_scsi_next_data_in(msc_scsi_t *st, uint8_t out64[64], bool *out_send_zlp);
bool msc_scsi_build_csw(msc_scsi_t *st, uint8_t out13[MSC_CSW_LEN]);

void msc_scsi_on_bot_reset(msc_scsi_t *st);
void msc_scsi_on_bus_reset(msc_scsi_t *st);
bool msc_scsi_clear_halt(msc_scsi_t *st, uint8_t ep_addr);
bool msc_scsi_set_halt(msc_scsi_t *st, uint8_t ep_addr);
bool msc_scsi_is_halted(const msc_scsi_t *st, uint8_t ep_addr);

/* Phase 2: 2 x 32 KB Ping-Pong Overlap & ISR Bulk Streaming helpers (exported for Host C tests) */
void msc_pp_wr_init(msc_pp_wr_t *pp, uint8_t *staging_64k);
bool msc_pp_wr_isr_rx(msc_pp_wr_t *pp, const uint8_t *pkt, uint16_t amt);
void msc_pp_wr_finish_slot(msc_pp_wr_t *pp, uint8_t wr_slot, bool write_ok);
bool msc_pp_wr_flush_all(msc_pp_wr_t *pp);

void msc_pp_rd_init(msc_pp_rd_t *rd);
uint16_t msc_pp_rd_isr_next(msc_pp_rd_t *rd, uint8_t dst64[64]);

#ifdef __cplusplus
}
#endif

#endif /* HAL_USBD_MSC_H */
