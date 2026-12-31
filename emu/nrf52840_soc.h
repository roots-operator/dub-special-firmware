/*
 * Pure C11 Nordic nRF52840 SoC & SP-1 Peripheral Models
 * Zero libc/OS dependencies (-nostdlib & wasm32 safe).
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_EMU_NRF52840_SOC_H
#define SP1_EMU_NRF52840_SOC_H

#include "cm4_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NRF_FLASH_SIZE   (1024U * 1024U)
#define NRF_SRAM_BASE    (0x20000000UL)
#define NRF_SRAM_SIZE    (256U * 1024U)
#define NRF_APP_BASE     (0x00020000UL)

#define SP1_EMU_LED_COUNT      8U
#define SP1_EMU_MIDI_RING      512U
#define SP1_EMU_CDC_RING       2048U /* CDC ACM virtual serial ring (power of 2) */
#define SP1_EMU_USB_AUDIO_RING 4096U /* stereo frames (power of 2) */
#define SP1_EMU_MAX_PCM        2048U

typedef void (*nrf_audio_cb_t)(void *ctx, float l, float r);
typedef bool (*nrf_emmc_read512_cb_t)(void *ctx, uint32_t lba_512, uint8_t out512[512]);
typedef bool (*nrf_emmc_write512_cb_t)(void *ctx, uint32_t lba_512, const uint8_t in512[512]);

typedef struct {
    uint32_t tasks_start;
    uint32_t running;
    uint32_t mode;
    uint32_t bitmode;
    uint32_t prescaler;
    uint32_t cc[6];
    uint32_t ev_cc[6];
    uint32_t shorts;
    uint32_t inten;
    uint32_t counter;
    uint64_t cycle_acc;
} nrf_timer_t;

typedef struct {
    uint32_t running;
    uint32_t prescaler;
    uint32_t counter;
    uint32_t cc[4];
    uint32_t ev_tick;
    uint32_t ev_ovrflw;
    uint32_t ev_cc[4];
    uint32_t evten;
    uint32_t inten;
    uint64_t cycle_acc;
} nrf_rtc_t;

typedef struct {
    uint32_t enable;
    uint32_t mode;
    uint32_t countertop;
    uint32_t prescaler;
    uint32_t decoder;
    uint32_t loop;
    uint32_t seq_ptr[2];
    uint32_t seq_cnt[2];
    uint32_t seq_refresh[2];
    uint32_t seq_enddelay[2];
    uint32_t psel_out[4];
    uint32_t ev_stopped;
    uint32_t ev_seqstarted[2];
    uint32_t ev_seqend[2];
    uint32_t ev_pwmperiodend;
    uint32_t ev_loopsdone;
    uint32_t shorts;
    uint32_t inten;
    uint32_t seq_pending_cycles;
    uint32_t loop_rem;
    uint8_t  active_seq;
    uint8_t  running;
    uint8_t  duty[4]; /* normalized 0..255 */
} nrf_pwm_t;

typedef struct {
    uint32_t enable;
    uint32_t psel_rxd, psel_txd, psel_cts, psel_rts;
    uint32_t baudrate;
    uint32_t config;
    uint32_t rxd_ptr, rxd_maxcnt, rxd_amount;
    uint32_t txd_ptr, txd_maxcnt, txd_amount;
    uint32_t ev_rxdrdy, ev_endrx, ev_txdrdy, ev_endtx, ev_error, ev_rxto, ev_rxstarted, ev_txstarted, ev_txstopped;
    uint32_t shorts, inten, errorsrc;
    uint32_t tx_pending_cycles;
    uint8_t  rx_fifo[64];
    uint32_t rx_head, rx_tail;
} nrf_uarte_t;

typedef struct {
    uint32_t enable;
    uint32_t address;
    uint32_t frequency;
    uint32_t psel_scl, psel_sda;
    uint32_t shorts, inten, errorsrc;
    uint32_t rxd_ptr, rxd_maxcnt, rxd_amount, rxd_list;
    uint32_t txd_ptr, txd_maxcnt, txd_amount, txd_list;
    uint32_t ev_stopped, ev_error, ev_suspended, ev_rxstarted, ev_txstarted, ev_lastrx, ev_lasttx;
} nrf_twim_t;

typedef struct {
    uint8_t  page;
    uint8_t  reg_ptr;
    uint8_t  regs[256][128]; /* reg 0x00..0x7F per page for CS42L42 */
    uint8_t  hp_plugged;
    uint8_t  hp_muted;
    uint8_t  pll_locked;
    uint32_t write_count;
} cs42l42_t;

typedef struct {
    uint8_t  page;
    uint8_t  regs[16][128];
    uint8_t  spk_on;
    uint8_t  dac_muted;
    uint8_t  spk_atten; /* 0..127 */
    uint32_t write_count;
} tas2505_t;

typedef struct {
    cm4_t    cpu;
    uint8_t  flash[NRF_FLASH_SIZE];
    uint8_t  sram[NRF_SRAM_SIZE];
    uint32_t boot_vtor;

    /* System */
    uint32_t hfclk_run, lfclk_run, lfclk_src;
    uint32_t ev_hfclkstarted, ev_lfclkstarted;
    uint32_t ev_usbdetected, ev_usbremoved, ev_usbpwrrdy;
    uint32_t clock_inten;
    uint32_t resetreas, gpregret, gpregret2, dcdcen, dcdcen0;
    uint32_t usb_vbus;
    uint32_t system_off;
    uint32_t nvmc_config, nvmc_icachecnf;
    uint32_t uicr_nfcpins, uicr_regout0;
    uint32_t wdt_run, wdt_crv, wdt_rren, wdt_config;
    uint32_t wdt_feeds;

    /* GPIO P0 (0), P1 (1) */
    uint32_t gpio_out[2];
    uint32_t gpio_dir[2];
    uint32_t gpio_ext_in[2]; /* external driven levels (active-LOW buttons, etc.) */
    uint32_t gpio_ext_mask[2];
    uint32_t gpio_latch[2];
    uint32_t gpio_cnf[2][32];

    /* GPIOTE & PPI */
    uint32_t gpiote_config[8];
    uint32_t gpiote_ev_in[8];
    uint32_t gpiote_ev_port;
    uint32_t gpiote_inten;
    uint32_t ppi_chen;
    uint32_t ppi_ch[20][2]; /* eep, tep */
    uint32_t ppi_depth;

    /* CRYPTOCELL stub (0x5002A000..0x5002BFFF) */
    uint32_t cryptocell_enable;

    /* Timers & RTCs */
    nrf_timer_t timer[5];
    nrf_rtc_t   rtc[3];

    /* SAADC */
    uint32_t saadc_enable, saadc_res, saadc_oversample, saadc_samplerate;
    uint32_t saadc_ch_pselp[8], saadc_ch_pseln[8], saadc_ch_cfg[8], saadc_ch_limit[8];
    uint32_t saadc_res_ptr, saadc_res_maxcnt, saadc_res_amount;
    uint32_t saadc_ev_started, saadc_ev_end, saadc_ev_done, saadc_ev_resdone, saadc_ev_caldone, saadc_ev_stopped;
    uint32_t saadc_inten;
    uint16_t ain_raw[9]; /* 1..8 -> AIN0..AIN7 (12-bit 0..4095) */

    /* PWM0..3 */
    nrf_pwm_t pwm[4];
    uint8_t   led_levels[SP1_EMU_LED_COUNT]; /* Track 0..3, Play 4..7 */

    /* TWIM0..1 + codecs */
    nrf_twim_t twim[2];
    cs42l42_t  cs42;
    tas2505_t  tas;

    /* I2S */
    uint32_t i2s_enable, i2s_running;
    uint32_t i2s_cfg_mode, i2s_cfg_rxen, i2s_cfg_txen, i2s_cfg_mcken, i2s_cfg_mckfreq;
    uint32_t i2s_cfg_ratio, i2s_cfg_swidth, i2s_cfg_align, i2s_cfg_format, i2s_cfg_channels;
    uint32_t i2s_rxd_ptr, i2s_txd_ptr, i2s_maxcnt;
    uint32_t i2s_psel[5];
    uint32_t i2s_ev_rxptrupd, i2s_ev_stopped, i2s_ev_txptrupd;
    uint32_t i2s_inten;
    uint64_t i2s_cycle_acc;
    uint32_t i2s_blocks_sent;
    uint32_t i2s_sample_pos;
    uint32_t i2s_next_tx_ptr;

    /* UARTE0 (CYBT) & UARTE1 (TRS MIDI) */
    nrf_uarte_t uarte[2];
    uint8_t  midi_ring[SP1_EMU_MIDI_RING];
    uint32_t midi_head, midi_tail;
    uint32_t midi_tx_total;

    /* USBD (Full nRF52840 register model + Virtual Full-Speed USB Host) */
    uint32_t usbd_enable, usbd_pullup, usbd_eventcause, usbd_inten;
    uint32_t usbd_ev_usbreset, usbd_ev_started, usbd_ev_ep0datadone, usbd_ev_endisoin;
    uint32_t usbd_ev_endisoout, usbd_ev_sof, usbd_ev_usbevent, usbd_ev_ep0setup, usbd_ev_epdata;
    uint32_t usbd_ev_endepin[8], usbd_ev_endepout[8];
    uint32_t usbd_epstatus, usbd_epdatastatus, usbd_usbaddr;
    uint32_t usbd_bmreqtype, usbd_breq, usbd_wval_l, usbd_wval_h;
    uint32_t usbd_widx_l, usbd_widx_h, usbd_wlen_l, usbd_wlen_h;
    uint32_t usbd_size_epout[8], usbd_size_isoout;
    uint32_t usbd_dtoggle, usbd_epinen, usbd_epouten, usbd_epstall;
    uint32_t usbd_isosplit, usbd_framecntr, usbd_lowpower, usbd_isoinconfig;
    uint32_t usbd_epin_ptr[8], usbd_epin_maxcnt[8], usbd_epin_amount[8];
    uint32_t usbd_epout_ptr[8], usbd_epout_maxcnt[8], usbd_epout_amount[8];
    uint32_t usbd_isoin_ptr, usbd_isoin_maxcnt, usbd_isoin_amount;
    uint32_t usbd_isoout_ptr, usbd_isoout_maxcnt, usbd_isoout_amount;
    /* Virtual USB Host FSM */
    uint8_t  usbh_state;       /* 0=detached 1=wait_reset 2=get_dev 3=set_addr 4=get_cfg 5=set_cfg 6=set_if 7=ready */
    uint32_t usbh_delay_cyc;
    uint32_t usbh_sof_acc;
    uint8_t  usbh_dev_desc[18];
    uint8_t  usbh_cfg_desc[1024];
    uint8_t  usbh_ep0_out_buf[64];
    uint16_t usbh_ep0_len;
    uint16_t usbh_ep0_want;
    uint8_t  usbh_ep0_in_active;
    uint8_t  usbh_wait_status;
    uint8_t  usbh_has_uac1, usbh_uac1_if, usbh_uac1_alt;
    uint8_t  usbh_has_uac_out, usbh_uac_out_if, usbh_uac_out_alt, usbh_uac_out_ch, usbh_uac_out_subslot;
    uint8_t  usbh_has_uac_in,  usbh_uac_in_if,  usbh_uac_in_alt,  usbh_uac_in_ch,  usbh_uac_in_subslot;
    uint8_t  usbh_uac_is_uac2, usbh_uac2_clk_id, usbh_set_if_step;
    uint8_t  usbh_has_midi, usbh_midi_in_ep, usbh_midi_out_ep;
    uint8_t  usbh_has_hid,  usbh_hid_in_ep,  usbh_hid_out_ep;
    uint8_t  usbh_has_cdc,  usbh_cdc_ctrl_if, usbh_cdc_in_ep, usbh_cdc_out_ep;
    uint8_t  usbh_isoout_buf[1024];
    uint32_t usbh_iso_packets;
    uint32_t usbh_isoin_packets;
    uint32_t usbh_last_fb_10_14;
    uint16_t usbh_vid, usbh_pid, usbh_bcd, usbh_max_power_ma;
    uint8_t  usbh_has_msc, usbh_msc_in_ep, usbh_msc_out_ep;
    uint8_t  usbh_msc_step, usbh_msc_sub;
    uint8_t  usbh_msc_rx_pkt[64];
    uint32_t usbh_msc_rx_len;
    uint8_t  usbh_msc_in_buf[512];
    uint16_t usbh_msc_in_len;
    uint16_t usbh_msc_in_want;
    uint8_t  usbh_msc_csw[13];
    uint8_t  usbh_msc_csw_len;
    uint32_t usbh_msc_tag;
    uint8_t  usbh_msc_inquiry[36];
    uint32_t usbh_msc_last_lba;
    uint32_t usbh_msc_blk_bytes;
    uint32_t usbh_msc_part_lba;
    uint32_t usbh_msc_root_lba;
    uint32_t usbh_msc_data_lba;
    uint32_t usbh_msc_spc;
    uint32_t usbh_msc_file_lba;
    uint8_t  usbh_msc_tur_ok;
    uint8_t  usbh_msc_read_ok;
    uint8_t  usbh_msc_csw_err;
    uint8_t  usbh_msc_sample_buf[512];
    int16_t  usbd_audio_l[SP1_EMU_USB_AUDIO_RING];
    int16_t  usbd_audio_r[SP1_EMU_USB_AUDIO_RING];
    uint32_t usbd_audio_wr, usbd_audio_rd;
    uint8_t  usbd_midi_ring[SP1_EMU_MIDI_RING];
    uint32_t usbd_midi_head, usbd_midi_tail, usbd_midi_tx_total;
    uint8_t  usbd_cdc_tx_ring[SP1_EMU_CDC_RING];
    uint32_t usbd_cdc_tx_head, usbd_cdc_tx_tail, usbd_cdc_tx_total;
    uint8_t  usbd_cdc_rx_ring[SP1_EMU_CDC_RING];
    uint32_t usbd_cdc_rx_head, usbd_cdc_rx_tail;
    uint8_t  usbd_cdc_out_pkt[64];
    uint32_t usbd_cdc_out_len;
    uint8_t  usbd_hid_last_in[32];
    uint32_t usbd_hid_in_count;

    /* SPIM3 + Virtual 1-bit eMMC (THGBMNG5D1LBAIL) */
    uint32_t spim3_enable, spim3_freq, spim3_cfg, spim3_orc, spim3_inten;
    uint32_t spim3_psel_sck, spim3_psel_mosi, spim3_psel_miso, spim3_psel_csn;
    uint32_t spim3_rxd_ptr, spim3_rxd_maxcnt, spim3_rxd_amount;
    uint32_t spim3_txd_ptr, spim3_txd_maxcnt, spim3_txd_amount;
    uint32_t spim3_ev_stopped, spim3_ev_endrx, spim3_ev_end, spim3_ev_endtx, spim3_ev_started;
    uint32_t spim3_pending_cycles;
    nrf_emmc_read512_cb_t  emmc_read_cb;
    nrf_emmc_write512_cb_t emmc_write_cb;
    void    *emmc_ctx;
    uint32_t emmc_total_blocks;
    uint8_t  emmc_prev_clk;
    uint8_t  emmc_cmd_buf[6];
    uint8_t  emmc_cmd_bits;
    uint8_t  emmc_resp_buf[17];
    uint16_t emmc_resp_bit_pos;
    uint16_t emmc_resp_bit_len;
    uint8_t  emmc_resp_lead_clks;
    uint8_t  emmc_data_mode; /* 0=idle 1=CMD17 2=CMD18 3=CMD8_EXT_CSD 4=CMD24 5=CMD25 */
    uint32_t emmc_cur_lba;
    uint32_t emmc_blk_cnt;
    uint8_t  emmc_dat0_nac;
    uint8_t  emmc_dat0_start_sent;
    uint8_t  emmc_extcsd_buf[514]; /* 512 B EXT_CSD + CRC16 for bit-bang DAT0 readout */
    uint16_t emmc_dat0_bit_pos;
    uint16_t emmc_dat0_bit_len;
    uint8_t  emmc_wr_buf[512];
    uint16_t emmc_wr_bit_pos;
    uint8_t  emmc_wr_state;
    uint8_t  emmc_wr_status_pos;
    uint32_t emmc_blocks_read;
    uint32_t emmc_blocks_written;
    uint32_t emmc_cache_flushes;
    uint8_t  emmc_write_cache;
    uint8_t  emmc_hs_timing;
    uint32_t emmc_ovl_lba[128];
    uint8_t  emmc_ovl_valid[128];
    uint8_t  emmc_ovl_data[128][512];
    uint32_t emmc_ovl_next;

    /* RNG */
    uint32_t rng_run, rng_ev_valrdy, rng_inten, rng_state;

    /* Audio output callback */
    nrf_audio_cb_t audio_cb;
    void          *audio_ctx;

    /* Diagnostics: unmapped peripheral accesses */
    uint32_t unmapped_reads;
    uint32_t unmapped_writes;
    uint32_t last_unmapped_addr;
    uint32_t tick_acc;
    uint64_t sleep_cycles;
} nrf52840_t;

void nrf_init(nrf52840_t *s);
void nrf_clear_flash(nrf52840_t *s);
bool nrf_load_bin(nrf52840_t *s, uint32_t addr, const uint8_t *data, uint32_t len);
void nrf_reset(nrf52840_t *s, uint32_t vtor, uint32_t resetreas);
void nrf_set_ext_pin(nrf52840_t *s, uint32_t port, uint32_t pin, bool high);
void nrf_wake_from_systemoff(nrf52840_t *s, bool vbus);
void nrf_set_vbus(nrf52840_t *s, bool vbus);
uint32_t nrf_run_cycles(nrf52840_t *s, uint32_t target_cycles);
int  nrf_pop_midi_byte(nrf52840_t *s);
int  nrf_pop_usbd_midi_byte(nrf52840_t *s);
uint32_t nrf_push_usbd_cdc_rx(nrf52840_t *s, const uint8_t *data, uint32_t len);
int  nrf_pop_usbd_cdc_byte(nrf52840_t *s);
uint32_t nrf_push_usb_audio_i16(nrf52840_t *s, const int16_t *interleaved_lr, uint32_t frames);
void nrf_attach_emmc(nrf52840_t *s, nrf_emmc_read512_cb_t cb, void *ctx, uint32_t total_blocks_512);
void nrf_attach_emmc_rw(nrf52840_t *s, nrf_emmc_read512_cb_t rcb, nrf_emmc_write512_cb_t wcb, void *ctx, uint32_t total_blocks_512);
uint32_t nrf_get_sram_touched_bytes(const nrf52840_t *s);
void nrf_update_gpio_leds(nrf52840_t *s);
void nrf_refresh_pwm_leds(nrf52840_t *s);
bool nrf_emmc_default_read512(uint32_t lba_512, uint32_t total_blocks_512, uint8_t out512[512]);
bool nrf_emmc_default_read512_cb(void *ctx, uint32_t lba_512, uint8_t out512[512]);

#ifdef __cplusplus
}
#endif

#endif /* SP1_EMU_NRF52840_SOC_H */
