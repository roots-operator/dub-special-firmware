/*
 * dub+special SP-1 3.5mm TRS Type-A MIDI TX HAL
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "hal_trs_midi.h"
#include "hal_audio.h"
#include "../bsp/bsp_sp1.h"

#define TRS_RT_RING_SIZE    32U
#define TRS_VOICE_RING_SIZE 256U
#define TRS_BYTE_PERIOD_US  320U /* 10 bits / 31,250 bps = 320 us */
#define TRS_TIMEOUT_US      500U /* TIMER2 safety guard if ENDTX misses */

typedef struct {
    uint8_t  buf[TRS_RT_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} rt_ring_t;

typedef struct {
    uint8_t  buf[TRS_VOICE_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} voice_ring_t;

static rt_ring_t s_rt_ring;
static voice_ring_t s_voice_ring;
static volatile bool s_enabled = false;
#ifndef DUBSPECIAL_HOST_TEST
static volatile bool s_tx_busy = false;
static volatile uint8_t s_dma_byte = 0U;
#endif
static volatile uint32_t s_tx_count = 0U;
static volatile uint32_t s_drop_count = 0U;

static inline bool rt_push(uint8_t b) {
    uint16_t next = (uint16_t)((s_rt_ring.head + 1U) % TRS_RT_RING_SIZE);
    if (next == s_rt_ring.tail) {
        return false;
    }
    s_rt_ring.buf[s_rt_ring.head] = b;
    s_rt_ring.head = next;
    return true;
}

static inline bool rt_pop(uint8_t *out) {
    if (s_rt_ring.head == s_rt_ring.tail) {
        return false;
    }
    *out = s_rt_ring.buf[s_rt_ring.tail];
    s_rt_ring.tail = (uint16_t)((s_rt_ring.tail + 1U) % TRS_RT_RING_SIZE);
    return true;
}

static inline bool voice_push(uint8_t b) {
    uint16_t next = (uint16_t)((s_voice_ring.head + 1U) % TRS_VOICE_RING_SIZE);
    if (next == s_voice_ring.tail) {
        return false;
    }
    s_voice_ring.buf[s_voice_ring.head] = b;
    s_voice_ring.head = next;
    return true;
}

static inline bool voice_pop(uint8_t *out) {
    if (s_voice_ring.head == s_voice_ring.tail) {
        return false;
    }
    *out = s_voice_ring.buf[s_voice_ring.tail];
    s_voice_ring.tail = (uint16_t)((s_voice_ring.tail + 1U) % TRS_VOICE_RING_SIZE);
    return true;
}

static inline bool is_realtime_byte(uint8_t b) {
    return b >= 0xF8U;
}

static bool pop_next_byte(uint8_t *out) {
    /* Tier 0 real-time strictly preempts Tier 1 channel voice/CCs */
    if (rt_pop(out)) {
        return true;
    }
    return voice_pop(out);
}

#ifndef DUBSPECIAL_HOST_TEST

static void trs_kick_tx_locked(void) {
    if (!s_enabled || s_tx_busy) {
        return;
    }
    uint8_t b = 0U;
    if (!pop_next_byte(&b)) {
        return;
    }
    s_tx_busy = true;
    s_dma_byte = b;

    NRF_UARTE1->EVENTS_ENDTX = 0UL;
    NRF_UARTE1->TXD.PTR = (uint32_t)&s_dma_byte;
    NRF_UARTE1->TXD.MAXCNT = 1UL;
    NRF_UARTE1->TASKS_STARTTX = 1UL;

    /* TIMER2 1 us/tick safety timeout guard (ENDTX drives normal pacing) */
    NRF_TIMER2->TASKS_CLEAR = 1UL;
    NRF_TIMER2->EVENTS_COMPARE[0] = 0UL;
    NRF_TIMER2->CC[0] = TRS_TIMEOUT_US;
    NRF_TIMER2->TASKS_START = 1UL;
}

void UARTE1_IRQHandler(void) {
    if (NRF_UARTE1->EVENTS_ENDTX != 0UL) {
        NRF_UARTE1->EVENTS_ENDTX = 0UL;
        NRF_TIMER2->TASKS_STOP = 1UL;
        NRF_TIMER2->EVENTS_COMPARE[0] = 0UL;
        if (s_tx_busy) {
            s_tx_count++;
            s_tx_busy = false;
            trs_kick_tx_locked();
        }
    }
}

void TIMER2_IRQHandler(void) {
    if (NRF_TIMER2->EVENTS_COMPARE[0] != 0UL) {
        NRF_TIMER2->EVENTS_COMPARE[0] = 0UL;
        NRF_TIMER2->TASKS_STOP = 1UL;
        if (NRF_UARTE1->EVENTS_ENDTX != 0UL) {
            NRF_UARTE1->EVENTS_ENDTX = 0UL;
        }
        if (s_tx_busy) {
            s_tx_count++;
            s_tx_busy = false;
            trs_kick_tx_locked();
        }
    }
}

void hal_trs_midi_init(void) {
    s_rt_ring.head = s_rt_ring.tail = 0U;
    s_voice_ring.head = s_voice_ring.tail = 0U;
    s_tx_busy = false;
    s_tx_count = 0U;
    s_drop_count = 0U;

    /* Ring PNP current source is GPIO_ACTIVE_LOW (HIGH = off by default) */
    bsp_gpio_cfg_output(SP1_PIN_TRS_MIDI_RING, true);
    bsp_gpio_cfg_output(SP1_PIN_TRS_MIDI_TX, true);

    /* Configure UARTE1 TX-only @ 31,250 baud */
    NRF_UARTE1->ENABLE = 0UL;
    NRF_UARTE1->PSEL.TXD = SP1_PIN_TRS_MIDI_TX;
    NRF_UARTE1->PSEL.RXD = 0xFFFFFFFFUL;
    NRF_UARTE1->PSEL.CTS = 0xFFFFFFFFUL;
    NRF_UARTE1->PSEL.RTS = 0xFFFFFFFFUL;
    NRF_UARTE1->BAUDRATE = UARTE_BAUDRATE_31250;
    NRF_UARTE1->CONFIG   = 0UL; /* No parity, no flow control, 1 stop bit */
    NRF_UARTE1->INTENCLR = 0xFFFFFFFFUL;
    NRF_UARTE1->INTENSET = (1UL << 8); /* ENDTX drives normal byte pacing (P1-7) */

    NVIC_SetPriority(UARTE1_IRQn, 2U);
    NVIC_ClearPendingIRQ(UARTE1_IRQn);
    NVIC_EnableIRQ(UARTE1_IRQn);

    /* Configure TIMER2 @ 1 MHz (1 us/tick) as timeout fallback */
    NRF_TIMER2->TASKS_STOP = 1UL;
    NRF_TIMER2->MODE = 0UL;      /* Timer mode */
    NRF_TIMER2->BITMODE = 3UL;   /* 32-bit */
    NRF_TIMER2->PRESCALER = 4UL; /* 16 MHz / 2^4 = 1 MHz (1 us/tick) */
    NRF_TIMER2->INTENCLR = 0xFFFFFFFFUL;
    NRF_TIMER2->INTENSET = (1UL << 16); /* COMPARE[0] */

    NVIC_SetPriority(TIMER2_IRQn, 2U);
    NVIC_ClearPendingIRQ(TIMER2_IRQn);
    NVIC_EnableIRQ(TIMER2_IRQn);

    hal_trs_midi_set_enabled(false);
}

void hal_trs_midi_set_enabled(bool enable) {
    if (enable) {
        /* Guard CS42L42 headphone driver BEFORE disabling IRQs or enabling Ring PNP */
        hal_audio_set_hp_midi_guard(true);

        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        s_enabled = true;
        bsp_gpio_write(SP1_PIN_TRS_MIDI_RING, false); /* Active-LOW -> ON */
        NRF_UARTE1->ENABLE = 8UL; /* UARTE enable */
        bsp_delay_us(50U); /* Allow PNP current source & UARTE line to settle */
        trs_kick_tx_locked();
        __set_PRIMASK(primask);
    } else {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        s_enabled = false;
        NRF_TIMER2->TASKS_STOP = 1UL;
        NRF_UARTE1->EVENTS_TXSTOPPED = 0UL;
        NRF_UARTE1->TASKS_STOPTX = 1UL;
        for (uint32_t g = 4000UL; NRF_UARTE1->EVENTS_TXSTOPPED == 0UL && g > 0UL; g--) {}
        NRF_UARTE1->ENABLE = 0UL;
        s_tx_busy = false;
        s_rt_ring.head = s_rt_ring.tail = 0U;
        s_voice_ring.head = s_voice_ring.tail = 0U;
        bsp_gpio_write(SP1_PIN_TRS_MIDI_RING, true); /* Active-LOW -> OFF */
        __set_PRIMASK(primask);

        /* Unguard CS42L42 headphone driver AFTER disabling Ring PNP and outside IRQ lock */
        hal_audio_set_hp_midi_guard(false);
    }
}

bool hal_trs_midi_send(const uint8_t *msg, size_t len) {
    if (!s_enabled || !msg || len == 0U || len > 3U) {
        return false;
    }

    if (len == 1U && is_realtime_byte(msg[0])) {
        return hal_trs_midi_send_realtime(msg[0]);
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* Atomic check: ensure full 1..3 byte channel message fits in Tier 1 */
    uint16_t used = (uint16_t)((s_voice_ring.head - s_voice_ring.tail + TRS_VOICE_RING_SIZE) % TRS_VOICE_RING_SIZE);
    uint16_t free_slots = (uint16_t)(TRS_VOICE_RING_SIZE - 1U - used);
    bool ok = false;
    if (free_slots >= len) {
        for (size_t i = 0; i < len; i++) {
            (void)voice_push(msg[i]);
        }
        trs_kick_tx_locked();
        ok = true;
    } else {
        s_drop_count++;
    }

    __set_PRIMASK(primask);
    return ok;
}

bool hal_trs_midi_send_realtime(uint8_t rt_byte) {
    if (!s_enabled) {
        return false;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    bool ok = rt_push(rt_byte);
    if (ok) {
        trs_kick_tx_locked();
    } else {
        s_drop_count++;
    }

    __set_PRIMASK(primask);
    return ok;
}

#else /* DUBSPECIAL_HOST_TEST */

static uint32_t s_host_pacing_rem_us = 0U;
static uint8_t s_host_tx_out[512];
static uint16_t s_host_tx_head = 0U;
static uint16_t s_host_tx_tail = 0U;

static void host_pump_byte(void) {
    if (!s_enabled || s_host_pacing_rem_us > 0U) {
        return;
    }
    uint8_t b = 0U;
    if (!pop_next_byte(&b)) {
        return;
    }
    uint16_t next = (uint16_t)((s_host_tx_head + 1U) % 512U);
    if (next != s_host_tx_tail) {
        s_host_tx_out[s_host_tx_head] = b;
        s_host_tx_head = next;
    }
    s_tx_count++;
    s_host_pacing_rem_us = TRS_BYTE_PERIOD_US;
}

void hal_trs_midi_init(void) {
    s_rt_ring.head = s_rt_ring.tail = 0U;
    s_voice_ring.head = s_voice_ring.tail = 0U;
    s_host_tx_head = s_host_tx_tail = 0U;
    s_host_pacing_rem_us = 0U;
    s_tx_count = 0U;
    s_drop_count = 0U;
    hal_trs_midi_set_enabled(false);
}

void hal_trs_midi_set_enabled(bool enable) {
    s_enabled = enable;
    if (enable) {
        hal_audio_set_hp_midi_guard(true);
        bsp_gpio_write(SP1_PIN_TRS_MIDI_RING, false);
    } else {
        s_host_pacing_rem_us = 0U;
        bsp_gpio_write(SP1_PIN_TRS_MIDI_RING, true);
        hal_audio_set_hp_midi_guard(false);
    }
}

bool hal_trs_midi_send(const uint8_t *msg, size_t len) {
    if (!s_enabled || !msg || len == 0U || len > 3U) {
        return false;
    }
    if (len == 1U && is_realtime_byte(msg[0])) {
        return hal_trs_midi_send_realtime(msg[0]);
    }
    uint16_t used = (uint16_t)((s_voice_ring.head - s_voice_ring.tail + TRS_VOICE_RING_SIZE) % TRS_VOICE_RING_SIZE);
    uint16_t free_slots = (uint16_t)(TRS_VOICE_RING_SIZE - 1U - used);
    if (free_slots < len) {
        s_drop_count++;
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        (void)voice_push(msg[i]);
    }
    host_pump_byte();
    return true;
}

bool hal_trs_midi_send_realtime(uint8_t rt_byte) {
    if (!s_enabled) {
        return false;
    }
    if (!rt_push(rt_byte)) {
        s_drop_count++;
        return false;
    }
    host_pump_byte();
    return true;
}

bool hal_trs_midi_host_pop_tx(uint8_t *out_byte) {
    if (!out_byte || s_host_tx_head == s_host_tx_tail) {
        return false;
    }
    *out_byte = s_host_tx_out[s_host_tx_tail];
    s_host_tx_tail = (uint16_t)((s_host_tx_tail + 1U) % 512U);
    return true;
}

void hal_trs_midi_host_step_us(uint32_t us) {
    while (us > 0U) {
        if (s_host_pacing_rem_us > 0U) {
            uint32_t d = (us < s_host_pacing_rem_us) ? us : s_host_pacing_rem_us;
            s_host_pacing_rem_us -= d;
            us -= d;
        }
        if (s_host_pacing_rem_us == 0U) {
            uint16_t prev_cnt = (uint16_t)s_tx_count;
            host_pump_byte();
            if ((uint16_t)s_tx_count == prev_cnt) {
                break;
            }
        }
    }
}

size_t hal_trs_midi_host_queued_rt(void) {
    return (size_t)((s_rt_ring.head - s_rt_ring.tail + TRS_RT_RING_SIZE) % TRS_RT_RING_SIZE);
}

size_t hal_trs_midi_host_queued_voice(void) {
    return (size_t)((s_voice_ring.head - s_voice_ring.tail + TRS_VOICE_RING_SIZE) % TRS_VOICE_RING_SIZE);
}

#endif /* DUBSPECIAL_HOST_TEST */

bool hal_trs_midi_is_enabled(void) {
    return s_enabled;
}

uint32_t hal_trs_midi_tx_bytes(void) {
    return s_tx_count;
}

uint32_t hal_trs_midi_drops(void) {
    return s_drop_count;
}
