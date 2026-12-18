#include "lf_reader_data.h"

#include <string.h>

#include "bsp_delay.h"
#include "bsp_time.h"
#include "bsp_wdt.h"
#include "circular_buffer.h"
#include "hw_connect.h"
#include "lf_125khz_radio.h"
#include "nrf_gpio.h"
#include "nrfx_saadc.h"
#include "protocols/fdxb.h"
#include "protocols/protocols.h"
#include "rfid_main.h"
#include "rgb_marquee.h"
#include "utils/dipdetect.h"

#define NRF_LOG_MODULE_NAME fdxb_reader
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
NRF_LOG_MODULE_REGISTER();

/*
 * FDX-B is read from ADC samples, not from the comparator edges the other ASK
 * readers use. At RF/32 the comparator misses the shortest dips of the
 * envelope, even with a tag lying on the antenna, and a frame needs 128 bits
 * in a row. In the samples every rising step shows as a dip and a sharp rise;
 * see utils/dipdetect.h.
 *
 * The SAADC hands over blocks of 2048 samples, one per carrier cycle. The
 * callback keeps the lowest of every four, which keeps the dips (each is
 * several samples wide) and makes a block fit in the buffer.
 */
#define FDXB_DECIMATION (4)
#define FDXB_BUFFER_SIZE (640)

// The signal changes shape with the coupling, so several detectors run side by
// side, each feeding its own decoder. A decoder reports a tag only after two
// frames agree, so a detector that is wrong for the signal reports nothing.
static const uint8_t m_dip_prominence[] = {20, 40, 70};
static const uint8_t m_min_jump[] = {25, 40};
#define FDXB_DIPS (sizeof(m_dip_prominence))
#define FDXB_JUMPS (sizeof(m_min_jump))
#define FDXB_DECODERS (FDXB_DIPS + FDXB_JUMPS)

static circular_buffer cb;
static int16_t m_min;
static uint8_t m_count;

static void fdxb_saadc_cb(nrf_saadc_value_t *vals, size_t size) {
    for (size_t i = 0; i < size; i++) {
        if (vals[i] < m_min) {
            m_min = vals[i];
        }
        if (++m_count < FDXB_DECIMATION) {
            continue;
        }
        // 14-bit sample to 8 bits, as the generic ADC read returns them
        int16_t v = m_min < 0 ? 0 : (m_min >> 5);
        uint16_t val = v > 0xff ? 0xff : (uint16_t)v;
        m_min = INT16_MAX;
        m_count = 0;
        cb_push_back(&cb, &val);
    }
}

// Three green blinks of all LEDs, so a read can be seen without the client.
static void fdxb_found_blink(void) {
    uint32_t *led_pins = hw_get_led_array();
    rgb_marquee_stop();
    set_slot_light_color(RGB_GREEN);
    for (int blink = 0; blink < 3; blink++) {
        for (int i = 0; i < RGB_LIST_NUM; i++) {
            nrf_gpio_pin_set(led_pins[i]);
        }
        bsp_delay_ms(200);
        for (int i = 0; i < RGB_LIST_NUM; i++) {
            nrf_gpio_pin_clear(led_pins[i]);
        }
        bsp_delay_ms(120);
        bsp_wdt_feed();
    }
    light_up_by_slot();
}

/**
 * Read an FDX-B tag.
 *
 * @param data: output, the 13 bytes of frame data (see fdxb.h)
 */
bool fdxb_read(uint8_t *data, uint32_t timeout_ms) {
    void *codec[FDXB_DECODERS] = {NULL};
    dipdetect dips[FDXB_DIPS];
    jumpdetect jumps[FDXB_JUMPS];
    bool ok = false;

    for (size_t k = 0; k < FDXB_DECODERS; k++) {
        codec[k] = fdxb.alloc();
        if (codec[k] == NULL) {
            goto out;
        }
        fdxb.decoder.start(codec[k], 0);
    }
    for (size_t k = 0; k < FDXB_DIPS; k++) {
        dipdetect_init(&dips[k], m_dip_prominence[k], FDXB_DECIMATION);
    }
    for (size_t k = 0; k < FDXB_JUMPS; k++) {
        jumpdetect_init(&jumps[k], m_min_jump[k], FDXB_DECIMATION);
    }

    cb_init(&cb, FDXB_BUFFER_SIZE, sizeof(uint16_t));
    m_min = INT16_MAX;
    m_count = 0;

    // FDX-B tags are read at 134.2 kHz. The carrier is changed while the PWM
    // is stopped, and set back to 125 kHz below for the other LF commands.
    lf_radio_set_carrier(LF_CARRIER_134KHZ);
    lf_125khz_radio_saadc_enable(fdxb_saadc_cb);
    start_lf_125khz_radio();

    autotimer *p_at = bsp_obtain_timer(0);
    while (!ok && NO_TIMEOUT_1MS(p_at, timeout_ms)) {
        uint16_t val = 0;
        while (!ok && cb_pop_front(&cb, &val)) {
            for (size_t k = 0; k < FDXB_DECODERS && !ok; k++) {
                uint8_t interval = k < FDXB_DIPS
                                       ? dipdetect_feed(&dips[k], (uint8_t)val)
                                       : jumpdetect_feed(&jumps[k - FDXB_DIPS], (uint8_t)val);
                if (interval && fdxb.decoder.feed(codec[k], interval)) {
                    memcpy(data, fdxb.get_data(codec[k]), fdxb.data_size);
                    ok = true;
                }
            }
        }
        bsp_wdt_feed();
    }
    bsp_return_timer(p_at);

    stop_lf_125khz_radio();
    lf_125khz_radio_saadc_disable();
    lf_radio_set_carrier(LF_CARRIER_125KHZ);
    cb_free(&cb);

    if (ok) {
        fdxb_found_blink();
    }

out:
    for (size_t k = 0; k < FDXB_DECODERS; k++) {
        if (codec[k] != NULL) {
            fdxb.free(codec[k]);
        }
    }
    return ok;
}
