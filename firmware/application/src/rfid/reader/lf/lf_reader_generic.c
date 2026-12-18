#include "lf_reader_generic.h"
#include "lf_reader_data.h"

#include "bsp_delay.h"
#include "bsp_wdt.h"
#include "bsp_time.h"
#include "circular_buffer.h"
#include "lf_125khz_radio.h"
#include "lf_reader_data.h"
#include "protocols/protocols.h"

#define NRF_LOG_MODULE_NAME lfgeneric
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
NRF_LOG_MODULE_REGISTER();

/*
 * Circular buffer for SAADC samples.
 * Increased from 128 to 512 to reduce overrun risk during USB transfer.
 * The main loop drains it as fast as possible into the output buffer.
 */
#define CIRCULAR_BUFFER_SIZE (512)
static circular_buffer cb;

static void saadc_cb(nrf_saadc_value_t *vals, size_t size) {
    for (int i = 0; i < size; i++) {
        nrf_saadc_value_t val = vals[i];
        if (!cb_push_back(&cb, &val)) {
            return;  /* buffer full — oldest samples dropped */
        }
    }
}

/*
 * The SAADC hands over blocks of 2048 samples (ADC_BUF_SIZE in ble_main.c),
 * more than this buffer holds, so the plain callback above drops the end of
 * every block. The debug capture decimates here instead: the minimum of each
 * group of m_decim samples, so a block fits in the buffer.
 */
static uint8_t m_decim = 1;
static int16_t m_dmin = INT16_MAX;
static uint8_t m_dcount = 0;
static uint32_t m_dropped = 0;

static void saadc_decim_cb(nrf_saadc_value_t *vals, size_t size) {
    for (size_t i = 0; i < size; i++) {
        if (vals[i] < m_dmin) {
            m_dmin = vals[i];
        }
        if (++m_dcount < m_decim) {
            continue;
        }
        uint16_t v = m_dmin < 0 ? 0 : (uint16_t)m_dmin;
        m_dmin = INT16_MAX;
        m_dcount = 0;
        if (!cb_push_back(&cb, &v)) {
            m_dropped++;
        }
    }
}

static void init_saadc_hw(void) {
    lf_125khz_radio_saadc_enable(saadc_cb);
}

static void uninit_saadc_hw(void) {
    lf_125khz_radio_saadc_disable();
}

bool raw_read_to_buffer(uint8_t *data, size_t maxlen, uint32_t timeout_ms, size_t *outlen) {
    *outlen = 0;

    cb_init(&cb, CIRCULAR_BUFFER_SIZE, sizeof(uint16_t));
    init_saadc_hw();
    start_lf_125khz_radio();

    /* Wait for antenna to settle before capturing.
     * The LC circuit rings for ~400µs on field startup, then takes
     * another ~800µs to reach steady state. Skip 2ms to be safe. */
    bsp_delay_ms(2);

    autotimer *p_at = bsp_obtain_timer(0);
    while (NO_TIMEOUT_1MS(p_at, timeout_ms) && *outlen < maxlen) {
        uint16_t val = 0;
        while (cb_pop_front(&cb, &val) && *outlen < maxlen) {
            val = val >> 5;  /* 14-bit ADC → 9-bit, then >>5 gives 8-bit */
            data[*outlen] = val > 0xff ? 0xff : (uint8_t)val;
            ++(*outlen);
        }
        bsp_wdt_feed();  /* prevent watchdog reset during long captures */
    }

    bsp_return_timer(p_at);
    stop_lf_125khz_radio();
    uninit_saadc_hw();
    cb_free(&cb);

    return true;
}

/*
 * Debug capture for the FDX-B work: the same carrier switch the FDX-B reader
 * uses, and either ADC samples or the comparator edge intervals (in carrier
 * cycles, capped at 0xff) that the ASK/biphase decoders are fed.
 */
static void edge_cb(void) {
    uint32_t cntr = get_lf_counter_value();
    uint16_t val = cntr > 0xff ? 0xff : (uint16_t)cntr;
    cb_push_back(&cb, &val);
    clear_lf_counter_value();
}

bool raw_read_to_buffer_ex(uint8_t *data, size_t maxlen, uint32_t timeout_ms, size_t *outlen, uint8_t mode) {
    bool carrier134 = mode & LF_RAW_MODE_134KHZ;
    bool edges = mode & LF_RAW_MODE_EDGES;
    *outlen = 0;

    cb_init(&cb, CIRCULAR_BUFFER_SIZE, sizeof(uint16_t));
    if (carrier134) {
        lf_radio_set_carrier(LF_CARRIER_134KHZ);
    }
    if (edges) {
        register_rio_callback(edge_cb);
        lf_125khz_radio_gpiote_enable();
    } else {
        m_decim = (mode & LF_RAW_MODE_DECIM4) ? 4 : 1;
        m_dmin = INT16_MAX;
        m_dcount = 0;
        m_dropped = 0;
        lf_125khz_radio_saadc_enable(saadc_decim_cb);
    }
    start_lf_125khz_radio();
    bsp_delay_ms(2);
    if (edges) {
        uint16_t dummy;
        while (cb_pop_front(&cb, &dummy)) {
        }
    }

    autotimer *p_at = bsp_obtain_timer(0);
    while (NO_TIMEOUT_1MS(p_at, timeout_ms) && *outlen < maxlen) {
        uint16_t val = 0;
        while (cb_pop_front(&cb, &val) && *outlen < maxlen) {
            if (!edges) {
                val = val >> 5;
            }
            if (val > 0xff) {
                val = 0xff;
            }
            data[*outlen] = (uint8_t)val;
            ++(*outlen);
        }
        bsp_wdt_feed();
    }

    bsp_return_timer(p_at);
    stop_lf_125khz_radio();
    if (edges) {
        lf_125khz_radio_gpiote_disable();
        unregister_rio_callback();
    } else {
        uninit_saadc_hw();
    }
    if (carrier134) {
        lf_radio_set_carrier(LF_CARRIER_125KHZ);
    }
    if (m_dropped) {
        NRF_LOG_INFO("raw capture dropped %d samples", m_dropped);
    }
    cb_free(&cb);
    return true;
}
