// nRF52 hardware model for the uMyo BLE simulator.
//
// Replaces urf_timer.c, urf_radio.c, urf_uart.c, the SMP/encryption units and the uMyo sensor
// drivers. What matters for BLE is modelled exactly:
//   TIMER3   - compare/clear/stop semantics and the IRQ handler logic of urf_timer.c
//              (delayed first period, one-shot adjustment), 16 ticks per microsecond.
//   RADIO    - RX on a channel/access address; at END the END->DISABLE and DISABLED->TXEN
//              shorts are sampled *before* the interrupt runs (RX disable takes ~0 us, so the
//              hardware has already committed to transmitting); the reply is whatever
//              PACKETPTR points to when the IRQ returns; after TX, a still-armed TXEN short is
//              a second (stray) transmission. RAM layout S0/LENGTH/S1(=0)/payload, MAXLEN.
// Everything else is a deterministic stub.
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sim.h"
#include "nrf.h"
#include "urf_timer.h"
#include "urf_radio.h"
#include "urf_uart.h"
#include "ble_const.h"
#include "urf_ble_encryption.h"
#include "urf_ble_smp_process.h"
#include "leds.h"
#include "adc_read.h"
#include "lsm6ds3.h"
#include "qmc7983.h"
#include "persistent_storage.h"
#include "fft_opt.h"
#include "fast_math.h"
#include "urf_star_protocol.h"

int64_t sim_now_ns = 0;
DWT_Type sim_DWT;
CoreDebug_Type sim_CoreDebug;

// ---------------- RNG (xorshift64*) ----------------
static uint64_t rng_state = 88172645463325252ULL;
void rng_seed(uint64_t s) { rng_state = s ? s * 0x9E3779B97F4A7C15ULL : 88172645463325252ULL; rng_u32(); }
uint32_t rng_u32(void)
{
    rng_state ^= rng_state >> 12;
    rng_state ^= rng_state << 25;
    rng_state ^= rng_state >> 27;
    return (uint32_t)((rng_state * 2685821657736338717ULL) >> 32);
}
double rng_unit(void) { return rng_u32() / 4294967296.0; }
int rng_range(int lo, int hi) { return lo + (int)(rng_unit() * (hi - lo + 1)); }

// ---------------- interrupts ----------------
static int irq_disable_depth = 0;
void sim_irq_disable(void) { irq_disable_depth++; }
// On hardware __disable_irq()/__enable_irq() set/clear one PRIMASK bit: they don't nest.
// The depth here only exists to catch code that relies on nesting.
void sim_irq_enable(void)
{
    if (irq_disable_depth <= 0)
        sim_violation("IRQ_ENABLE_UNBALANCED", "__enable_irq() without matching __disable_irq()");
    else
    {
        if (irq_disable_depth > 1)
            sim_violation("IRQ_NESTED_ENABLE", "__enable_irq() inside an outer __disable_irq() section: hardware re-enables interrupts here");
        irq_disable_depth--;
    }
}
uint32_t sim_get_primask(void) { return irq_disable_depth > 0; }
void sim_set_primask(uint32_t v)
{
    if (v) { if (irq_disable_depth > 1) irq_disable_depth--; } // restoring "disabled" after a nested section
    else irq_disable_depth = 0;
}

// ---------------- channels ----------------
int ble_chan_to_freq(int ch)
{
    if (ch == 37) return 2;
    if (ch == 38) return 26;
    if (ch == 39) return 80;
    if (ch < 0 || ch > 36) return -1;
    return ch < 11 ? 4 + 2 * ch : 6 + 2 * ch;
}
int ble_freq_to_chan(int freq)
{
    for (int ch = 0; ch < 40; ch++)
        if (ble_chan_to_freq(ch) == freq)
            return ch;
    return -1;
}

static void apply_tasks(void);
static void apply_tasks_extern(void) { apply_tasks(); }

// ================= TIMER3 (urf_timer.c) =================
static void (*timed_event)(void) = 0;
static int timed_event_repeat = 0;
static int timed_event_delayed = 0;
static uint32_t timed_event_period = 0;
static int timed_event_adjustment = 0;
static int timed_event_adjustment_state = 0;
static int t3_running = 0;
static int t3_clear_on_compare = 0;
static int64_t t3_start_ns = 0;
static uint32_t t3_cc = 0;

static int64_t ticks_ns(uint32_t ticks) { return (int64_t)ticks * 1000 / 16; }

void schedule_event(uint32_t steps_dt, void (*tm_event)(void), int repeated)
{
    timed_event_repeat = repeated;
    timed_event_period = steps_dt;
    timed_event = tm_event;
    t3_start_ns = sim_now_ns; // TASKS_STOP + TASKS_CLEAR + TASKS_START
    t3_cc = steps_dt;
    t3_clear_on_compare = repeated; // SHORTS: compare->clear (repeat) or compare->stop
    t3_running = 1;
}
void schedule_event_delayed(uint32_t delay, uint32_t steps_dt, void (*tm_event)(void), int repeated)
{
    (void)repeated;
    timed_event_delayed = 1;
    schedule_event(delay, tm_event, 1);
    timed_event_period = steps_dt;
}
void schedule_event_stop() { t3_running = 0; }
// urf_timer.c schedule_event_shift(): CAPTURE[3] = counter; CC[0] += dt unless < 50 us ahead
int schedule_event_shift(int dt)
{
    uint32_t cnt = t3_running ? (uint32_t)((sim_now_ns - t3_start_ns) * 16 / 1000) : 0;
    uint32_t cc = t3_cc + dt;
    if ((int32_t)(cc - cnt) < 50 * 16) return 0;
    t3_cc = cc;
    timed_event_delayed = 1;
    return 1;
}
// urf_timer.c: CC[0] - captured counter. The counter restarts at every compare (CLEAR short).
uint32_t schedule_event_remaining_us(void)
{
    if (!t3_running) return 0;
    int64_t left = t3_start_ns + ticks_ns(t3_cc) - sim_now_ns;
    return left > 0 ? (uint32_t)(left / NS_PER_US) : 0;
}
void schedule_event_adjust(int dt)
{
    timed_event_adjustment = dt;
    timed_event_adjustment_state = 1;
}
void schedule_subevent1(uint32_t steps_dt, void (*tm_event)(void)) { (void)steps_dt; (void)tm_event; sim_fatal("schedule_subevent1 not modelled"); }
void schedule_subevent2(uint32_t steps_dt, void (*tm_event)(void)) { (void)steps_dt; (void)tm_event; sim_fatal("schedule_subevent2 not modelled"); }
void schedule_event_cancel_sub1() {}
void schedule_event_cancel_sub2() {}

int64_t hw_timer_next(void) { return t3_running ? t3_start_ns + ticks_ns(t3_cc) : INT64_MAX; }

static void timer3_irq_handler(void);
static int t3_irq_pending = 0, t3_coalesced = 0;
static int64_t t3_irq_since = 0;

// COMPARE[0]: the hardware part (CLEAR/STOP short) happens on time; the interrupt handler only
// when the CPU runs. While it is held off, further compares just set the same event again.
void hw_timer_fire(void)
{
    int64_t ft = hw_timer_next();
    if (t3_clear_on_compare)
        t3_start_ns = ft;
    else
        t3_running = 0;
    if (hw_cpu_stalled())
    {
        if (t3_irq_pending) t3_coalesced++;
        else { t3_irq_pending = 1; t3_irq_since = ft; }
        return;
    }
    timer3_irq_handler();
}

static void timer3_irq_handler(void) // urf_timer.c TIMER3_IRQHandler
{
    if (timed_event_delayed)
    {
        t3_cc = timed_event_period;
        timed_event_delayed = 0;
    }
    if (timed_event)
        timed_event();
    apply_tasks_extern();
    if (!timed_event_adjustment_state)
        return;
    if (timed_event_adjustment_state == 1)
    {
        uint32_t nt = timed_event_period + timed_event_adjustment;
        if (nt < 50) nt = 50;
        t3_cc = nt;
        timed_event_adjustment_state = 2;
    }
    else if (timed_event_adjustment_state == 2)
    {
        t3_cc = timed_event_period;
        timed_event_adjustment_state = 0;
    }
}

uint32_t micros() { return (uint32_t)(sim_now_ns / NS_PER_US); }
uint32_t micros_count() { return micros(); }
uint32_t millis() { return (uint32_t)(sim_now_ns / NS_PER_MS); }
uint32_t seconds() { return (uint32_t)(sim_now_ns / 1000000000LL); }
void time_start() {}
void time_pause() {}
void time_resume() {}
void time_stop() {}
void time_adjust(int ms_shift) { (void)ms_shift; }
void delay_ms(uint32_t ms) { (void)ms; }
void delay_mcs(uint32_t mcs) { (void)mcs; }

// ================= RADIO =================
// nRF52832 timings (Product Specification v1.4, RADIO): TXEN/RXEN ramp-up 140 us (default
// mode), RX->DISABLED ~0 us, TX->DISABLED ~6 us. T_IFS 150 us is enforced by the TIFS register.
extern volatile uint8_t ble_tx_buffer[270];
extern volatile uint8_t ble_rx_buffer[270];
extern volatile uint8_t ble_tx_buffer_encr[270];
extern volatile uint8_t ble_rx_buffer_encr[270];

#define ST_DISABLED 0
#define ST_RXRU 1
#define ST_RXIDLE 2
#define ST_RX 3
#define ST_TXRU 9
#define ST_TXIDLE 10
#define ST_TX 11
#define RAMP_NS (140 * NS_PER_US)

static void (*radio_irq)(void) = 0;
static int64_t rx_ready_ns = 0;   // RXRU -> RX at this time
static int spont_tx = 0;          // rf_mode_tx_only() started a transmission
static air_pdu_t spont_pdu;
static int spont_channel;
static int64_t spont_start;
static int stray_tx = 0;
static int auto_tx_armed = 0;     // DISABLED->TXEN fired at the last END
static int tx_aborts = 0;
int hw_radio_tx_aborts(void) { return tx_aborts; }

static void set_state(int st) { *(volatile uint32_t *)&NRF_RADIO->STATE = st; }
static int get_state(void) { return NRF_RADIO->STATE; }
static int receiving(void) { int st = get_state(); return st == ST_RX || st == ST_RXRU; }

static volatile uint8_t *resolve_ptr(uint32_t p)
{
    if (p == (uint32_t)(uintptr_t)ble_rx_buffer) return ble_rx_buffer;
    if (p == (uint32_t)(uintptr_t)ble_tx_buffer) return ble_tx_buffer;
    if (p == (uint32_t)(uintptr_t)ble_rx_buffer_encr) return ble_rx_buffer_encr;
    if (p == (uint32_t)(uintptr_t)ble_tx_buffer_encr) return ble_tx_buffer_encr;
    return 0;
}
static const char *ptr_name(uint32_t p)
{
    if (p == (uint32_t)(uintptr_t)ble_rx_buffer) return "ble_rx_buffer";
    if (p == (uint32_t)(uintptr_t)ble_tx_buffer) return "ble_tx_buffer";
    if (p == (uint32_t)(uintptr_t)ble_rx_buffer_encr) return "ble_rx_buffer_encr";
    if (p == (uint32_t)(uintptr_t)ble_tx_buffer_encr) return "ble_tx_buffer_encr";
    return "?";
}

static void radio_off(void)
{
    auto_tx_armed = 0;
    spont_tx = 0;
    set_state(ST_DISABLED);
}

// A bare TASKS_DISABLE write (ble_LL_hop, ble_LL_radio_off) takes effect immediately
static void apply_tasks(void)
{
    if (NRF_RADIO->TASKS_DISABLE)
    {
        NRF_RADIO->TASKS_DISABLE = 0;
        if (get_state() != ST_DISABLED)
            radio_off();
    }
}

static int radio_irq_pending = 0;
static int64_t radio_irq_since = 0;
static void run_irq(void)
{
    if (!radio_irq)
        sim_fatal("radio interrupt fired with no handler installed");
    if (hw_cpu_stalled())
    {
        // the event stays set; the handler runs when the CPU does (hw_stall_release)
        if (!radio_irq_pending) { radio_irq_pending = 1; radio_irq_since = sim_now_ns; }
        return;
    }
    radio_irq();
    apply_tasks();
}

// ================= CPU stalls (NVMC) =================
// nRF52832 PS, NVMC: "The CPU is halted while the NVMC is writing to the Flash" / "... performs
// the erase operation". Peripherals keep running; interrupt handlers wait.
static int64_t stall_until_ns = 0;
static int64_t stall_started_ns = 0;
static int64_t stall_total_ns = 0, stall_max_ns = 0;
static int stall_blocked_irqs = 0;
int hw_cpu_stalled(void) { return sim_now_ns < stall_until_ns; }
int64_t hw_cpu_stall_end(void) { return stall_until_ns; }
void hw_cpu_stall(int64_t ns)
{
    if (stall_until_ns <= sim_now_ns)
    {
        stall_until_ns = sim_now_ns;
        stall_started_ns = sim_now_ns;
    }
    stall_until_ns += ns;
    stall_total_ns += ns;
    if (stall_until_ns - stall_started_ns > stall_max_ns) stall_max_ns = stall_until_ns - stall_started_ns;
}
int64_t hw_stall_irq_due(void) { return (radio_irq_pending || t3_irq_pending) ? stall_until_ns : INT64_MAX; }
void hw_stall_release(void)
{
    int64_t len = stall_until_ns - stall_started_ns;
    if (radio_irq_pending)
    {
        radio_irq_pending = 0;
        stall_blocked_irqs++;
        sim_violation("CPU_STALL_BLOCKED_IRQ", "flash operation (%.0f us) held off the RADIO interrupt for %.0f us",
                      len / 1e3, (sim_now_ns - radio_irq_since) / 1e3);
        radio_irq();
        apply_tasks();
    }
    if (t3_irq_pending)
    {
        t3_irq_pending = 0;
        stall_blocked_irqs++;
        sim_violation("CPU_STALL_BLOCKED_IRQ", "flash operation (%.0f us) held off the TIMER3 (hop) interrupt for %.0f us%s",
                      len / 1e3, (sim_now_ns - t3_irq_since) / 1e3, t3_coalesced ? ", compares merged: hops lost" : "");
        t3_coalesced = 0;
        timer3_irq_handler();
    }
}
void hw_stall_stats(int64_t *total_ns, int64_t *max_ns, int *blocked)
{
    *total_ns = stall_total_ns;
    *max_ns = stall_max_ns;
    *blocked = stall_blocked_irqs;
}

void rf_override_irq(void (*new_irq))
{
    radio_irq = (void (*)(void))new_irq;
}
void rf_dettach_rx_irq() {}
void rf_dettach_tx_irq() {}
void rf_attach_rx_irq(void (*rx_irq)) { (void)rx_irq; }
void rf_attach_tx_irq(void (*tx_irq)) { (void)tx_irq; }
void rf_clear_events()
{
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->EVENTS_DISABLED = 0;
}
// urf_radio.c: returns early (SHORTS untouched) when already disabled
void rf_disable()
{
    apply_tasks();
    if (get_state() == ST_DISABLED)
        return;
    NRF_RADIO->SHORTS = 0;
    NRF_RADIO->EVENTS_DISABLED = 0;
    radio_off();
}
void rf_mode_rx_only()
{
    apply_tasks();
    int st = get_state();
    if (!(st == ST_RX || st == ST_RXRU || st == ST_RXIDLE))
        rf_disable();
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
    // TASKS_RXEN only works from DISABLED: in RXIDLE the radio stays deaf
    if (get_state() == ST_DISABLED)
    {
        set_state(ST_RXRU);
        rx_ready_ns = sim_now_ns + RAMP_NS;
    }
    else if (get_state() == ST_RXIDLE)
        sim_log(2, "radio: RXEN in RXIDLE has no effect (receiver stays off)");
}
void rf_mode_tx_only()
{
    apply_tasks();
    int st = get_state();
    if (!(st == ST_TXRU || st == ST_TXIDLE))
        rf_disable();
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    if (get_state() == ST_TXIDLE)
    {
        sim_log(1, "radio: TXEN in TXIDLE has no effect");
        return;
    }
    if (get_state() == ST_TXRU && auto_tx_armed)
        auto_tx_armed = 0; // ramp-up already running: this transmission replaces the automatic one
    volatile uint8_t *b = resolve_ptr(NRF_RADIO->PACKETPTR);
    if (!b)
        sim_fatal("rf_mode_tx_only: PACKETPTR 0x%08X is not a known buffer", NRF_RADIO->PACKETPTR);
    spont_pdu.hdr = b[0];
    spont_pdu.len = b[1];
    for (int i = 0; i < spont_pdu.len; i++)
        spont_pdu.payload[i] = b[3 + i];
    spont_channel = ble_freq_to_chan(NRF_RADIO->FREQUENCY);
    spont_start = sim_now_ns + RAMP_NS;
    spont_tx = 1;
    set_state(ST_TXRU);
}
void rf_mode_tx_then_rx() { sim_fatal("rf_mode_tx_then_rx not modelled"); }
void rf_init(int channel, int speed, int crc_len) { (void)channel; (void)speed; (void)crc_len; }
void rf_init_ext(int channel, int speed, int crc_len, int white_en, int s1_sz, int added_length, int max_length)
{
    (void)channel; (void)speed; (void)crc_len; (void)white_en; (void)s1_sz; (void)added_length; (void)max_length;
}
void rf_send(uint8_t *pack, int length) { (void)pack; (void)length; sim_fatal("rf_send (nRF24 mode) called in BLE simulation"); }
void rf_listen() {}

int hw_radio_stray_tx_count(void) { return stray_tx; }

int hw_radio_tx_pending(air_pdu_t *p, int *channel, int64_t *t_start)
{
    if (!spont_tx) return 0;
    *p = spont_pdu;
    *channel = spont_channel;
    *t_start = spont_start;
    return 1;
}

// END of a transmission: shorts are sampled now, then the END interrupt runs
static void tx_end_sequence(void)
{
    uint32_t sh = NRF_RADIO->SHORTS;
    int end_dis = (sh & RADIO_SHORTS_END_DISABLE_Msk) != 0;
    int txen = end_dis && (sh & RADIO_SHORTS_DISABLED_TXEN_Msk);
    int rxen = end_dis && (sh & RADIO_SHORTS_DISABLED_RXEN_Msk);
    if (txen) set_state(ST_TXRU);
    else if (rxen) { set_state(ST_RXRU); rx_ready_ns = sim_now_ns + RAMP_NS; }
    else set_state(end_dis ? ST_DISABLED : ST_TXIDLE);
    auto_tx_armed = txen;
    NRF_RADIO->EVENTS_END = 1;
    run_irq();
    if (auto_tx_armed)
    {
        stray_tx++;
        sim_violation("RADIO_STRAY_TX", "DISABLED->TXEN still armed after the peripheral's TX: radio transmits PACKETPTR=%s again",
                      ptr_name(NRF_RADIO->PACKETPTR));
        auto_tx_armed = 0;
        set_state(ST_DISABLED);
    }
}

int hw_radio_tx_finish(int64_t t_start, int64_t t_end)
{
    sim_advance_to(t_end);
    apply_tasks();
    if (!spont_tx || spont_start != t_start)
        return 0; // aborted or replaced by firmware while on air
    spont_tx = 0;
    set_state(ST_TX);
    tx_end_sequence();
    return 1;
}

uint32_t hw_radio_crcinit(void) { return NRF_RADIO->CRCINIT & 0xFFFFFF; }
int hw_radio_channel(void) { return ble_freq_to_chan(NRF_RADIO->FREQUENCY); }

static uint32_t radio_aa(void) { return (NRF_RADIO->BASE0 >> 8) | ((NRF_RADIO->PREFIX0 & 0xFF) << 24); }

int hw_radio_rx_ready(int channel, uint32_t aa, int *why_not)
{
    apply_tasks();
    int wn = 0;
    if (!receiving() || spont_tx) wn = 1;
    else if (radio_aa() != aa) wn = 3;
    else if (rx_ready_ns > sim_now_ns) wn = 4;
    else if (ble_freq_to_chan(NRF_RADIO->FREQUENCY) != channel) wn = 2;
    if (why_not) *why_not = wn;
    return wn == 0;
}

int hw_radio_receive(int64_t t_start, const air_pdu_t *p, int crc_ok, air_pdu_t *reply, int64_t *reply_start)
{
    int channel = ble_freq_to_chan(NRF_RADIO->FREQUENCY);
    uint32_t aa = radio_aa();
    if ((NRF_RADIO->DATAWHITEIV & 0x3F) != (uint32_t)channel)
        crc_ok = 0; // wrong whitening seed: garbage
    // ADDRESS (preamble + access address)
    sim_advance_to(t_start + 40 * NS_PER_US);
    apply_tasks();
    if (!receiving() || ble_freq_to_chan(NRF_RADIO->FREQUENCY) != channel || radio_aa() != aa)
        return 0;
    set_state(ST_RX);
    NRF_RADIO->EVENTS_ADDRESS = 1;
    run_irq();
    // END
    sim_advance_to(t_start + airtime_ns(p->len));
    apply_tasks();
    if (get_state() != ST_RX || ble_freq_to_chan(NRF_RADIO->FREQUENCY) != channel)
        return 0; // receiver turned off mid-packet
    volatile uint8_t *b = resolve_ptr(NRF_RADIO->PACKETPTR);
    if (!b)
        sim_fatal("RX into unknown buffer PACKETPTR=0x%08X", NRF_RADIO->PACKETPTR);
    if (b != ble_rx_buffer && b != ble_rx_buffer_encr)
        sim_violation("RADIO_RX_INTO_TX_BUFFER", "radio receives into %s", ptr_name(NRF_RADIO->PACKETPTR));
    int maxlen = NRF_RADIO->PCNF1 & 0xFF;
    int n = p->len;
    if (n > maxlen)
    {
        n = maxlen;
        crc_ok = 0;
    }
    b[0] = p->hdr;
    b[1] = p->len;
    b[2] = 0;
    for (int i = 0; i < n; i++)
        b[3 + i] = p->payload[i];
    if (!crc_ok)
    {
        // corrupt a few bits, header included (the receiver must not trust anything)
        int nb = 1 + rng_range(0, 3);
        for (int k = 0; k < nb; k++)
        {
            int pos = rng_range(0, n + 1);
            if (pos == 1) pos = 0;
            if (pos >= 2) pos++;
            b[pos] ^= (uint8_t)(1u << rng_range(0, 7));
        }
    }
    *(volatile uint32_t *)&NRF_RADIO->CRCSTATUS = crc_ok ? 1 : 0;
    uint32_t sh = NRF_RADIO->SHORTS;
    int end_dis = (sh & RADIO_SHORTS_END_DISABLE_Msk) != 0;
    int txen = end_dis && (sh & RADIO_SHORTS_DISABLED_TXEN_Msk);
    int rxen = end_dis && (sh & RADIO_SHORTS_DISABLED_RXEN_Msk);
    auto_tx_armed = txen;
    if (txen) set_state(ST_TXRU);
    else if (rxen) { set_state(ST_RXRU); rx_ready_ns = sim_now_ns + RAMP_NS; }
    else set_state(end_dis ? ST_DISABLED : ST_RXIDLE); // no END->START short: RXIDLE, deaf
    NRF_RADIO->EVENTS_END = 1;
    run_irq();
    if (!auto_tx_armed)
        return 0;
    // TX START after T_IFS: the radio sends what PACKETPTR points to at that moment
    *reply_start = t_start + airtime_ns(p->len) + 150 * NS_PER_US;
    sim_advance_to(*reply_start);
    apply_tasks();
    if (!auto_tx_armed)
    {
        tx_aborts++;
        sim_log(1, "radio: reply aborted during T_IFS (firmware disabled the radio)");
        return 0;
    }
    auto_tx_armed = 0;
    volatile uint8_t *t = resolve_ptr(NRF_RADIO->PACKETPTR);
    if (!t)
        sim_fatal("TX from unknown buffer PACKETPTR=0x%08X", NRF_RADIO->PACKETPTR);
    if (t == ble_rx_buffer || t == ble_rx_buffer_encr)
        sim_violation("RADIO_TX_FROM_RX_BUFFER", "reply transmitted from %s (echo of the received packet)", ptr_name(NRF_RADIO->PACKETPTR));
    reply->hdr = t[0];
    reply->len = t[1];
    int tn = reply->len;
    if (tn > maxlen)
    {
        sim_violation("RADIO_TX_OVER_MAXLEN", "TX length %d > PCNF1.MAXLEN %d", tn, maxlen);
        tn = maxlen;
        reply->len = tn;
    }
    for (int i = 0; i < tn; i++)
        reply->payload[i] = t[3 + i];
    if (t[2] != 0)
        sim_violation("RADIO_S1_NONZERO", "S1 byte of TX buffer is 0x%02X", t[2]);
    set_state(ST_TX);
    sim_advance_to(*reply_start + 40 * NS_PER_US);
    apply_tasks();
    if (get_state() != ST_TX)
    {
        tx_aborts++;
        sim_log(1, "radio: reply aborted on air");
        return 0;
    }
    NRF_RADIO->EVENTS_ADDRESS = 1;
    run_irq();
    sim_advance_to(*reply_start + airtime_ns(reply->len));
    apply_tasks();
    if (get_state() != ST_TX)
    {
        tx_aborts++;
        sim_log(1, "radio: reply aborted on air");
        return 0;
    }
    tx_end_sequence();
    return 1;
}

// ================= signals =================
uint32_t hw_emg_chunks = 0;
#define DROP_BITS (1u << 22)
static uint8_t dropped_map[DROP_BITS / 8];
void hw_note_dropped_chunk(uint32_t chunk)
{
    if (chunk < DROP_BITS) dropped_map[chunk >> 3] |= 1u << (chunk & 7);
}
int hw_chunk_was_dropped(uint32_t chunk) { return chunk < DROP_BITS && (dropped_map[chunk >> 3] >> (chunk & 7)) & 1; }
static int emg_ready = 0;
static int64_t emg_t0 = -1;
int16_t emg_value(uint32_t n)
{
    uint32_t h = n * 2654435761u;
    h ^= h >> 15;
    return (int16_t)((int32_t)(h & 0x3FFF) - 0x2000);
}
uint32_t hw_emg_overwritten = 0;
// which ADC chunk the k-th fetch returned: fetch k -> produced chunk k + offset, offset growing
// with every overwritten chunk (change points only)
static uint32_t emg_produced = 0;
#define EMG_MAPN 4096
static struct { uint32_t fetch, prod; } emg_map[EMG_MAPN];
static int emg_map_n = 0;
// SAADC finished a chunk. adc_read.c keeps one: a chunk the main loop hasn't fetched is replaced,
// and the firmware's sample counter (counting fetches) silently skips 8 samples of real time.
// (The data model stays indexed by fetches, so this shows up as EMG_CHUNK_LOST, not corruption.)
void hw_emg_make_ready(void)
{
    if (emg_t0 < 0) emg_t0 = sim_now_ns;
    if (emg_ready)
    {
        hw_emg_overwritten++;
        central_on_emg_overwrite();
    }
    emg_ready = 1;
    emg_produced++;
}
int64_t hw_emg_sample_time(uint32_t idx)
{
    uint32_t k = idx / 8, prod = k;
    for (int i = emg_map_n - 1; i >= 0; i--)
        if (emg_map[i].fetch <= k) { prod = emg_map[i].prod + (k - emg_map[i].fetch); break; }
    return emg_t0 + (int64_t)prod * SIM_EMG_CHUNK_NS;
}

void adc_init() {}
uint8_t adc_has_data() { return emg_ready; }
int adc_get_data(int16_t *raw_data, float *sp_data)
{
    if (!emg_ready) return 0;
    emg_ready = 0;
    uint32_t prod = emg_produced - 1; // the latest chunk: older unfetched ones were overwritten
    uint32_t off = emg_map_n ? emg_map[emg_map_n - 1].prod - emg_map[emg_map_n - 1].fetch : 0;
    if (prod - hw_emg_chunks != off)
    {
        if (emg_map_n >= EMG_MAPN) sim_fatal("EMG fetch map full");
        emg_map[emg_map_n].fetch = hw_emg_chunks;
        emg_map[emg_map_n].prod = prod;
        emg_map_n++;
    }
    uint32_t base = hw_emg_chunks * 8;
    for (int i = 0; i < 8; i++)
    {
        raw_data[i] = emg_value(base + i);
        sp_data[i] = 0;
    }
    hw_emg_chunks++;
    return 1;
}
uint32_t adc_read_battery() { return 3700; }

// IMU: acc x/y carry the time (ms) the sample was taken, so the receiver can check order/latency
void lsm_init(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e) { (void)a; (void)b; (void)c; (void)d; (void)e; }
uint8_t lsm_read() { return 1; }
void lsm_get_angles(int16_t *yaw, int16_t *pitch, int16_t *roll) { *yaw = 1; *pitch = 2; *roll = 3; }
void lsm_get_quat_packed(int16_t *qww, int16_t *qwx, int16_t *qwy, int16_t *qwz) { *qww = 32000; *qwx = -100; *qwy = 200; *qwz = -300; }
void lsm_get_acc(int16_t *raX, int16_t *raY, int16_t *raZ)
{
    uint32_t ms = millis();
    *raX = (int16_t)(ms & 0x7FFF);
    *raY = (int16_t)((ms >> 15) & 0x7FFF);
    *raZ = 0x1234;
}
void lsm_get_W(int16_t *rwX, int16_t *rwY, int16_t *rwZ) { *rwX = 1000; *rwY = 2000; *rwZ = 3000; }
int16_t lsm_get_roll() { return 3; }
int16_t lsm_get_yaw() { return 1; }
int16_t lsm_get_pitch() { return 2; }
int hw_gyro_zero_ok = 1; // still device at boot: the 20 s zero-offset test passes and gets stored
void lsm_get_zero_offsets_packed(uint8_t *ox, uint8_t *oy, uint8_t *oz) { *ox = 5; *oy = 6; *oz = 7; }
void lsm_set_zero_offsets_packed(uint8_t ox, uint8_t oy, uint8_t oz) { (void)ox; (void)oy; (void)oz; }
uint8_t lsm_get_zero_test_result() { return (uint8_t)hw_gyro_zero_ok; }
void qmc_init() {}
void qmc_read() {}
void qmc_get_mag(int16_t *mx, int16_t *my, int16_t *mz) { *mx = -1; *my = -2; *mz = -3; }
void qmc_get_mag_raw(int16_t *mx, int16_t *my, int16_t *mz) { *mx = -1; *my = -2; *mz = -3; }
int qmc_process_calibration() { return 0; }
void qmc_end_calibration() {}
void qmc_get_calibration_data(int16_t *min_x, int16_t *max_x, int16_t *min_y, int16_t *max_y, int16_t *min_z, int16_t *max_z)
{
    *min_x = *min_y = *min_z = -100;
    *max_x = *max_y = *max_z = 100;
}
void qmc_set_calibration_state(int16_t min_x, int16_t max_x, int16_t min_y, int16_t max_y, int16_t min_z, int16_t max_z)
{
    (void)min_x; (void)max_x; (void)min_y; (void)max_y; (void)min_z; (void)max_z;
}
void leds_init(int pin_r, int pin_g, int pin_b, int pin_corr) { (void)pin_r; (void)pin_g; (void)pin_b; (void)pin_corr; }
void leds_pulse(int r, int g, int b, int corr, int length) { (void)r; (void)g; (void)b; (void)corr; (void)length; }
void fft8_real(float *Xr, float *Yr, float *Yi)
{
    for (int i = 0; i < 8; i++) { (void)Xr[i]; Yr[i] = 0; Yi[i] = 0; }
}
float sin_f(float v) { return sinf(v); }
float cos_f(float v) { return cosf(v); }

// ================= flash (NVMC) =================
// The firmware's persistent_storage.c runs against this array (sim_storage.c). Word programs
// come through sim_flash_store(); page erases through the ERASEPAGE register, picked up at the
// next NVMC register access (the firmware polls READY after every operation).
// Timing: nRF52832 PS "Flash programming" maximums (typ. not specified): tWRITE 338 us/word,
// tERASEPAGE 89.7 ms.
#define FLASH_SIZE 0x80000u
#define FLASH_PAGE 4096u
#define STATE_PAGE 0x2B000u
#define NAME_PAGE 0x40000u
uint8_t sim_flash[FLASH_SIZE];
int64_t hw_flash_word_ns = 338 * NS_PER_US;
int64_t hw_flash_erase_ns = 89700 * NS_PER_US;
static int flash_word_writes = 0, flash_erases = 0, flash_name_writes = 0, flash_state_writes = 0;

static uint32_t flash_rd32(uint32_t a) { uint32_t v; memcpy(&v, sim_flash + a, 4); return v; }
static void flash_wr32(uint32_t a, uint32_t v) { memcpy(sim_flash + a, &v, 4); }

void sim_flash_store(uint32_t addr, uint32_t value)
{
    NRF_NVMC_Type *n = &sim_NRF_NVMC;
    if (addr & 3) sim_fatal("flash write to unaligned 0x%05X: HardFault on the device", addr);
    if (addr >= FLASH_SIZE) sim_fatal("flash write outside flash: 0x%08X", addr);
    if ((n->CONFIG & 3) != 1)
    {
        sim_violation("FLASH_WRITE_NOT_ENABLED", "word write to 0x%05X with NVMC CONFIG=%u (ignored by the device)", addr, n->CONFIG);
        return;
    }
    uint32_t page = addr & ~(FLASH_PAGE - 1);
    if (page != STATE_PAGE && page != NAME_PAGE)
        sim_violation("FLASH_WRITE_OUTSIDE_STORAGE", "word write to 0x%05X", addr);
    uint32_t old = flash_rd32(addr);
    if (value & ~old)
        sim_violation("FLASH_WRITE_NEEDS_ERASE", "0x%05X: writing 0x%08X over 0x%08X (flash can only clear bits; stored 0x%08X)",
                      addr, value, old, value & old);
    flash_wr32(addr, value & old);
    flash_word_writes++;
    if (page == NAME_PAGE && ((addr - page) & 15) == 0) flash_name_writes++;
    if (page == STATE_PAGE && ((addr - page) & 15) == 0) flash_state_writes++;
    hw_cpu_stall(hw_flash_word_ns);
}

NRF_NVMC_Type *sim_nvmc_access(void)
{
    NRF_NVMC_Type *n = &sim_NRF_NVMC;
    *(volatile uint32_t *)&n->READY = 1;
    if (n->ERASEPAGE)
    {
        uint32_t a = n->ERASEPAGE;
        n->ERASEPAGE = 0;
        if ((n->CONFIG & 3) != 2)
            sim_violation("FLASH_ERASE_NOT_ENABLED", "ERASEPAGE 0x%05X with NVMC CONFIG=%u", a, n->CONFIG);
        else if ((a & (FLASH_PAGE - 1)) || a >= FLASH_SIZE)
            sim_fatal("ERASEPAGE with a bad address 0x%08X", a);
        else
        {
            if (a != STATE_PAGE && a != NAME_PAGE) sim_violation("FLASH_ERASE_OUTSIDE_STORAGE", "erased page 0x%05X", a);
            memset(sim_flash + a, 0xFF, FLASH_PAGE);
            flash_erases++;
            hw_cpu_stall(hw_flash_erase_ns);
        }
    }
    return n;
}

// Independent parsers (the checks must not trust the code under test)
static int flash_records_used(uint32_t page, int rec)
{
    int n = 0;
    while (n < (int)(FLASH_PAGE / rec) && flash_rd32(page + n * rec) != 0xFFFFFFFF) n++;
    return n;
}
void hw_flash_name_get(char out[16])
{
    int n = flash_records_used(NAME_PAGE, 16);
    memset(out, 0, 16);
    if (n) memcpy(out, sim_flash + NAME_PAGE + (n - 1) * 16, 16);
}
// the next dev_name_write() has to erase the page first
int hw_flash_name_write_needs_erase(void) { return flash_records_used(NAME_PAGE, 16) >= (int)(FLASH_PAGE / 16) - 1; }
int hw_flash_name_records(void) { return flash_records_used(NAME_PAGE, 16); }
int hw_flash_state_records(void) { return flash_records_used(STATE_PAGE, 16); }
void hw_flash_state_get(uint32_t out[4])
{
    int n = flash_records_used(STATE_PAGE, 16);
    for (int i = 0; i < 4; i++) out[i] = n ? flash_rd32(STATE_PAGE + (n - 1) * 16 + i * 4) : 0xFFFFFFFF;
}
void hw_flash_stats(int *word_writes, int *erases, int *name_writes, int *state_writes)
{
    *word_writes = flash_word_writes;
    *erases = flash_erases;
    *name_writes = flash_name_writes;
    *state_writes = flash_state_writes;
}

// Scenario presets: `records` records in the page, the last one holding the given content
void hw_flash_preset_name(const char *name, int records)
{
    for (int i = 0; i < records; i++)
    {
        char rec[16];
        memset(rec, 0, 16);
        if (i == records - 1 && name) strncpy(rec, name, 15);
        else snprintf(rec, 16, "old-%d", i);
        memcpy(sim_flash + NAME_PAGE + i * 16, rec, 16);
    }
}
void hw_flash_preset_state(const uint32_t st[4], int records)
{
    for (int i = 0; i < records; i++)
        for (int w = 0; w < 4; w++)
            flash_wr32(STATE_PAGE + i * 16 + w * 4, i == records - 1 ? st[w] : (0x00000011u + (uint32_t)i));
}

void star_init(int channel, int speed, int phase_length_mcs, int is_central) { (void)channel; (void)speed; (void)phase_length_mcs; (void)is_central; }
void star_set_id(uint32_t id) { (void)id; }
void star_queue_send(uint8_t *pack, int length) { (void)pack; (void)length; }
void star_loop_step() {}

// ================= UART (BLE_DEBUG_PRINTS) =================
void uprintf(const char *format, ...)
{
    if (g_verbose < 3) return;
    va_list ap;
    va_start(ap, format);
    printf("    [fw %9.3f ms] ", sim_now_ns / 1e6);
    vprintf(format, ap);
    va_end(ap);
}
void uhex_print(volatile uint8_t *buf, int len, int spaced)
{
    if (g_verbose < 3) return;
    for (int i = 0; i < len; i++) printf(spaced ? "%02X " : "%02X", buf[i]);
}

// ================= SMP / encryption (unused by uMyo, never exercised) =================
void ble_process_SMP(int length, volatile uint8_t *pdu, sSMP_link *smp_link, sLLData *ll_link)
{
    (void)length; (void)pdu; (void)smp_link; (void)ll_link;
    sim_violation("SMP_RECEIVED", "SMP PDU reached the peripheral (pairing is not simulated)");
}
int ble_check_SMP(sSMP_link *smp_link, sLLData *ll_link) { (void)smp_link; (void)ll_link; return 0; }
void ble_SMP_notify_security(sSMP_link *smp_link, int is_secure) { (void)smp_link; (void)is_secure; }
void ble_rand_init() {}
uint32_t ble_rand_num() { return rng_u32(); }
void ble_rand_fill8(uint8_t *buf) { for (int i = 0; i < 8; i++) buf[i] = rng_u32(); }
void ble_encr_fill_key(uint8_t *key) { (void)key; }
void ble_encr_e(uint8_t *plain, uint8_t *encr) { memcpy(encr, plain, 16); }
uint32_t ble_encr_ah(uint8_t *key, uint32_t r) { (void)key; return r; }
void ble_encr_ccm_fill_array(sLLData *ll_link) { (void)ll_link; }
void ble_encr_ccm_config(uint8_t is_on) { if (is_on) sim_violation("ENCRYPTION_ON", "link-layer encryption enabled (not simulated)"); }
void ble_encr_set_ER(uint8_t *er_text, sLLData *ll_link) { (void)er_text; (void)ll_link; }
void ble_encr_set_IR(uint8_t *ir_text, sLLData *ll_link) { (void)ir_text; (void)ll_link; }
void ble_encr_generate_keys(sLLData *ll_link) { (void)ll_link; }
void ble_encr_restore_keys(sLLData *ll_link) { (void)ll_link; }

// ================= init =================
void hw_init(uint32_t deviceid0, uint32_t deviceid1)
{
    memset((void *)&sim_NRF_RADIO, 0, sizeof(sim_NRF_RADIO));
    *(volatile uint32_t *)&NRF_FICR->DEVICEID[0] = deviceid0;
    *(volatile uint32_t *)&NRF_FICR->DEVICEID[1] = deviceid1;
    *(volatile uint32_t *)&NRF_RNG->VALUE = 0x5A;
    t3_running = 0;
    timed_event = 0;
    timed_event_delayed = 0;
    timed_event_adjustment_state = 0;
    spont_tx = 0;
    rx_ready_ns = 0;
    tx_aborts = 0;
    stray_tx = 0;
    auto_tx_armed = 0;
    irq_disable_depth = 0;
    hw_emg_chunks = 0;
    memset(dropped_map, 0, sizeof(dropped_map));
    emg_ready = 0;
    emg_t0 = -1;
    hw_emg_overwritten = 0;
    emg_produced = 0;
    emg_map_n = 0;
    sim_DWT.CYCCNT = 0;
    // CPU stalls / interrupts held off
    stall_until_ns = stall_started_ns = 0;
    stall_total_ns = stall_max_ns = 0;
    stall_blocked_irqs = 0;
    radio_irq_pending = 0;
    t3_irq_pending = 0;
    t3_coalesced = 0;
    // flash: erased, NVMC idle
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    memset((void *)&sim_NRF_NVMC, 0, sizeof(sim_NRF_NVMC));
    *(volatile uint32_t *)&sim_NRF_NVMC.READY = 1;
    *(volatile uint32_t *)&NRF_FICR->CODEPAGESIZE = FLASH_PAGE;
    *(volatile uint32_t *)&NRF_FICR->CODESIZE = FLASH_SIZE / FLASH_PAGE;
    flash_word_writes = flash_erases = flash_name_writes = flash_state_writes = 0;
    hw_gyro_zero_ok = 1;
}
