// uMyo BLE simulator - shared declarations.
//
// The firmware (main.c) and urf_lib run unmodified on the host against RAM register models
// (mock/nrf.h). sim_hw.c emulates the parts of the nRF52 that the BLE path depends on;
// central.c is an independent, spec-based BLE central that also checks every packet the
// peripheral sends.
#ifndef SIM_H
#define SIM_H

#include <stdint.h>
#include <stdio.h>

// ---------------- time ----------------
extern int64_t sim_now_ns; // true time = peripheral clock
#define NS_PER_US 1000LL
#define NS_PER_MS 1000000LL

// Run everything on the peripheral side (timer interrupt, ADC, main loop) that is due up to t,
// then set sim_now_ns = t. The central and the radio model call it before each air activity.
void sim_advance_to(int64_t t);

// ---------------- random ----------------
void rng_seed(uint64_t s);
uint32_t rng_u32(void);
double rng_unit(void);               // [0,1)
int rng_range(int lo, int hi);       // inclusive

// ---------------- reporting ----------------
extern int g_verbose;   // 0 summary, 1 events, 2 every packet
void sim_log(int level, const char *fmt, ...);
// A spec or contract violation: the run fails. code is a short stable identifier.
void sim_violation(const char *code, const char *fmt, ...);
void sim_fatal(const char *fmt, ...);
int sim_violation_count(void);

// ---------------- air ----------------
typedef struct
{
    uint8_t hdr;           // first header byte (LLID/NESN/SN/MD for data, type/addr bits for adv)
    uint8_t len;           // payload length
    uint8_t payload[255];
} air_pdu_t;

static inline int64_t airtime_ns(int len) { return (int64_t)(1 + 4 + 2 + len + 3) * 8 * NS_PER_US; } // 1M PHY
int ble_chan_to_freq(int ch);
int ble_freq_to_chan(int freq);

// ---------------- peripheral hardware (sim_hw.c) ----------------
void hw_init(uint32_t deviceid0, uint32_t deviceid1);
int64_t hw_timer_next(void);   // INT64_MAX when stopped
void hw_timer_fire(void);
// RX side: is the peripheral radio receiving on this channel / access address right now?
int hw_radio_rx_ready(int channel, uint32_t aa, int *why_not); // why_not: 0 ok, 1 off, 2 channel, 3 aa, 4 ramping up
uint32_t hw_radio_crcinit(void);
int hw_radio_channel(void);
// A packet whose first bit is at t_start reaches the peripheral. crc_ok=0 models a corrupted packet.
// Returns 1 if the peripheral radio transmits in response (reply + start time filled in).
int hw_radio_receive(int64_t t_start, const air_pdu_t *p, int crc_ok, air_pdu_t *reply, int64_t *reply_start);
// Spontaneous transmission (advertising) started by firmware code
int hw_radio_tx_pending(air_pdu_t *p, int *channel, int64_t *t_start);
int hw_radio_tx_finish(int64_t t_start, int64_t t_end); // 0 if the firmware aborted it
int hw_radio_tx_aborts(void);
int hw_radio_stray_tx_count(void);

// EMG / IMU signal model
#define SIM_EMG_CHUNK_NS 7168459LL // 8 samples at ~1116 Hz
int16_t emg_value(uint32_t sample_index);
void hw_emg_make_ready(void);
int64_t hw_emg_sample_time(uint32_t sample_index); // when the chunk holding this sample was produced
extern uint32_t hw_emg_chunks;
void hw_note_dropped_chunk(uint32_t chunk);  // firmware queue overflow discarded this chunk
int hw_chunk_was_dropped(uint32_t chunk);

extern uint32_t hw_emg_overwritten;    // ADC chunks replaced before the main loop fetched them
void central_on_emg_overwrite(void);  // (central.c) a chunk of real time is missing from the stream
extern int hw_gyro_zero_ok;           // lsm_get_zero_test_result()

// CPU stalls: flash operations halt the CPU; interrupt handlers wait (sim_hw.c)
int hw_cpu_stalled(void);
int64_t hw_cpu_stall_end(void);
void hw_cpu_stall(int64_t ns);
int64_t hw_stall_irq_due(void);   // when held-off interrupts get to run (INT64_MAX: none)
void hw_stall_release(void);
void hw_stall_stats(int64_t *total_ns, int64_t *max_ns, int *blocked);

// Flash model (the firmware's persistent_storage.c runs against it)
extern int64_t hw_flash_word_ns, hw_flash_erase_ns;
void hw_flash_name_get(char out[16]);           // what dev_name_read() would return, parsed independently
int hw_flash_name_write_needs_erase(void);
int hw_flash_name_records(void);
int hw_flash_state_records(void);
void hw_flash_state_get(uint32_t out[4]);
void hw_flash_stats(int *word_writes, int *erases, int *name_writes, int *state_writes);
void hw_flash_preset_name(const char *name, int records);
void hw_flash_preset_state(const uint32_t st[4], int records);

// ---------------- firmware (fw_glue.c) ----------------
void fw_boot(void);
void fw_loop(void);
int fw_push_emg(void);
uint32_t fw_queue_drops(void);
int fw_connected(void);
int fw_profile(void);
const char *fw_name(void);
int fw_has_s2p(void);  // built from firmware that knows the S2P profile
uint32_t fw_tx_setup_max_us(void);

// ---------------- link-layer view used by checks ----------------
uint16_t fw_ll_event_count(void);
#endif
