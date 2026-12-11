// Simulated BLE central (phone) for the uMyo simulator.
#ifndef CENTRAL_H
#define CENTRAL_H
#include "sim.h"

typedef struct
{
    double loss;        // probability a packet is not received at all
    double crc;         // probability it is received with a CRC error
    double burst_enter; // per-packet probability of entering a fading burst
    double burst_exit;  // per-packet probability of leaving it
    double burst_loss;  // loss probability while in a burst
} link_cfg_t;

typedef struct
{
    const char *name;
    // CONNECT_IND
    uint16_t interval;   // 1.25 ms units
    uint16_t latency;
    uint16_t timeout;    // 10 ms units
    uint8_t win_size;    // 1.25 ms units
    double ppm;          // central clock error, + = fast
    double jitter_us;    // anchor jitter (uniform +-)
    uint8_t chmap[5];
    // link layer behaviour
    int pipeline_ctrl;   // start the next LL procedure once the previous PDU is acked (don't wait for the response)
    int ctrl_seq[8];     // LL procedures to start after connecting (opcodes), -1 terminated
    int dle_octets;      // our MaxTx/MaxRxOctets; 27 = no Data Length Extension
    int use_md;          // set MD when more data is queued
    // L2CAP signaling: answer to the peripheral's Connection Parameter Update Request
    int conn_param_policy;   // 0 reject, 1 accept (then LL_CONNECTION_UPDATE_IND), 2 Command Reject
    int apple_param_rules;   // check requests against Apple's accessory guidelines; pick a 15 ms multiple
    int max_param_updates;   // how many accepted requests lead to an update
    // link maintenance by the central
    int chmap_update_ms;     // send a random channel map every N ms (0 = never)
    int conn_update_ms;      // send a random connection update every N ms (0 = never)
    int update_to_interval;  // one connection update to this interval after update_at_ms (Android priority HIGH)
    int update_at_ms;
    // GATT client
    int mtu;                 // Exchange MTU value, 0 = never exchange (MTU stays 23)
    int disc_style;          // 0 full discovery, 1 discoverServices([uuid]) via Find By Type Value
    int sub_name;            // subscribe to FBD02 notifications (Android does)
    int select_profile;      // write FBD03 01 pp after subscribing, -1 = don't
    int status_every_ms;     // read FBD03 periodically (0 = never)
    int rename_at_ms;        // write a new name (0 = never)
    const char *rename_to;
    int rename_count;        // >1: that many renames per connection ("<rename_to>-NN"), each after the previous read back
    int rename_every_ms;     //     at least this far apart
    int conformance;         // run the ATT conformance suite after discovery
    int fuzz;                // number of malformed / random ATT, L2CAP and LL PDUs to send while streaming
    int late_update;         // lose every copy of instant-based updates until instant + late_update - 1
                             // (1 = delivered in the instant event, 3 = two events after it; 0 = off)
    int late_update_kind;    // which ones: 1 = channel map, 2 = connection update, 3 = both
    int late_update_max;     // only this many of them (0 = all)
    // session
    int disconnect_at_ms;    // LL_TERMINATE_IND (0 = never)
    int walk_away_ms;        // stop transmitting for this long at disconnect_at_ms instead of terminating
    int reconnects;          // reconnect this many times after a disconnect
    // medium
    link_cfg_t c2p, p2c, adv;
    // expectations (what counts as a pass)
    int expect_profile;      // profile the stream must end up in (-1 = don't check)
    int expect_no_drops;     // firmware queue must never overflow while streaming
    int max_latency_ms;      // max EMG sample age at reception (0 = don't check). A tail statistic: every lost
                             // or CRC-failed packet costs one interval, so allow ~5 failed events in a row
    int max_mean_latency_ms; // mean EMG sample age (0 = don't check): the stable regression indicator
    int min_aux_per_s;       // aux26 rate floor while streaming (0 = don't check)
    int expect_interval;     // connection interval the link must end up at (0 = don't check)
} central_cfg_t;

void central_init(const central_cfg_t *cfg, int fw_v311, const char *pcap_path);
int64_t central_next_time(void);
void central_run(void);
void central_on_adv(const air_pdu_t *adv, int channel, int64_t t_start, int64_t t_end);
void central_finish(void);   // end-of-run checks
void central_report(void);
int central_failed(void);
void central_close(void);
#endif
