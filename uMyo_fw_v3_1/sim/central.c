// Simulated BLE central (phone) for the uMyo simulator.
//
// Written from the Bluetooth Core Specification, independently of urf_lib, so the two
// implementations check each other. Every packet the peripheral sends is checked against the
// spec (link layer acknowledgement and flow control, data length, LL control procedures,
// L2CAP framing, ATT request/response rules and MTU) and against the uMyo contracts (GATT
// table, advertising data, telemetry payloads, control characteristic). Anything wrong is a
// sim_violation() and fails the run.
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "central.h"
#include "uf1_s2p.h"

// ---------------- LL control opcodes ----------------
enum
{
    LL_CONNECTION_UPDATE_IND = 0x00, LL_CHANNEL_MAP_IND = 0x01, LL_TERMINATE_IND = 0x02, LL_ENC_REQ = 0x03,
    LL_ENC_RSP = 0x04, LL_UNKNOWN_RSP = 0x07, LL_FEATURE_REQ = 0x08, LL_FEATURE_RSP = 0x09,
    LL_VERSION_IND = 0x0C, LL_REJECT_IND = 0x0D, LL_PERIPH_FEATURE_REQ = 0x0E, LL_CONN_PARAM_REQ = 0x0F,
    LL_REJECT_EXT_IND = 0x11, LL_PING_REQ = 0x12, LL_PING_RSP = 0x13, LL_LENGTH_REQ = 0x14,
    LL_LENGTH_RSP = 0x15, LL_PHY_REQ = 0x16, LL_PHY_RSP = 0x17, LL_CLOCK_ACCURACY_REQ = 0x1D,
    LL_CLOCK_ACCURACY_RSP = 0x1E,
};
// ---------------- ATT opcodes ----------------
enum
{
    A_ERR = 0x01, A_MTU_REQ = 0x02, A_MTU_RSP = 0x03, A_FIND_INFO_REQ = 0x04, A_FIND_INFO_RSP = 0x05,
    A_FBTV_REQ = 0x06, A_FBTV_RSP = 0x07, A_RBT_REQ = 0x08, A_RBT_RSP = 0x09, A_READ_REQ = 0x0A,
    A_READ_RSP = 0x0B, A_BLOB_REQ = 0x0C, A_BLOB_RSP = 0x0D, A_RMULT_REQ = 0x0E, A_RBGT_REQ = 0x10,
    A_RBGT_RSP = 0x11, A_WRITE_REQ = 0x12, A_WRITE_RSP = 0x13, A_PREP_REQ = 0x16, A_EXEC_REQ = 0x18,
    A_NTF = 0x1B, A_IND = 0x1D, A_CFM = 0x1E, A_RMULTV_REQ = 0x20, A_MULT_NTF = 0x23, A_WRITE_CMD = 0x52,
    A_SIGNED_WRITE_CMD = 0xD2,
};
#define E_INVALID_HANDLE 0x01
#define E_WRITE_NOT_PERMITTED 0x03
#define E_NOT_SUPPORTED 0x06
#define E_INVALID_OFFSET 0x07
#define E_NOT_FOUND 0x0A
#define E_UNSUPPORTED_GROUP 0x10

#define QN 48
#define MAXH 0x40

typedef struct { uint8_t llid; uint8_t len; uint8_t fuzz; uint8_t tag; uint8_t d[251]; } llpdu_t;
typedef struct { uint16_t cid; uint16_t len; uint8_t tag; uint8_t d[256]; } sdu_t;
enum { TAG_NONE = 0, TAG_RENAME = 1 }; // on_acked() actions for the LL PDU carrying the end of an SDU
typedef void (*att_cb_t)(const uint8_t *r, int len, int err, intptr_t ctx);
typedef struct { uint8_t pdu[256]; int len; int is_cmd; att_cb_t cb; intptr_t ctx; const char *what; } attop_t;
typedef struct { uint16_t start, end; int is128; uint16_t u16; uint8_t u128[16]; } dsvc_t;
typedef struct { uint16_t decl, val, svc_end; uint8_t props; int is128; uint16_t u16; uint8_t u128[16]; } dchr_t;
typedef struct { uint16_t h; int is128; uint16_t u16; uint8_t u128[16]; } dattr_t;

enum { ST_IDLE, ST_SCAN, ST_CONN };
enum { PH_START, PH_MTU_WAIT, PH_SVC, PH_CHR, PH_DSC, PH_VERIFY, PH_CONF, PH_APP, PH_STREAM };

// uMyo UUIDs as they appear on air (little-endian)
static uint8_t UUID_SVC[16], UUID_FBD01[16], UUID_FBD02[16], UUID_FBD03[16];
static void uuid_le(uint8_t *out, const char *s)
{
    uint8_t be[16];
    int n = 0, hi = -1;
    for (; *s && n < 16; s++)
    {
        int v = (*s >= '0' && *s <= '9') ? *s - '0' : (*s >= 'a' && *s <= 'f') ? *s - 'a' + 10 : (*s >= 'A' && *s <= 'F') ? *s - 'A' + 10 : -1;
        if (v < 0) continue;
        if (hi < 0) hi = v;
        else { be[n++] = (uint8_t)(hi * 16 + v); hi = -1; }
    }
    for (int i = 0; i < 16; i++) out[i] = be[15 - i];
}

static struct
{
    central_cfg_t cfg;
    int v311;
    int state;
    int64_t next_scan_ns, scan_deadline_ns, walk_until_ns, lost_at_ns;
    int connections, established_conns, establish_failures, walked_away;
    // advertising
    uint8_t mac[6], our_mac[6];
    int have_mac, scan_req_sent, scan_rsp_ok, scan_rsp_this_scan, adv_seen, adv_since_scan;
    // connection
    uint32_t aa, crcinit;
    uint8_t hop, chmap[5], used[37], nused, last_unmapped;
    uint16_t interval, latency, timeout, ev;
    double anchor_nom;
    int64_t conn_start_ns, last_rx_ns;
    int established, events_unanswered;
    int64_t term_queued_ns; // T_Terminate start (Core Vol 6 Part B 5.1.3)
    int term_acked_truth;   // the peripheral did acknowledge our LL_TERMINATE_IND (even if that reply was lost on air)
    int term_ack_lost;
    int planned_disconnects;
    int cur_late, late_used;
    int64_t periph_rx_ns;     // ground truth: last valid packet the peripheral received from us
    int periph_timeout_ms;    // the supervision timeout the peripheral believes in  // the update PDU in flight is forced late; how many were (across connections)
    int upd_truth;          // ground truth: the peripheral has accepted the current instant-based update PDU
    int instant_missed;     // 1 = channel map, 2 = connection update reached its instant before the peripheral had it
    int instant_misses, desync_expected, links_lost_expected;
    int upd_pending, chm_pending;
    uint16_t upd_instant, upd_interval, upd_latency, upd_timeout, upd_off, chm_instant;
    uint8_t upd_win, chm_new[5];
    int64_t next_chmap_ns, next_connupd_ns;
    int android_update_done, param_updates_done;
    // link layer
    uint8_t sn, nesn, cur_md, peer_md;
    int unacked;
    llpdu_t cur, last_rx;
    int have_last_rx;
    llpdu_t ctrl_rsp[QN]; int ctrl_rsp_n;
    llpdu_t ctrl_init[QN]; int ctrl_init_n;
    struct { int op; int64_t t; } proc[16]; int nproc;
    int version_tx, version_rx, features_rx;
    uint8_t peer_features;
    int peer_max_rx, peer_max_tx, peer_rx_time, peer_tx_time, c2p_max, p2c_max, dle_done;
    sdu_t l2q[QN]; int l2q_n;
    sdu_t l2cur; int l2cur_off, l2cur_active; uint8_t l2_next_tag;
    char pending_name[17];
    uint8_t l2rx[300]; int l2rx_len, l2rx_need;
    // signaling
    int sig_reqs;
    // ATT client
    int mtu;
    attop_t ops[QN]; int ops_n;
    int att_busy; attop_t cur_op; int64_t att_t;
    uint16_t cccd[MAXH];
    // GATT
    int phase, disc_i;
    uint32_t disc_next;
    dsvc_t svc[16]; int nsvc;
    dchr_t chr[32]; int nchr;
    dattr_t dsc[32]; int ndsc;
    dattr_t walk[64]; int nwalk;
    int db_verified, conf_step, conf_done, app_step;
    int fuzz_sent, fuzz_answered, fuzz_ll_pending, fuzz_ll_op, sig_fuzz_pending, sig_fuzz_ident, fuzz_sig_rejects, fuzz_ll_unknown;
    int64_t next_status_ns, rename_check_ns;
    int renamed, rename_verified, name_notifies, status_reads, status_ok;
    int64_t rename_committed_ns; // this connection: when the LL acknowledged the rename write
    char name[17];
    // renames vs. flash: every acknowledged name must be in flash within 1 s (or a later one),
    // unless writing it needs a page erase, which has to wait for the link to end
    int conn_renames, total_renames, renames_deferred, flash_ok_idx;
    int64_t last_rename_ns;
    char sent_names[256][16];
    struct { int idx; int64_t due; } persist_q[64];
    int persist_n;
    uint32_t emg_lost;
    // stream
    int stream_started;
    int64_t stream_t0;
    int steady;
    uint32_t drops_steady0;
    uint32_t next_idx, drops0;
    int next_idx_valid, s2p_seq_valid;
    uint8_t s2p_seq;
    uint64_t lost_transport;
    uint64_t raw_pk, raw_samples, aux_pk, s1_pk, s2p_frames, missing, dups, s2p_chunks;
    uint64_t aux_in_stream; int64_t aux_stream_t0;
    int64_t lat_max_ns; double lat_sum; uint64_t lat_n;
    uint32_t last_aux_ms;
    // stats
    uint64_t events, pk_c2p, pk_p2c, nack_rx, dup_rx, crc_p2c, lost_c2p, lost_p2c, miss_off, miss_ramp, miss_chan, miss_aa;
    uint64_t data_pdus_p2c, max_p2c_len;
    int64_t worst_rx_gap_ns;
    int interval_log[16]; int ninterval_log;
    uint16_t prev_interval; int64_t interval_changed_ns;
    FILE *pcap;
    int failed;
} C;

static int failed_now(void) { return sim_violation_count() > 0; }

// ======================= medium =======================
static int link_bad[3];
static int fate(int which) // 0 ok, 1 crc error, 2 lost
{
    link_cfg_t *L = which == 0 ? &C.cfg.c2p : which == 1 ? &C.cfg.p2c : &C.cfg.adv;
    if (!link_bad[which]) { if (rng_unit() < L->burst_enter) link_bad[which] = 1; }
    else if (rng_unit() < L->burst_exit) link_bad[which] = 0;
    double loss = link_bad[which] ? L->burst_loss : L->loss;
    if (rng_unit() < loss) return 2;
    if (rng_unit() < L->crc) return 1;
    return 0;
}

// ======================= pcap (LINKTYPE_BLUETOOTH_LE_LL_WITH_PHDR) =======================
static uint32_t rev24(uint32_t x)
{
    uint32_t r = 0;
    for (int i = 0; i < 24; i++) if (x & (1u << i)) r |= 1u << (23 - i);
    return r;
}
static uint32_t ble_crc(uint32_t crcinit, const uint8_t *d, int n)
{
    uint32_t st = rev24(crcinit);
    for (int i = 0; i < n; i++)
    {
        uint8_t c = d[i];
        for (int b = 0; b < 8; b++)
        {
            int nb = (st ^ c) & 1;
            c >>= 1;
            st >>= 1;
            if (nb) { st |= 1u << 23; st ^= 0x5A6000; }
        }
    }
    return st;
}
static void pcap_u32(uint32_t v) { fwrite(&v, 4, 1, C.pcap); }
static void pcap_pkt(int64_t t, int ch, uint32_t aa, uint32_t crcinit, const air_pdu_t *p, int dir, int crc_ok)
{
    if (!C.pcap) return;
    uint8_t b[300];
    int n = 0;
    b[n++] = (uint8_t)ch; b[n++] = (uint8_t)(int8_t)-45; b[n++] = (uint8_t)(int8_t)-95; b[n++] = 0;
    b[n++] = aa; b[n++] = aa >> 8; b[n++] = aa >> 16; b[n++] = aa >> 24;
    uint16_t fl = 0x0001 | 0x0002 | 0x0004 | 0x0010 | 0x0400 | (crc_ok ? 0x0800 : 0) | ((dir & 3) << 7);
    b[n++] = fl; b[n++] = fl >> 8;
    b[n++] = aa; b[n++] = aa >> 8; b[n++] = aa >> 16; b[n++] = aa >> 24;
    int hs = n;
    b[n++] = p->hdr; b[n++] = p->len;
    memcpy(b + n, p->payload, p->len); n += p->len;
    uint32_t crc = ble_crc(crcinit, b + hs, 2 + p->len);
    if (!crc_ok) crc ^= 0x000001;
    b[n++] = crc; b[n++] = crc >> 8; b[n++] = crc >> 16;
    pcap_u32((uint32_t)(t / 1000000000LL));
    pcap_u32((uint32_t)((t / 1000) % 1000000));
    pcap_u32(n); pcap_u32(n);
    fwrite(b, 1, n, C.pcap);
}

// ======================= helpers =======================
static uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static double now_ms(void) { return sim_now_ns / 1e6; }
static int64_t conn_ms(void) { return (sim_now_ns - C.conn_start_ns) / NS_PER_MS; }
static const char *ctrl_name(int op)
{
    static const char *n[] = {"CONNECTION_UPDATE_IND", "CHANNEL_MAP_IND", "TERMINATE_IND", "ENC_REQ", "ENC_RSP", "START_ENC_REQ",
        "START_ENC_RSP", "UNKNOWN_RSP", "FEATURE_REQ", "FEATURE_RSP", "PAUSE_ENC_REQ", "PAUSE_ENC_RSP", "VERSION_IND",
        "REJECT_IND", "PERIPHERAL_FEATURE_REQ", "CONNECTION_PARAM_REQ", "CONNECTION_PARAM_RSP", "REJECT_EXT_IND", "PING_REQ",
        "PING_RSP", "LENGTH_REQ", "LENGTH_RSP", "PHY_REQ", "PHY_RSP", "PHY_UPDATE_IND", "MIN_USED_CHANNELS_IND", "CTE_REQ",
        "CTE_RSP", "PERIODIC_SYNC_IND", "CLOCK_ACCURACY_REQ", "CLOCK_ACCURACY_RSP"};
    return (op >= 0 && op < (int)(sizeof(n) / sizeof(n[0]))) ? n[op] : "?";
}

static void chmap_build(void)
{
    C.nused = 0;
    for (int ch = 0; ch < 37; ch++)
        if ((C.chmap[ch / 8] >> (ch % 8)) & 1) C.used[C.nused++] = ch;
}
static int csa1_next(void) // Channel Selection Algorithm #1
{
    C.last_unmapped = (C.last_unmapped + C.hop) % 37;
    int ch = C.last_unmapped;
    if (!((C.chmap[ch / 8] >> (ch % 8)) & 1)) ch = C.used[C.last_unmapped % C.nused];
    return ch;
}

// ======================= queues =======================
static void ctrl_push(llpdu_t *q, int *n, const uint8_t *d, int len)
{
    if (*n >= QN) sim_fatal("central control queue full");
    q[*n].llid = 3; q[*n].len = len; q[*n].fuzz = 0; memcpy(q[*n].d, d, len); (*n)++;
}
static void ctrl_pop(llpdu_t *q, int *n, llpdu_t *out)
{
    *out = q[0];
    memmove(q, q + 1, sizeof(llpdu_t) * (*n - 1));
    (*n)--;
}
static void l2_push(uint16_t cid, const uint8_t *d, int len)
{
    if (C.l2q_n >= QN) sim_fatal("central L2CAP queue full");
    sdu_t *s = &C.l2q[C.l2q_n++];
    s->cid = cid; s->len = len; s->tag = C.l2_next_tag; memcpy(s->d, d, len);
    C.l2_next_tag = TAG_NONE;
}
static int proc_find(int op)
{
    for (int i = 0; i < C.nproc; i++) if (C.proc[i].op == op) return i;
    return -1;
}
static int proc_done(int op)
{
    int i = proc_find(op);
    if (i < 0) return 0;
    C.proc[i] = C.proc[--C.nproc];
    return 1;
}
static int expects_response(int op)
{
    return op == LL_VERSION_IND || op == LL_FEATURE_REQ || op == LL_LENGTH_REQ || op == LL_PHY_REQ || op == LL_PING_REQ ||
           op == LL_ENC_REQ || op == LL_CLOCK_ACCURACY_REQ || op == LL_CONN_PARAM_REQ;
}

static void queue_ctrl_init(int op)
{
    uint8_t d[32];
    int n = 0;
    d[n++] = op;
    switch (op)
    {
    case LL_VERSION_IND: d[n++] = 0x0D; d[n++] = 0x4C; d[n++] = 0x00; d[n++] = 0x34; d[n++] = 0x12; break; // 5.4, Apple-style ID
    case LL_FEATURE_REQ: d[n++] = 0xFF; d[n++] = 0x79; for (int i = 0; i < 6; i++) d[n++] = 0; break;
    case LL_LENGTH_REQ:
        wr16(d + n, C.cfg.dle_octets); n += 2; wr16(d + n, (C.cfg.dle_octets + 14) * 8); n += 2;
        wr16(d + n, C.cfg.dle_octets); n += 2; wr16(d + n, (C.cfg.dle_octets + 14) * 8); n += 2;
        break;
    case LL_PHY_REQ: d[n++] = 0x03; d[n++] = 0x03; break;
    case LL_PING_REQ: break;
    case LL_CLOCK_ACCURACY_REQ: d[n++] = 0; break;
    case LL_ENC_REQ: for (int i = 0; i < 22; i++) d[n++] = rng_u32(); break;
    default: sim_fatal("queue_ctrl_init: opcode %d", op);
    }
    ctrl_push(C.ctrl_init, &C.ctrl_init_n, d, n);
}

static void queue_conn_update(uint16_t interval, uint16_t latency, uint16_t timeout)
{
    uint8_t d[12];
    d[0] = LL_CONNECTION_UPDATE_IND;
    d[1] = (uint8_t)rng_range(1, interval > 9 ? 8 : interval - 1 > 0 ? interval - 1 : 1); // WinSize
    wr16(d + 2, (uint16_t)rng_range(0, C.interval - 1)); // WinOffset (< old interval)
    wr16(d + 4, interval); wr16(d + 6, latency); wr16(d + 8, timeout);
    wr16(d + 10, 0); // instant: set when first transmitted
    ctrl_push(C.ctrl_init, &C.ctrl_init_n, d, 12);
}
static void queue_chmap(void)
{
    uint8_t d[8];
    d[0] = LL_CHANNEL_MAP_IND;
    uint8_t m[5] = {0, 0, 0, 0, 0};
    int nset = 0, want = rng_range(4, 37);
    while (nset < want)
    {
        int ch = rng_range(0, 36);
        if (!(m[ch / 8] & (1 << (ch % 8)))) { m[ch / 8] |= 1 << (ch % 8); nset++; }
    }
    memcpy(d + 1, m, 5);
    wr16(d + 6, 0);
    ctrl_push(C.ctrl_init, &C.ctrl_init_n, d, 8);
}

static int ctrl_can_start(const llpdu_t *p)
{
    int op = p->d[0];
    int instant = (op == LL_CONNECTION_UPDATE_IND || op == LL_CHANNEL_MAP_IND);
    if (instant && (C.upd_pending || C.chm_pending)) return 0;
    if (proc_find(op) >= 0) return 0;
    if (!C.cfg.pipeline_ctrl && (C.nproc > 0 || C.upd_pending || C.chm_pending)) return 0;
    if (op == LL_VERSION_IND && C.version_tx && !p->fuzz) return 0;
    return 1;
}

// ======================= transmit =======================
static int more_to_send(void)
{
    return C.ctrl_rsp_n > 0 || (C.ctrl_init_n > 0 && ctrl_can_start(&C.ctrl_init[0])) || C.l2cur_active || C.l2q_n > 0;
}

static void build_new_pdu(llpdu_t *o)
{
    o->tag = TAG_NONE; // the PDU buffer is reused: an empty PDU must not inherit the last SDU's on-ack action
    o->fuzz = 0;
    if (C.ctrl_rsp_n) { ctrl_pop(C.ctrl_rsp, &C.ctrl_rsp_n, o); return; }
    if (C.ctrl_init_n && ctrl_can_start(&C.ctrl_init[0]))
    {
        ctrl_pop(C.ctrl_init, &C.ctrl_init_n, o);
        int op = o->d[0];
        if (op == LL_CONNECTION_UPDATE_IND)
        {
            uint16_t inst = C.ev + rng_range(6, 12);
            wr16(o->d + 10, inst);
            C.upd_pending = 1; C.upd_instant = inst; C.upd_win = o->d[1]; C.upd_off = rd16(o->d + 2); C.upd_truth = 0;
            C.cur_late = (C.cfg.late_update_kind & 2) && (!C.cfg.late_update_max || C.late_used < C.cfg.late_update_max);
            if (C.cur_late) C.late_used++;
            C.upd_interval = rd16(o->d + 4); C.upd_latency = rd16(o->d + 6); C.upd_timeout = rd16(o->d + 8);
            sim_log(1, "central: CONNECTION_UPDATE_IND interval %d (%.2f ms) instant %u (now %u)", C.upd_interval, C.upd_interval * 1.25, inst, C.ev);
        }
        else if (op == LL_CHANNEL_MAP_IND)
        {
            uint16_t inst = C.ev + rng_range(6, 12);
            wr16(o->d + 6, inst);
            C.chm_pending = 1; C.chm_instant = inst; memcpy(C.chm_new, o->d + 1, 5); C.upd_truth = 0;
            C.cur_late = (C.cfg.late_update_kind & 1) && (!C.cfg.late_update_max || C.late_used < C.cfg.late_update_max);
            if (C.cur_late) C.late_used++;
            sim_log(1, "central: CHANNEL_MAP_IND instant %u", inst);
        }
        else if (expects_response(op) && !o->fuzz)
        {
            if (C.nproc >= 16) sim_fatal("too many procedures");
            C.proc[C.nproc].op = op; C.proc[C.nproc].t = sim_now_ns; C.nproc++;
            if (op == LL_VERSION_IND) C.version_tx = 1;
        }
        return;
    }
    if (!C.l2cur_active && C.l2q_n)
    {
        sdu_t *s = &C.l2q[0];
        C.l2cur.tag = s->tag;
        C.l2cur.len = s->len + 4;
        wr16(C.l2cur.d, s->len); wr16(C.l2cur.d + 2, s->cid);
        memcpy(C.l2cur.d + 4, s->d, s->len);
        memmove(C.l2q, C.l2q + 1, sizeof(sdu_t) * (C.l2q_n - 1));
        C.l2q_n--;
        C.l2cur_active = 1; C.l2cur_off = 0;
    }
    if (C.l2cur_active)
    {
        int n = C.l2cur.len - C.l2cur_off;
        if (n > C.c2p_max) n = C.c2p_max;
        o->llid = C.l2cur_off == 0 ? 2 : 1;
        o->len = n;
        memcpy(o->d, C.l2cur.d + C.l2cur_off, n);
        C.l2cur_off += n;
        o->tag = TAG_NONE;
        if (C.l2cur_off >= C.l2cur.len) { C.l2cur_active = 0; o->tag = C.l2cur.tag; }
        return;
    }
    o->llid = 1; o->len = 0;
}

static int rename_due(void);
static void disconnect(const char *why);

static void on_acked(const llpdu_t *p)
{
    if (p->llid == 3 && p->d[0] == LL_TERMINATE_IND)
        disconnect("central terminated");
    else if (p->llid != 3 && p->tag == TAG_RENAME)
    {
        // the peripheral's LL has the whole write: from now on the device must carry the new name
        memcpy(C.name, C.pending_name, sizeof(C.name));
        C.rename_check_ns = sim_now_ns + 200 * NS_PER_MS;
        C.rename_committed_ns = sim_now_ns;
        if (C.persist_n < 64)
        {
            C.persist_q[C.persist_n].idx = C.total_renames - 1;
            C.persist_q[C.persist_n].due = sim_now_ns + 1000 * NS_PER_MS;
            C.persist_n++;
        }
    }
}

// ======================= GATT / ATT client =======================
static void att_pump(void)
{
    while (C.ops_n > 0)
    {
        attop_t *op = &C.ops[0];
        if (!op->is_cmd && C.att_busy) return;
        if (op->is_cmd) C.l2_next_tag = (uint8_t)op->ctx; // commands use ctx as an on-ack tag
        l2_push(4, op->pdu, op->len);
        if (!op->is_cmd) { C.cur_op = *op; C.att_busy = 1; C.att_t = sim_now_ns; }
        memmove(C.ops, C.ops + 1, sizeof(attop_t) * (C.ops_n - 1));
        C.ops_n--;
    }
}
static void att_send(const uint8_t *pdu, int len, int is_cmd, att_cb_t cb, intptr_t ctx, const char *what)
{
    if (C.ops_n >= QN) sim_fatal("ATT op queue full");
    if (len > C.mtu) sim_fatal("central bug: ATT PDU %d > MTU %d (%s)", len, C.mtu, what);
    attop_t *o = &C.ops[C.ops_n++];
    memcpy(o->pdu, pdu, len); o->len = len; o->is_cmd = is_cmd; o->cb = cb; o->ctx = ctx; o->what = what;
    att_pump();
}

// ---- expected uMyo GATT table ----
typedef struct { uint16_t h; int kind; uint16_t u16; const uint8_t *u128; uint8_t props; uint16_t val, end; } exp_attr_t;
enum { K_SVC, K_CHR, K_VAL, K_DSC };
static exp_attr_t EXP[24];
static int NEXP;
static void exp_add(uint16_t h, int kind, uint16_t u16, const uint8_t *u128, uint8_t props, uint16_t val, uint16_t end)
{
    exp_attr_t *e = &EXP[NEXP++];
    e->h = h; e->kind = kind; e->u16 = u16; e->u128 = u128; e->props = props; e->val = val; e->end = end;
}
static void build_expected_db(void)
{
    NEXP = 0;
    if (!C.v311)
    {
        exp_add(0x01, K_SVC, 0x1800, 0, 0, 0, 0x05);
        exp_add(0x02, K_CHR, 0x2A00, 0, 0x02, 0x03, 0); exp_add(0x03, K_VAL, 0x2A00, 0, 0, 0, 0);
        exp_add(0x04, K_CHR, 0x2A01, 0, 0x02, 0x05, 0); exp_add(0x05, K_VAL, 0x2A01, 0, 0, 0, 0);
        exp_add(0x06, K_SVC, 0x1801, 0, 0, 0, 0x09);
        exp_add(0x07, K_CHR, 0x2A05, 0, 0x20, 0x08, 0); exp_add(0x08, K_VAL, 0x2A05, 0, 0, 0, 0); exp_add(0x09, K_DSC, 0x2902, 0, 0, 0, 0);
    }
    exp_add(0x30, K_SVC, 0, UUID_SVC, 0, 0, 0x3F);
    exp_add(0x31, K_CHR, 0, UUID_FBD01, 0x12, 0x32, 0); exp_add(0x32, K_VAL, 0, UUID_FBD01, 0, 0, 0); exp_add(0x33, K_DSC, 0x2902, 0, 0, 0, 0);
    exp_add(0x34, K_CHR, 0, UUID_FBD02, 0x16, 0x35, 0); exp_add(0x35, K_VAL, 0, UUID_FBD02, 0, 0, 0); exp_add(0x36, K_DSC, 0x2902, 0, 0, 0, 0);
    if (!C.v311)
    {
        exp_add(0x37, K_CHR, 0, UUID_FBD03, 0x0E, 0x38, 0); exp_add(0x38, K_VAL, 0, UUID_FBD03, 0, 0, 0);
    }
}
static uint16_t exp_type16(const exp_attr_t *e)
{
    if (e->kind == K_SVC) return 0x2800;
    if (e->kind == K_CHR) return 0x2803;
    return e->u16;
}

static void verify_db(void)
{
    int bad = 0;
    char msg[256];
    int by_uuid = C.cfg.disc_style == 1;
    // services
    int ns = 0;
    for (int i = 0; i < NEXP; i++)
    {
        exp_attr_t *e = &EXP[i];
        if (e->kind != K_SVC) continue;
        if (by_uuid && e->u128 != UUID_SVC) continue;
        ns++;
        int found = 0;
        for (int k = 0; k < C.nsvc; k++)
            if (C.svc[k].start == e->h)
            {
                found = 1;
                int uok = e->u128 ? (C.svc[k].is128 && !memcmp(C.svc[k].u128, e->u128, 16)) : (!C.svc[k].is128 && C.svc[k].u16 == e->u16);
                if (!uok || C.svc[k].end != e->end) { snprintf(msg, sizeof msg, "service 0x%04X: wrong UUID or end 0x%04X (want 0x%04X)", e->h, C.svc[k].end, e->end); sim_violation("GATT_DB_MISMATCH", "%s", msg); bad = 1; }
            }
        if (!found) { sim_violation("GATT_DB_MISMATCH", "service at 0x%04X not discovered", e->h); bad = 1; }
    }
    if (C.nsvc != ns) { sim_violation("GATT_DB_MISMATCH", "discovered %d services, expected %d", C.nsvc, ns); bad = 1; }
    // characteristics
    int nc = 0;
    for (int i = 0; i < NEXP; i++)
    {
        exp_attr_t *e = &EXP[i];
        if (e->kind != K_CHR) continue;
        if (by_uuid && e->h < 0x30) continue;
        nc++;
        int found = 0;
        for (int k = 0; k < C.nchr; k++)
            if (C.chr[k].decl == e->h)
            {
                found = 1;
                int uok = e->u128 ? (C.chr[k].is128 && !memcmp(C.chr[k].u128, e->u128, 16)) : (!C.chr[k].is128 && C.chr[k].u16 == e->u16);
                if (!uok || C.chr[k].props != e->props || C.chr[k].val != e->val)
                {
                    sim_violation("GATT_DB_MISMATCH", "characteristic 0x%04X: props 0x%02X value 0x%04X (want 0x%02X / 0x%04X)%s", e->h,
                                  C.chr[k].props, C.chr[k].val, e->props, e->val, uok ? "" : ", wrong UUID");
                    bad = 1;
                }
            }
        if (!found) { sim_violation("GATT_DB_MISMATCH", "characteristic 0x%04X not discovered", e->h); bad = 1; }
    }
    if (C.nchr != nc) { sim_violation("GATT_DB_MISMATCH", "discovered %d characteristics, expected %d", C.nchr, nc); bad = 1; }
    // descriptors
    int nd = 0;
    for (int i = 0; i < NEXP; i++)
    {
        exp_attr_t *e = &EXP[i];
        if (e->kind != K_DSC) continue;
        if (by_uuid && e->h < 0x30) continue;
        nd++;
        int found = 0;
        for (int k = 0; k < C.ndsc; k++)
            if (C.dsc[k].h == e->h && !C.dsc[k].is128 && C.dsc[k].u16 == e->u16) found = 1;
        if (!found) { sim_violation("GATT_DB_MISMATCH", "descriptor 0x%04X (0x%04X) not discovered", e->h, e->u16); bad = 1; }
    }
    if (C.ndsc != nd) { sim_violation("GATT_DB_MISMATCH", "discovered %d descriptors, expected %d", C.ndsc, nd); bad = 1; }
    if (!bad) C.db_verified++;
}

// ---- discovery callbacks ----
static void cb_mtu(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)ctx;
    if (err) { sim_violation("ATT_MTU_ERROR", "Exchange MTU answered with error 0x%02X", err); C.phase = PH_SVC; C.disc_next = 1; return; }
    if (len != 3) sim_violation("ATT_BAD_FORMAT", "MTU response length %d", len);
    int server = rd16(r + 1);
    if (server < 23) sim_violation("ATT_BAD_MTU", "server MTU %d < 23", server);
    C.mtu = C.cfg.mtu < server ? C.cfg.mtu : server;
    if (C.mtu < 23) C.mtu = 23;
    sim_log(1, "central: ATT MTU %d (server offered %d)", C.mtu, server);
    C.phase = PH_SVC;
    C.disc_next = 1;
}
static void cb_svc(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)ctx;
    if (err)
    {
        if (err != E_NOT_FOUND) sim_violation("GATT_DISCOVERY", "service discovery error 0x%02X", err);
        C.phase = PH_CHR; C.disc_i = 0; C.disc_next = 0;
        return;
    }
    uint32_t last_end = 0;
    if (C.cfg.disc_style == 1) // Find By Type Value: handle ranges only
    {
        if ((len - 1) % 4 || len < 5) sim_violation("ATT_BAD_FORMAT", "Find By Type Value response length %d", len);
        for (int o = 1; o + 4 <= len; o += 4)
        {
            dsvc_t *s = &C.svc[C.nsvc < 16 ? C.nsvc++ : 15];
            s->start = rd16(r + o); s->end = rd16(r + o + 2); s->is128 = 1; memcpy(s->u128, UUID_SVC, 16);
            if (s->start < C.disc_next || s->end < s->start) sim_violation("GATT_DISCOVERY", "bad handle range 0x%04X-0x%04X", s->start, s->end);
            last_end = s->end;
        }
    }
    else
    {
        int L = r[1];
        if ((L != 6 && L != 20) || len < 2 + L || (len - 2) % L) { sim_violation("ATT_BAD_FORMAT", "Read By Group Type response: entry %d len %d", L, len); C.phase = PH_CHR; return; }
        for (int o = 2; o + L <= len; o += L)
        {
            if (C.nsvc >= 16) { sim_violation("GATT_DISCOVERY", "too many services"); break; }
            dsvc_t *s = &C.svc[C.nsvc++];
            s->start = rd16(r + o); s->end = rd16(r + o + 2);
            s->is128 = L == 20;
            if (s->is128) memcpy(s->u128, r + o + 4, 16); else s->u16 = rd16(r + o + 4);
            if (s->start < C.disc_next || s->end < s->start || s->start <= last_end)
                sim_violation("GATT_DISCOVERY", "service range 0x%04X-0x%04X out of order (request from 0x%04X)", s->start, s->end, C.disc_next);
            last_end = s->end;
        }
    }
    if (last_end >= 0xFFFF || last_end == 0) { C.phase = PH_CHR; C.disc_i = 0; C.disc_next = 0; }
    else C.disc_next = last_end + 1;
}
static void cb_chr(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)ctx;
    dsvc_t *s = &C.svc[C.disc_i];
    if (err)
    {
        if (err != E_NOT_FOUND) sim_violation("GATT_DISCOVERY", "characteristic discovery error 0x%02X", err);
        C.disc_i++; C.disc_next = 0;
        return;
    }
    int L = r[1];
    if ((L != 7 && L != 21) || len < 2 + L || (len - 2) % L) { sim_violation("ATT_BAD_FORMAT", "Read By Type (0x2803) entry %d len %d", L, len); C.disc_i++; C.disc_next = 0; return; }
    uint16_t last = 0;
    for (int o = 2; o + L <= len; o += L)
    {
        if (C.nchr >= 32) { sim_violation("GATT_DISCOVERY", "too many characteristics"); break; }
        dchr_t *c = &C.chr[C.nchr++];
        c->decl = rd16(r + o); c->props = r[o + 2]; c->val = rd16(r + o + 3); c->svc_end = s->end;
        c->is128 = L == 21;
        if (c->is128) memcpy(c->u128, r + o + 5, 16); else c->u16 = rd16(r + o + 5);
        if (c->decl < C.disc_next || c->decl > s->end || c->val <= c->decl || c->val > s->end || c->decl <= last)
            sim_violation("GATT_DISCOVERY", "characteristic 0x%04X (value 0x%04X) outside 0x%04X-0x%04X or out of order", c->decl, c->val, C.disc_next, s->end);
        last = c->decl;
    }
    if (last >= s->end) { C.disc_i++; C.disc_next = 0; }
    else C.disc_next = last + 1;
}
static void cb_dsc(const uint8_t *r, int len, int err, intptr_t ctx)
{
    uint16_t end = (uint16_t)ctx;
    if (err)
    {
        if (err != E_NOT_FOUND) sim_violation("GATT_DISCOVERY", "descriptor discovery error 0x%02X", err);
        C.disc_i++; C.disc_next = 0;
        return;
    }
    int fmt = r[0 + 1];
    int L = fmt == 1 ? 4 : fmt == 2 ? 18 : 0;
    if (!L || len < 2 + L || (len - 2) % L) { sim_violation("ATT_BAD_FORMAT", "Find Information format %d len %d", fmt, len); C.disc_i++; C.disc_next = 0; return; }
    uint16_t last = 0;
    for (int o = 2; o + L <= len; o += L)
    {
        uint16_t h = rd16(r + o);
        if (h < C.disc_next || h > end || h <= last) sim_violation("GATT_DISCOVERY", "Find Information handle 0x%04X outside 0x%04X-0x%04X or out of order", h, C.disc_next, end);
        if (C.ndsc < 32)
        {
            dattr_t *d = &C.dsc[C.ndsc++];
            d->h = h; d->is128 = fmt == 2;
            if (d->is128) memcpy(d->u128, r + o + 2, 16); else d->u16 = rd16(r + o + 2);
        }
        last = h;
    }
    if (last >= end) { C.disc_i++; C.disc_next = 0; }
    else C.disc_next = last + 1;
}

// ---- conformance suite ----
typedef struct { const char *what; uint8_t pdu[40]; int len; int expect_err; int expect_op; int no_response; int check; } conf_t;
enum { CK_NONE, CK_FIND_SVC_RANGE_30, CK_FIND_SVC_RANGE_01, CK_FIND_SVC_RANGE_06, CK_GAP_NAME, CK_NAME_CHAR, CK_APPEARANCE,
       CK_DECL_1800, CK_DECL_31, CK_BLOB_FULL, CK_BLOB_EMPTY, CK_STATUS16, CK_NAME_UNCHANGED };
static conf_t CONF[48];
static int NCONF;
static uint16_t conf_name_len;
static void conf_add(const char *what, const uint8_t *pdu, int len, int expect_err, int expect_op, int no_rsp, int check)
{
    conf_t *t = &CONF[NCONF++];
    t->what = what; memcpy(t->pdu, pdu, len); t->len = len; t->expect_err = expect_err; t->expect_op = expect_op; t->no_response = no_rsp; t->check = check;
}
static void build_conformance(void)
{
    NCONF = 0;
    uint8_t p[40];
    int nlen = (int)strlen(C.name);
    conf_name_len = nlen + 1;
    // Find By Type Value: primary service by UUID
    p[0] = A_FBTV_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800); memcpy(p + 7, UUID_SVC, 16);
    conf_add("Find By Type Value uMyo service", p, 23, 0, A_FBTV_RSP, 0, CK_FIND_SVC_RANGE_30);
    p[0] = A_FBTV_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800); wr16(p + 7, 0x1800);
    conf_add("Find By Type Value 0x1800 (16-bit)", p, 9, 0, A_FBTV_RSP, 0, CK_FIND_SVC_RANGE_01);
    static const uint8_t base1801[16] = {0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x01, 0x18, 0x00, 0x00};
    p[0] = A_FBTV_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800); memcpy(p + 7, base1801, 16);
    conf_add("Find By Type Value 0x1801 as 128-bit", p, 23, 0, A_FBTV_RSP, 0, CK_FIND_SVC_RANGE_06);
    p[0] = A_FBTV_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800); for (int i = 0; i < 16; i++) p[7 + i] = 0xA0 + i;
    conf_add("Find By Type Value unknown UUID", p, 23, E_NOT_FOUND, 0, 0, CK_NONE);
    // Read By Group Type
    p[0] = A_RBGT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2801);
    conf_add("Read By Group Type secondary service", p, 7, E_NOT_FOUND, 0, 0, CK_NONE);
    p[0] = A_RBGT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2803);
    conf_add("Read By Group Type 0x2803 (not a group)", p, 7, E_UNSUPPORTED_GROUP, 0, 0, CK_NONE);
    p[0] = A_RBGT_REQ; wr16(p + 1, 5); wr16(p + 3, 1); wr16(p + 5, 0x2800);
    conf_add("Read By Group Type start > end", p, 7, E_INVALID_HANDLE, 0, 0, CK_NONE);
    // Read By Type by UUID
    p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2A00);
    conf_add("Read By Type 0x2A00 (GAP Device Name)", p, 7, 0, A_RBT_RSP, 0, CK_GAP_NAME);
    p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); memcpy(p + 5, UUID_FBD02, 16);
    conf_add("Read By Type FBD02 (128-bit)", p, 21, 0, A_RBT_RSP, 0, CK_NAME_CHAR);
    p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2802);
    conf_add("Read By Type include", p, 7, E_NOT_FOUND, 0, 0, CK_NONE);
    p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); for (int i = 0; i < 16; i++) p[5 + i] = 0x50 + i;
    conf_add("Read By Type unknown 128-bit UUID", p, 21, E_NOT_FOUND, 0, 0, CK_NONE);
    // Read / Read Blob
    p[0] = A_READ_REQ; wr16(p + 1, 0x05);
    conf_add("Read Appearance", p, 3, 0, A_READ_RSP, 0, CK_APPEARANCE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x01);
    conf_add("Read service declaration 0x0001", p, 3, 0, A_READ_RSP, 0, CK_DECL_1800);
    p[0] = A_READ_REQ; wr16(p + 1, 0x31);
    conf_add("Read characteristic declaration 0x0031", p, 3, 0, A_READ_RSP, 0, CK_DECL_31);
    p[0] = A_READ_REQ; wr16(p + 1, 0x99);
    conf_add("Read nonexistent handle", p, 3, E_INVALID_HANDLE, 0, 0, CK_NONE);
    p[0] = A_BLOB_REQ; wr16(p + 1, 0x35); wr16(p + 3, 0);
    conf_add("Read Blob name offset 0", p, 5, 0, A_BLOB_RSP, 0, CK_BLOB_FULL);
    p[0] = A_BLOB_REQ; wr16(p + 1, 0x35); wr16(p + 3, conf_name_len);
    conf_add("Read Blob name offset = length", p, 5, 0, A_BLOB_RSP, 0, CK_BLOB_EMPTY);
    p[0] = A_BLOB_REQ; wr16(p + 1, 0x35); wr16(p + 3, conf_name_len + 1);
    conf_add("Read Blob name offset > length", p, 5, E_INVALID_OFFSET, 0, 0, CK_NONE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x38);
    conf_add("Read FBD03 status", p, 3, 0, A_READ_RSP, 0, CK_STATUS16);
    // unsupported requests must get Request Not Supported, commands must get nothing
    p[0] = A_RMULT_REQ; wr16(p + 1, 0x03); wr16(p + 3, 0x05);
    conf_add("Read Multiple", p, 5, E_NOT_SUPPORTED, 0, 0, CK_NONE);
    p[0] = A_PREP_REQ; wr16(p + 1, 0x35); wr16(p + 3, 0); p[5] = 'x';
    conf_add("Prepare Write", p, 6, E_NOT_SUPPORTED, 0, 0, CK_NONE);
    p[0] = A_EXEC_REQ; p[1] = 0;
    conf_add("Execute Write", p, 2, E_NOT_SUPPORTED, 0, 0, CK_NONE);
    p[0] = A_RMULTV_REQ; wr16(p + 1, 0x03); wr16(p + 3, 0x05);
    conf_add("Read Multiple Variable", p, 5, E_NOT_SUPPORTED, 0, 0, CK_NONE);
    p[0] = 0x30; p[1] = 0;
    conf_add("Unknown request opcode 0x30", p, 2, E_NOT_SUPPORTED, 0, 0, CK_NONE);
    p[0] = A_SIGNED_WRITE_CMD; wr16(p + 1, 0x35); memcpy(p + 3, "EVIL", 4); memset(p + 7, 0, 12);
    conf_add("Signed Write Command (must be ignored)", p, 19, 0, 0, 1, CK_NONE);
    p[0] = A_WRITE_CMD; wr16(p + 1, 0x99); p[3] = 1;
    conf_add("Write Command to nonexistent handle", p, 4, 0, 0, 1, CK_NONE);
    p[0] = A_WRITE_REQ; wr16(p + 1, 0x31); p[3] = 0;
    conf_add("Write Request to a declaration", p, 4, E_WRITE_NOT_PERMITTED, 0, 0, CK_NONE);
    p[0] = A_WRITE_REQ; wr16(p + 1, 0x99); p[3] = 0;
    conf_add("Write Request to nonexistent handle", p, 4, E_INVALID_HANDLE, 0, 0, CK_NONE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x35);
    conf_add("Name unchanged after ignored commands", p, 3, 0, A_READ_RSP, 0, CK_NAME_UNCHANGED);
    // invalid names must be rejected (the characteristic keeps showing the stored name)
    p[0] = A_WRITE_CMD; wr16(p + 1, 0x35); memcpy(p + 3, "\x01" "Bad", 4);
    conf_add("Name write starting with a control character", p, 7, 0, 0, 1, CK_NONE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x35);
    conf_add("Name unchanged after control-character write", p, 3, 0, A_READ_RSP, 0, CK_NAME_UNCHANGED);
    p[0] = A_WRITE_CMD; wr16(p + 1, 0x35); memcpy(p + 3, "Ok\x07x", 4);
    conf_add("Name write with a control character inside", p, 7, 0, 0, 1, CK_NONE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x35);
    conf_add("Name unchanged after embedded control character", p, 3, 0, A_READ_RSP, 0, CK_NAME_UNCHANGED);
    p[0] = A_WRITE_CMD; wr16(p + 1, 0x35);
    conf_add("Empty name write", p, 3, 0, 0, 1, CK_NONE);
    p[0] = A_READ_REQ; wr16(p + 1, 0x35);
    conf_add("Name unchanged after empty write", p, 3, 0, A_READ_RSP, 0, CK_NAME_UNCHANGED);
}
static void cb_conf(const uint8_t *r, int len, int err, intptr_t ctx)
{
    conf_t *t = &CONF[ctx];
    if (t->expect_err)
    {
        if (err != t->expect_err) sim_violation("ATT_CONFORMANCE", "%s: got %s 0x%02X, want error 0x%02X", t->what, err ? "error" : "response", err ? err : r[0], t->expect_err);
        return;
    }
    if (err) { sim_violation("ATT_CONFORMANCE", "%s: error 0x%02X", t->what, err); return; }
    int nl = (int)strlen(C.name);
    switch (t->check)
    {
    case CK_FIND_SVC_RANGE_30: if (len != 5 || rd16(r + 1) != 0x30 || rd16(r + 3) != 0x3F) sim_violation("ATT_CONFORMANCE", "%s: wrong range", t->what); break;
    case CK_FIND_SVC_RANGE_01: if (len != 5 || rd16(r + 1) != 0x01 || rd16(r + 3) != 0x05) sim_violation("ATT_CONFORMANCE", "%s: wrong range", t->what); break;
    case CK_FIND_SVC_RANGE_06: if (len != 5 || rd16(r + 1) != 0x06 || rd16(r + 3) != 0x09) sim_violation("ATT_CONFORMANCE", "%s: wrong range", t->what); break;
    case CK_GAP_NAME:
    {
        int vl = len - 4;
        if (len < 4 || r[1] != 2 + vl || rd16(r + 2) != 0x03 || vl != (nl < C.mtu - 4 ? nl : C.mtu - 4) || memcmp(r + 4, C.name, vl))
            sim_violation("ATT_CONFORMANCE", "%s: unexpected value", t->what);
        break;
    }
    case CK_NAME_CHAR:
        if (len < 4 || rd16(r + 2) != 0x35 || memcmp(r + 4, C.name, nl)) sim_violation("ATT_CONFORMANCE", "%s: unexpected value", t->what);
        break;
    case CK_APPEARANCE: if (len != 3 || r[1] != 0x40 || r[2] != 0x05) sim_violation("ATT_CONFORMANCE", "%s: want 40 05", t->what); break;
    case CK_DECL_1800: if (len != 3 || r[1] != 0x00 || r[2] != 0x18) sim_violation("ATT_CONFORMANCE", "%s: want 00 18", t->what); break;
    case CK_DECL_31:
        if (len != 1 + (C.mtu - 1 < 19 ? C.mtu - 1 : 19) || r[1] != 0x12 || rd16(r + 2) != 0x32 || memcmp(r + 4, UUID_FBD01, len - 4))
            sim_violation("ATT_CONFORMANCE", "%s: unexpected value", t->what);
        break;
    case CK_BLOB_FULL: if (len - 1 != (conf_name_len < C.mtu - 1 ? conf_name_len : C.mtu - 1) || memcmp(r + 1, C.name, len - 1 < nl ? len - 1 : nl)) sim_violation("ATT_CONFORMANCE", "%s: unexpected value", t->what); break;
    case CK_BLOB_EMPTY: if (len != 1) sim_violation("ATT_CONFORMANCE", "%s: want empty value, got %d bytes", t->what, len - 1); break;
    case CK_STATUS16: if (len != 1 + (16 < C.mtu - 1 ? 16 : C.mtu - 1)) sim_violation("ATT_CONFORMANCE", "%s: length %d", t->what, len - 1); break;
    case CK_NAME_UNCHANGED:
    {
        int want = nl + 1 < C.mtu - 1 ? nl + 1 : C.mtu - 1; // name + NUL
        if (len - 1 != want || memcmp(r + 1, C.name, len - 1 < nl ? len - 1 : nl))
            sim_violation("ATT_CONFORMANCE", "%s: reads '%.*s' (%d B), expected '%s' + NUL", t->what, len - 1, (const char *)r + 1, len - 1, C.name);
        break;
    }
    }
}

// ---- fuzzing: random and malformed PDUs; the peripheral must answer per spec, never crash ----
static void cb_fuzz(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)r; (void)len; (void)err; (void)ctx; // att_rx already checked response/request pairing
    C.fuzz_answered++;
}
// handles whose writes change state the central tracks (CCCDs, name, control): never fuzzed
static int fuzz_writable(uint16_t h)
{
    return h == 0x09 || h == 0x33 || h == 0x35 || h == 0x36 || h == 0x38 || h == 0x39;
}
static void fuzz_step(void)
{
    uint8_t p[300];
    int kind = rng_range(0, 99);
    C.fuzz_sent++;
    if (kind < 50) // ATT request: known or unknown opcode, random length (malformed ones need Invalid PDU)
    {
        static const uint8_t ops[] = {0x02, 0x04, 0x06, 0x08, 0x0A, 0x0C, 0x0E, 0x10, 0x12, 0x16, 0x18, 0x20, 0x22, 0x30, 0x3C};
        p[0] = ops[rng_range(0, (int)sizeof(ops) - 1)];
        int n = 1 + rng_range(0, rng_range(0, 3) ? 24 : C.mtu - 1);
        for (int i = 1; i < n; i++) p[i] = rng_u32();
        if (n >= 3 && rng_range(0, 1)) { p[1] = rng_range(0, 0x40); p[2] = 0; } // mostly real handles
        if ((p[0] == 0x12 || p[0] == 0x16) && n >= 3 && fuzz_writable(rd16(p + 1))) wr16(p + 1, 0x32); // keep subscriptions, name and profile stable
        if (p[0] == 0x02) { n = 3; wr16(p + 1, C.mtu); } // a second MTU exchange must not change anything
        att_send(p, n, 0, cb_fuzz, 0, "fuzz request");
        return;
    }
    if (kind < 65) // ATT command or response-type opcodes: must be ignored (no reply)
    {
        static const uint8_t ops[] = {0x52, 0xD2, 0x01, 0x03, 0x0B, 0x13, 0x1B, 0x1D, 0x1E, 0x7F, 0x53};
        p[0] = ops[rng_range(0, (int)sizeof(ops) - 1)];
        int n = 1 + rng_range(0, 20);
        for (int i = 1; i < n; i++) p[i] = rng_u32();
        if ((p[0] == 0x52 || p[0] == 0xD2) && n >= 3 && fuzz_writable(rd16(p + 1))) wr16(p + 1, 0x32);
        att_send(p, n, 1, 0, 0, "fuzz command");
        return;
    }
    if (kind < 75) // L2CAP signaling: unknown requests need Command Reject, responses are ignored
    {
        static const uint8_t codes[] = {0x02, 0x04, 0x06, 0x08, 0x0A, 0x0C, 0x0E, 0x14, 0x16, 0x17, 0x19, 0x1A, 0x40, 0x13, 0x15, 0x0B, 0x18, 0x1B};
        int code = codes[rng_range(0, (int)sizeof(codes) - 1)];
        int dl = rng_range(0, 12);
        p[0] = code; p[1] = (uint8_t)rng_range(1, 255); wr16(p + 2, dl);
        for (int i = 0; i < dl; i++) p[4 + i] = rng_u32();
        // spec response codes: no reply; 0x16 credit indication: no reply; anything else is a request
        static const uint8_t rsp[] = {0x01, 0x03, 0x05, 0x07, 0x09, 0x0B, 0x0D, 0x0F, 0x11, 0x13, 0x15, 0x18, 0x1A, 0x16};
        int needs_reject = 1;
        for (int i = 0; i < (int)sizeof(rsp); i++) if (rsp[i] == code) needs_reject = 0;
        if (needs_reject) { C.sig_fuzz_ident = p[1]; C.sig_fuzz_pending = 1; }
        l2_push(5, p, 4 + dl);
        return;
    }
    if (kind < 82) // unknown CID: silently dropped
    {
        int n = rng_range(0, 30);
        for (int i = 0; i < n; i++) p[i] = rng_u32();
        uint16_t cid = (uint16_t)rng_range(0x07, 0x7F);
        l2_push(cid, p, n);
        return;
    }
    if (kind < 90) // L2CAP frame longer than the peripheral's MTU (fragmented, 248..251 B of ATT)
    {
        int n = 248 + rng_range(0, 3);
        p[0] = 0x52; wr16(p + 1, 0x31);
        for (int i = 3; i < n; i++) p[i] = rng_u32();
        l2_push(4, p, n);
        return;
    }
    // LL control: unknown opcodes, and known ones truncated -> LL_UNKNOWN_RSP
    {
        uint8_t d[30];
        int op;
        int len;
        if (rng_range(0, 1)) { op = rng_range(0x20, 0xFF); len = 1 + rng_range(0, 26); }
        else
        {
            static const uint8_t trunc_ops[] = {0x08, 0x0C, 0x14}; // FEATURE_REQ, VERSION_IND, LENGTH_REQ cut short
            op = trunc_ops[rng_range(0, 2)];
            len = 1 + rng_range(0, 3);
        }
        d[0] = op;
        for (int i = 1; i < len; i++) d[i] = rng_u32();
        ctrl_push(C.ctrl_init, &C.ctrl_init_n, d, len);
        C.ctrl_init[C.ctrl_init_n - 1].fuzz = 1;
        C.fuzz_ll_op = op;
        C.fuzz_ll_pending++;
        sim_log(1, "central: fuzz LL control opcode 0x%02X length %d", op, len);
    }
}

// ---- app ----
static void cb_expect_write(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)r; (void)len;
    if (err) sim_violation("ATT_WRITE_FAILED", "write to 0x%04X failed with 0x%02X", (int)ctx, err);
}
static int rename_due(void)
{
    if (!C.cfg.rename_at_ms) return 0;
    if (!C.renamed) return conn_ms() >= C.cfg.rename_at_ms;
    int count = C.cfg.rename_count > 1 ? C.cfg.rename_count : 1;
    if (C.conn_renames >= count) return 0;
    // next one once the previous write is acknowledged (sending cancels its GATT read-back:
    // only the last name is read back; flash and advertising are checked for every one)
    if (C.rename_committed_ns < C.last_rename_ns) return 0;
    return sim_now_ns >= C.last_rename_ns + (int64_t)C.cfg.rename_every_ms * NS_PER_MS;
}
static void cb_read_name(const uint8_t *r, int len, int err, intptr_t ctx)
{
    int nl = (int)strlen(C.name);
    int match = 1;
    if (err) { sim_violation("ATT_READ_FAILED", "name read failed 0x%02X", err); return; }
    if ((int)ctx == 0x35)
    {
        int want = nl + 1 < C.mtu - 1 ? nl + 1 : C.mtu - 1;
        if (len - 1 != want || memcmp(r + 1, C.name, len - 1 < nl ? len - 1 : nl) || (len - 1 > nl && r[1 + nl] != 0))
            match = 0, sim_violation("NAME_MISMATCH", "FBD02 reads '%.*s' (%d B), expected '%s' + NUL", len - 1, (const char *)r + 1, len - 1, C.name);
    }
    else
    {
        if (len < 4 || rd16(r + 2) != 0x03 || len - 4 != (nl < C.mtu - 4 ? nl : C.mtu - 4) || memcmp(r + 4, C.name, len - 4))
            match = 0, sim_violation("NAME_MISMATCH", "GAP Device Name reads '%.*s', expected '%s'", len > 4 ? len - 4 : 0, (const char *)r + 4, C.name);
    }
    if (C.renamed && !C.rename_verified && match && !C.rename_check_ns) C.rename_verified = 1;
}
static void cb_status(const uint8_t *r, int len, int err, intptr_t ctx)
{
    (void)ctx;
    if (err) { sim_violation("STATUS_READ_FAILED", "FBD03 read error 0x%02X", err); return; }
    C.status_reads++;
    if (len - 1 != 16) { sim_violation("STATUS_FORMAT", "FBD03 status is %d bytes, expected 16", len - 1); return; }
    const uint8_t *v = r + 1;
    int ok = 1;
    if (v[0] != 1) { sim_violation("STATUS_FORMAT", "status version %d", v[0]); ok = 0; }
    if (v[1] != fw_profile()) { sim_violation("STATUS_PROFILE", "status profile %d, firmware profile %d", v[1], fw_profile()); ok = 0; }
    if (rd16(v + 2) != C.mtu) { sim_violation("STATUS_MTU", "status MTU %d, negotiated %d", rd16(v + 2), C.mtu); ok = 0; }
    if (rd16(v + 4) != C.p2c_max) { sim_violation("STATUS_LL_TX", "status LL TX %d, effective %d", rd16(v + 4), C.p2c_max); ok = 0; }
    int iv_ok = rd16(v + 6) == C.interval || C.upd_pending ||
                (rd16(v + 6) == C.prev_interval && sim_now_ns - C.interval_changed_ns < 400 * NS_PER_MS);
    if (!iv_ok) { sim_violation("STATUS_INTERVAL", "status interval %d, link interval %d", rd16(v + 6), C.interval); ok = 0; }
    if (!(v[9] & 0x02)) { sim_violation("STATUS_FEATURES", "features 0x%02X lack S2P", v[9]); ok = 0; }
    if (ok) C.status_ok++;
}
static void cb_any(const uint8_t *r, int len, int err, intptr_t ctx) { (void)r; (void)len; (void)err; (void)ctx; }

static void write_req(uint16_t h, const uint8_t *v, int n, const char *what)
{
    uint8_t p[40];
    p[0] = A_WRITE_REQ; wr16(p + 1, h); memcpy(p + 3, v, n);
    att_send(p, 3 + n, 0, cb_expect_write, h, what);
}
static void read_req(uint16_t h, att_cb_t cb, const char *what)
{
    uint8_t p[3] = {A_READ_REQ, (uint8_t)h, (uint8_t)(h >> 8)};
    att_send(p, 3, 0, cb, h, what);
}

static void app_step(void)
{
    if (C.state != ST_CONN || C.att_busy || C.ops_n) return;
    uint8_t p[40];
    switch (C.phase)
    {
    case PH_START:
        if (C.cfg.mtu)
        {
            p[0] = A_MTU_REQ; wr16(p + 1, C.cfg.mtu);
            att_send(p, 3, 0, cb_mtu, 0, "Exchange MTU");
            C.phase = PH_MTU_WAIT;
        }
        else { C.phase = PH_SVC; C.disc_next = 1; }
        break;
    case PH_MTU_WAIT: break;
    case PH_SVC:
        if (C.cfg.disc_style == 1)
        {
            p[0] = A_FBTV_REQ; wr16(p + 1, C.disc_next); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800); memcpy(p + 7, UUID_SVC, 16);
            att_send(p, 23, 0, cb_svc, 0, "discover services by UUID");
        }
        else
        {
            p[0] = A_RBGT_REQ; wr16(p + 1, C.disc_next); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2800);
            att_send(p, 7, 0, cb_svc, 0, "discover services");
        }
        break;
    case PH_CHR:
        if (C.disc_i >= C.nsvc) { C.phase = PH_DSC; C.disc_i = 0; C.disc_next = 0; app_step(); return; }
        if (!C.disc_next) C.disc_next = C.svc[C.disc_i].start;
        p[0] = A_RBT_REQ; wr16(p + 1, C.disc_next); wr16(p + 3, C.svc[C.disc_i].end); wr16(p + 5, 0x2803);
        att_send(p, 7, 0, cb_chr, 0, "discover characteristics");
        break;
    case PH_DSC:
    {
        while (C.disc_i < C.nchr)
        {
            dchr_t *c = &C.chr[C.disc_i];
            uint16_t end = c->svc_end;
            for (int k = 0; k < C.nchr; k++)
                if (C.chr[k].decl > c->decl && C.chr[k].decl - 1 < end) end = C.chr[k].decl - 1;
            if (!C.disc_next) C.disc_next = c->val + 1;
            if (C.disc_next > end) { C.disc_i++; C.disc_next = 0; continue; }
            p[0] = A_FIND_INFO_REQ; wr16(p + 1, C.disc_next); wr16(p + 3, end);
            att_send(p, 5, 0, cb_dsc, end, "discover descriptors");
            return;
        }
        C.phase = PH_VERIFY;
        app_step();
        return;
    }
    case PH_VERIFY:
        verify_db();
        C.phase = (C.cfg.conformance && !C.v311 && !C.conf_done) ? PH_CONF : PH_APP;
        C.conf_step = 0; C.app_step = 0;
        if (C.phase == PH_CONF) build_conformance();
        app_step();
        return;
    case PH_CONF:
        if (C.conf_step >= NCONF) { C.conf_done = 1; C.phase = PH_APP; app_step(); return; }
        {
            conf_t *t = &CONF[C.conf_step];
            int i = C.conf_step++;
            if (t->no_response) { att_send(t->pdu, t->len, 1, 0, 0, t->what); app_step(); return; }
            att_send(t->pdu, t->len, 0, cb_conf, i, t->what);
        }
        break;
    case PH_APP:
        switch (C.app_step++)
        {
        case 0:
            if (!C.v311)
            {
                p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2A00);
                att_send(p, 7, 0, cb_read_name, 0x03, "read GAP Device Name");
                break;
            }
            app_step(); return;
        case 1:
            if (!C.v311) { uint8_t v[2] = {0x02, 0x00}; write_req(0x09, v, 2, "subscribe Service Changed"); C.cccd[0x09] = 2; break; }
            app_step(); return;
        case 2: read_req(0x35, cb_read_name, "read FBD02 name"); break;
        case 3:
            if (C.cfg.sub_name) { uint8_t v[2] = {1, 0}; write_req(0x36, v, 2, "subscribe FBD02"); C.cccd[0x36] = 1; break; }
            app_step(); return;
        case 4: { uint8_t v[2] = {1, 0}; write_req(0x33, v, 2, "subscribe FBD01"); C.cccd[0x33] = 1; break; }
        case 5:
            if (C.cfg.select_profile >= 0 && !C.v311)
            {
                uint8_t v[2] = {0x01, (uint8_t)C.cfg.select_profile};
                write_req(0x38, v, 2, "select profile");
                break;
            }
            app_step(); return;
        default:
            C.phase = PH_STREAM;
            C.next_status_ns = sim_now_ns + (int64_t)C.cfg.status_every_ms * NS_PER_MS;
            break;
        }
        break;
    case PH_STREAM:
        if (C.cfg.status_every_ms && !C.v311 && sim_now_ns >= C.next_status_ns)
        {
            read_req(0x38, cb_status, "read FBD03 status");
            C.next_status_ns = sim_now_ns + (int64_t)C.cfg.status_every_ms * NS_PER_MS;
            break;
        }
        if (rename_due())
        {
            char nm[24];
            if (C.cfg.rename_count > 1) snprintf(nm, sizeof(nm), "%.9s-%02d", C.cfg.rename_to, C.total_renames % 100);
            else snprintf(nm, sizeof(nm), "%s", C.cfg.rename_to);
            int n = (int)strlen(nm);
            p[0] = A_WRITE_CMD; wr16(p + 1, 0x35); memcpy(p + 3, nm, n); // no terminator: clients may or may not send one
            att_send(p, 3 + n, 1, 0, TAG_RENAME, "rename (write without response)");
            C.renamed = 1;
            C.rename_verified = 0;
            C.rename_check_ns = 0;
            C.conn_renames++;
            C.last_rename_ns = sim_now_ns;
            int keep = n > 15 ? 15 : n;
            memset(C.pending_name, 0, sizeof(C.pending_name));
            memcpy(C.pending_name, nm, keep); // committed to C.name when the LL acks the write
            memcpy(C.sent_names[C.total_renames % 256], C.pending_name, 16);
            C.total_renames++;
            break;
        }
        if (C.cfg.fuzz && C.fuzz_sent < C.cfg.fuzz && conn_ms() > 3000 && !C.att_busy && !C.ops_n && C.l2q_n == 0 && !C.l2cur_active &&
            !C.sig_fuzz_pending && !C.fuzz_ll_pending && C.ctrl_init_n == 0 && C.nproc == 0)
        {
            fuzz_step();
            break;
        }
        if (C.renamed && C.rename_check_ns && sim_now_ns >= C.rename_check_ns)
        {
            C.rename_check_ns = 0;
            read_req(0x35, cb_read_name, "read FBD02 after rename");
            if (!C.v311)
            {
                p[0] = A_RBT_REQ; wr16(p + 1, 1); wr16(p + 3, 0xFFFF); wr16(p + 5, 0x2A00);
                att_send(p, 7, 0, cb_read_name, 0x03, "read GAP name after rename");
            }
            break;
        }
        break;
    }
}

// ======================= stream validation =======================
static void stream_samples(uint32_t idx, const uint8_t *s, int n)
{
    if (!C.stream_started)
    {
        C.stream_started = 1;
        C.stream_t0 = sim_now_ns;
        C.drops0 = fw_queue_drops();
    }
    // the backlog queued before subscribing (up to 32 chunks) drains during the first second
    if (!C.steady && sim_now_ns - C.stream_t0 >= 1000 * NS_PER_MS)
    {
        C.steady = 1;
        C.drops_steady0 = fw_queue_drops();
    }
    for (int i = 0; i < n; i++)
    {
        int16_t v = (int16_t)rd16(s + 2 * i);
        if (v != emg_value(idx + i))
        {
            sim_violation("EMG_CORRUPT", "sample %u = %d, expected %d", idx + i, v, emg_value(idx + i));
            break;
        }
    }
    if (idx % 8) sim_violation("EMG_FORMAT", "first sample index %u is not chunk aligned", idx);
    if (C.next_idx_valid)
    {
        if (idx < C.next_idx) { C.dups++; sim_violation("EMG_DUP_OR_REORDER", "sample index %u after %u", idx, C.next_idx); }
        else
        {
            C.missing += idx - C.next_idx;
            // every missing chunk must be one the firmware queue discarded
            for (uint32_t ck = C.next_idx / 8; ck < idx / 8; ck++)
                if (!hw_chunk_was_dropped(ck))
                {
                    C.lost_transport++;
                    sim_violation("EMG_LOST_IN_TRANSPORT", "chunk %u (samples %u..%u) never arrived and was not dropped by the firmware queue", ck, ck * 8, ck * 8 + 7);
                }
        }
    }
    C.next_idx = idx + n;
    C.next_idx_valid = 1;
    C.raw_samples += n;
    int64_t lat = sim_now_ns - hw_emg_sample_time(idx);
    if (C.steady)
    {
        if (lat > C.lat_max_ns) C.lat_max_ns = lat;
        C.lat_sum += lat; C.lat_n++;
    }
}
static void stream_aux(const uint8_t *a)
{
    uint32_t ms = (rd16(a) & 0x7FFF) | ((uint32_t)(rd16(a + 2) & 0x7FFF) << 15);
    if (rd16(a + 4) != 0x1234 || rd16(a + 6) != 1000 || rd16(a + 8) != 2000 || rd16(a + 10) != 3000 ||
        (int16_t)rd16(a + 12) != -1 || (int16_t)rd16(a + 14) != -2 || (int16_t)rd16(a + 16) != -3 ||
        (int16_t)rd16(a + 18) != 32000 || (int16_t)rd16(a + 20) != -100 || (int16_t)rd16(a + 22) != 200 || (int16_t)rd16(a + 24) != -300)
        sim_violation("AUX_CORRUPT", "aux26 fields don't match the IMU model");
    if (ms > (uint32_t)(sim_now_ns / NS_PER_MS)) sim_violation("AUX_CORRUPT", "aux26 timestamp %u ms in the future", ms);
    if (C.aux_pk && ms < C.last_aux_ms) sim_violation("AUX_REORDER", "aux26 %u ms after %u ms", ms, C.last_aux_ms);
    C.last_aux_ms = ms;
    C.aux_pk++;
    if (C.stream_started)
    {
        if (!C.aux_in_stream) C.aux_stream_t0 = sim_now_ns;
        C.aux_in_stream++;
    }
}
static void stream_rx(const uint8_t *d, int len)
{
    if (s2p_is_frame(d, len))
    {
        if (C.s2p_seq_valid && d[2] != (uint8_t)(C.s2p_seq + 1))
            sim_violation("S2P_SEQ_GAP", "S2P frame seq %u after %u", d[2], C.s2p_seq);
        C.s2p_seq = d[2];
        C.s2p_seq_valid = 1;
        C.s2p_frames++;
        int n = d[3];
        if (n) stream_samples(rd32(d + 4), d + 8, n * 8);
        C.s2p_chunks += n;
        if (d[1] & S2P_FLAG_AUX) stream_aux(d + 8 + n * 16);
        if (d[1] & ~S2P_FLAG_AUX) sim_violation("S2P_FORMAT", "unknown flag bits 0x%02X", d[1]);
        return;
    }
    if (len >= S2P_HEADER_LEN && d[0] == S2P_FRAME_TYPE && len != 26 && len != 52 && len != 36 && len != 20 && len != 60)
    {
        sim_violation("S2P_FORMAT", "S2P frame with inconsistent length %d (n_chunks %d flags 0x%02X)", len, d[3], d[1]);
        return;
    }
    switch (len)
    {
    case 26: stream_aux(d); return;
    case 20: case 36: case 52:
        C.raw_pk++;
        stream_samples(rd32(d), d + 4, (len - 4) / 2);
        return;
    case 60:
        C.s1_pk++;
        stream_samples(rd32(d), d + 4, 24);
        return;
    default:
        sim_violation("STREAM_BAD_LENGTH", "telemetry notification of %d bytes", len);
    }
}
static void on_notify(uint16_t h, const uint8_t *v, int n)
{
    if (h == 0x32) { stream_rx(v, n); return; }
    if (h == 0x35)
    {
        int nl = (int)strlen(C.name);
        if (n < nl || memcmp(v, C.name, nl)) sim_violation("NAME_MISMATCH", "name notification '%.*s', expected '%s'", n, (const char *)v, C.name);
        C.name_notifies++;
        return;
    }
    sim_violation("ATT_NTF_UNKNOWN_HANDLE", "notification for handle 0x%04X", h);
}

// ======================= L2CAP / ATT receive =======================
static void att_rx(const uint8_t *p, int len)
{
    if (len < 1) { sim_violation("ATT_EMPTY", "empty ATT PDU"); return; }
    if (len > C.mtu) sim_violation("ATT_PDU_OVER_MTU", "ATT PDU 0x%02X of %d bytes, MTU %d", p[0], len, C.mtu);
    int op = p[0];
    if (op == A_NTF)
    {
        if (len < 3) { sim_violation("ATT_BAD_FORMAT", "short notification"); return; }
        uint16_t h = rd16(p + 1);
        if (h >= MAXH || !(C.cccd[h + 1] & 1))
            sim_violation("ATT_NTF_NOT_SUBSCRIBED", "notification on 0x%04X without its CCCD enabled", h);
        on_notify(h, p + 3, len - 3);
        return;
    }
    if (op == A_IND)
    {
        uint8_t cfm = A_CFM;
        l2_push(4, &cfm, 1);
        sim_violation("ATT_UNEXPECTED_INDICATION", "indication on 0x%04X", rd16(p + 1));
        return;
    }
    if (op == A_ERR || ((op & 1) && op != A_MULT_NTF))
    {
        if (!C.att_busy) { sim_violation("ATT_UNEXPECTED_RSP", "response 0x%02X with no request outstanding", op); return; }
        int req = C.cur_op.pdu[0];
        int err = 0;
        if (op == A_ERR)
        {
            if (len != 5) sim_violation("ATT_BAD_FORMAT", "Error Response length %d", len);
            if (p[1] != req) sim_violation("ATT_ERR_WRONG_REQUEST", "Error Response for 0x%02X, request was 0x%02X", p[1], req);
            err = p[4];
            if (!err) sim_violation("ATT_BAD_FORMAT", "Error Response with error code 0");
        }
        else if (op != req + 1)
            sim_violation("ATT_WRONG_RSP", "response 0x%02X to request 0x%02X (%s)", op, req, C.cur_op.what);
        if (op == A_WRITE_RSP && len != 1) sim_violation("ATT_BAD_FORMAT", "Write Response length %d", len);
        attop_t done = C.cur_op;
        C.att_busy = 0;
        sim_log(2, "central: ATT %s -> %s 0x%02X", done.what, err ? "error" : "ok", err ? err : op);
        if (done.cb) done.cb(p, len, err, done.ctx);
        att_pump();
        return;
    }
    sim_violation("ATT_REQUEST_FROM_PERIPHERAL", "peripheral sent ATT opcode 0x%02X (we have no GATT server)", op);
}

static void sig_rx(const uint8_t *p, int len)
{
    if (len < 4) { sim_violation("L2CAP_SIG_FORMAT", "signaling packet of %d bytes", len); return; }
    int code = p[0], ident = p[1], dlen = rd16(p + 2);
    if (dlen != len - 4) sim_violation("L2CAP_SIG_FORMAT", "signaling length field %d, payload %d", dlen, len - 4);
    if (ident == 0) sim_violation("L2CAP_SIG_FORMAT", "identifier 0");
    if (code == 0x12) // Connection Parameter Update Request
    {
        C.sig_reqs++;
        if (dlen != 8) { sim_violation("L2CAP_SIG_FORMAT", "Conn Param Update Request length %d", dlen); return; }
        uint16_t mn = rd16(p + 4), mx = rd16(p + 6), lat = rd16(p + 8), to = rd16(p + 10);
        int valid = mn >= 6 && mx <= 3200 && mn <= mx && lat <= 499 && to >= 10 && to <= 3200 && (int64_t)to * 10000 > (int64_t)(1 + lat) * mx * 1250 * 2;
        if (!valid) sim_violation("L2CAP_PARAMS_INVALID", "requested %u-%u lat %u to %u breaks the Core spec limits", mn, mx, lat, to);
        if (C.cfg.apple_param_rules)
        {
            // Apple Accessory Design Guidelines: min >= 15 ms, min multiple of 15 ms, min + 15 ms <= max
            // (unless min = max = 15 ms), latency <= 30, timeout 2..6 s (older ADG) / 6..18 s (current),
            // max * (latency + 1) <= 2 s, max * (latency + 1) * 3 < timeout.
            int ok = mn >= 12 && mn % 12 == 0 && (mn + 12 <= mx || (mn == 12 && mx == 12)) && lat <= 30 &&
                     (int64_t)mx * 1250 * (lat + 1) <= 2000000 && (int64_t)mx * 1250 * (lat + 1) * 3 < (int64_t)to * 10000;
            int to_old = to >= 200 && to <= 600, to_new = to >= 600 && to <= 1800;
            if (!ok || !(to_old || to_new)) sim_violation("APPLE_PARAMS", "request %u-%u lat %u to %u fails Apple's accessory rules", mn, mx, lat, to);
            if (!(to_old && to_new)) sim_log(1, "central: note: timeout %u ms is only within %s ADG range", to * 10, to_new ? "the current" : "the older");
        }
        uint8_t rsp[6];
        if (C.cfg.conn_param_policy == 2)
        {
            rsp[0] = 0x01; rsp[1] = ident; wr16(rsp + 2, 2); wr16(rsp + 4, 0);
            l2_push(5, rsp, 6);
            return;
        }
        int accept = C.cfg.conn_param_policy == 1 && valid && C.param_updates_done < C.cfg.max_param_updates;
        rsp[0] = 0x13; rsp[1] = ident; wr16(rsp + 2, 2); wr16(rsp + 4, accept ? 0 : 1);
        l2_push(5, rsp, 6);
        sim_log(1, "central: Conn Param Update Request %u-%u lat %u to %u -> %s", mn, mx, lat, to, accept ? "accepted" : "rejected");
        if (accept)
        {
            uint16_t iv = mn;
            if (C.cfg.apple_param_rules) { iv = ((mn + 11) / 12) * 12; if (iv > mx) iv = mx; }
            C.param_updates_done++;
            queue_conn_update(iv, lat, to);
        }
        return;
    }
    if (code == 0x01) // Command Reject
    {
        if (C.sig_fuzz_pending && ident == C.sig_fuzz_ident)
        {
            C.sig_fuzz_pending = 0;
            C.fuzz_sig_rejects++;
            if (dlen < 2 || rd16(p + 4) != 0) sim_violation("L2CAP_SIG_FORMAT", "Command Reject reason %d, expected 0 (not understood)", dlen >= 2 ? rd16(p + 4) : -1);
            return;
        }
        sim_violation("L2CAP_COMMAND_REJECT", "peripheral rejected our signaling command (ident %d)", ident);
        return;
    }
    if (code & 1) { sim_violation("L2CAP_UNEXPECTED_RSP", "signaling response 0x%02X without a request", code); return; }
    sim_violation("L2CAP_UNEXPECTED_REQ", "signaling request 0x%02X from the peripheral", code);
}

static void l2cap_dispatch(const uint8_t *f, int n)
{
    int len = rd16(f), cid = rd16(f + 2);
    if (len != n - 4) { sim_violation("L2CAP_LENGTH", "L2CAP length %d, frame payload %d", len, n - 4); return; }
    if (cid == 4) att_rx(f + 4, len);
    else if (cid == 5) sig_rx(f + 4, len);
    else sim_violation("L2CAP_CID", "frame on CID %d", cid);
}
static void l2cap_rx(int llid, const uint8_t *d, int n)
{
    if (llid == 2)
    {
        if (C.l2rx_need) sim_violation("L2CAP_FRAGMENT", "new start fragment while a %d-byte frame is incomplete (%d received)", C.l2rx_need, C.l2rx_len);
        C.l2rx_need = 0;
        if (n < 4) { sim_violation("L2CAP_FRAGMENT", "start fragment of %d bytes (no full header)", n); return; }
        int total = 4 + rd16(d);
        if (total == n) { l2cap_dispatch(d, n); return; }
        if (total < n) { sim_violation("L2CAP_LENGTH", "start fragment %d bytes longer than its frame (%d)", n, total); return; }
        if (total > (int)sizeof(C.l2rx)) { sim_violation("L2CAP_LENGTH", "frame of %d bytes exceeds MTU", total); return; }
        memcpy(C.l2rx, d, n);
        C.l2rx_len = n; C.l2rx_need = total;
        return;
    }
    if (!C.l2rx_need) { sim_violation("L2CAP_FRAGMENT", "continuation fragment without a start"); return; }
    if (C.l2rx_len + n > C.l2rx_need) { sim_violation("L2CAP_FRAGMENT", "continuation overruns the frame"); C.l2rx_need = 0; return; }
    memcpy(C.l2rx + C.l2rx_len, d, n);
    C.l2rx_len += n;
    if (C.l2rx_len == C.l2rx_need) { C.l2rx_need = 0; l2cap_dispatch(C.l2rx, C.l2rx_len); }
}

// ======================= LL control receive =======================
static void apply_dle(void)
{
    int our = C.cfg.dle_octets;
    int prx = C.peer_max_rx, ptx = C.peer_max_tx;
    int prx_t = C.peer_rx_time / 8 - 14, ptx_t = C.peer_tx_time / 8 - 14; // 1M PHY time limit in octets
    if (prx_t < prx) prx = prx_t;
    if (ptx_t < ptx) ptx = ptx_t;
    C.c2p_max = our < prx ? our : prx;
    C.p2c_max = our < ptx ? our : ptx;
    if (C.c2p_max < 27) C.c2p_max = 27;
    if (C.p2c_max < 27) C.p2c_max = 27;
    C.dle_done = 1;
    sim_log(1, "central: data length c->p %d, p->c %d", C.c2p_max, C.p2c_max);
}
static int read_length_pdu(const uint8_t *d)
{
    C.peer_max_rx = rd16(d + 1); C.peer_rx_time = rd16(d + 3); C.peer_max_tx = rd16(d + 5); C.peer_tx_time = rd16(d + 7);
    int ok = C.peer_max_rx >= 27 && C.peer_max_rx <= 251 && C.peer_max_tx >= 27 && C.peer_max_tx <= 251 &&
             C.peer_rx_time >= 328 && C.peer_rx_time <= 17040 && C.peer_tx_time >= 328 && C.peer_tx_time <= 17040;
    if (!ok) sim_violation("LL_LENGTH_VALUES", "length values rx %d/%d us tx %d/%d us out of range", C.peer_max_rx, C.peer_rx_time, C.peer_max_tx, C.peer_tx_time);
    return ok;
}
static void ctrl_rx(const uint8_t *d, int n)
{
    int op = d[0];
    static const int8_t want_len[0x20] = {12, 8, 2, 23, 13, 1, 1, 2, 9, 9, 1, 1, 6, 2, 9, 24, 24, 3, 1, 1, 9, 9, 3, 3, 5, 3, 2, 2, 35, 2, 2, -1};
    if (op < 0x1F && want_len[op] != n)
        sim_violation("LL_CTRL_LENGTH", "%s with %d bytes (want %d)", ctrl_name(op), n, want_len[op]);
    sim_log(2, "central: <- LL %s", ctrl_name(op));
    uint8_t r[16];
    switch (op)
    {
    case LL_VERSION_IND:
        if (C.version_rx) sim_violation("LL_VERSION_TWICE", "second LL_VERSION_IND");
        C.version_rx = 1;
        if (!proc_done(LL_VERSION_IND) && !C.version_tx)
        {
            r[0] = LL_VERSION_IND; r[1] = 0x0D; r[2] = 0x4C; r[3] = 0; r[4] = 0x34; r[5] = 0x12;
            ctrl_push(C.ctrl_rsp, &C.ctrl_rsp_n, r, 6);
            C.version_tx = 1;
        }
        break;
    case LL_FEATURE_RSP:
        if (!proc_done(LL_FEATURE_REQ)) sim_violation("LL_UNSOLICITED_RSP", "LL_FEATURE_RSP without LL_FEATURE_REQ");
        C.features_rx = 1;
        C.peer_features = d[1];
        break;
    case LL_PERIPH_FEATURE_REQ:
        r[0] = LL_FEATURE_RSP; r[1] = 0xFF; r[2] = 0x79; memset(r + 3, 0, 6);
        ctrl_push(C.ctrl_rsp, &C.ctrl_rsp_n, r, 9);
        break;
    case LL_LENGTH_REQ:
        if (C.peer_features && !(C.peer_features & 0x20)) sim_violation("LL_FEATURE_MISUSE", "LL_LENGTH_REQ but the peripheral doesn't claim Data Length Extension");
        read_length_pdu(d);
        if (C.cfg.dle_octets > 27)
        {
            r[0] = LL_LENGTH_RSP;
            wr16(r + 1, C.cfg.dle_octets); wr16(r + 3, (C.cfg.dle_octets + 14) * 8);
            wr16(r + 5, C.cfg.dle_octets); wr16(r + 7, (C.cfg.dle_octets + 14) * 8);
            ctrl_push(C.ctrl_rsp, &C.ctrl_rsp_n, r, 9);
            apply_dle();
        }
        else
        {
            r[0] = LL_UNKNOWN_RSP; r[1] = LL_LENGTH_REQ;
            ctrl_push(C.ctrl_rsp, &C.ctrl_rsp_n, r, 2);
        }
        break;
    case LL_LENGTH_RSP:
        if (!proc_done(LL_LENGTH_REQ)) { sim_violation("LL_UNSOLICITED_RSP", "LL_LENGTH_RSP without LL_LENGTH_REQ"); break; }
        if (read_length_pdu(d)) apply_dle();
        break;
    case LL_UNKNOWN_RSP:
        if (C.fuzz_ll_pending && d[1] == C.fuzz_ll_op)
        {
            C.fuzz_ll_pending--;
            C.fuzz_ll_unknown++;
            break;
        }
        if (!proc_done(d[1])) sim_violation("LL_UNEXPECTED_UNKNOWN_RSP", "LL_UNKNOWN_RSP for %s which we never sent", ctrl_name(d[1]));
        if (d[1] == LL_VERSION_IND || d[1] == LL_FEATURE_REQ) sim_violation("LL_MANDATORY_UNSUPPORTED", "peripheral doesn't know %s", ctrl_name(d[1]));
        if (d[1] == LL_LENGTH_REQ && (C.peer_features & 0x20)) sim_violation("LL_FEATURE_MISUSE", "claims Data Length Extension but answers UNKNOWN to LL_LENGTH_REQ");
        break;
    case LL_REJECT_EXT_IND:
        if (!proc_done(d[1])) sim_violation("LL_UNSOLICITED_RSP", "LL_REJECT_EXT_IND for %s which we never sent", ctrl_name(d[1]));
        break;
    case LL_PING_RSP:
        if (!proc_done(LL_PING_REQ)) sim_violation("LL_UNSOLICITED_RSP", "LL_PING_RSP without LL_PING_REQ");
        break;
    case LL_TERMINATE_IND:
        sim_violation("LL_PERIPHERAL_TERMINATED", "peripheral terminated the connection (reason 0x%02X)", d[1]);
        disconnect("peripheral terminated");
        break;
    default:
        sim_violation("LL_CTRL_UNEXPECTED", "unexpected %s (0x%02X) from the peripheral", ctrl_name(op), op);
    }
}

// ======================= packet from the peripheral =======================
static void process_p2c(const air_pdu_t *r, int64_t t_end)
{
    int llid = r->hdr & 3, nesn = (r->hdr >> 2) & 1, sn = (r->hdr >> 3) & 1;
    C.peer_md = (r->hdr >> 4) & 1;
    if (r->hdr & 0xE0) sim_violation("LL_HEADER_RFU", "header 0x%02X sets CP/RFU bits", r->hdr);
    if (llid == 0) sim_violation("LL_LLID_RESERVED", "LLID 0");
    if (llid == 3 && r->len == 0) sim_violation("LL_EMPTY_CONTROL", "LL control PDU without opcode");
    if (C.established && t_end - C.last_rx_ns > C.worst_rx_gap_ns) C.worst_rx_gap_ns = t_end - C.last_rx_ns;
    C.last_rx_ns = t_end;
    if (!C.established) { sim_log(1, "central: connection established (event %u)", C.ev); C.established_conns++; }
    C.established = 1;
    C.events_unanswered = 0;
    // acknowledgement of our PDU
    if (nesn != C.sn)
    {
        if (!C.unacked) sim_violation("LL_ACK_STATE", "peripheral acknowledges a PDU we did not send");
        C.sn ^= 1;
        C.unacked = 0;
        llpdu_t acked = C.cur;
        on_acked(&acked);
        if (C.state != ST_CONN) return;
    }
    else
        C.nack_rx++;
    // their PDU
    if (sn == C.nesn)
    {
        if (r->len > C.p2c_max) sim_violation("LL_PDU_TOO_LONG", "%d-byte LL payload, effective maximum %d", r->len, C.p2c_max);
        C.nesn ^= 1;
        C.last_rx.llid = llid; C.last_rx.len = r->len; memcpy(C.last_rx.d, r->payload, r->len);
        C.have_last_rx = 1;
        if (r->len)
        {
            C.data_pdus_p2c++;
            if (r->len > C.max_p2c_len) C.max_p2c_len = r->len;
            if (llid == 3) ctrl_rx(r->payload, r->len);
            else l2cap_rx(llid, r->payload, r->len);
        }
    }
    else
    {
        C.dup_rx++;
        if (C.have_last_rx && (C.last_rx.llid != llid || C.last_rx.len != r->len || memcmp(C.last_rx.d, r->payload, r->len)))
            sim_violation("LL_RETX_CHANGED", "retransmission (SN %d) differs from the PDU it repeats (LLID %d len %d vs LLID %d len %d)",
                          sn, llid, r->len, C.last_rx.llid, C.last_rx.len);
    }
}

// ======================= connection =======================
static void reset_conn_state(void)
{
    C.sn = C.nesn = 0; C.unacked = 0; C.have_last_rx = 0; C.peer_md = 0;
    C.ctrl_rsp_n = C.ctrl_init_n = 0; C.nproc = 0; C.version_tx = C.version_rx = C.features_rx = 0; C.peer_features = 0;
    C.c2p_max = C.p2c_max = 27; C.dle_done = 0; C.peer_max_rx = C.peer_max_tx = 27; C.peer_rx_time = C.peer_tx_time = 328;
    C.l2q_n = 0; C.l2cur_active = 0; C.l2rx_need = 0;
    C.mtu = 23; C.ops_n = 0; C.att_busy = 0;
    memset(C.cccd, 0, sizeof(C.cccd));
    C.phase = PH_START; C.disc_i = 0; C.disc_next = 1;
    C.nsvc = C.nchr = C.ndsc = 0;
    C.app_step = 0; C.conf_step = 0;
    C.upd_pending = C.chm_pending = 0;
    C.established = 0; C.events_unanswered = 0; C.term_queued_ns = 0; C.term_acked_truth = 0; C.instant_missed = 0; C.upd_truth = 0;
    C.next_idx_valid = 0; C.s2p_seq_valid = 0; C.stream_started = 0; C.steady = 0; C.aux_in_stream = 0;
    C.android_update_done = 0; C.param_updates_done = 0;
    C.renamed = 0; C.rename_check_ns = 0; C.rename_committed_ns = 0; C.conn_renames = 0;
}

static void disconnect(const char *why)
{
    sim_log(1, "central: disconnected (%s) after %.1f s", why, (sim_now_ns - C.conn_start_ns) / 1e9);
    C.state = ST_IDLE;
    C.next_scan_ns = sim_now_ns + 300 * NS_PER_MS;
    C.scan_deadline_ns = 0;
}

static void connect_now(int adv_channel, int64_t t_adv_end)
{
    // CONNECT_IND right after the ADV_IND
    C.aa = 0;
    while (1)
    {
        C.aa = rng_u32();
        if (C.aa == 0x8E89BED6) continue;
        int ok = 1, run = 1;
        for (int b = 1; b < 32; b++)
        {
            run = (((C.aa >> b) & 1) == ((C.aa >> (b - 1)) & 1)) ? run + 1 : 1;
            if (run > 6) ok = 0;
        }
        if (ok) break;
    }
    C.crcinit = rng_u32() & 0xFFFFFF;
    C.hop = (uint8_t)rng_range(5, 16);
    memcpy(C.chmap, C.cfg.chmap, 5);
    chmap_build();
    C.interval = C.cfg.interval; C.latency = C.cfg.latency; C.timeout = C.cfg.timeout;
    C.periph_timeout_ms = C.timeout * 10; C.periph_rx_ns = 0;
    uint16_t win_off = (uint16_t)rng_range(0, C.interval - 1);
    air_pdu_t ci;
    ci.hdr = 0x05 | 0x40 | 0x80; // CONNECT_IND, TxAdd random, RxAdd random, ChSel 0
    ci.len = 34;
    uint8_t *q = ci.payload;
    memcpy(q, C.our_mac, 6); memcpy(q + 6, C.mac, 6);
    q[12] = C.aa; q[13] = C.aa >> 8; q[14] = C.aa >> 16; q[15] = C.aa >> 24;
    q[16] = C.crcinit; q[17] = C.crcinit >> 8; q[18] = C.crcinit >> 16;
    q[19] = C.cfg.win_size; wr16(q + 20, win_off); wr16(q + 22, C.interval); wr16(q + 24, C.latency); wr16(q + 26, C.timeout);
    memcpy(q + 28, C.chmap, 5);
    q[33] = C.hop | (5 << 5); // SCA 31-50 ppm
    int64_t t = t_adv_end + 150 * NS_PER_US;
    int f = fate(2);
    pcap_pkt(t, adv_channel, 0x8E89BED6, 0x555555, &ci, 1, f == 0);
    air_pdu_t rep;
    int64_t rep_t;
    sim_advance_to(t);
    if (f != 2 && hw_radio_rx_ready(adv_channel, 0x8E89BED6, 0))
        if (hw_radio_receive(t, &ci, f == 0, &rep, &rep_t))
            sim_violation("ADV_REPLY_TO_CONNECT_IND", "peripheral transmitted after CONNECT_IND");
    int64_t t_end = t + airtime_ns(34);
    C.state = ST_CONN;
    C.connections++;
    reset_conn_state();
    for (int i = 0; i < 8 && C.cfg.ctrl_seq[i] >= 0; i++) queue_ctrl_init(C.cfg.ctrl_seq[i]);
    C.ev = 0; C.last_unmapped = 0;
    C.conn_start_ns = t_end;
    C.last_rx_ns = t_end;
    C.anchor_nom = t_end + 1250.0 * NS_PER_US + win_off * 1250.0 * NS_PER_US + rng_unit() * C.cfg.win_size * 1250.0 * NS_PER_US;
    C.next_chmap_ns = C.cfg.chmap_update_ms ? t_end + (int64_t)C.cfg.chmap_update_ms * NS_PER_MS : INT64_MAX;
    C.next_connupd_ns = C.cfg.conn_update_ms ? t_end + (int64_t)C.cfg.conn_update_ms * NS_PER_MS : INT64_MAX;
    C.ninterval_log = 0;
    C.interval_log[C.ninterval_log++] = C.interval;
    sim_log(1, "central: CONNECT_IND #%d interval %d (%.2f ms) hop %d winoffset %d%s", C.connections, C.interval, C.interval * 1.25, C.hop, win_off,
            f ? " (lost on air)" : "");
}

// AD structure sanity: lengths add up, no zero-length fields
static int ad_walk(const uint8_t *d, int n, int type, const uint8_t **val, int *vlen)
{
    int found = 0;
    for (int i = 0; i < n;)
    {
        int l = d[i];
        if (l == 0) { sim_violation("AD_FORMAT", "zero-length AD structure"); return found; }
        if (i + 1 + l > n) { sim_violation("AD_FORMAT", "AD structure overruns the PDU"); return found; }
        if (d[i + 1] == type && !found) { *val = d + i + 2; *vlen = l - 1; found = 1; }
        i += 1 + l;
    }
    return found;
}

void central_on_adv(const air_pdu_t *adv, int channel, int64_t t_start, int64_t t_end)
{
    int f = fate(2);
    pcap_pkt(t_start, channel, 0x8E89BED6, 0x555555, adv, 2, f == 0);
    C.adv_seen++;
    if (g_verbose >= 3) sim_log(3, "adv ch %d len %d%s%s", channel, adv->len, f == 2 ? " LOST" : f == 1 ? " CRC-ERR" : "", C.state != ST_SCAN ? " (not scanning)" : "");
    if (C.state != ST_SCAN || f) return;
    int type = adv->hdr & 0x0F;
    if (type != 0) { sim_violation("ADV_TYPE", "advertising PDU type %d", type); return; }
    if (!(adv->hdr & 0x40)) sim_violation("ADV_ADDRESS", "public TxAdd, expected random static");
    if (adv->len < 6 || adv->len > 37) { sim_violation("ADV_FORMAT", "ADV_IND payload %d bytes", adv->len); return; }
    const uint8_t *a = adv->payload;
    if ((a[5] & 0xC0) != 0xC0) sim_violation("ADV_ADDRESS", "random static address needs the top two bits set (0x%02X)", a[5]);
    if (C.have_mac && memcmp(C.mac, a, 6)) sim_violation("ADV_ADDRESS", "advertising address changed");
    memcpy(C.mac, a, 6);
    C.have_mac = 1;
    const uint8_t *v; int vl;
    if (!ad_walk(a + 6, adv->len - 6, 0x01, &v, &vl) || vl != 1 || v[0] != 0x06) sim_violation("ADV_FLAGS", "flags AD missing or not 0x06");
    if (ad_walk(a + 6, adv->len - 6, 0x08, &v, &vl))
    {
        int nl = (int)strlen(C.name);
        int want = nl < 7 ? nl : 7;
        if (C.name[0] && (vl != want || memcmp(v, C.name, want))) sim_violation("ADV_NAME", "advertised name '%.*s', expected '%.*s'", vl, (const char *)v, want, C.name);
    }
    else sim_violation("ADV_NAME", "no shortened name in ADV_IND");
    if (!ad_walk(a + 6, adv->len - 6, 0xFF, &v, &vl) || vl != 15) sim_violation("ADV_MANUFACTURER", "manufacturer data missing or not 15 bytes");
    C.adv_since_scan++;
    // active scan: SCAN_REQ until a scan response arrives (at most 8 per scan session)
    if (!C.scan_rsp_this_scan && C.scan_req_sent < 8)
    {
        C.scan_req_sent++;
        air_pdu_t sr;
        sr.hdr = 0x03 | 0x40 | 0x80;
        sr.len = 12;
        memcpy(sr.payload, C.our_mac, 6); memcpy(sr.payload + 6, C.mac, 6);
        int64_t t = t_end + 150 * NS_PER_US;
        int f2 = fate(2);
        pcap_pkt(t, channel, 0x8E89BED6, 0x555555, &sr, 1, f2 == 0);
        air_pdu_t rep; int64_t rt;
        sim_advance_to(t);
        int ready = f2 != 2 && hw_radio_rx_ready(channel, 0x8E89BED6, 0);
        int answered = ready && hw_radio_receive(t, &sr, f2 == 0, &rep, &rt);
        if (ready && f2 == 0 && !answered)
            sim_violation("SCAN_REQ_UNANSWERED", "intact SCAN_REQ received by a listening peripheral got no SCAN_RSP");
        if (answered)
        {
            int f3 = fate(2);
            pcap_pkt(rt, channel, 0x8E89BED6, 0x555555, &rep, 2, f3 == 0);
            if (f2 != 0) sim_violation("SCAN_RSP_TO_BAD_CRC", "peripheral answered a corrupted SCAN_REQ");
            if ((rep.hdr & 0x0F) != 4) sim_violation("SCAN_RSP_TYPE", "reply type %d to SCAN_REQ", rep.hdr & 0x0F);
            else if (rep.len < 6 || memcmp(rep.payload, C.mac, 6)) sim_violation("SCAN_RSP_FORMAT", "SCAN_RSP AdvA mismatch");
            else if (!C.v311)
            {
                int ok = 1;
                if (!ad_walk(rep.payload + 6, rep.len - 6, 0x07, &v, &vl) || vl != 16 || memcmp(v, UUID_SVC, 16))
                { sim_violation("SCAN_RSP_UUID", "scan response lacks the complete 128-bit uMyo service UUID"); ok = 0; }
                const uint8_t *nm; int nml;
                int nl = (int)strlen(C.name);
                if (ad_walk(rep.payload + 6, rep.len - 6, 0x09, &nm, &nml)) { if (nml != nl || memcmp(nm, C.name, nl)) { sim_violation("SCAN_RSP_NAME", "complete name '%.*s' != '%s'", nml, (const char *)nm, C.name); ok = 0; } }
                else if (ad_walk(rep.payload + 6, rep.len - 6, 0x08, &nm, &nml)) { if (nml >= nl || memcmp(nm, C.name, nml)) { sim_violation("SCAN_RSP_NAME", "short name '%.*s' not a prefix of '%s'", nml, (const char *)nm, C.name); ok = 0; } }
                else { sim_violation("SCAN_RSP_NAME", "scan response has no name"); ok = 0; }
                if (rep.len - 6 > 31) { sim_violation("SCAN_RSP_FORMAT", "scan response data %d > 31 bytes", rep.len - 6); ok = 0; }
                if (ok && f3 == 0) { C.scan_rsp_ok++; C.scan_rsp_this_scan = 1; }
            }
        }
        return;
    }
    if (C.adv_since_scan >= 3 && (C.scan_rsp_this_scan || C.v311 || C.scan_req_sent >= 8))
        connect_now(channel, t_end);
}

static void run_event(void)
{
    // instant: new channel map applies to the instant event
    if (C.chm_pending && C.ev == C.chm_instant)
    {
        if (!C.upd_truth) // every transmission lost before the instant: the link is out of sync (Core Vol 6 Part B 5.5.6)
        {
            C.instant_missed = 1; C.instant_misses++;
            sim_log(1, "central: CHANNEL_MAP_IND never reached the peripheral before instant %u", C.ev);
        }
        memcpy(C.chmap, C.chm_new, 5);
        chmap_build();
        C.chm_pending = 0;
    }
    int ch = csa1_next();
    int64_t anchor = (int64_t)llround(C.anchor_nom + (rng_unit() * 2 - 1) * C.cfg.jitter_us * NS_PER_US);
    if (anchor < sim_now_ns) anchor = sim_now_ns;
    C.events++;
    // T_Terminate: our LL_TERMINATE_IND has not been acknowledged within connSupervisionTimeout
    if (C.term_queued_ns && anchor - C.term_queued_ns > (int64_t)C.timeout * 10 * NS_PER_MS)
    {
        if (C.term_acked_truth)
        {
            // the peripheral acked and left (as it must); only its ack was lost on air
            C.term_ack_lost++;
            sim_log(1, "central: terminate ACK lost on air, T_Terminate expired");
        }
        else
            sim_violation("TERMINATE_NOT_ACKED", "peripheral never acknowledged LL_TERMINATE_IND within %d ms", C.timeout * 10);
        disconnect("central terminated (T_Terminate)");
        return;
    }
    // supervision
    if (C.established && !C.term_queued_ns && anchor - C.last_rx_ns > (int64_t)C.timeout * 10 * NS_PER_MS && C.instant_missed)
    {
        C.links_lost_expected++;
        disconnect("supervision timeout after a missed instant (expected)");
        return;
    }
    if (C.established && !C.term_queued_ns && anchor - C.last_rx_ns > (int64_t)C.timeout * 10 * NS_PER_MS)
    {
        sim_violation("SUPERVISION_TIMEOUT", "no packet from the peripheral for %.0f ms (timeout %d ms)", (anchor - C.last_rx_ns) / 1e6, C.timeout * 10);
        disconnect("supervision timeout");
        return;
    }
    if (!C.established && C.events_unanswered >= 6)
    {
        C.establish_failures++;
        sim_log(1, "central: connection failed to be established");
        if (C.establish_failures > 3) sim_violation("CONNECT_FAILED", "connection failed to be established %d times", C.establish_failures);
        disconnect("not established");
        return;
    }
    // procedure timeouts
    for (int i = 0; i < C.nproc; i++)
        if (anchor - C.proc[i].t > 40LL * 1000 * NS_PER_MS)
        {
            sim_violation("LL_RESPONSE_TIMEOUT", "no response to %s within 40 s", ctrl_name(C.proc[i].op));
            disconnect("LL response timeout");
            return;
        }
    if (C.att_busy && anchor - C.att_t > (C.cfg.fuzz ? 2000LL : 30000LL) * NS_PER_MS)
    {
        sim_violation("ATT_TIMEOUT", "no response to ATT %s within 30 s", C.cur_op.what);
        disconnect("ATT timeout");
        return;
    }

    int64_t t = anchor;
    int64_t limit = anchor + (int64_t)(C.interval * 1250.0 * NS_PER_US) - 1250 * NS_PER_US;
    int answered = 0;
    for (int k = 0; k < 16; k++)
    {
        if (!C.unacked)
        {
            build_new_pdu(&C.cur);
            C.unacked = 1;
        }
        int md = C.cfg.use_md && more_to_send();
        air_pdu_t p;
        p.hdr = C.cur.llid | (C.nesn << 2) | (C.sn << 3) | (md << 4);
        p.len = C.cur.len;
        memcpy(p.payload, C.cur.d, C.cur.len);
        C.pk_c2p++;
        int f = fate(0);
        if (C.cfg.late_update && C.cur_late && C.cur.llid == 3 && (C.cur.d[0] == LL_CHANNEL_MAP_IND || C.cur.d[0] == LL_CONNECTION_UPDATE_IND))
        {
            uint16_t inst = rd16(C.cur.d + (C.cur.d[0] == LL_CHANNEL_MAP_IND ? 6 : 10));
            uint16_t ev_now = C.ev; // counter of this event
            f = ((int16_t)(ev_now - (uint16_t)(inst + C.cfg.late_update - 1)) < 0) ? 2 : 0;
        }
        pcap_pkt(t, ch, C.aa, C.crcinit, &p, 1, f == 0);
        sim_advance_to(t);
        int why = 0;
        air_pdu_t rep;
        int64_t rep_t;
        int got = 0;
        if (f == 2) C.lost_c2p++;
        else if (!hw_radio_rx_ready(ch, C.aa, &why))
        {
            if (k == 0)
            {
                if (why == 1) C.miss_off++;
                else if (why == 4) C.miss_ramp++;
                else if (why == 2 && C.instant_missed) C.desync_expected++;
                else if (why == 2) { C.miss_chan++; sim_violation("CHANNEL_DESYNC", "event %u: central on channel %d, peripheral listening on channel %d", C.ev, ch, hw_radio_channel()); }
                else C.miss_aa++; // not (or no longer) in this connection: supervision / establishment checks judge it
            }
        }
        else
        {
            int crc_ok = (f == 0) && hw_radio_crcinit() == C.crcinit;
            got = hw_radio_receive(t, &p, crc_ok, &rep, &rep_t);
            if (crc_ok) C.periph_rx_ns = t;
        }
        char whybuf[48];
        if (g_verbose >= 3)
            sim_log(3, "ev %u ch %2d  c->p LLID %d SN %d NESN %d MD %d len %3d op %02X  %s", C.ev, ch, p.hdr & 3, (p.hdr >> 3) & 1, (p.hdr >> 2) & 1,
                    (p.hdr >> 4) & 1, p.len, p.len ? p.payload[0] : 0,
                    f == 2 ? "LOST" : f == 1 ? "CRC-ERR" : got ? "" : why == 1 ? "not heard (radio off)" : why == 2 ? (snprintf(whybuf, sizeof whybuf, "not heard (peripheral on ch %d)", hw_radio_channel()), whybuf)
                    : why == 3 ? "not heard (other access address)" : why == 4 ? "not heard (ramping up)" : "no reply");
        if (!got) { sim_advance_to(t + airtime_ns(p.len) + 150 * NS_PER_US); break; }
        // ground truth, independent of whether the reply survives the air: did the peripheral ack our terminate?
        if (C.unacked && C.cur.llid == 3 && C.cur.d[0] == LL_TERMINATE_IND && (((rep.hdr >> 2) & 1) != C.sn))
            C.term_acked_truth = 1;
        if (C.unacked && C.cur.llid == 3 && (C.cur.d[0] == LL_CHANNEL_MAP_IND || C.cur.d[0] == LL_CONNECTION_UPDATE_IND) &&
            (((rep.hdr >> 2) & 1) != C.sn))
        {
            C.upd_truth = 1;
            if (C.instant_missed == 2 && C.cur.d[0] == LL_CONNECTION_UPDATE_IND && C.ev == rd16(C.cur.d + 10))
            {
                // received in the instant event itself, at the new anchor: the peripheral must take it from here
                C.instant_missed = 0;
                C.periph_timeout_ms = C.timeout * 10;
                sim_log(1, "central: peripheral got the CONNECTION_UPDATE_IND in its instant event");
            }
            else if (C.instant_missed == 2)
                sim_log(1, "central: peripheral got the CONNECTION_UPDATE_IND %u events after its instant", (uint16_t)(C.ev - rd16(C.cur.d + 10)));
            if (C.instant_missed == 1)
            {
                // late channel map: the peripheral switches from the next event on and must be back in sync
                C.instant_missed = 0;
                sim_log(1, "central: peripheral got the CHANNEL_MAP_IND %u events after its instant", (uint16_t)(C.ev - C.chm_instant));
            }
        }
        answered = 1;
        C.pk_p2c++;
        int f2 = fate(1);
        pcap_pkt(rep_t, ch, C.aa, C.crcinit, &rep, 2, f2 == 0);
        int64_t rep_end = rep_t + airtime_ns(rep.len);
        sim_advance_to(rep_end);
        if (g_verbose >= 3)
            sim_log(3, "ev %u ch %2d  p->c LLID %d SN %d NESN %d MD %d len %3d op %02X  %s", C.ev, ch, rep.hdr & 3, (rep.hdr >> 3) & 1,
                    (rep.hdr >> 2) & 1, (rep.hdr >> 4) & 1, rep.len, rep.len ? rep.payload[0] : 0, f2 == 2 ? "LOST" : f2 == 1 ? "CRC-ERR" : "");
        if (f2 == 2) { C.lost_p2c++; break; }
        if (f2 == 1) { C.crc_p2c++; break; }
        process_p2c(&rep, rep_end);
        if (C.state != ST_CONN) return;
        if (!md && !C.peer_md) break;
        t = rep_end + 150 * NS_PER_US;
        if (t + airtime_ns(251) * 2 > limit) break;
    }
    if (!answered) C.events_unanswered++;
    app_step();

    // next event
    double scale = 1.0 - C.cfg.ppm * 1e-6;
    double step = C.interval * 1250.0 * NS_PER_US * scale;
    C.ev++;
    if (C.upd_pending && C.ev == C.upd_instant)
    {
        if (!C.upd_truth)
        {
            C.instant_missed = 2; C.instant_misses++;
            sim_log(1, "central: CONNECTION_UPDATE_IND never reached the peripheral before instant %u", C.ev);
        }
        C.anchor_nom += step + C.upd_off * 1250.0 * NS_PER_US * scale + rng_unit() * C.upd_win * 1250.0 * NS_PER_US;
        C.prev_interval = C.interval; C.interval_changed_ns = sim_now_ns;
        C.interval = C.upd_interval; C.latency = C.upd_latency; C.timeout = C.upd_timeout;
        if (C.upd_truth) C.periph_timeout_ms = C.timeout * 10;
        C.upd_pending = 0;
        if (C.ninterval_log < 16) C.interval_log[C.ninterval_log++] = C.interval;
        sim_log(1, "central: now at interval %d (%.2f ms)", C.interval, C.interval * 1.25);
    }
    else
        C.anchor_nom += step;

    // central-initiated link maintenance
    if (sim_now_ns >= C.next_chmap_ns)
    {
        queue_chmap();
        C.next_chmap_ns = sim_now_ns + (int64_t)C.cfg.chmap_update_ms * NS_PER_MS;
    }
    if (sim_now_ns >= C.next_connupd_ns)
    {
        static const uint16_t ivs[] = {6, 8, 9, 12, 16, 20, 24, 36, 40};
        queue_conn_update(ivs[rng_range(0, 8)], 0, (uint16_t)rng_range(200, 600));
        C.next_connupd_ns = sim_now_ns + (int64_t)C.cfg.conn_update_ms * NS_PER_MS;
    }
    if (C.cfg.update_to_interval && !C.android_update_done && conn_ms() >= C.cfg.update_at_ms)
    {
        C.android_update_done = 1;
        queue_conn_update(C.cfg.update_to_interval, 0, C.timeout);
    }
    if (C.cfg.disconnect_at_ms && conn_ms() >= C.cfg.disconnect_at_ms && C.established_conns <= C.cfg.reconnects)
    {
        if (C.cfg.walk_away_ms)
        {
            sim_log(1, "central: walking out of range for %d ms", C.cfg.walk_away_ms);
            C.state = ST_IDLE;
            C.walked_away++;
            C.planned_disconnects++;
            C.lost_at_ns = sim_now_ns;
            C.next_scan_ns = sim_now_ns + (int64_t)C.cfg.walk_away_ms * NS_PER_MS;
        }
        else
        {
            uint8_t d[2] = {LL_TERMINATE_IND, 0x13};
            if (!C.term_queued_ns)
            {
                ctrl_push(C.ctrl_rsp, &C.ctrl_rsp_n, d, 2);
                C.term_queued_ns = sim_now_ns;
                C.planned_disconnects++;
            }
        }
    }
}

int64_t central_next_time(void)
{
    if (C.state == ST_CONN) return (int64_t)llround(C.anchor_nom - C.cfg.jitter_us * NS_PER_US);
    if (C.state == ST_IDLE) return C.next_scan_ns;
    return C.scan_deadline_ns;
}

// Which of our renames does flash hold now? (-1: none of them)
static int flash_rename_idx(void)
{
    char nm[16];
    hw_flash_name_get(nm);
    for (int k = C.total_renames - 1; k >= 0 && k >= C.total_renames - 256; k--)
        if (!strncmp(nm, C.sent_names[k % 256], 16)) return k;
    return -1;
}
static void check_persistence(void)
{
    if (!C.persist_n) return;
    int k = flash_rename_idx();
    if (k > C.flash_ok_idx) C.flash_ok_idx = k;
    while (C.persist_n && sim_now_ns >= C.persist_q[0].due)
    {
        int idx = C.persist_q[0].idx;
        if (C.flash_ok_idx < idx)
        {
            if (hw_flash_name_write_needs_erase() && C.state == ST_CONN) C.renames_deferred++; // must wait for the link to end
            else
            {
                char nm[16];
                hw_flash_name_get(nm);
                sim_violation("RENAME_NOT_PERSISTED", "1 s after the acknowledged write of '%.16s' flash still holds '%.16s'", C.sent_names[idx % 256], nm);
            }
        }
        memmove(&C.persist_q[0], &C.persist_q[1], (size_t)(C.persist_n - 1) * sizeof(C.persist_q[0]));
        C.persist_n--;
    }
}

void central_on_emg_overwrite(void)
{
    // only a stream the peripheral is still serving (not after it has accepted our LL_TERMINATE_IND)
    if (C.state != ST_CONN || !C.stream_started || C.term_queued_ns || !fw_connected()) return;
    C.emg_lost++;
    sim_violation("EMG_CHUNK_LOST", "an ADC chunk was replaced before the main loop fetched it: 8 samples (7.2 ms) silently missing");
}

void central_run(void)
{
    check_persistence();
    if (C.state == ST_CONN) { run_event(); return; }
    if (C.state == ST_IDLE && sim_now_ns >= C.next_scan_ns)
    {
        // the reconnect budget only limits *planned* disconnects; after a link loss the app always reconnects
        if (C.cfg.disconnect_at_ms && C.planned_disconnects > C.cfg.reconnects) { C.next_scan_ns = INT64_MAX; return; }
        C.state = ST_SCAN;
        C.scan_req_sent = 0;
        C.scan_rsp_this_scan = 0;
        C.adv_since_scan = 0;
        // The peripheral may stay in the old connection until its own supervision timeout runs out
        // (it counts from the last valid packet *it* received, with the timeout *it* knows), then
        // it has to advertise within ~1.5 s
        C.scan_deadline_ns = sim_now_ns + 3000 * NS_PER_MS;
        if (C.periph_rx_ns && C.periph_timeout_ms)
        {
            int64_t t = C.periph_rx_ns + (int64_t)C.periph_timeout_ms * NS_PER_MS + 1500 * NS_PER_MS;
            if (t > C.scan_deadline_ns) C.scan_deadline_ns = t;
        }
        return;
    }
    if (C.state == ST_SCAN && sim_now_ns >= C.scan_deadline_ns)
    {
        sim_violation("NO_ADVERTISING", "peripheral not connectable by %.1f s (its last valid packet from us: %.1f s, its timeout %d ms)",
                      C.scan_deadline_ns / 1e9, C.periph_rx_ns / 1e9, C.periph_timeout_ms);
        C.scan_deadline_ns = INT64_MAX; // keep scanning, like an app with a pending connect()
    }
}

void central_init(const central_cfg_t *cfg, int fw_v311, const char *pcap_path)
{
    memset(&C, 0, sizeof(C));
    memset(link_bad, 0, sizeof(link_bad));
    C.cfg = *cfg;
    C.v311 = fw_v311;
    uuid_le(UUID_SVC, "93375900-F229-8B49-B397-44B5899B8601");
    uuid_le(UUID_FBD01, "FC7A850D-C1A5-F61F-0DA7-9995621FBD01");
    uuid_le(UUID_FBD02, "FC7A850D-C1A5-F61F-0DA7-9995621FBD02");
    uuid_le(UUID_FBD03, "FC7A850D-C1A5-F61F-0DA7-9995621FBD03");
    build_expected_db();
    for (int i = 0; i < 6; i++) C.our_mac[i] = rng_u32();
    C.our_mac[5] |= 0xC0;
    strncpy(C.name, fw_name(), 16);
    C.flash_ok_idx = -1;
    C.state = ST_IDLE;
    C.next_scan_ns = 50 * NS_PER_MS;
    if (pcap_path)
    {
        C.pcap = fopen(pcap_path, "wb");
        if (!C.pcap) sim_fatal("can't write %s", pcap_path);
        uint32_t gh[6] = {0xA1B2C3D4, 0x00040002, 0, 0, 65535, 256};
        fwrite(gh, 4, 6, C.pcap);
    }
}

void central_finish(void)
{
    const central_cfg_t *c = &C.cfg;
    {
        // the last acknowledged name must be in flash; only a full page while still connected may hold it back
        char nm[16];
        hw_flash_name_get(nm);
        // (and the newest one gets the same 1 s as the others)
        if (c->rename_at_ms && C.total_renames && strncmp(nm, C.name, 16) && !(C.state == ST_CONN && hw_flash_name_write_needs_erase()) &&
            sim_now_ns - C.rename_committed_ns >= 1000 * NS_PER_MS)
            sim_violation("RENAME", "flash holds '%.16s', expected '%s'%s", nm, C.name, C.state == ST_CONN ? "" : " (link ended)");
    }
    if (C.state != ST_CONN && !(c->disconnect_at_ms && C.established_conns > c->reconnects))
        sim_violation("NOT_CONNECTED_AT_END", "connection is down at the end of the run");
    // waiting out T_Terminate after our LL_TERMINATE_IND (its ACK was lost): the link is being
    // torn down, the peripheral may already be advertising
    if (C.state == ST_CONN && !C.term_queued_ns)
    {
        if (C.phase != PH_STREAM) sim_violation("GATT_INCOMPLETE", "client still in setup phase %d at the end", C.phase);
        if (!C.db_verified) sim_violation("GATT_DB_UNVERIFIED", "GATT table never verified");
        if (c->expect_profile >= 0 && fw_profile() != c->expect_profile)
            sim_violation("PROFILE", "firmware profile %d, expected %d", fw_profile(), c->expect_profile);
        if (c->expect_profile == 2 && C.s2p_frames == 0) sim_violation("PROFILE", "no S2P frames received");
        if (c->expect_profile == 1 && C.raw_pk == 0) sim_violation("PROFILE", "no S2 raw packets received");
        if (c->expect_no_drops && C.steady && fw_queue_drops() != C.drops_steady0)
            sim_violation("EMG_QUEUE_OVERFLOW", "firmware dropped %u EMG chunks while streaming", fw_queue_drops() - C.drops_steady0);
        if (c->max_mean_latency_ms && C.lat_n && C.lat_sum / C.lat_n > c->max_mean_latency_ms * 1e6)
            sim_violation("EMG_MEAN_LATENCY", "mean EMG sample latency %.1f ms > %d ms", C.lat_sum / C.lat_n / 1e6, c->max_mean_latency_ms);
        if (c->max_latency_ms && C.lat_max_ns > (int64_t)c->max_latency_ms * NS_PER_MS)
            sim_violation("EMG_LATENCY", "worst EMG sample latency %.1f ms > %d ms", C.lat_max_ns / 1e6, c->max_latency_ms);
        if (c->min_aux_per_s && C.aux_in_stream > 1)
        {
            double rate = (C.aux_in_stream - 1) / ((sim_now_ns - C.aux_stream_t0) / 1e9);
            if (rate < c->min_aux_per_s) sim_violation("AUX_RATE", "aux26 %.1f/s < %d/s", rate, c->min_aux_per_s);
        }
        if (!C.stream_started) sim_violation("NO_STREAM", "no telemetry received");
        if (c->expect_interval && C.interval != c->expect_interval)
            sim_violation("CONN_INTERVAL", "link at interval %d (%.2f ms), expected %d", C.interval, C.interval * 1.25, c->expect_interval);
        if (c->sub_name && C.name_notifies == 0) sim_violation("NAME_NOTIFY", "no one-shot name notification");
        // read-back must have happened if the link stayed up for 2 s after the acknowledged write
        if (c->rename_at_ms && C.renamed && !C.rename_verified && C.state == ST_CONN && C.rename_committed_ns &&
            sim_now_ns - C.rename_committed_ns > 2000 * NS_PER_MS)
            sim_violation("RENAME", "rename acknowledged %.1f s ago but never read back", (sim_now_ns - C.rename_committed_ns) / 1e9);
        if (c->conformance && !C.v311 && !C.conf_done) sim_violation("ATT_CONFORMANCE", "suite did not finish");
        if (c->status_every_ms && !C.v311 && C.status_reads == 0) sim_violation("STATUS", "status never read");
        if (c->fuzz && C.fuzz_sent < c->fuzz) sim_violation("FUZZ_INCOMPLETE", "only %d of %d fuzz PDUs sent", C.fuzz_sent, c->fuzz);
        if (c->fuzz && C.fuzz_ll_pending) sim_violation("LL_NO_UNKNOWN_RSP", "fuzzed LL control opcode 0x%02X never answered", C.fuzz_ll_op);
        if (c->fuzz && C.sig_fuzz_pending) sim_violation("L2CAP_NO_COMMAND_REJECT", "fuzzed signaling request never rejected");
    }
    if (!C.v311 && C.scan_req_sent && !C.scan_rsp_ok) sim_violation("SCAN_RSP", "no valid scan response seen");
}

void central_report(void)
{
    printf("  link:      %llu events, %llu c->p / %llu p->c packets, interval history:", (unsigned long long)C.events,
           (unsigned long long)C.pk_c2p, (unsigned long long)C.pk_p2c);
    for (int i = 0; i < C.ninterval_log; i++) printf(" %.2f", C.interval_log[i] * 1.25);
    printf(" ms\n");
    printf("  faults:    lost c->p %llu, lost p->c %llu, CRC p->c %llu; NACKs seen %llu, duplicates %llu; peripheral not listening %llu, still ramping up %llu, tx aborted %d\n",
           (unsigned long long)C.lost_c2p, (unsigned long long)C.lost_p2c, (unsigned long long)C.crc_p2c, (unsigned long long)C.nack_rx,
           (unsigned long long)C.dup_rx, (unsigned long long)C.miss_off, (unsigned long long)C.miss_ramp, hw_radio_tx_aborts());
    printf("  setup:     connections %d, MTU %d, data length p->c %d (largest PDU %llu), DLE %s, conn-param requests %d, scan responses ok %d\n",
           C.connections, C.mtu, C.p2c_max, (unsigned long long)C.max_p2c_len, C.dle_done ? "yes" : "no", C.sig_reqs, C.scan_rsp_ok);
    double secs = C.stream_started ? (sim_now_ns - C.conn_start_ns) / 1e9 : 0;
    printf("  stream:    profile %d; S2 raw %llu, aux %llu, S1 %llu, S2P %llu frames (%llu chunks); %llu samples (%.0f/s); missing %llu, dup %llu; queue drops %u\n",
           fw_profile(), (unsigned long long)C.raw_pk, (unsigned long long)C.aux_pk, (unsigned long long)C.s1_pk, (unsigned long long)C.s2p_frames,
           (unsigned long long)C.s2p_chunks, (unsigned long long)C.raw_samples, secs > 0 ? C.raw_samples / secs : 0, (unsigned long long)C.missing,
           (unsigned long long)C.dups, C.stream_started ? fw_queue_drops() - C.drops0 : 0);
    printf("  latency:   EMG worst %.1f ms, mean %.1f ms; worst gap between peripheral packets %.1f ms\n", C.lat_max_ns / 1e6,
           C.lat_n ? C.lat_sum / C.lat_n / 1e6 : 0, C.worst_rx_gap_ns / 1e6);
    if (C.cfg.fuzz)
        printf("  fuzz:      %d PDUs sent, %d ATT requests answered, %d signaling rejects, %d LL unknown-rsp\n", C.fuzz_sent, C.fuzz_answered,
               C.fuzz_sig_rejects, C.fuzz_ll_unknown);
    if (C.instant_misses)
        printf("  note:      %d update(s) missed their instant (all transmissions lost); %d desynced events, %d link(s) lost as a result\n",
               C.instant_misses, C.desync_expected, C.links_lost_expected);
    if (C.term_ack_lost) printf("  note:      %d terminate ACK(s) lost on air (central waited T_Terminate, spec behaviour)\n", C.term_ack_lost);
    {
        int ww, er, nw, sw, blocked;
        int64_t st_total, st_max;
        hw_flash_stats(&ww, &er, &nw, &sw);
        hw_stall_stats(&st_total, &st_max, &blocked);
        printf("  flash:     %d word writes (%d name, %d calibration records), %d page erases; CPU halted %.1f ms in all, longest %.2f ms; "
               "%d interrupt(s) held off; %u ADC chunk(s) overwritten\n",
               ww, nw, sw, er, st_total / 1e6, st_max / 1e6, blocked, hw_emg_overwritten);
        if (C.total_renames)
            printf("  renames:   %d sent, %d persisted late because the page needed an erase while connected\n", C.total_renames, C.renames_deferred);
    }
    printf("  gatt:      table verified %d, conformance %s, status reads %d ok %d, name notifies %d%s\n", C.db_verified,
           C.conf_done ? "passed" : (C.cfg.conformance ? "not finished" : "-"), C.status_reads, C.status_ok, C.name_notifies,
           C.renamed ? (C.rename_verified ? ", rename ok" : ", rename NOT verified") : "");
}

int central_failed(void) { return C.failed; }
void central_close(void)
{
    if (C.pcap) fclose(C.pcap);
    C.pcap = 0;
}
