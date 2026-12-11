// uMyo BLE simulator: scheduler, scenarios, reporting.
//
//   ./build/umyo_sim_strict -list
//   ./build/umyo_sim_strict -s all -n 20          every scenario, 20 seeds each
//   ./build/umyo_sim_strict -s ios-s2p -seed 7 -v 1 -pcap ios.pcap
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include "sim.h"
#include "central.h"

int g_verbose = 0;

// ======================= reporting =======================
typedef struct { const char *code; int n; } vcount_t;
static vcount_t vcounts[128];
static int nvcounts = 0, total_violations = 0;
static int max_print = 3;

void sim_log(int level, const char *fmt, ...)
{
    if (g_verbose < level) return;
    va_list ap;
    va_start(ap, fmt);
    printf("    [%10.3f ms] ", sim_now_ns / 1e6);
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
}
void sim_violation(const char *code, const char *fmt, ...)
{
    total_violations++;
    int i;
    for (i = 0; i < nvcounts; i++)
        if (!strcmp(vcounts[i].code, code)) break;
    if (i == nvcounts && nvcounts < 128) { vcounts[nvcounts].code = code; vcounts[nvcounts].n = 0; nvcounts++; }
    if (i < 128) vcounts[i].n++;
    if (i < 128 && vcounts[i].n > max_print && g_verbose < 2) return;
    va_list ap;
    va_start(ap, fmt);
    printf("    VIOLATION %-26s [%10.3f ms] ", code, sim_now_ns / 1e6);
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
}
int sim_violation_count(void) { return total_violations; }
void sim_fatal(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    printf("FATAL [%10.3f ms] ", sim_now_ns / 1e6);
    vprintf(fmt, ap);
    printf("\n");
    va_end(ap);
    fflush(stdout);
    exit(3);
}

// ======================= scheduler =======================
static int64_t next_emg_ns, next_loop_ns;
static int in_loop = 0;

void sim_advance_to(int64_t t)
{
    for (;;)
    {
        int64_t tt = hw_timer_next(), te = next_emg_ns, tl = in_loop ? INT64_MAX : next_loop_ns, ts = hw_stall_irq_due();
        int64_t m = tt < te ? tt : te;
        if (tl < m) m = tl;
        if (ts < m) m = ts;
        if (m > t) break;
        if (m > sim_now_ns) sim_now_ns = m;
        if (m == ts)
            hw_stall_release(); // the CPU runs again: held-off interrupts, RADIO (priority 0) first
        else if (m == tt)
            hw_timer_fire(); // TIMER3 compare; its interrupt (priority 3) unless the CPU is stalled
        else if (m == te)
        {
            hw_emg_make_ready();
            next_emg_ns += SIM_EMG_CHUNK_NS;
        }
        else
        {
            // one pass of the firmware main loop (busy loop on the device; ~20-120 us per pass)
            in_loop = 1;
            fw_loop();
            in_loop = 0;
            next_loop_ns = sim_now_ns + rng_range(20, 120) * NS_PER_US;
            if (hw_cpu_stall_end() > next_loop_ns) next_loop_ns = hw_cpu_stall_end(); // flash operation
        }
    }
    if (t > sim_now_ns) sim_now_ns = t;
}

// ======================= scenarios =======================
enum { OP_VERSION = 0x0C, OP_FEATURE = 0x08, OP_LENGTH = 0x14, OP_PHY = 0x16, OP_PING = 0x12, OP_CLKACC = 0x1D, OP_ENC = 0x03 };

typedef struct
{
    const char *name;
    const char *what;
    int duration_ms;
    const char *stored_name; // device name already in flash (NULL = blank, default uMyo-XXYY)
    int name_records;        // records already in the name page (stored_name is the last); 0 = 1 if stored_name
    int state_records;       // records already in the calibration page (preset_state is the last)
    int gyro_zero_ok;        // the 20 s gyro zero-offset test passes (writes the calibration page)
    central_cfg_t c;
} scenario_t;

static link_cfg_t lk(double loss, double crc) { link_cfg_t l = {loss, crc, 0, 0, 0}; return l; }
static link_cfg_t lkb(double loss, double crc, double enter, double exit, double bloss)
{
    link_cfg_t l = {loss, crc, enter, exit, bloss};
    return l;
}

static central_cfg_t ios_base(void)
{
    central_cfg_t c;
    memset(&c, 0, sizeof(c));
    c.name = "iPhone";
    c.interval = 24; c.latency = 0; c.timeout = 72; c.win_size = 2; // iOS connects at 30 ms / 720 ms
    c.ppm = 0; c.jitter_us = 2;
    c.chmap[0] = c.chmap[1] = c.chmap[2] = c.chmap[3] = 0xFF; c.chmap[4] = 0x1F;
    c.pipeline_ctrl = 1;
    int seq[] = {OP_VERSION, OP_FEATURE, OP_LENGTH, OP_PHY, -1};
    memcpy(c.ctrl_seq, seq, sizeof(seq));
    c.dle_octets = 251; c.use_md = 1;
    c.conn_param_policy = 1; c.apple_param_rules = 1; c.max_param_updates = 4;
    c.mtu = 527; c.disc_style = 0; c.sub_name = 0; c.select_profile = 2; c.status_every_ms = 1000;
    c.rename_at_ms = 6000; c.rename_to = "iPhone-Rename";
    c.c2p = lk(0.01, 0.005); c.p2c = lk(0.01, 0.005); c.adv = lk(0.05, 0.01);
    c.expect_profile = 2; c.expect_no_drops = 1; c.max_latency_ms = 110; c.max_mean_latency_ms = 25; c.min_aux_per_s = 15; c.expect_interval = 12;
    return c;
}
static central_cfg_t android_base(void)
{
    central_cfg_t c;
    memset(&c, 0, sizeof(c));
    c.name = "Android";
    c.interval = 24; c.latency = 0; c.timeout = 500; c.win_size = 1;
    c.ppm = 0; c.jitter_us = 2;
    c.chmap[0] = c.chmap[1] = c.chmap[2] = c.chmap[3] = 0xFF; c.chmap[4] = 0x1F;
    c.pipeline_ctrl = 0;
    int seq[] = {OP_FEATURE, OP_VERSION, OP_LENGTH, -1};
    memcpy(c.ctrl_seq, seq, sizeof(seq));
    c.dle_octets = 251; c.use_md = 1;
    c.conn_param_policy = 1; c.apple_param_rules = 0; c.max_param_updates = 4;
    c.update_to_interval = 9; c.update_at_ms = 300; // requestConnectionPriority(HIGH)
    c.mtu = 64; c.disc_style = 0; c.sub_name = 1; c.select_profile = -1; c.status_every_ms = 0;
    c.rename_at_ms = 6000; c.rename_to = "L-Forearm";
    c.c2p = lk(0.01, 0.005); c.p2c = lk(0.01, 0.005); c.adv = lk(0.05, 0.01);
    c.expect_profile = 1; c.expect_no_drops = 1; c.max_latency_ms = 110; c.max_mean_latency_ms = 32; c.min_aux_per_s = 20; c.expect_interval = 9;
    return c;
}

#define MAXSCN 32
static scenario_t SCN[MAXSCN];
static int NSCN = 0;
static scenario_t *add(const char *name, const char *what, int dur, central_cfg_t c)
{
    scenario_t *s = &SCN[NSCN++];
    s->name = name; s->what = what; s->duration_ms = dur; s->stored_name = 0; s->c = c;
    s->name_records = 0; s->state_records = 0; s->gyro_zero_ok = 1;
    return s;
}

static void build_scenarios(void)
{
    central_cfg_t c;
    add("ios-s2p", "iPhone app: full discovery, selects S2P, peripheral asks for 15 ms", 20000, ios_base());

    c = ios_base(); c.disc_style = 1; c.conformance = 1;
    add("ios-s2p-uuid", "discoverServices([uuid]) via Find By Type Value + ATT conformance suite", 20000, c);

    c = ios_base(); c.select_profile = -1; c.expect_profile = 1; c.expect_no_drops = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.expect_interval = 24;
    add("ios-s2-only", "iPhone app that never selects S2P: S2 at 30 ms (drops expected, link must stay clean)", 20000, c);

    c = ios_base(); c.conn_param_policy = 0; c.expect_interval = 24; c.max_latency_ms = 200; c.max_mean_latency_ms = 45;
    add("ios-param-reject", "central rejects the parameter request: S2P must still stream at 30 ms", 20000, c);

    c = ios_base(); c.conn_param_policy = 2; c.expect_interval = 24; c.max_latency_ms = 200; c.max_mean_latency_ms = 45;
    add("ios-cmd-reject", "central answers the parameter request with Command Reject", 15000, c);

    c = ios_base();
    c.c2p = lkb(0.08, 0.03, 0.01, 0.2, 0.7); c.p2c = lkb(0.08, 0.03, 0.01, 0.2, 0.7); c.adv = lk(0.2, 0.05);
    c.ppm = 40; c.jitter_us = 15; c.chmap_update_ms = 2500; c.conn_update_ms = 6000;
    c.expect_no_drops = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.min_aux_per_s = 0; c.expect_interval = 0;
    add("ios-harsh", "8% loss + bursts + CRC errors, 40 ppm, jitter, channel-map and connection updates", 40000, c);

    add("android-samsung", "Android app: compliant LL control, MTU 64, 11.25 ms, S2", 20000, android_base());

    c = android_base(); c.mtu = 517; c.pipeline_ctrl = 1; c.interval = 6; c.update_to_interval = 0; c.expect_interval = 6;
    int seq14[] = {OP_VERSION, OP_FEATURE, OP_LENGTH, OP_PHY, -1};
    memcpy(c.ctrl_seq, seq14, sizeof(seq14));
    add("android14", "Android 14+: MTU 517 forced by the stack, pipelined control, 7.5 ms", 20000, c);

    c = android_base(); c.dle_octets = 27; c.mtu = 0; c.interval = 6; c.update_to_interval = 0; c.expect_interval = 6;
    c.pipeline_ctrl = 0; c.rename_at_ms = 0; c.expect_no_drops = 0; c.min_aux_per_s = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0;
    int seq40[] = {OP_FEATURE, OP_VERSION, -1};
    memcpy(c.ctrl_seq, seq40, sizeof(seq40));
    add("legacy-central", "BLE 4.0 central: no DLE, no MTU exchange (23), 7.5 ms", 15000, c);

    c = ios_base();
    int seqx[] = {OP_VERSION, OP_FEATURE, OP_LENGTH, OP_PHY, OP_PING, OP_CLKACC, OP_ENC, -1};
    memcpy(c.ctrl_seq, seqx, sizeof(seqx));
    c.chmap_update_ms = 1000; c.conn_update_ms = 2500;
    c.expect_no_drops = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.min_aux_per_s = 0; c.expect_interval = 0;
    add("ll-stress", "pipelined PING/CLOCK_ACCURACY/ENC_REQ/PHY + channel map every 1 s + updates every 2.5 s", 30000, c);

    c = ios_base(); c.disconnect_at_ms = 4000; c.reconnects = 3; c.rename_at_ms = 2000;
    add("reconnect", "terminate and reconnect 3 times: per-connection state must reset", 30000, c);

    c = ios_base(); c.disconnect_at_ms = 5000; c.walk_away_ms = 4000; c.reconnects = 1; c.rename_at_ms = 0;
    add("walk-away", "central disappears (supervision timeout), then reconnects", 25000, c);

    c = ios_base(); c.conn_param_policy = 0; c.select_profile = 1; c.expect_profile = 1; c.expect_interval = 24;
    c.expect_no_drops = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.min_aux_per_s = 0; c.ppm = 60; c.rename_at_ms = 0;
    add("drift+60-30ms", "central clock +60 ppm (packets early) at 30 ms for 90 s", 90000, c);

    c.ppm = -60;
    add("drift-60-30ms", "central clock -60 ppm (packets late) at 30 ms for 90 s", 90000, c);

    c.ppm = 120;
    add("drift+120-30ms", "central clock +120 ppm (both ends at the edge of their tolerance) at 30 ms", 90000, c);

    c = ios_base(); c.ppm = 120; c.max_param_updates = 4; c.rename_at_ms = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.expect_no_drops = 0;
    add("drift+120-15ms", "central clock +120 ppm at 15 ms with S2P", 60000, c);

    c = ios_base(); c.fuzz = 1500; c.rename_at_ms = 0; c.expect_no_drops = 0; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.min_aux_per_s = 0;
    c.conformance = 1;
    add("fuzz", "1500 malformed/random ATT, signaling, unknown-CID, oversized and LL control PDUs while streaming", 60000, c);

    c = ios_base(); c.select_profile = 2; c.chmap_update_ms = 3000; c.late_update = 4; c.late_update_kind = 1; c.late_update_max = 4; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.expect_no_drops = 0;
    add("late-chmap", "4 channel map updates reach the peripheral only 3 events after their instant: must resync (or re-advertise)", 30000, c);
    c = ios_base(); c.conn_update_ms = 3000; c.late_update = 1; c.late_update_kind = 2; c.late_update_max = 4; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.expect_no_drops = 0; c.min_aux_per_s = 0;
    c.expect_interval = 0;
    add("late-update-instant", "4 connection updates reach the peripheral only in their instant event: must re-anchor", 30000, c);
    c = ios_base(); c.conn_update_ms = 3000; c.late_update = 3; c.late_update_kind = 2; c.late_update_max = 1; c.max_latency_ms = 0; c.max_mean_latency_ms = 0; c.expect_no_drops = 0; c.min_aux_per_s = 0;
    c.expect_interval = 0; c.max_param_updates = 0;
    add("late-update-lost", "a connection update reaches the peripheral after its instant: link lost, must re-advertise and reconnect", 30000, c);

    scenario_t *s = add("long-name", "15-character stored name: scan response must shorten it", 10000, ios_base());
    s->stored_name = "L-Forearm-Long1";
    s->c.rename_at_ms = 0;

    // flash: the CPU halts for every word written (338 us max) and page erased (89.7 ms max)
    // (disconnect early enough that a lost terminate ACK - 6 s T_Terminate - still leaves time to reconnect)
    c = ios_base(); c.rename_at_ms = 2000; c.rename_count = 70; c.rename_every_ms = 100; c.rename_to = "Storm";
    c.disconnect_at_ms = 22000; c.reconnects = 1;
    s = add("rename-storm", "70 renames on a name page with 64 free records: the erase must wait for the link to end", 32000, c);
    s->stored_name = "L-Forearm"; s->name_records = 192;

    c = android_base(); c.rename_at_ms = 2000; c.rename_count = 70; c.rename_every_ms = 100; c.rename_to = "Storm";
    c.disconnect_at_ms = 22000; c.reconnects = 1;
    s = add("rename-storm-and", "same on Android at 11.25 ms, then reconnect: the new connection must see the last name", 32000, c);
    s->stored_name = "L-Forearm"; s->name_records = 192;

    c = ios_base(); c.rename_at_ms = 4000;
    s = add("boot-compact", "name and calibration pages nearly full at boot: compacted before the radio starts", 25000, c);
    s->stored_name = "R-Biceps"; s->name_records = 250; s->state_records = 250;
}

// last record of the calibration page in the boot-compact preset (zero offsets 1,2,3; mag cal -100..100)
static const uint32_t preset_state[4] = {0x03020100, 0x0064FF9C, 0x0064FF9C, 0x0064FF9C};

// ======================= run =======================
static int run_one(scenario_t *s, uint64_t seed, int duration_override, const char *pcap)
{
    rng_seed(seed * 1000003ULL + 17);
    nvcounts = 0;
    total_violations = 0;
    sim_now_ns = 0;
    uint32_t id0 = rng_u32(), id1 = rng_u32();
    hw_init(id0, id1);
    hw_gyro_zero_ok = s->gyro_zero_ok;
    if (s->stored_name || s->name_records) hw_flash_preset_name(s->stored_name, s->name_records ? s->name_records : 1);
    if (s->state_records) hw_flash_preset_state(preset_state, s->state_records);
    next_emg_ns = 3 * NS_PER_MS;
    next_loop_ns = 0;
    fw_boot();
    if (hw_cpu_stall_end() > 0)
    {
        // boot-time flash work (compaction) runs before the ADC and the main loop start
        next_loop_ns = hw_cpu_stall_end();
        next_emg_ns += hw_cpu_stall_end();
    }
    if (fw_has_s2p()) // working-tree firmware: nearly full pages are compacted at boot, content kept
    {
        char nm[16];
        uint32_t st[4];
        hw_flash_name_get(nm);
        hw_flash_state_get(st);
        if (s->name_records > 192 && (hw_flash_name_records() != 1 || strncmp(nm, s->stored_name ? s->stored_name : "", 16)))
            sim_violation("BOOT_COMPACT", "name page: %d records, last '%.16s' (expected 1, '%s')", hw_flash_name_records(), nm, s->stored_name);
        if (s->state_records > 192 && (hw_flash_state_records() != 1 || memcmp(st, preset_state, sizeof(st))))
            sim_violation("BOOT_COMPACT", "calibration page: %d records, last %08X %08X %08X %08X", hw_flash_state_records(), st[0], st[1], st[2], st[3]);
    }
    central_cfg_t c = s->c;
    int v311 = !fw_has_s2p();
    if (v311)
    {
        // the baseline has no S2P or FBD03: judge it on what it could do
        if (c.expect_profile == 2) c.expect_profile = 1;
        c.expect_interval = 0;
    }
    central_init(&c, v311, pcap);
    int64_t end = (int64_t)(duration_override ? duration_override : s->duration_ms) * NS_PER_MS;
    while (sim_now_ns < end)
    {
        int64_t tc = central_next_time();
        air_pdu_t adv;
        int ch;
        int64_t ts, ta = INT64_MAX;
        if (hw_radio_tx_pending(&adv, &ch, &ts)) ta = ts + airtime_ns(adv.len);
        // step one peripheral activity at a time so advertising transmissions are not skipped
        int64_t tp = hw_timer_next();
        if (hw_stall_irq_due() < tp) tp = hw_stall_irq_due();
        if (next_emg_ns < tp) tp = next_emg_ns;
        if (next_loop_ns < tp) tp = next_loop_ns;
        int64_t t = tc < ta ? tc : ta;
        if (tp < t) t = tp;
        if (t > end) t = end;
        if (t == ta)
        {
            if (hw_radio_tx_finish(ts, ta))
                central_on_adv(&adv, ch, ts, ta);
            continue;
        }
        sim_advance_to(t);
        if (t == tc && t < end) central_run();
    }
    central_finish();
    // the 20 s gyro zero-offset result must reach flash (working-tree firmware runs that code)
    if (fw_has_s2p() && s->gyro_zero_ok && sim_now_ns > 25000 * NS_PER_MS)
    {
        uint32_t st[4];
        hw_flash_state_get(st);
        if (((st[0] >> 8) & 0xFFFFFF) != 0x070605)
            sim_violation("STATE_NOT_PERSISTED", "gyro zero offsets not in flash (last record %08X)", st[0]);
    }
    int failed = total_violations > 0;
    printf("%-16s seed %-4llu %s", s->name, (unsigned long long)seed, failed ? "FAIL" : "pass");
    if (failed)
    {
        printf("  ");
        for (int i = 0; i < nvcounts; i++) printf(" %s x%d", vcounts[i].code, vcounts[i].n);
    }
    printf("\n");
    if (g_verbose >= 1 || failed) central_report();
    central_close();
    fflush(stdout);
    return failed;
}

int main(int argc, char **argv)
{
    const char *which = "all", *pcap = 0;
    int nseeds = 1, seed0 = 1, dur = 0;
    for (int i = 1; i < argc; i++)
    {
        if (!strcmp(argv[i], "-s") && i + 1 < argc) which = argv[++i];
        else if (!strcmp(argv[i], "-n") && i + 1 < argc) nseeds = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-seed") && i + 1 < argc) seed0 = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-t") && i + 1 < argc) dur = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-v") && i + 1 < argc) g_verbose = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-pcap") && i + 1 < argc) pcap = argv[++i];
        else if (!strcmp(argv[i], "-maxprint") && i + 1 < argc) max_print = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-list"))
        {
            build_scenarios();
            for (int k = 0; k < NSCN; k++) printf("%-16s %s\n", SCN[k].name, SCN[k].what);
            return 0;
        }
        else
        {
            printf("usage: %s [-s scenario|all] [-n seeds] [-seed first] [-t ms] [-v 0-3] [-pcap file] [-maxprint n] [-list]\n", argv[0]);
            return 2;
        }
    }
    build_scenarios();
    int runs = 0, fails = 0, matched = 0;
    for (int k = 0; k < NSCN; k++)
    {
        if (strcmp(which, "all") && strcmp(which, SCN[k].name)) continue;
        matched++;
        for (int n = 0; n < nseeds; n++)
        {
            runs++;
            // every run in its own process: the firmware's static state must start from a clean boot
            fflush(stdout);
            pid_t pid = fork();
            if (pid == 0)
                _exit(run_one(&SCN[k], (uint64_t)(seed0 + n), dur, (pcap && nseeds == 1) ? pcap : 0) ? 1 : 0);
            int st = 0;
            waitpid(pid, &st, 0);
            if (!WIFEXITED(st) || WEXITSTATUS(st) != 0)
            {
                fails++;
                if (!WIFEXITED(st) || WEXITSTATUS(st) > 1)
                    printf("%-16s seed %-4d CRASH (status 0x%x)\n", SCN[k].name, seed0 + n, st);
            }
        }
    }
    if (!matched) { printf("no scenario '%s' (use -list)\n", which); return 2; }
    printf("\n%d run(s), %d failed\n", runs, fails);
    return fails ? 1 : 0;
}
