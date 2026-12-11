// Compiles the real firmware main.c into the simulator (its main() is renamed and never run)
// and exposes the pieces the simulation drives. FW_MAIN_C is set by the Makefile: the working
// tree's main.c, or the v3.1.1 baseline extracted from git.
#define main umyo_fw_main
#include FW_MAIN_C
#undef main

#include "sim.h"

// Working-tree firmware (strict / legacy variants) vs. the v3.1.1 baseline
#ifdef UF1_S2P_H
#define FW_WORKING_TREE 1
#endif

void fw_boot(void)
{
#ifdef FW_WORKING_TREE
    load_persistent_state(); // the code main() runs
#else
    // v3.1.1 main(): stored state and name, or the uMyo-XXYY default
    dev_state = read_current_state();
    dev_name_read(g_device_name);
    if (g_device_name[0] == '\0')
    {
        uint8_t mac[6];
        umyo_get_ble_mac(mac);
        int pos = 0;
        const char *prefix = "uMyo-";
        while (*prefix) g_device_name[pos++] = *prefix++;
        const char hex[] = "0123456789ABCDEF";
        g_device_name[pos++] = hex[(mac[3] >> 4) & 0xF];
        g_device_name[pos++] = hex[mac[3] & 0xF];
        g_device_name[pos++] = hex[(mac[4] >> 4) & 0xF];
        g_device_name[pos++] = hex[mac[4] & 0xF];
        g_device_name[pos] = '\0';
    }
#endif
    radio_mode = radio_mode_ble;
    switch_to_ble();
}

// One pass of the main loop, BLE-mode parts, in main()'s order
void fw_loop(void)
{
    uint32_t ms = millis();
#ifdef FW_WORKING_TREE
    housekeeping_service(ms);
    if (hw_cpu_stalled())
        return; // the rest of this pass runs when the CPU does (the scheduler's next pass)
#endif
    fw_push_emg();
    ble_mode_service(ms);
}

// What the main loop does when the ADC has a new chunk
int fw_push_emg(void)
{
    // record exactly which chunk a queue overflow throws away (the oldest one)
    uint32_t drops = dbg_raw_queue_drops;
    uint32_t victim = g_raw_q_tsrc[g_raw_q_tail];
    if (!push_adc_data())
        return 0;
    if (dbg_raw_queue_drops != drops)
        hw_note_dropped_chunk(victim / 8);
    if (unsent_cnt < 30)
        unsent_cnt++;
    return 1;
}

uint32_t fw_queue_drops(void) { return dbg_raw_queue_drops; }
int fw_connected(void) { return ble_get_conn_state() != 0; } // the peripheral's own view of the link
int fw_profile(void) { return (int)g_phone_profile; }
const char *fw_name(void) { return g_device_name; }
uint16_t fw_ll_event_count(void)
{
    sLLData *l = (sLLData *)ble_get_ll_link();
    return l->event_count;
}
#ifdef UF1_S2P_H
int fw_has_s2p(void) { return 1; }
uint32_t fw_tx_setup_max_us(void) { return ble_get_tx_setup_max_us(); }
#else
int fw_has_s2p(void) { return 0; }
uint32_t fw_tx_setup_max_us(void) { return 0; }
#endif
