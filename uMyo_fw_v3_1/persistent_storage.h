#include <stdint.h>

typedef struct
{
    union {
        struct { //LSB first
            unsigned radio_mode : 3;
            unsigned irrelevant1 : 5;
            unsigned zero_wx_packed : 8;
            unsigned zero_wy_packed : 8;
            unsigned zero_wz_packed : 8;
            unsigned magn_minx : 16;
            unsigned magn_maxx : 16;
            unsigned magn_miny : 16;
            unsigned magn_maxy : 16;
            unsigned magn_minz : 16;
            unsigned magn_maxz : 16;
        } fields;
        uint32_t values[4];
    };
}sDevice_state;

sDevice_state read_current_state();
void update_current_state(sDevice_state state);

#define DEVICE_NAME_LEN 16
void dev_name_read(char *out_name);
void dev_name_write(const char *name);

// A page erase halts the CPU, and every interrupt with it, for up to 89.7 ms on nRF52832
// (one 16-byte record write: up to 4 x 338 us). The *_needs_erase() calls tell the caller what
// the next write will cost; *_compact() erases a nearly full page at boot (before the radio runs)
// so a session never has to.
int state_write_needs_erase(void);
int dev_name_write_needs_erase(void);
void state_compact(int min_free_records);
void dev_name_compact(int min_free_records);
