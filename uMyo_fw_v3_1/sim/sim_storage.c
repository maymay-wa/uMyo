// Compiles the firmware's persistent_storage.c (always the working tree's: every variant, v3.1.1
// included, uses the same record format and only its existing functions) against the simulated
// flash in sim_hw.c: reads see the sim_flash array, word programs go through sim_flash_store().
#include <stdint.h>
extern uint8_t sim_flash[];
void sim_flash_store(uint32_t addr, uint32_t value);
#define FLASH_BASE ((uintptr_t)sim_flash)
#define FLASH_WRITE32(a, v) sim_flash_store((uint32_t)(a), (v))
#include FW_STORAGE_C
