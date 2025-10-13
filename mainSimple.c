/**
 * Simple LED Flasher - Cycles through red, green, blue every 2 seconds
 * Stripped down version with only LED functionality
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "nrf.h"
#include "leds.h"
#include "urf_timer.h"

// Pin definitions
uint8_t pin_syson = 4; 

// Global variables for LED flashing
uint32_t last_led_flash = 0;
uint8_t led_flash_state = 0;

// Timer functions
void fast_clock_start()
{
    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0) {}
}

// Flash LED red, green, blue every 2 seconds
void update_led_flash()
{
    uint32_t ms = millis();
    
    if (ms - last_led_flash >= 2000) { // Flash every 2 seconds
        last_led_flash = ms;
        led_flash_state = (led_flash_state + 1) % 3;
        
        switch(led_flash_state) {
            case 0: // Red
                leds_pulse(255, 0, 0, -1, 500);
                break;
            case 1: // Green
                leds_pulse(0, 255, 0, -1, 500);
                break;
            case 2: // Blue
                leds_pulse(0, 0, 255, -1, 500);
                break;
        }
    }
}

int main(void)
{
    // Basic hardware initialization
    NRF_GPIO->DIRSET = 1<<pin_syson;
    NRF_GPIO->OUTSET = 1<<pin_syson;
    NRF_POWER->DCDCEN = 1;
    
    // Initialize watchdog
    NRF_WDT->CRV = 2*32768; // 2 second timeout
    NRF_WDT->TASKS_START = 1;
    
    // Initialize clocks
    fast_clock_start();
    time_start();
    
    // Initialize LEDs
    leds_init(6, 7, 8, 26);
    
    // Flash startup sequence - red, green, blue
    for(int x = 0; x < 3; x++) {
        leds_pulse((x==0)*255, (x==1)*255, (x==2)*255, 0, 250); 
        NRF_WDT->RR[0] = 0x6E524635; // Reload watchdog
        delay_ms(300);
    }
    
    // Initialize timing
    last_led_flash = millis();
    
    // Main loop
    while(1) {
        NRF_WDT->RR[0] = 0x6E524635; // Reload watchdog
        
        // Flash LEDs every 2 seconds
        update_led_flash();
        
        // Small delay to prevent overwhelming the CPU
        delay_ms(10);
    }
}