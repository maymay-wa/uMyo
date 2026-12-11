// Host stand-in for nrf.h, used by the simulator only (generated from nrf52.h peripheral list).
// Real register layouts and bit definitions from the bundled SDK; every peripheral instance is
// a RAM struct so firmware and urf_lib code run unmodified on the host.
#ifndef SIM_MOCK_NRF_H
#define SIM_MOCK_NRF_H
#include <stdint.h>
#include "nrf52.h"
#include "nrf52_bitfields.h"
#include "nrf51_to_nrf52.h"
#include "nrf52_name_change.h"

#undef NRF_FICR
extern NRF_FICR_Type sim_NRF_FICR;
#define NRF_FICR (&sim_NRF_FICR)
#undef NRF_UICR
extern NRF_UICR_Type sim_NRF_UICR;
#define NRF_UICR (&sim_NRF_UICR)
#undef NRF_BPROT
extern NRF_BPROT_Type sim_NRF_BPROT;
#define NRF_BPROT (&sim_NRF_BPROT)
#undef NRF_POWER
extern NRF_POWER_Type sim_NRF_POWER;
#define NRF_POWER (&sim_NRF_POWER)
#undef NRF_CLOCK
extern NRF_CLOCK_Type sim_NRF_CLOCK;
#define NRF_CLOCK (&sim_NRF_CLOCK)
#undef NRF_RADIO
extern NRF_RADIO_Type sim_NRF_RADIO;
#define NRF_RADIO (&sim_NRF_RADIO)
#undef NRF_UARTE0
extern NRF_UARTE_Type sim_NRF_UARTE0;
#define NRF_UARTE0 (&sim_NRF_UARTE0)
#undef NRF_UART0
extern NRF_UART_Type sim_NRF_UART0;
#define NRF_UART0 (&sim_NRF_UART0)
#undef NRF_SPIM0
extern NRF_SPIM_Type sim_NRF_SPIM0;
#define NRF_SPIM0 (&sim_NRF_SPIM0)
#undef NRF_SPIS0
extern NRF_SPIS_Type sim_NRF_SPIS0;
#define NRF_SPIS0 (&sim_NRF_SPIS0)
#undef NRF_TWIM0
extern NRF_TWIM_Type sim_NRF_TWIM0;
#define NRF_TWIM0 (&sim_NRF_TWIM0)
#undef NRF_TWIS0
extern NRF_TWIS_Type sim_NRF_TWIS0;
#define NRF_TWIS0 (&sim_NRF_TWIS0)
#undef NRF_SPI0
extern NRF_SPI_Type sim_NRF_SPI0;
#define NRF_SPI0 (&sim_NRF_SPI0)
#undef NRF_TWI0
extern NRF_TWI_Type sim_NRF_TWI0;
#define NRF_TWI0 (&sim_NRF_TWI0)
#undef NRF_SPIM1
extern NRF_SPIM_Type sim_NRF_SPIM1;
#define NRF_SPIM1 (&sim_NRF_SPIM1)
#undef NRF_SPIS1
extern NRF_SPIS_Type sim_NRF_SPIS1;
#define NRF_SPIS1 (&sim_NRF_SPIS1)
#undef NRF_TWIM1
extern NRF_TWIM_Type sim_NRF_TWIM1;
#define NRF_TWIM1 (&sim_NRF_TWIM1)
#undef NRF_TWIS1
extern NRF_TWIS_Type sim_NRF_TWIS1;
#define NRF_TWIS1 (&sim_NRF_TWIS1)
#undef NRF_SPI1
extern NRF_SPI_Type sim_NRF_SPI1;
#define NRF_SPI1 (&sim_NRF_SPI1)
#undef NRF_TWI1
extern NRF_TWI_Type sim_NRF_TWI1;
#define NRF_TWI1 (&sim_NRF_TWI1)
#undef NRF_NFCT
extern NRF_NFCT_Type sim_NRF_NFCT;
#define NRF_NFCT (&sim_NRF_NFCT)
#undef NRF_GPIOTE
extern NRF_GPIOTE_Type sim_NRF_GPIOTE;
#define NRF_GPIOTE (&sim_NRF_GPIOTE)
#undef NRF_SAADC
extern NRF_SAADC_Type sim_NRF_SAADC;
#define NRF_SAADC (&sim_NRF_SAADC)
#undef NRF_TIMER0
extern NRF_TIMER_Type sim_NRF_TIMER0;
#define NRF_TIMER0 (&sim_NRF_TIMER0)
#undef NRF_TIMER1
extern NRF_TIMER_Type sim_NRF_TIMER1;
#define NRF_TIMER1 (&sim_NRF_TIMER1)
#undef NRF_TIMER2
extern NRF_TIMER_Type sim_NRF_TIMER2;
#define NRF_TIMER2 (&sim_NRF_TIMER2)
#undef NRF_RTC0
extern NRF_RTC_Type sim_NRF_RTC0;
#define NRF_RTC0 (&sim_NRF_RTC0)
#undef NRF_TEMP
extern NRF_TEMP_Type sim_NRF_TEMP;
#define NRF_TEMP (&sim_NRF_TEMP)
#undef NRF_RNG
extern NRF_RNG_Type sim_NRF_RNG;
#define NRF_RNG (&sim_NRF_RNG)
#undef NRF_ECB
extern NRF_ECB_Type sim_NRF_ECB;
#define NRF_ECB (&sim_NRF_ECB)
#undef NRF_CCM
extern NRF_CCM_Type sim_NRF_CCM;
#define NRF_CCM (&sim_NRF_CCM)
#undef NRF_AAR
extern NRF_AAR_Type sim_NRF_AAR;
#define NRF_AAR (&sim_NRF_AAR)
#undef NRF_WDT
extern NRF_WDT_Type sim_NRF_WDT;
#define NRF_WDT (&sim_NRF_WDT)
#undef NRF_RTC1
extern NRF_RTC_Type sim_NRF_RTC1;
#define NRF_RTC1 (&sim_NRF_RTC1)
#undef NRF_QDEC
extern NRF_QDEC_Type sim_NRF_QDEC;
#define NRF_QDEC (&sim_NRF_QDEC)
#undef NRF_COMP
extern NRF_COMP_Type sim_NRF_COMP;
#define NRF_COMP (&sim_NRF_COMP)
#undef NRF_LPCOMP
extern NRF_LPCOMP_Type sim_NRF_LPCOMP;
#define NRF_LPCOMP (&sim_NRF_LPCOMP)
#undef NRF_SWI0
extern NRF_SWI_Type sim_NRF_SWI0;
#define NRF_SWI0 (&sim_NRF_SWI0)
#undef NRF_EGU0
extern NRF_EGU_Type sim_NRF_EGU0;
#define NRF_EGU0 (&sim_NRF_EGU0)
#undef NRF_SWI1
extern NRF_SWI_Type sim_NRF_SWI1;
#define NRF_SWI1 (&sim_NRF_SWI1)
#undef NRF_EGU1
extern NRF_EGU_Type sim_NRF_EGU1;
#define NRF_EGU1 (&sim_NRF_EGU1)
#undef NRF_SWI2
extern NRF_SWI_Type sim_NRF_SWI2;
#define NRF_SWI2 (&sim_NRF_SWI2)
#undef NRF_EGU2
extern NRF_EGU_Type sim_NRF_EGU2;
#define NRF_EGU2 (&sim_NRF_EGU2)
#undef NRF_SWI3
extern NRF_SWI_Type sim_NRF_SWI3;
#define NRF_SWI3 (&sim_NRF_SWI3)
#undef NRF_EGU3
extern NRF_EGU_Type sim_NRF_EGU3;
#define NRF_EGU3 (&sim_NRF_EGU3)
#undef NRF_SWI4
extern NRF_SWI_Type sim_NRF_SWI4;
#define NRF_SWI4 (&sim_NRF_SWI4)
#undef NRF_EGU4
extern NRF_EGU_Type sim_NRF_EGU4;
#define NRF_EGU4 (&sim_NRF_EGU4)
#undef NRF_SWI5
extern NRF_SWI_Type sim_NRF_SWI5;
#define NRF_SWI5 (&sim_NRF_SWI5)
#undef NRF_EGU5
extern NRF_EGU_Type sim_NRF_EGU5;
#define NRF_EGU5 (&sim_NRF_EGU5)
#undef NRF_TIMER3
extern NRF_TIMER_Type sim_NRF_TIMER3;
#define NRF_TIMER3 (&sim_NRF_TIMER3)
#undef NRF_TIMER4
extern NRF_TIMER_Type sim_NRF_TIMER4;
#define NRF_TIMER4 (&sim_NRF_TIMER4)
#undef NRF_PWM0
extern NRF_PWM_Type sim_NRF_PWM0;
#define NRF_PWM0 (&sim_NRF_PWM0)
#undef NRF_PDM
extern NRF_PDM_Type sim_NRF_PDM;
#define NRF_PDM (&sim_NRF_PDM)
#undef NRF_NVMC
extern NRF_NVMC_Type sim_NRF_NVMC;
// every register access goes through the flash model first (it carries out a pending ERASEPAGE)
NRF_NVMC_Type *sim_nvmc_access(void);
#define NRF_NVMC (sim_nvmc_access())
#undef NRF_PPI
extern NRF_PPI_Type sim_NRF_PPI;
#define NRF_PPI (&sim_NRF_PPI)
#undef NRF_MWU
extern NRF_MWU_Type sim_NRF_MWU;
#define NRF_MWU (&sim_NRF_MWU)
#undef NRF_PWM1
extern NRF_PWM_Type sim_NRF_PWM1;
#define NRF_PWM1 (&sim_NRF_PWM1)
#undef NRF_PWM2
extern NRF_PWM_Type sim_NRF_PWM2;
#define NRF_PWM2 (&sim_NRF_PWM2)
#undef NRF_SPIM2
extern NRF_SPIM_Type sim_NRF_SPIM2;
#define NRF_SPIM2 (&sim_NRF_SPIM2)
#undef NRF_SPIS2
extern NRF_SPIS_Type sim_NRF_SPIS2;
#define NRF_SPIS2 (&sim_NRF_SPIS2)
#undef NRF_SPI2
extern NRF_SPI_Type sim_NRF_SPI2;
#define NRF_SPI2 (&sim_NRF_SPI2)
#undef NRF_RTC2
extern NRF_RTC_Type sim_NRF_RTC2;
#define NRF_RTC2 (&sim_NRF_RTC2)
#undef NRF_I2S
extern NRF_I2S_Type sim_NRF_I2S;
#define NRF_I2S (&sim_NRF_I2S)
#undef NRF_FPU
extern NRF_FPU_Type sim_NRF_FPU;
#define NRF_FPU (&sim_NRF_FPU)
#undef NRF_P0
extern NRF_GPIO_Type sim_NRF_P0;
#define NRF_P0 (&sim_NRF_P0)

#endif
