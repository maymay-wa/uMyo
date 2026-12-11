// Host stand-in for CMSIS core_cm4.h, used by the simulator only.
// The real nrf52.h includes this; it needs the access qualifiers, plus the core
// functions/peripherals the firmware and urf_lib call.
#ifndef SIM_CORE_CM4_H
#define SIM_CORE_CM4_H
#include <stdint.h>

#define __I volatile const
#define __O volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile

typedef struct { volatile uint32_t CTRL; volatile uint32_t CYCCNT; } DWT_Type;
typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
extern DWT_Type sim_DWT;
extern CoreDebug_Type sim_CoreDebug;
#define DWT (&sim_DWT)
#define CoreDebug (&sim_CoreDebug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk (1UL)

void sim_irq_disable(void);
void sim_irq_enable(void);
void sim_fatal(const char *fmt, ...);
static inline void __disable_irq(void) { sim_irq_disable(); }
static inline void __enable_irq(void) { sim_irq_enable(); }
uint32_t sim_get_primask(void);
void sim_set_primask(uint32_t v);
static inline uint32_t __get_PRIMASK(void) { return sim_get_primask(); }
static inline void __set_PRIMASK(uint32_t v) { sim_set_primask(v); }
static inline void __NOP(void) {}
static inline void __WFI(void) {}
static inline void __WFE(void) {}
static inline void __SEV(void) {}
static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline void __DMB(void) {}
static inline void NVIC_EnableIRQ(int irq) { (void)irq; }
static inline void NVIC_DisableIRQ(int irq) { (void)irq; }
static inline void NVIC_SetPriority(int irq, uint32_t prio) { (void)irq; (void)prio; }
static inline void NVIC_ClearPendingIRQ(int irq) { (void)irq; }
static inline void NVIC_SetPendingIRQ(int irq) { (void)irq; }
static inline void NVIC_SystemReset(void) { sim_fatal("firmware called NVIC_SystemReset"); }
#endif
