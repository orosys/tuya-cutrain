/* Host build shim: registers become an array, ISRs plain functions. */
#include <stdint.h>
extern volatile uint8_t regs[0x1600];
#define R8(a) (regs[(a) - 0x4000])
#define __at(x)
#define __interrupt(x)
#define DI()
#define EI()
#define SIM_EOC() (regs[0x5400 - 0x4000] |= 0x80)
#define SIM_EE() (regs[0x505F - 0x4000] |= 0x0C)
