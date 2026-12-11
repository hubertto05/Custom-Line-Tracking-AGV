#ifndef APP_STARTUP_POLICY_H
#define APP_STARTUP_POLICY_H
#include "bsp/bsp_system.h"
/* Only actual power-on arms standalone start. Pin/software/watchdog resets
 * require explicit START after checking the system. */
static inline bool startup_may_autostart(bsp_reset_cause_t cause)
{return cause==BSP_RESET_POWER_ON;}
#endif
