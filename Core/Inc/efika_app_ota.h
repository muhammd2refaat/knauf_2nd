/*
 * efika_app_ota.h -- add to every STM32 APP project (Core/Inc). Bootloader 1.1.
 * =============================================================================
 * Lets the app run behind the EFIKA bootloader, hand over for an update, and
 * tell the bootloader "I run fine" (otherwise the bootloader rolls back after
 * 3 failed starts). Numbers MUST match efika_boot.h.
 *
 * Linker file of the app (STM32F401RCTX_FLASH.ld), MEMORY section:
 *   RAM    (xrw) : ORIGIN = 0x20000000, LENGTH = 56K     <- last 8 KB kept for the bootloader
 *   FLASH  (rx)  : ORIGIN = 0x8008000,  LENGTH = 96K
 *
 * In main():
 *   USER CODE BEGIN 1 :  EfikaApp_SetVectorTable();          (first line)
 *   in the main loop  :  if (EfikaApp_HealthTick()) { ...optional: print "DBG:HEALTHY"... }
 *   on CMD:FWUPDATE   :  stop outputs, answer DBG:FWUPDATE_OK, EfikaApp_EnterBootloader();
 * Telemetry line ends with ",FW:" APP_VERSION
 */
#ifndef EFIKA_APP_OTA_H
#define EFIKA_APP_OTA_H

#include "main.h"

#define APP_VERSION              "2.0.0"          // site robot app          /* x.y.z -- change for every release */

#define EFIKA_APP_START          0x08008000UL
#define EFIKA_SHARED_RAM         0x2000E000UL
#define EFIKA_BOOT_MAGIC_ADDR    (EFIKA_SHARED_RAM + 0x0UL)
#define EFIKA_BOOT_MAGIC_VALUE   0xB007F10DUL
#define EFIKA_HEALTHY_ADDR       (EFIKA_SHARED_RAM + 0x4UL)
#define EFIKA_HEALTHY_VALUE      0x600DA44EUL
#define EFIKA_HEALTHY_AFTER_MS   60000U           /* running this long = healthy */

/* First line of main(): interrupts must use the app's own vector table. */
static inline void EfikaApp_SetVectorTable(void)
{
    SCB->VTOR = EFIKA_APP_START;
    __DSB();
}

/* Restart into the bootloader, which then waits for the new firmware. */
static inline void EfikaApp_EnterBootloader(void)
{
    *(volatile uint32_t *)EFIKA_BOOT_MAGIC_ADDR = EFIKA_BOOT_MAGIC_VALUE;
    __DSB();
    NVIC_SystemReset();
}

/* Tell the bootloader this firmware works (it confirms it at the next reset). */
static inline void EfikaApp_MarkHealthy(void)
{
    *(volatile uint32_t *)EFIKA_HEALTHY_ADDR = EFIKA_HEALTHY_VALUE;
    __DSB();
}

/* Call every main-loop pass. Marks healthy once, after 60 s of normal running.
 * Returns 1 exactly once (when it marks), else 0. */
static inline int EfikaApp_HealthTick(void)
{
    static uint8_t done = 0;
    if (!done && HAL_GetTick() >= EFIKA_HEALTHY_AFTER_MS) {
        EfikaApp_MarkHealthy();
        done = 1;
        return 1;
    }
    return 0;
}

#endif
