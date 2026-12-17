#include <zephyr/init.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sys/sys_io.h>
#include <fsl_clock.h>

#define WDOG1_WCR 0x400b8000
#define WDOG_WCR_WDE BIT(2)
#define WDOG_WCR_SRS BIT(4)
#define WDOG_WCR_WDA BIT(5)
/* Timeout is (WT + 1) * 0.5 s */
#define WDOG_WCR_WT_30S (59U << 8)
#define SRC_SCR 0x400f8000
#define SRC_SCR_LOCKUP_RST BIT(4)

void board_early_init_hook(void) {
  /* Zephyr leaves the LPSPI root at PLL3 PFD0 / 1 (about 393 MHz). Divide by 8. */
  CLOCK_SetDiv(kCLOCK_LpspiDiv, 7);

  /* Arm WDOG1 and the core lockup reset before anything can hang the boot. */
  if ((sys_read16(WDOG1_WCR) & WDOG_WCR_WDE) == 0U) {
    sys_write16(WDOG_WCR_WT_30S | WDOG_WCR_WDE | WDOG_WCR_SRS | WDOG_WCR_WDA, WDOG1_WCR);
  }
  sys_write32(sys_read32(SRC_SCR) | SRC_SCR_LOCKUP_RST, SRC_SCR);
}
