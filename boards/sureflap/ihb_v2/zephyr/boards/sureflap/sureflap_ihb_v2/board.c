#include <zephyr/init.h>
#include <fsl_clock.h>

/* The timeout is (WT + 1) * 0.5 s */
#define WDOG_TIMEOUT_30S 59U

void board_early_init_hook(void) {
  /* Zephyr leaves the LPSPI root at PLL3 PFD0 / 1 (about 393 MHz). Divide by 8. */
  CLOCK_SetDiv(kCLOCK_LpspiDiv, 7);

  /* Arm WDOG1 and the core lockup reset before anything can hang the boot. */
  if ((WDOG1->WCR & WDOG_WCR_WDE_MASK) == 0U) {
    WDOG1->WCR = WDOG_WCR_WT(WDOG_TIMEOUT_30S) | WDOG_WCR_WDE_MASK | WDOG_WCR_SRS_MASK | WDOG_WCR_WDA_MASK;
  }
  SRC->SCR |= SRC_SCR_LOCKUP_RST_MASK;
}
