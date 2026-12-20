#include <fsl_device_registers.h>

void mcuboot_watchdog_feed(void) {
  if ((WDOG1->WCR & WDOG_WCR_WDE_MASK) != 0U) {
    WDOG1->WSR = 0x5555;
    WDOG1->WSR = 0xaaaa;
  }
}
