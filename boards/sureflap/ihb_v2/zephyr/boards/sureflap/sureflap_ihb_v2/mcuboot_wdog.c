#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>

#define WDOG1_WCR 0x400b8000
#define WDOG1_WSR 0x400b8002
#define WDOG_WDE_BIT BIT(2)

void mcuboot_watchdog_feed(void) {
  if ((sys_read16(WDOG1_WCR) & WDOG_WDE_BIT) != 0U) {
    sys_write16(0x5555, WDOG1_WSR);
    sys_write16(0xaaaa, WDOG1_WSR);
  }
}
