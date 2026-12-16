#include <zephyr/init.h>
#include <fsl_clock.h>

/* Zephyr leaves the LPSPI root at PLL3 PFD0 / 1 (about 393 MHz). Divide by 8. */
void board_early_init_hook(void)
{
	CLOCK_SetDiv(kCLOCK_LpspiDiv, 7);
}
