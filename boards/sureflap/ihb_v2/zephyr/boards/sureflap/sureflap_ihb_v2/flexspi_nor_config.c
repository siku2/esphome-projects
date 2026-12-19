#include "flexspi_nor_config.h"

/* FlexSPI NOR configuration block for the MX25L3233F. */
__attribute__((section(".boot_hdr.conf"), used)) const struct fcb_nor_config sureflap_flexspi_nor_config = {
    .mem_config =
        {
            .tag = FCB_TAG,
            .version = FCB_VERSION,
            .read_sample_clk_src = 1,
            .cs_hold_time = 3,
            .cs_setup_time = 3,
            .device_type = 0,
            .sflash_pad_type = 4,
            .serial_clk_freq = 6,
            .sflash_a1_size = 4U * 1024U * 1024U,
            .lookup_table =
                {
                    /* Quad I/O read: 0xEB, 24 bit address on 4 pads, 6 dummy cycles, data on 4 pads */
                    [0] = LUT_SEQ(LUT_INSTR(LUT_CMD_SDR, LUT_1PAD, 0xeb), LUT_INSTR(LUT_RADDR_SDR, LUT_4PAD, 0x18)),
                    [1] = LUT_SEQ(LUT_INSTR(LUT_DUMMY_SDR, LUT_4PAD, 6), LUT_INSTR(LUT_READ_SDR, LUT_4PAD, 4)),
                },
        },
    .page_size = 256,
    .sector_size = 4096,
    .block_size = 256U * 1024U,
};
