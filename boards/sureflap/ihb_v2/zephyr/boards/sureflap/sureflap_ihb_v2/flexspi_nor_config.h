#ifndef SUREFLAP_FLEXSPI_NOR_CONFIG_H_
#define SUREFLAP_FLEXSPI_NOR_CONFIG_H_

#include <stdint.h>

#define FCB_TAG 0x42464346UL
#define FCB_VERSION 0x56010400UL

#define LUT_CMD_SDR 0x01
#define LUT_RADDR_SDR 0x02
#define LUT_READ_SDR 0x09
#define LUT_DUMMY_SDR 0x0c

#define LUT_1PAD 0
#define LUT_4PAD 2

#define LUT_INSTR(op, pads, operand) ((((op) & 0x3fU) << 10) | (((pads) & 3U) << 8) | ((operand) & 0xffU))
#define LUT_SEQ(i0, i1) ((uint32_t) (i0) | ((uint32_t) (i1) << 16))

struct fcb_lut_seq {
  uint8_t num;
  uint8_t id;
  uint16_t reserved;
};

struct fcb_mem_config {
  uint32_t tag;
  uint32_t version;
  uint32_t reserved0;
  uint8_t read_sample_clk_src;
  uint8_t cs_hold_time;
  uint8_t cs_setup_time;
  uint8_t column_address_width;
  uint8_t device_mode_cfg_enable;
  uint8_t device_mode_type;
  uint16_t wait_time_cfg_commands;
  struct fcb_lut_seq device_mode_seq;
  uint32_t device_mode_arg;
  uint8_t config_cmd_enable;
  uint8_t config_mode_type[3];
  struct fcb_lut_seq config_cmd_seqs[3];
  uint32_t reserved1;
  uint32_t config_cmd_args[3];
  uint32_t reserved2;
  uint32_t controller_misc_option;
  uint8_t device_type;
  uint8_t sflash_pad_type;
  uint8_t serial_clk_freq;
  uint8_t lut_custom_seq_enable;
  uint32_t reserved3[2];
  uint32_t sflash_a1_size;
  uint32_t sflash_a2_size;
  uint32_t sflash_b1_size;
  uint32_t sflash_b2_size;
  uint32_t cs_pad_setting_override;
  uint32_t sclk_pad_setting_override;
  uint32_t data_pad_setting_override;
  uint32_t dqs_pad_setting_override;
  uint32_t timeout_in_ms;
  uint32_t command_interval;
  uint16_t data_valid_time[2];
  uint16_t busy_offset;
  uint16_t busy_bit_polarity;
  uint32_t lookup_table[64];
  struct fcb_lut_seq lut_custom_seq[12];
  uint32_t reserved4[4];
};

struct fcb_nor_config {
  struct fcb_mem_config mem_config;
  uint32_t page_size;
  uint32_t sector_size;
  uint8_t ipcmd_serial_clk_freq;
  uint8_t is_uniform_block_size;
  uint8_t reserved0[2];
  uint8_t serial_nor_type;
  uint8_t need_exit_nocmd_mode;
  uint8_t half_clk_for_non_read_cmd;
  uint8_t need_restore_nocmd_mode;
  uint32_t block_size;
  uint32_t reserved2[11];
};

_Static_assert(sizeof(struct fcb_mem_config) == 0x1c0, "mem config size");
_Static_assert(sizeof(struct fcb_nor_config) == 0x200, "nor config size");

#endif
