zephyr_library()
zephyr_library_sources(early_reset.S board.c)
zephyr_library_sources_ifdef(CONFIG_MCUBOOT mcuboot_wdog.c)

if(CONFIG_NXP_IMXRT_BOOT_HEADER)
  zephyr_library_sources(flexspi_nor_config.c)
endif()
