# Copyright (c) 2026, Realtek Semiconductor Corporation
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(.)
zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../../../../modules/hal/realtek/bee/boot/inc/rtl87x2j)

zephyr_library_sources(soc.c)
zephyr_library_sources_ifdef(CONFIG_SOC_FAMILY_REALTEK_BEE_IMAGE_HEADER bee_image_header.c)

zephyr_link_libraries_ifdef(CONFIG_BT
  ${CMAKE_CURRENT_SOURCE_DIR}/librtl87x2j_btcontroller_v0.1.2.a
)

zephyr_link_libraries(
  ${CMAKE_CURRENT_SOURCE_DIR}/librtl87x2j_platform_v0.1.3.a
)

zephyr_link_libraries(
  ${ZEPHYR_HAL_REALTEK_MODULE_DIR}/bee/ld/rtl87x2j/libdriver.a
)

zephyr_linker_sources(SECTIONS trace_section.ld)
zephyr_linker_sources(SECTIONS rtk_bt_controller_bss.ld)
zephyr_linker_sources(RAMFUNC_SECTION rtk_ramfunc.ld)
zephyr_linker_sources(ROM_SECTIONS rtk_xip.ld)
zephyr_linker_sources(RWDATA rtk_data.ld)

zephyr_linker_sources(ROM_START SORT_KEY 0x0header bee_image_header.ld)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")

zephyr_library_sources_ifdef(CONFIG_PM power.c)
