cmake_minimum_required(VERSION 3.20)
project(moco_sc1_foc C)
set(CMAKE_C_STANDARD 11)

add_executable(moco_sc1_foc.elf
  src/main.c src/periph.c src/foc_core.c src/ma702.c src/stspin32g4.c src/cli.c
  src/startup_stm32g431.c
)
target_include_directories(moco_sc1_foc.elf PRIVATE src cmsis)
target_compile_definitions(moco_sc1_foc.elf PRIVATE STM32G431xx)
target_compile_options(moco_sc1_foc.elf PRIVATE -O2 -g -Wall -Wextra)
target_link_options(moco_sc1_foc.elf PRIVATE
  -T${CMAKE_SOURCE_DIR}/src/stm32g431vb.ld -Wl,-Map=moco_sc1_foc.map)
target_link_libraries(moco_sc1_foc.elf m)

add_custom_command(TARGET moco_sc1_foc.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:moco_sc1_foc.elf> moco_sc1_foc.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:moco_sc1_foc.elf> moco_sc1_foc.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:moco_sc1_foc.elf>)
