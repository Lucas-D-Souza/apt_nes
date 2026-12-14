file(GLOB nofrendo_nes_srcs "nes/*.c")
file(GLOB nofrendo_map_srcs "mappers/*.c")

idf_component_register(
    SRCS
        "nofrendo.c"
        ${nofrendo_nes_srcs}
        ${nofrendo_map_srcs}
    INCLUDE_DIRS
        "."
    REQUIRES
        esp_rom
        esp_common
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-array-bounds
    -Wno-format
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-maybe-uninitialized
    -Wno-implicit-fallthrough
)