# Compiler warning and language flags applied to all flight targets.
# Stored as a list so callers use: target_compile_options(tgt PRIVATE ${FLIGHT_WARNINGS})

set(FLIGHT_WARNINGS
    -Wall
    -Wextra
    -Wpedantic
    -Werror
    -Wconversion
    -Wshadow
    -Wnon-virtual-dtor
    -Wold-style-cast
    -Wcast-align
    -Wunused
    -Woverloaded-virtual
    -Wnull-dereference
    -Wdouble-promotion
    -Wformat=2
    -fno-exceptions
    -fno-rtti
    -ffunction-sections
    -fdata-sections
)
