if(FLIGHT_ENABLE_ASAN)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Generic")
        # -fno-sanitize=vptr: vptr checking requires RTTI everywhere; our flight
        # code builds with -fno-rtti, making mixed-linkage vptr checks unreliable.
        add_compile_options(-fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined -fno-sanitize=vptr)
    else()
        message(WARNING "FLIGHT_ENABLE_ASAN ignored for embedded target")
    endif()
endif()
