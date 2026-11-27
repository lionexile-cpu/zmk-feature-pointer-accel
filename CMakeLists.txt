# SPDX-License-Identifier: MIT
if(CONFIG_ZMK_POINTER_ACCEL)
    target_sources(app PRIVATE src/input_processor_pointer_accel.c)
endif()
