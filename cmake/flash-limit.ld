/* STM32G474RBT3 with DBANK enabled. Bank 2 is reserved for configuration. */
ASSERT(LOADADDR(.tdata) + SIZEOF(.tdata) <= 0x08010000,
       "vblink image exceeds the first 64 KiB of STM32G474RB Flash")
