# Local small-buffer Wire

Copied from Arduino renesas_uno 1.6.0 libraries/Wire; original license notices retained in source. Only changes: I2C_BUFFER_LENGTH 255 to 32, header renamed AmrWire32.h and corresponding source include. Saves SRAM on the 32KB UNO R4. MPU6050 burst is 14 bytes. Do not link stock Wire simultaneously: both define the same TwoWire/Wire objects. Do not use for peripherals requiring transfers above32 bytes without review. Installed core files remain untouched.
