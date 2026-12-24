TilauScope Ambiant - manual flashing
See README.md for the full documentation.

SPI mode:   DIO
Baudrate:   921600
Flash tool: Espressif Flash Download Tool

ESP32-S3-WROOM-1-N8R8 (roast probe, env esp32s3) - flash size 8MB
0x0      bootloader.bin
0x8000   partitions.bin
0x10000  firmware.bin

ESP32-WROOM-32D (audio only, env wroom32d) - flash size 4MB
0x1000   bootloader.bin
0x8000   partitions.bin
0x10000  firmware.bin

The two builds are not interchangeable.
