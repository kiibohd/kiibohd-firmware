MEMORY
{
  /* Reserve 16 KiB bootloader (0x00400000..0x00404000) and 32 KiB tail partitions
     (0x00478000..0x00480000: settings journal, RMK Vial, DFU journal, factory reserved). */
  FLASH (rx) : ORIGIN = 0x00404000, LENGTH = 464K
  RAM (xrw)  : ORIGIN = 0x20000000, LENGTH = 128K
  CS0 (xrw)  : ORIGIN = 0x60000000, LENGTH = 16M
  CS1 (xrw)  : ORIGIN = 0x61000000, LENGTH = 16M
  CS2 (xrw)  : ORIGIN = 0x62000000, LENGTH = 16M
  CS3 (xrw)  : ORIGIN = 0x63000000, LENGTH = 16M
}

_flash = ORIGIN(FLASH);
