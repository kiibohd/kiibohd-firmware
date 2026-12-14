MEMORY
{
  /* Reserve 16 KiB bootloader and 32 KiB tail partitions (settings journal, RMK Vial, DFU journal, factory). */
  FLASH (rx) : ORIGIN = 0x00404000, LENGTH = 464K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
