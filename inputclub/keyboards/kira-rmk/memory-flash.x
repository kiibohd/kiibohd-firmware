MEMORY
{
  /* Leave the bootloader, RMK settings, signed journal, and legacy settings reserved. */
  FLASH (rx) : ORIGIN = 0x00404000, LENGTH = 472K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
