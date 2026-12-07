MEMORY
{
  /* SWD-only application in scratch flash, beyond the signed loader's 96 KiB slot. */
  FLASH (rx) : ORIGIN = 0x00430000, LENGTH = 296K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
