MEMORY
{
  SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

REGION_ALIAS("FLASH", SRAM);
REGION_ALIAS("RAM", SRAM);

ASSERT(_stack_start - _stack_end >= 4096, "SRAM image leaves less than 4 KiB for stack");

_flash = 0x00404000;
