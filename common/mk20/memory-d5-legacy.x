/* Legacy Infinity factory application offset. */
MEMORY {
  FLASH : ORIGIN = 0x00001000, LENGTH = 124K
  RAM : ORIGIN = 0x1FFFE000, LENGTH = 16K
}

ASSERT(_stack_start - _stack_end >= 4608, "MK20D5 image must leave 4608 bytes of stack");
