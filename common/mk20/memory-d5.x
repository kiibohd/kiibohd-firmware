/* Rust recovery loader owns the first 8 KiB and the final 1 KiB. */
MEMORY {
  FLASH : ORIGIN = 0x00002000, LENGTH = 119K
  RAM : ORIGIN = 0x1FFFE000, LENGTH = 16K
}

ASSERT(_stack_start - _stack_end >= 4608, "MK20D5 image must leave 4608 bytes of stack");
