/* C factory loader owns 0x0000..0x2000. Reserve the final 2 KiB for
 * the Rust loader's commit record. No application data may use it. */
MEMORY {
  FLASH : ORIGIN = 0x00002000, LENGTH = 246K
  RAM : ORIGIN = 0x1FFF8000, LENGTH = 64K
}
