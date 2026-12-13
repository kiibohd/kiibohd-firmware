//! Shared Kinetis watchdog and C-loader handoff for MK20 applications.

// Unlock and disable the watchdog before cortex-m-rt initializes RAM.
core::arch::global_asm!(
    r#"
    .section .text.__pre_init,"ax",%progbits
    .global __pre_init
    .thumb_func
__pre_init:
    ldr r0, =0x40052000
    movw r1, #0xc520
    strh r1, [r0, #0x0e]
    movw r1, #0xd928
    strh r1, [r0, #0x0e]
    nop
    nop
    ldrh r1, [r0]
    bic r1, r1, #1
    strh r1, [r0]
    bx lr
"#
);

pub fn reset_to_loader() -> ! {
    // Matches the Kinetis retained request in kiibohd/controller Lib/kinetis.c.
    let rf_vbat = 0x4003e000 as *mut u8;
    for (offset, &byte) in b"\xff\x00\x7fRESET TO LOADER\x7f\x00\xff\x00"
        .iter()
        .enumerate()
    {
        unsafe { rf_vbat.add(offset).write_volatile(byte) };
    }
    cortex_m::peripheral::SCB::sys_reset();
}
