//! ARMv7-M CPU memory protection for the SAM4S8B's 128 KiB SRAM.

use core::ops::Range;

const SRAM_START: usize = 0x2000_0000;
const SRAM_END: usize = 0x2002_0000;
const SUBREGION_BYTES: usize = (SRAM_END - SRAM_START) / 8;
const GUARD_BYTES: usize = 32;

#[derive(Debug, Eq, PartialEq)]
struct Layout {
    executable_subregions: u8,
    stack_guard: usize,
}

impl Layout {
    fn from_linker(
        text: Range<usize>,
        data: Range<usize>,
        stack_start: usize,
        stack_end: usize,
    ) -> Self {
        assert!((SRAM_START + GUARD_BYTES..=SRAM_END).contains(&stack_start));
        assert!((SRAM_START..=SRAM_END).contains(&stack_end));

        // Conventional cortex-m-rt puts the stack above data and BSS. With
        // flip-link the stack grows down from the data region into SRAM's base.
        let stack_guard = if stack_end < stack_start {
            stack_end.next_multiple_of(GUARD_BYTES)
        } else {
            assert_eq!(
                stack_end.next_multiple_of(GUARD_BYTES),
                SRAM_END,
                "unexpected flipped stack layout"
            );
            SRAM_START
        };
        assert!(stack_guard + GUARD_BYTES < stack_start);

        let mut executable_subregions = 0;
        for region in 0..8 {
            let low = SRAM_START + region * SUBREGION_BYTES;
            let high = low + SUBREGION_BYTES;
            if [&text, &data]
                .into_iter()
                .any(|range| range.start < range.end && range.start < high && low < range.end)
            {
                executable_subregions |= 1 << region;
            }
        }
        Self {
            executable_subregions,
            stack_guard,
        }
    }
}

#[cfg(target_arch = "arm")]
pub fn configure(mpu: &mut cortex_m::peripheral::MPU) {
    unsafe extern "C" {
        static __stext: u8;
        static __etext: u8;
        static __sdata: u8;
        static __edata: u8;
        static _stack_start: u8;
        static _stack_end: u8;
    }

    // The HAL's EFC sequencers execute from .data.ramfunc, within .data.
    // SRAM qualification also places .text in SRAM.
    let layout = Layout::from_linker(
        (&raw const __stext as usize)..(&raw const __etext as usize),
        (&raw const __sdata as usize)..(&raw const __edata as usize),
        &raw const _stack_start as usize,
        &raw const _stack_end as usize,
    );

    const XN: u32 = 1 << 28;
    const ENABLE: u32 = 1;
    const PRIVILEGED_BACKGROUND: u32 = 1 << 2;
    // AP=011 allows reads/writes. S/C/B=111 selects shareable Normal memory.
    const SRAM_ATTRIBUTES: u32 = XN | (0b011 << 24) | (0b111 << 16);
    const REGION_128_KIB: u32 = 16 << 1;
    const REGION_32_BYTES: u32 = 4 << 1;
    let count = (mpu._type.read() >> 8) & 0xff;
    assert!(count >= 2, "the SRAM MPU policy requires two regions");

    cortex_m::interrupt::free(|_| {
        cortex_m::asm::dsb();
        // SAFETY: Startup owns the MPU. Disable it before changing regions and
        // re-enable it only after a complete configuration is installed.
        unsafe {
            mpu.ctrl.write(0);
            cortex_m::asm::isb();
            for region in 0..count {
                mpu.rnr.write(region);
                mpu.rasr.write(0);
            }

            // Disable XN coverage on subregions that include executable RAM.
            // The privileged default SRAM attributes apply in those subregions.
            mpu.rnr.write(0);
            mpu.rbar.write(SRAM_START as u32);
            mpu.rasr.write(
                SRAM_ATTRIBUTES
                    | (u32::from(layout.executable_subregions) << 8)
                    | REGION_128_KIB
                    | ENABLE,
            );

            // Highest priority overrides both the XN region and the default map.
            // AP=000 rejects reads and writes at either privilege level.
            mpu.rnr.write(count - 1);
            mpu.rbar.write(layout.stack_guard as u32);
            mpu.rasr.write(XN | REGION_32_BYTES | ENABLE);
            mpu.ctrl.write(PRIVILEGED_BACKGROUND | ENABLE);
        }
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flash_layouts_cover_only_ram_code_and_place_guard_at_stack_limit() {
        let text = 0x0040_40cc..0x0042_8000;
        let flip = Layout::from_linker(
            text.clone(),
            0x2001_b440..0x2001_b4f4,
            0x2001_b440,
            SRAM_END - 4,
        );
        assert_eq!(
            flip,
            Layout {
                executable_subregions: 0x40,
                stack_guard: SRAM_START
            }
        );

        let normal = Layout::from_linker(text, 0x2000_0000..0x2000_0080, SRAM_END, 0x2000_6604);
        assert_eq!(
            normal,
            Layout {
                executable_subregions: 1,
                stack_guard: 0x2000_6620
            }
        );
    }

    #[test]
    fn sram_layout_keeps_application_code_executable_and_guards_stack() {
        let layout = Layout::from_linker(
            0x2000_0100..0x2001_0100,
            0x2001_4000..0x2001_4000,
            SRAM_END,
            0x2001_8000,
        );
        assert_eq!(
            layout,
            Layout {
                executable_subregions: 0x1f,
                stack_guard: 0x2001_8000
            }
        );
    }
}
