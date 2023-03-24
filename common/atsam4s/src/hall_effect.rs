// Copyright 2021-2023 Jacob Alexander
//
// Licensed under the Apache License, Version 2.0, <LICENSE-APACHE or
// http://apache.org/licenses/LICENSE-2.0> or the MIT license <LICENSE-MIT or
// http://opensource.org/licenses/MIT>, at your option. This file may not be
// copied, modified, or distributed except according to those terms.

use crate::constants::*;
use crate::*;
pub use kiibohd_hall_effect_keyscanning;

use atsam4_hal::pdc::TransferPayload;
use hal::{
    adc::{
        ch, Adc, AdcPayload, SettlingTime, SingleEndedGain, SingleSequence, StartupTime,
        TrackingTime, TransferTime,
    },
    pdc::{ReadDmaPaused, RxDma, Transfer, W},
};

// ----- Types -----

pub type AdcTransfer<const ADC_BUF_SIZE: usize> =
    Transfer<W, &'static mut [u16; ADC_BUF_SIZE], RxDma<AdcPayload<SingleSequence>>>;
pub type HallMatrix<const CSIZE: usize, const MSIZE: usize> =
    kiibohd_hall_effect_keyscanning::Matrix<PioX<Output<PushPull>>, CSIZE, MSIZE, INVERT_STROBE>;

// ----- Initialization Functions -----

static mut AVERAGE: [u16; 6] = [0; 6];
static mut TOTAL: u32 = 0;
static mut GOOD: u32 = 0;

/// Initialize Hall Effect Matrix
/// Sets up ADC and GPIO pins
#[allow(clippy::too_many_arguments)]
pub fn init<const CSIZE: usize, const MSIZE: usize>(
    adc: hal::pac::ADC,
    adc_clock: hal::clock::AdcClock<Enabled>,
    cols: [PioX<Output<PushPull>>; CSIZE],
    sense1: &mut Pa17<ExFn>,
    sense2: &mut Pa18<ExFn>,
    sense3: &mut Pa19<ExFn>,
    sense4: &mut Pa20<ExFn>,
    sense5: &mut Pa21<ExFn>,
    sense6: &mut Pa22<ExFn>,
    tc0_chs: &mut TimerCounterChannels,
) -> (
    hal::adc::AdcDma<hal::adc::SingleSequence>,
    HallMatrix<CSIZE, MSIZE>,
) {
    // Setup hall effect matrix
    defmt::trace!("HE Matrix initialization");
    let mut matrix = HallMatrix::new(cols).unwrap();
    matrix.next_strobe().unwrap(); // Strobe first column

    // Setup ADC for hall effect matrix
    defmt::trace!("ADC initialization");
    let mut adc = Adc::new(adc, adc_clock);

    adc.enable_channel(sense1);
    adc.enable_channel(sense2);
    adc.enable_channel(sense3);
    adc.enable_channel(sense4);
    adc.enable_channel(sense5);
    adc.enable_channel(sense6);

    // Enabling all channels from 0 to 11 so we can use an 11 channel sequence
    // This also takes care of sense1 to sense6
    // XXX We must make sure not to enable too many channels, otherwise the sequence
    //     will be too long.
    for ch in 0..=11 {
        adc.enable_channel_id(ch);
    }

    adc.sequence(&mut [0, 11, 1, 11, 2, 11, 3, 11, 8, 11, 9, 11]);
    //adc.sequence(&mut [0, 1, 2, 3, 8, 9]);
    //adc.sequence(&mut [4, 5, 6, 7, 8, 9]);
    adc.enable_sequencing();

    // Enable optimized mode by default
    let mut adc = optimized_mode(adc, sense1, sense2, sense3, sense4, sense5, sense6);

    adc.enable_tags();
    adc.enable_rxbuff_interrupt();
    let adc = adc.with_pdc();

    // Keyscanning Timer
    let tcc0 = &mut tc0_chs.ch0;
    tcc0.clock_input(TCC0_DIV);
    tcc0.start(150_u32.micros()); // Ok, some touches of bumps
    //tcc0.start(250_u32.micros()); // Ok, some touches of bumps
                                  //tcc0.start(260_u32.micros()); // Better, but still some bumps
                                  //tcc0.start(300_u32.micros());
                                  //tcc0.start(2000_u32.micros());
    defmt::trace!("TCC0 started - Keyscanning");
    tcc0.enable_interrupt();

    (adc, matrix)
}

/// Configures ADC to be optimized for Input Club Silo switches
/// Will not work if magnets are not with a specific strength range
/// Adds at least 10x more range compared to test_mode()
pub fn optimized_mode(
    mut adc: hal::adc::Adc,
    sense1: &mut Pa17<ExFn>,
    sense2: &mut Pa18<ExFn>,
    sense3: &mut Pa19<ExFn>,
    sense4: &mut Pa20<ExFn>,
    sense5: &mut Pa21<ExFn>,
    sense6: &mut Pa22<ExFn>,
) -> hal::adc::Adc {
    defmt::info!("ADC optimized mode");

    // Prescaler
    // NOTE: This affects the period of all timing settings
    //adc.prescaler(7); // ~8-9 MHz from 120 MHz

    // Startup time
    //adc.startup_time(StartupTime::Sut80);

    // Transfer time
    //adc.transfer_time(TransferTime::Tt7);

    // Tracking time
    //adc.tracking_time(TrackingTime::Tt16);

    // Settling time
    adc.settling_time(SettlingTime::Ast17);

    // Gain
    let gain = SingleEndedGain::Gain4x;
    adc.gain(sense1, gain);
    adc.gain(sense2, gain);
    adc.gain(sense3, gain);
    adc.gain(sense4, gain);
    adc.gain(sense5, gain);
    adc.gain(sense6, gain);

    // Offset
    let offset = true;
    adc.offset(sense1, offset);
    adc.offset(sense2, offset);
    adc.offset(sense3, offset);
    adc.offset(sense4, offset);
    adc.offset(sense5, offset);
    adc.offset(sense6, offset);

    // Autocalibration is needed after gain/offset setting changes
    adc.autocalibration(true);

    adc
}

/// Non-optimized ADC mode used to run manufacturing tests.
/// Can be used to diagnose switch and sensor faults.
/// Significantly reduces sensitivity.
pub fn test_mode(
    mut adc: hal::adc::Adc,
    sense1: &mut Pa17<ExFn>,
    sense2: &mut Pa18<ExFn>,
    sense3: &mut Pa19<ExFn>,
    sense4: &mut Pa20<ExFn>,
    sense5: &mut Pa21<ExFn>,
    sense6: &mut Pa22<ExFn>,
) -> hal::adc::Adc {
    defmt::warn!("ADC test mode");

    // Prescaler
    // NOTE: This affects the period of all timing settings
    adc.prescaler(10); // 6 MHz from 120 MHz

    // Startup time
    adc.startup_time(StartupTime::Sut80);

    // Transfer time
    adc.transfer_time(TransferTime::Tt11);

    // Tracking time
    adc.tracking_time(TrackingTime::Tt16);

    // Settling time
    adc.settling_time(SettlingTime::Ast17);

    // Gain
    let gain = SingleEndedGain::Gain2x;
    adc.gain(sense1, gain);
    adc.gain(sense2, gain);
    adc.gain(sense3, gain);
    adc.gain(sense4, gain);
    adc.gain(sense5, gain);
    adc.gain(sense6, gain);

    // Offset
    let offset = true;
    adc.offset(sense1, offset);
    adc.offset(sense2, offset);
    adc.offset(sense3, offset);
    adc.offset(sense4, offset);
    adc.offset(sense5, offset);
    adc.offset(sense6, offset);

    // Autocalibration is needed after gain/offset setting changes
    adc.autocalibration(true);

    adc
}

// ----- Software Interrupt Tasks -----

// ----- IRQ Functions -----

/// ADC Interrupt
/// Returns the current strobe index, this will wrap-around to 0 after the last strobe
pub fn adc_irq<
    const CSIZE: usize,
    const RSIZE: usize,
    const MSIZE: usize,
    const ADC_BUF_SIZE: usize,
>(
    adc_pdc: &mut Option<AdcTransfer<ADC_BUF_SIZE>>,
    hidio_intf: &mut HidioCommandInterface,
    layer_state: &mut LayerState,
    manu_test_data: &mut heapless::Vec<u8, { kiibohd_hid_io::MESSAGE_LEN - 4 }>,
    matrix: &mut HallMatrix<CSIZE, MSIZE>,
    strobe_cycle: &mut u32,
    switch_remap: &[u8],
) -> usize {
    let mut strobe_index = 0;

    // Determine if we should collect manufacturing data
    // There is too much data to send after every scan cycle (overwhelms HID-IO and USB)
    let collect_manu_test = *strobe_cycle % 25 == 0;

    // Current strobe
    let strobe = matrix.strobe();

    // Retrieve DMA buffer if ready
    // This only happens during the first strobe right after initialization
    if !adc_pdc.as_ref().unwrap().is_done() {
        return strobe;
    }
    let (buf, adc) = adc_pdc.take().unwrap().wait();
    if strobe == 0 {
        /*
        defmt::info!(
            "ADC DMA BUF: {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04}\nADC DMA BUF: {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04}",
            (buf[0] & 0xF000) >> 12,
            buf[0] & 0xFFF,
            (buf[1] & 0xF000) >> 12,
            buf[1] & 0xFFF,
            (buf[2] & 0xF000) >> 12,
            buf[2] & 0xFFF,
            (buf[3] & 0xF000) >> 12,
            buf[3] & 0xFFF,
            (buf[4] & 0xF000) >> 12,
            buf[4] & 0xFFF,
            (buf[5] & 0xF000) >> 12,
            buf[5] & 0xFFF,
            (buf[6] & 0xF000) >> 12,
            buf[6] & 0xFFF,
            (buf[7] & 0xF000) >> 12,
            buf[7] & 0xFFF,
            (buf[8] & 0xF000) >> 12,
            buf[8] & 0xFFF,
            (buf[9] & 0xF000) >> 12,
            buf[9] & 0xFFF,
            (buf[10] & 0xF000) >> 12,
            buf[10] & 0xFFF,
            (buf[11] & 0xF000) >> 12,
            buf[11] & 0xFFF,
            (buf[12] & 0xF000) >> 12,
            buf[12] & 0xFFF,
            (buf[13] & 0xF000) >> 12,
            buf[13] & 0xFFF,
            (buf[14] & 0xF000) >> 12,
            buf[14] & 0xFFF,
            (buf[15] & 0xF000) >> 12,
            buf[15] & 0xFFF,
            (buf[16] & 0xF000) >> 12,
            buf[16] & 0xFFF,
            (buf[17] & 0xF000) >> 12,
            buf[17] & 0xFFF,
            (buf[18] & 0xF000) >> 12,
            buf[18] & 0xFFF,
            (buf[19] & 0xF000) >> 12,
            buf[19] & 0xFFF,
            (buf[20] & 0xF000) >> 12,
            buf[20] & 0xFFF,
            (buf[21] & 0xF000) >> 12,
            buf[21] & 0xFFF,
            (buf[22] & 0xF000) >> 12,
            buf[22] & 0xFFF,
            (buf[23] & 0xF000) >> 12,
            buf[23] & 0xFFF,
        );
        */
        /*
        defmt::info!(
            "ADC DMA BUF: {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04} {}:{:04}",
            (buf[0] & 0xF000) >> 12,
            buf[0] & 0xFFF,
            (buf[1] & 0xF000) >> 12,
            buf[1] & 0xFFF,
            (buf[2] & 0xF000) >> 12,
            buf[2] & 0xFFF,
            (buf[3] & 0xF000) >> 12,
            buf[3] & 0xFFF,
            (buf[4] & 0xF000) >> 12,
            buf[4] & 0xFFF,
            (buf[5] & 0xF000) >> 12,
            buf[5] & 0xFFF,
            (buf[6] & 0xF000) >> 12,
            buf[6] & 0xFFF,
            (buf[7] & 0xF000) >> 12,
            buf[7] & 0xFFF,
            (buf[8] & 0xF000) >> 12,
            buf[8] & 0xFFF,
            (buf[9] & 0xF000) >> 12,
            buf[9] & 0xFFF,
            (buf[10] & 0xF000) >> 12,
            buf[10] & 0xFFF,
            (buf[11] & 0xF000) >> 12,
            buf[11] & 0xFFF,
        );
        */
    }
    /*
    let diffs: [i32; 6] = [
        buf[0] as i32 - buf[6] as i32,
        buf[1] as i32 - buf[7] as i32,
        buf[2] as i32 - buf[8] as i32,
        buf[3] as i32 - buf[9] as i32,
        buf[4] as i32 - buf[10] as i32,
        buf[5] as i32 - buf[11] as i32,
    ];
    unsafe {
        if strobe == 0 {
            let prev_avg = AVERAGE[0];
            if diffs[0].abs() < 64 {
                AVERAGE[0] = ((AVERAGE[0] + buf[0]) / 2 + buf[6]) / 2;
                GOOD += 1;
            }
            TOTAL += 1;
            /*
            defmt::info!(
                "DMA BUF ({}): {:04} {:04} {:04} {}/{}",
                strobe,
                buf,
                diffs,
                AVERAGE,
                GOOD,
                TOTAL
            );
            if AVERAGE[0] > 400 && prev_avg < 400 {
                if buf[0] > 400 && buf[6] > 400 {
                    defmt::warn!("Probably ok?");
                } else {
                    panic!("Probably not ok?");
                }
            }
            */
            /*
            if buf[0] > 400 || buf[6] > 400 {
                panic!("CHECK!");
            }
            */
        }
    }
    */

    // Manufacturing test data
    // Used to accumulate ADC data for manufacturing tests
    if collect_manu_test {
        manu_test_data.push(strobe as u8).unwrap(); // Current strobe in buffer
        manu_test_data.push(RSIZE as u8).unwrap(); // Size of buffer
                                                   // Extend the array for 6 (RSIZE) samples (each row)
                                                   // Each sample is u16 so this needs to be converted to be split
                                                   // This is necessary as samples may arrive out of order
                                                   // Use a value larger than 12-bits to indicate we didn't get a sample
        manu_test_data
            .resize(manu_test_data.len() + RSIZE * 2, 0xFF)
            .unwrap();
    }

    // Process retrieved ADC buffer
    // Loop through buffer. The buffer may have multiple buffers for each key.
    // For example, 12 entries + 6 rows, column 1:
    //  Col Row Channel Sample: Entry
    //    1   0       0      0  6 * 1 + 0 = 6
    //    1   1       1      1  6 * 1 + 1 = 7
    //    1   2       2      2  6 * 1 + 2 = 8
    //    1   3       3      3  6 * 1 + 3 = 9
    //    1   4       8      4  6 * 1 + 4 = 10
    //    1   5       9      5  6 * 1 + 5 = 11
    //    1   0       0      6  6 * 1 + 0 = 6
    //    1   1       1      7  6 * 1 + 1 = 7
    //    1   2       2      8  6 * 1 + 2 = 8
    //    1   3       3      9  6 * 1 + 3 = 9
    //    1   4       8     10  6 * 1 + 4 = 10
    //    1   5       9     11  6 * 1 + 5 = 11
    for (i, sample) in buf.iter().enumerate() {
        // Ignore first sample
        if i == 0 {
            continue;
        }

        // Handle multiple samples from the same buffer
        let channel = (sample & 0xF000) >> 12;
        let sample = sample & 0x0FFF;

        // Remap channels to rows
        let row = match channel {
            0..=3 => channel,
            8 => 4,
            9 => 5,
            _ => continue,
        } as usize;

        let index = row * CSIZE + strobe;
        if index == 0 {
            if sample > 600 {
                defmt::error!("Sample: {:04}", sample);
            }
        }
        match matrix.record::<ADC_SAMPLES, MAX_DEVIATION>(index, sample) {
            Ok(val) => {
                // If data bucket has accumulated enough samples, pass to the next stage
                if let Some(sense) = val {
                    // TODO Print debug info
                    if index == 0 {
                        //defmt::info!("Key {:02} {:04}", index, sense);
                    }

                    // Selected strobe/key
                    // Processed value
                    //

                    // Store data for manufacturing test results
                    if collect_manu_test {
                        let data_pos = manu_test_data.len() - RSIZE * 2;
                        for (i, byte) in sense.raw.to_le_bytes().iter().enumerate() {
                            manu_test_data[data_pos + i + row * 2] = *byte;
                        }
                    }

                    for event in sense.trigger_event(switch_remap[index] as usize, false) {
                        let _hidio_event = HidIoEvent::TriggerEvent(event);

                        // Enqueue KLL trigger event
                        let ret = layer_state.process_trigger::<MAX_LAYER_LOOKUP_SIZE>(event);
                        assert!(ret.is_ok(), "Failed to enqueue: {:?} - {:?}", event, ret);

                        /* TODO - Logs too noisy currently
                        // Enqueue HID-IO trigger event
                            if let Err(err) = hidio_intf.process_event(hidio_event)
                            {
                                defmt::error!(
                                    "Hidio TriggerEvent Error: {:?}",
                                    err
                                );
                            }
                        */
                    }
                }
            }
            Err(e) => {
                defmt::error!(
                    "Sample record failed ({}, {}, {}):{} -> {}",
                    i,
                    strobe,
                    index,
                    sample,
                    e
                );
            }
        }
    }

    // Strobe next column
    if let Ok(strobe) = matrix.next_strobe() {
        // When the manufacturing test buffer is full, send it and clear the buffer
        if collect_manu_test && manu_test_data.len() + 2 + RSIZE > manu_test_data.capacity() {
            // If manufacturing test is enabled, send accumulated data
            if hidio_intf.interface().manufacturing_config.hall_level_check
                && hidio_intf
                    .h0051_manufacturingres(h0051::Cmd {
                        command: h0051::Command::HallEffectSensorTest,
                        argument: h0051::Argument {
                            hall_effect_sensor_test: h0051::args::HallEffectSensorTest::LevelCheck,
                        },
                        data: manu_test_data.clone(),
                    })
                    .is_err()
            {
                defmt::warn!("Buffer full, failed to send hall level check data");
            }

            // Clear manufacturing test data
            manu_test_data.clear();
        }
        // Increment strobe cycle
        if strobe == 0 {
            *strobe_cycle = strobe_cycle.wrapping_add(1);
        }
    }

    // Prepare next DMA read, but don't start it yet
    adc_pdc.replace(adc.read_paused(buf));

    strobe
}
