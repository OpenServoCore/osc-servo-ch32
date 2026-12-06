//! The chip's fixed facts, and the board's pins: the bus, break-wake and
//! motor remaps, the motor channels and the STAT lamp come from the board
//! config the build reads (`OSC_BOARD`, written by osc-board-spec), so the
//! constants stay `const` at every use site. Anything in
//! [`super::BoardWiring`] is tunable per board and passed to `run!`.

use crate::hal::{Pin, Tim1Mapping, adc, timer};

// === The board's pins (`BUS_USART_MAPPING`, `BREAK_TIM2_MAPPING`,
// `MOTOR_TIM1_MAPPING`, `MOTOR_IN1_CH`, `MOTOR_IN2_CH`, `STAT_LED`) ===

include!(concat!(env!("OUT_DIR"), "/board_pins.rs"));

// The break wake (providers/break_wake) is TIM2's TI1 on the bus pin.
const _: () = assert!(BREAK_TIM2_MAPPING.ch1_pin() as u8 == BUS_USART_MAPPING.tx_pin() as u8);

pub const MOTOR_IN1_PIN: Pin = tim1_channel_pin(MOTOR_TIM1_MAPPING, MOTOR_IN1_CH);
pub const MOTOR_IN2_PIN: Pin = tim1_channel_pin(MOTOR_TIM1_MAPPING, MOTOR_IN2_CH);
pub const MOTOR_PWM_FREQ_HZ: u32 = 20_000;
/// The compare that starts the injected group (the low-side tap, then the
/// shunt), whose end is the kernel tick. CH4's output is never enabled, so
/// its pin stays a GPIO (the STAT lamp's on the dev board).
pub const LOW_TAP_TRIGGER_CH: timer::Channel = timer::Channel::CH4;
pub const LOW_TAP_TRIGGER: adc::Jextsel = adc::Jextsel::TIM1_CC4;

const fn tim1_channel_pin(m: Tim1Mapping, c: timer::Channel) -> Pin {
    match c {
        timer::Channel::CH1 => m.ch1_pin(),
        timer::Channel::CH2 => m.ch2_pin(),
        timer::Channel::CH3 => m.ch3_pin(),
        timer::Channel::CH4 => m.ch4_pin(),
    }
}

// === ADC ===

// Apertures at ADCCLK 24 MHz. TCONV = aperture + 12.5, so 13.5 cycles puts
// every scanned channel at 1.083 us, fS 0.92 MHz. That is the binding
// constraint: V006 datasheet Table 3-23 allows VDD down to 2.4 V only while
// fS stays at or under 1 MHz, and this board's MCU rail is 3.3 V. Above the
// line the part wants 4.5 V. 13.5 cycles also clears every source impedance
// here by a wide margin (RAIN table: 3.5 cycles already holds under 1.5 kOhm,
// 7.5 under 3 kOhm), which is free once the rate ceiling sets the aperture.
//
// The aperture width does not trade against rest current noise at 24 MHz:
// a 562 ns aperture holds the phase-locked part to 0.76 counts against 0.68
// for 146 ns. At 48 MHz the same widening (73 to 865 ns) took it from 0.42
// to 5.11, bus activity coupling into the amplifier output. No RC sits at
// the amplifier output pin to absorb that coupling.

/// OPA output, low-Z.
pub const ADC_SHUNT_SAMPLE_TIME: adc::SampleTime = adc::SampleTime::CYCLES15;
/// Motor-terminal dividers, under 3 kOhm with reservoir caps.
pub const ADC_TERMINAL_SAMPLE_TIME: adc::SampleTime = adc::SampleTime::CYCLES15;
/// Cap-backed board taps (pot, rail, NTC).
pub const ADC_RESERVOIR_SAMPLE_TIME: adc::SampleTime = adc::SampleTime::CYCLES15;
/// The 1.2 V reference, read alone at boot and never scanned: behind another
/// channel its reading follows that channel's code. 239.5 cycles, the
/// longest aperture (RM sec 9.3.4), one conversion 252 ADCCLK = 10.5 us.
pub const ADC_VREF_SAMPLE_TIME: adc::SampleTime = adc::SampleTime::CYCLES241;

/// ADC channels available as board-configurable sensor inputs on the V006F8P6.
/// A0 (PA2) doubles as an OPA positive-input route (PSEL=00), so a board
/// gets it as a sensor only with the amplifier's input elsewhere
/// (`BoardWiring::assert_valid`).
#[derive(Copy, Clone)]
#[repr(u8)]
pub enum AnalogChannel {
    A0,
    A1,
    A2,
    A3,
    A4,
    A5,
    A6,
    A7,
}

impl AnalogChannel {
    pub const fn channel(self) -> adc::Channel {
        match self {
            Self::A0 => adc::Channel::IN0,
            Self::A1 => adc::Channel::IN1,
            Self::A2 => adc::Channel::IN2,
            Self::A3 => adc::Channel::IN3,
            Self::A4 => adc::Channel::IN4,
            Self::A5 => adc::Channel::IN5,
            Self::A6 => adc::Channel::IN6,
            Self::A7 => adc::Channel::IN7,
        }
    }

    pub const fn pin(self) -> Pin {
        match self {
            Self::A0 => Pin::PA2,
            Self::A1 => Pin::PA1,
            Self::A2 => Pin::PC4,
            Self::A3 => Pin::PD2,
            Self::A4 => Pin::PD3,
            Self::A5 => Pin::PD5,
            Self::A6 => Pin::PD6,
            Self::A7 => Pin::PD4,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analog_channel_pin_map_matches_v006_silicon() {
        const MAP: &[(AnalogChannel, adc::Channel, Pin)] = &[
            (AnalogChannel::A0, adc::Channel::IN0, Pin::PA2),
            (AnalogChannel::A1, adc::Channel::IN1, Pin::PA1),
            (AnalogChannel::A2, adc::Channel::IN2, Pin::PC4),
            (AnalogChannel::A3, adc::Channel::IN3, Pin::PD2),
            (AnalogChannel::A4, adc::Channel::IN4, Pin::PD3),
            (AnalogChannel::A5, adc::Channel::IN5, Pin::PD5),
            (AnalogChannel::A6, adc::Channel::IN6, Pin::PD6),
            (AnalogChannel::A7, adc::Channel::IN7, Pin::PD4),
        ];

        for &(a, ch, pin) in MAP {
            assert_eq!(a.channel() as u8, ch as u8);
            assert_eq!(a.pin(), pin, "channel {} pin", ch as u8);
        }
    }
}
