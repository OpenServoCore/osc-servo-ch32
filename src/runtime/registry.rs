//! Driver registry - owns the static storage for each driver *instance*
//! and exposes typed accessors. Driver types themselves stay pure (no
//! statics, no `install`, no `get`); the registry is the only place that
//! knows which instance a driver type plays in this build.
//!
//! Adding an instance is a three-line change here (cell, install line,
//! accessor) - the driver type stays untouched.
//!
//! Each instance has its own [`SyncUnsafeCell`], so simultaneous mutable
//! access to two different instances (e.g. main loop touching `stat_led`
//! while a transport ISR touches `bus`) doesn't pass through a shared
//! `&mut Drivers` - no aliasing UB.

use core::cell::SyncUnsafeCell;

use osc_servo_drivers::bus::ServoBus;
#[cfg(stat_led)]
use osc_servo_drivers::led::Led;
use osc_servo_drivers::traits::bus::Providers;

use crate::providers::break_stamps::BreakStamps;
use crate::providers::crc::Crc;
use crate::providers::deadline::Deadline;
#[cfg(stat_led)]
use crate::providers::digital_out::DigitalOut;
#[cfg(stat_led)]
use crate::providers::monotonic::Monotonic;
use crate::providers::ring::RxRing;
use crate::providers::tx_wire::TxWire;
use crate::providers::usart_baud::UsartBaud;

#[cfg(stat_led)]
type StatLed = Led<DigitalOut, Monotonic>;

/// Bundle of the chip-side providers the `ServoBus` composite consumes
/// (driver-pattern sec 5.4). Each associated type maps to its zero-sized
/// provider impl (one per `providers/<role>.rs`).
pub struct V006Providers;

impl Providers for V006Providers {
    type Ring = RxRing;
    type Deadline = Deadline;
    type Crc = Crc;
    type Tx = TxWire;
    type Baud = UsartBaud;
    type Stamps = BreakStamps;
}

type Bus = ServoBus<V006Providers>;

/// `Bus` holds raw span pointers (zero-copy TX arms, driver-pattern sec 4.2) and
/// is therefore `!Sync`. All access is serialized: `&mut` only from the
/// transport ISRs at the bus level (which never preempt each other), and the
/// main loop reaches in only with the bus level masked. This wrapper asserts
/// that discipline so the cell can live in a `static`.
struct BusCell(SyncUnsafeCell<Option<Bus>>);
// SAFETY: see `BusCell` doc - access is serialized by PFIC priority + mask.
unsafe impl Sync for BusCell {}

struct Cells {
    #[cfg(stat_led)]
    stat_led: SyncUnsafeCell<Option<StatLed>>,
    bus: BusCell,
}

static CELLS: Cells = Cells {
    #[cfg(stat_led)]
    stat_led: SyncUnsafeCell::new(None),
    bus: BusCell(SyncUnsafeCell::new(None)),
};

pub struct Drivers;

// `SAFETY:` prose in each fn's doc comment is the project convention; the
// markdown-`# Safety`-section form clippy expects would add a one-off style
// island here. Keep the convention; allow the lint.
#[allow(clippy::missing_safety_doc)]
impl Drivers {
    /// SAFETY: bringup-only, pre-IRQ; sole writer. Must be called exactly
    /// once, after `runtime::init::bring_up_bus` has configured USART1, the
    /// CH5 ring, the CH2 break stamps, the break wake, and the SPI-CRC
    /// engine, and after the table's comms block is final (defaults
    /// seeded + saved image overlaid); `ServoBus::new` applies the
    /// effective baud to the live BRR and break-wake reload.
    ///
    /// Out of line: inlined, the bus's construction (a memcpy call) would
    /// land in `__run` beside the main loop.
    #[inline(never)]
    pub unsafe fn install() {
        #[cfg(stat_led)]
        {
            let (pin, active) = crate::cfg::chip::STAT_LED;
            // SAFETY: see fn doc.
            let stat_led = unsafe { &mut *CELLS.stat_led.get() };
            debug_assert!(stat_led.is_none(), "Drivers: stat_led already installed");
            *stat_led = Some(Led::new(
                DigitalOut::new(pin, active.inverted()),
                Monotonic,
                active,
            ));
        }

        // The table is the comms authority here - a saved image's id/baud
        // must be what the bus comes up as, not the board defaults.
        use osc_servo_abi::table::field::config::common as c;
        let t = &crate::runtime::statics::SHARED.table;
        let (id, baud, deadline_us) = (
            t.get(c::ID),
            t.get(c::BAUD_RATE_IDX),
            t.get(c::RESPONSE_DEADLINE_US),
        );

        // SAFETY: see fn doc.
        let bus = unsafe { &mut *CELLS.bus.0.get() };
        debug_assert!(bus.is_none(), "Drivers: bus already installed");
        *bus = Some(ServoBus::new(
            RxRing,
            Deadline,
            Crc,
            TxWire,
            UsartBaud,
            BreakStamps::new(),
            id,
            baud,
            deadline_us,
        ));
    }

    /// SAFETY: bringup installs `stat_led` before main loop runs; runtime
    /// access is from main-loop callers only.
    #[cfg(stat_led)]
    #[inline(always)]
    pub unsafe fn stat_led() -> &'static mut StatLed {
        // SAFETY: see fn doc.
        let cell = unsafe { &mut *CELLS.stat_led.get() };
        debug_assert!(cell.is_some(), "Drivers::stat_led() before install");
        // SAFETY: bringup ensures Some before main loop runs.
        unsafe { cell.as_mut().unwrap_unchecked() }
    }

    /// SAFETY: bringup installs `bus` before any IRQ runs; runtime `&mut`
    /// access is from the TIM2, USART1 and SysTick ISRs, all at the bus
    /// level (PFIC LOW), so same-level no-preemption serializes the
    /// composite's interior state; the kernel above them never calls in. The
    /// main loop reaches in only under `pfic::mask_bus` (see `runtime::run`).
    #[inline(always)]
    pub unsafe fn bus() -> &'static mut Bus {
        // SAFETY: see fn doc.
        let cell = unsafe { &mut *CELLS.bus.0.get() };
        debug_assert!(cell.is_some(), "Drivers::bus() before install");
        // SAFETY: bringup ensures Some before any IRQ fires.
        unsafe { cell.as_mut().unwrap_unchecked() }
    }
}
