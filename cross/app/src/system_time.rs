use core::cell::Cell;

use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::exception;
use critical_section::{CriticalSection, Mutex};

use stm32g0_hal::pac::{SCB, SYST};
use stm32g0_hal::rcc::Rcc;

use firmware::time::{Instant, TimerTicks};

static TICKS: Mutex<Cell<TimerTicks>> = Mutex::new(Cell::new(0));

#[derive(Clone, Copy, Debug)]
pub struct Ticker {}

impl Ticker {
    // Setup SysTick to tick at 100Hz
    pub fn new(mut syst: SYST, rcc: &Rcc) -> Self {
        syst.set_clock_source(SystClkSource::Core);
        syst.set_reload(rcc.sysclk().to_Hz() / 100 - 1);
        syst.clear_current();
        syst.enable_interrupt();
        syst.enable_counter();

        Self {}
    }

    // Read current tick count while already inside a critical section.
    pub fn ticks_in_cs(cs: CriticalSection) -> TimerTicks {
        TICKS.borrow(cs).get()
    }

    // Get current tick count.
    pub fn ticks(&self) -> TimerTicks {
        critical_section::with(Self::ticks_in_cs)
    }

    // Get current timestamp.
    #[allow(unused)]
    pub fn now(&self) -> Instant {
        let ticks = self.ticks();
        Instant::from_ticks(ticks)
    }

    // Wait for the next tick.
    // Makes sure the ticker is enabled.
    pub fn wait_for_tick(&self) {
        cortex_m::asm::wfi();
    }

    // Get sysclk ticks for precise timers
    #[allow(unsafe_code, unused)]
    pub unsafe fn systicks(cs: CriticalSection) -> u64 {
        let reload = SYST::get_reload() as u64;
        let period = reload + 1;
        let mut ticks = TICKS.borrow(cs).get();
        let pend_before = SCB::is_pendst_pending();
        let mut current = SYST::get_current() as u64;
        let pend_after = SCB::is_pendst_pending();

        if pend_after {
            if !pend_before {
                current = SYST::get_current() as u64;
            }
            if current == 0 {
                // On ARMv6-M, PENDSTSET asserts on 1 -> 0 while CVR stays 0 for one cycle
                // before reloading to RVR.
                return ticks * period + reload;
            }
            ticks = ticks.wrapping_add(1);
        }

        ticks * period + reload.saturating_sub(current)
    }
}

#[exception]
fn SysTick() {
    critical_section::with(|cs| {
        TICKS.borrow(cs).update(|ticks| ticks.wrapping_add(1));
    });
}
