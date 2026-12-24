use core::cell::RefCell;

use critical_section::Mutex;
use embedded_hal::digital::InputPin;
use firmware::error::Error;
use firmware::time::{Duration, sleep};
use rtt_target::debug_rprintln;
use stm32g0_hal::gpio::gpioa::{PA0, PA8, PA9, PA10, PA11};
use stm32g0_hal::gpio::{Floating, Input, Output, OutputGroup, PushPull};
use stm32g0_hal::pac::{GPIOA, Interrupt, NVIC, RCC, TIM6, interrupt};
use stm32g0_hal::rcc::Rcc;
use stm32g0_hal::timer::{BasicTimEvent, Counter, Timer};

use crate::system_time::Ticker;

#[derive(Debug)]
pub struct LaserMotorControl {}

impl LaserMotorControl {
    pub fn new(
        phase1: PA8<Output<PushPull>>,
        phase2: PA9<Output<PushPull>>,
        phase3: PA10<Output<PushPull>>,
        phase4: PA11<Output<PushPull>>,
        mut sensor: PA0<Input<Floating>>,
        timer: Timer<TIM6>,
        rcc: &mut Rcc,
    ) -> Result<Self, Error> {
        let mut motor = StepperMotor::new(StepperBus::new((phase1, phase2, phase3, phase4)));

        // Make timer tick at 1MHz, so we can use precise timing.
        let prescaler = rcc.tim_pclk().to_Hz() / 1_000_000;
        assert!(prescaler >= 1, "TIMPCLK must be at least 1 MHz");
        // Trigger an interrupt every two milliseconds (ARR is 0-indexed: 0..=1999).
        let mut counter = timer.upcounter(prescaler as u16 - 1, 2000 - 1, rcc);
        counter.start();

        // Reset motor to zero position with a bounded step limit.
        let mut steps = 0;
        while sensor.is_low().expect("Laser position read failed") {
            if steps >= HOMING_MAX_STEPS {
                motor.power_off();
                counter.stop();
                return Err(Error::HomingTimeout);
            }
            motor.move_backward();
            steps += 1;
            while !counter.is_pending(BasicTimEvent::Update) {}
            counter.unpend(BasicTimEvent::Update);
        }

        motor.power_off();
        counter.stop();
        counter.unpend(BasicTimEvent::Update);
        counter.listen(BasicTimEvent::Update);

        critical_section::with(|cs| {
            let mut borrow = STATE.borrow_ref_mut(cs);
            *borrow = Some(StepperData {
                motor,
                timer: counter,
                current_position: 0,
                target_position: 0,
            });
        });

        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::TIM6_DAC_LPTIM1);
        }

        Ok(Self {})
    }

    // TODO: this function should get a fractional value
    pub fn set_target_position(&self, position: i32) {
        let position = position.rem_euclid(TOTAL_STEPS);
        debug_rprintln!("Setting target position to {}", position);
        critical_section::with(|cs| {
            let mut borrow = STATE.borrow_ref_mut(cs);
            let state = borrow.as_mut().expect("StepperData not initialized");
            state.target_position = position;
            state.timer.start();
        });
    }

    // TODO: temporary task to move laser here and there.
    pub async fn task(&self, ticker: Ticker) -> Result<(), Error> {
        loop {
            let ticks = ticker.ticks();
            let position = (ticks % TOTAL_STEPS as u64) as i32;
            self.set_target_position(position);

            sleep(Duration::from_secs(5)).await;
        }
    }
}

/// Number of total steps for a full rotation of the stepper motor.
const TOTAL_STEPS: i32 = 2048;
/// Maximum homing steps before assuming the optical sensor failed or is blocked.
const HOMING_MAX_STEPS: i32 = TOTAL_STEPS + 64;

/// Stops `TIM6` and drives all stepper phase pins (`PA8..PA11`) low without borrowing `STATE`.
///
/// Intended for panic shutdown after interrupts are disabled.
#[allow(dead_code, unsafe_code)]
pub fn emergency_stop() {
    let rcc = unsafe { RCC::steal() };
    if rcc.apbenr1().read().tim6en().bit_is_set() {
        let tim6 = unsafe { TIM6::steal() };
        tim6.cr1().modify(|_, w| w.cen().disabled());
    }
    if rcc.iopenr().read().gpioaen().bit_is_set() {
        let gpioa = unsafe { GPIOA::steal() };
        gpioa
            .bsrr()
            .write(|w| w.br8().reset().br9().reset().br10().reset().br11().reset());
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Phase {
    Phase1,
    Phase2,
    Phase3,
    Phase4,
}

impl Phase {
    fn next(self) -> Self {
        match self {
            Phase::Phase1 => Phase::Phase2,
            Phase::Phase2 => Phase::Phase3,
            Phase::Phase3 => Phase::Phase4,
            Phase::Phase4 => Phase::Phase1,
        }
    }

    fn prev(self) -> Self {
        match self {
            Phase::Phase1 => Phase::Phase4,
            Phase::Phase2 => Phase::Phase1,
            Phase::Phase3 => Phase::Phase2,
            Phase::Phase4 => Phase::Phase3,
        }
    }
}

type StepperBus = OutputGroup<(
    PA8<Output<PushPull>>,
    PA9<Output<PushPull>>,
    PA10<Output<PushPull>>,
    PA11<Output<PushPull>>,
)>;

#[derive(Debug)]
struct StepperMotor {
    bus: StepperBus,
    current_phase: Phase,
}

impl StepperMotor {
    fn new(bus: StepperBus) -> Self {
        Self {
            bus,
            current_phase: Phase::Phase1,
        }
    }

    fn move_forward(&mut self) {
        self.current_phase = self.current_phase.next();
        self.update_phases();
    }

    fn move_backward(&mut self) {
        self.current_phase = self.current_phase.prev();
        self.update_phases();
    }

    fn update_phases(&mut self) {
        let bits = match self.current_phase {
            Phase::Phase1 => 0b0001,
            Phase::Phase2 => 0b0010,
            Phase::Phase3 => 0b0100,
            Phase::Phase4 => 0b1000,
        };
        self.bus.set_bits(bits);
    }

    fn power_off(&mut self) {
        self.bus.set_all_low();
    }
}

#[derive(Debug)]
struct StepperData {
    motor: StepperMotor,
    timer: Counter<TIM6>,
    current_position: i32,
    target_position: i32,
}

impl StepperData {
    fn distance_forward(&self) -> i32 {
        let distance = self.target_position - self.current_position;
        if distance >= 0 {
            distance
        } else {
            TOTAL_STEPS + distance
        }
    }

    fn distance_backward(&self) -> i32 {
        let distance = self.current_position - self.target_position;
        if distance >= 0 {
            distance
        } else {
            TOTAL_STEPS + distance
        }
    }
}

static STATE: Mutex<RefCell<Option<StepperData>>> = Mutex::new(RefCell::new(None));

#[interrupt]
fn TIM6_DAC_LPTIM1() {
    critical_section::with(|cs| {
        let mut borrow = STATE.borrow_ref_mut(cs);
        let Some(state) = borrow.as_mut() else {
            return;
        };

        if !state.timer.is_pending(BasicTimEvent::Update) {
            return;
        }
        state.timer.unpend(BasicTimEvent::Update);

        debug_assert!(state.current_position >= 0 && state.current_position < TOTAL_STEPS);
        debug_assert!(state.target_position >= 0 && state.target_position < TOTAL_STEPS);

        if state.current_position != state.target_position {
            if state.distance_forward() <= state.distance_backward() {
                state.motor.move_forward();
                state.current_position = (state.current_position + 1) % TOTAL_STEPS;
            } else {
                state.motor.move_backward();
                state.current_position = (state.current_position - 1 + TOTAL_STEPS) % TOTAL_STEPS;
            }
        } else {
            state.motor.power_off();
            state.timer.stop();
        }
    });
}
