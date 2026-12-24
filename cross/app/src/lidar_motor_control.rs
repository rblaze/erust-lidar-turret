use async_scheduler::sync::mailbox::Mailbox;
use embedded_hal::pwm::SetDutyCycle;
use firmware::types::EventWaiter;
use fugit::HertzU64;
use stm32g0_hal::exti::{Event, ExtiExt};
use stm32g0_hal::gpio::gpioa::{PA1, PA6};
use stm32g0_hal::gpio::{Analog, Floating, Input, SignalEdge};
use stm32g0_hal::pac::{EXTI, GPIOA, Interrupt, NVIC, RCC, TIM3, interrupt};
use stm32g0_hal::timer::{Channel1, PwmPin};

use firmware::error::Error;
use firmware::time::{Duration, Instant, sleep};

use crate::host_usart::HOST_DATA_READY;
use crate::lidar_reader::{DISTANCE_QUEUE, LIDAR_UPDATE_EVENT};
use crate::system_time::Ticker;

pub type MotorPwmPin = PwmPin<TIM3, Channel1, PA6<Analog>>;

pub struct LidarMotorControl {
    motor_pin: MotorPwmPin,
    target_interval: Duration,
}

impl LidarMotorControl {
    pub fn new(
        motor_pin: MotorPwmPin,
        mark_pin: PA1<Input<Floating>>,
        exti: &mut EXTI,
        target_freq: HertzU64,
    ) -> Self {
        Self::init_speed_timer(mark_pin, exti);

        Self {
            motor_pin,
            target_interval: target_freq.to_duration(),
        }
    }

    fn init_speed_timer(mut mark_pin: PA1<Input<Floating>>, exti: &mut EXTI) {
        mark_pin.make_interrupt_source(exti);
        mark_pin.trigger_on_edge(SignalEdge::Falling, exti);
        exti.listen(Event::Gpio1);

        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::EXTI0_1);
        }
    }

    pub async fn task(mut self, initial_delay: Duration) -> Result<(), Error> {
        let duty = self.motor_pin.max_duty_cycle() / 2;
        self.motor_pin.set_duty_cycle(duty)?;

        // Let motor spin up
        sleep(initial_delay).await;

        firmware::cav_motor_control::CavMotorControl::new(
            self.target_interval,
            duty,
            MarkWaiter {},
            self.motor_pin,
        )
        .run()
        .await
    }
}

/// Disables `TIM3` channel 1 PWM and drives `PA6` low during panic shutdown.
#[allow(unsafe_code)]
pub fn emergency_stop() {
    let rcc = unsafe { RCC::steal() };
    if rcc.apbenr1().read().tim3en().bit_is_set() {
        let tim3 = unsafe { TIM3::steal() };
        tim3.ccer().modify(|_, w| w.cc1e().disabled());
        tim3.cr1().modify(|_, w| w.cen().disabled());
    }
    if rcc.iopenr().read().gpioaen().bit_is_set() {
        let gpioa = unsafe { GPIOA::steal() };
        gpioa.bsrr().write(|w| w.br6().reset());
        gpioa.moder().modify(|_, w| w.mode6().output());
    }
}

struct MarkWaiter {}

impl EventWaiter for MarkWaiter {
    fn drain(&self) {
        let _ = WHEEL_MARK.try_read();
    }

    async fn wait(&self) -> Instant {
        WHEEL_MARK.read().await.expect("mark wait failed")
    }
}

static WHEEL_MARK: Mailbox<Instant> = Mailbox::new();

#[interrupt]
fn EXTI0_1() {
    #[allow(unsafe_code)]
    let mut exti = unsafe { EXTI::steal() };

    if exti.is_pending(Event::Gpio1, SignalEdge::Falling) {
        exti.unpend(Event::Gpio1);
        let now = critical_section::with(|cs| {
            DISTANCE_QUEUE.borrow_ref_mut(cs).set_zero_mark();
            Instant::from_ticks(Ticker::ticks_in_cs(cs))
        });
        WHEEL_MARK.post(now);
        HOST_DATA_READY.post(());
        LIDAR_UPDATE_EVENT.post(());
    }
}
