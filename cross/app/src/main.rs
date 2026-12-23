#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod env;
mod host_usart;
mod laser_motor_control;
mod lidar_motor_control;
mod lidar_reader;
mod system_time;

use core::panic::PanicInfo;
use core::pin::pin;

use async_scheduler::executor::LocalExecutor;
use cortex_m_rt::entry;
use fugit::HertzU32;
use rtt_target::debug_rprintln;
#[cfg(debug_assertions)]
use rtt_target::rtt_init_print;
use stm32g0_hal::gpio::GpioExt;
#[cfg(debug_assertions)]
use stm32g0_hal::pac::DBG;
use stm32g0_hal::pac::{CorePeripherals, DMA1, Peripherals};
use stm32g0_hal::pwr::PwrExt;
use stm32g0_hal::rcc::config::{Config, Prescaler};
use stm32g0_hal::rcc::{RccExt, ResetEnable};
use stm32g0_hal::timer::TimerExt;

use firmware::error::Error;
use firmware::time::Duration;

use crate::env::Env;
use crate::lidar_motor_control::LidarMotorControl;
use crate::system_time::Ticker;

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    debug_rprintln!("{}", info);

    cortex_m::asm::bkpt();
    cortex_m::asm::udf();
}

async fn panic_if_exited<F: core::future::Future<Output: core::fmt::Debug>>(f: F) {
    panic!("future exited with {:?}", f.await)
}

#[entry]
fn main() -> ! {
    move || -> Result<(), Error> {
        #[cfg(debug_assertions)]
        rtt_init_print!(rtt_target::ChannelMode::NoBlockSkip, 4096);

        debug_rprintln!("starting");

        let cp = CorePeripherals::take().ok_or(Error::AlreadyTaken)?;
        let mut dp = Peripherals::take().ok_or(Error::AlreadyTaken)?;

        let mut pwr = dp.PWR.constrain(&mut dp.RCC);
        // Set clock to 16MHz.
        // Check I2C clock requirements (RM0444 32.4.4) before lowering.
        let clocks = Config::sysclk_hsi(Prescaler::Div1).enable_lsi();
        let mut rcc = dp.RCC.constrain(clocks, &mut pwr, &mut dp.FLASH);

        // Keep FCLK/HCLK running in Stop mode so SWD stays attached under `--features debug-stop`,
        // and enable DMA1 so SRAM stays clocked for RTT in Sleep mode (RM0444 §40.9.1,
        // https://github.com/probe-rs/probe-rs/issues/350).
        #[cfg(debug_assertions)]
        {
            DBG::enable(&mut rcc);
            dp.DBG.cr().modify(|_, w| w.dbg_stop().set_bit());
            let _ = dp.DBG.cr().read();
            DBG::disable(&mut rcc);
            DMA1::enable(&mut rcc);
        }

        let ticker = Ticker::new(cp.SYST, &rcc);

        let gpioa = dp.GPIOA.split(&mut rcc);
        let gpiob = dp.GPIOB.split(&mut rcc);
        let mut exti = dp.EXTI;

        // Set PWM cycle to 10000 Hz to reduce power noise
        let max_duty = (rcc.sysclk().to_Hz() / 10000).clamp(0, u16::MAX as u32);
        let motor_pwm = dp.TIM3.constrain().pwm(0, max_duty as u16, &mut rcc);
        let motor_control = LidarMotorControl::new(
            motor_pwm.ch1.bind_pin(gpioa.pa6),
            gpioa.pa1.into_floating_input(),
            &mut exti,
            HertzU32::Hz(1),
        );

        DMA1::enable(&mut rcc);
        DMA1::reset(&mut rcc);

        let host_usart = host_usart::HostUsart::new(
            gpiob.pb10.into_alternate(),
            gpiob.pb11.into_alternate(),
            dp.USART3,
            &dp.DMA1,
            &dp.DMAMUX,
            &mut rcc,
        );

        let laser_motor_control = laser_motor_control::LaserMotorControl::new(
            gpioa.pa8.into_push_pull_output(),
            gpioa.pa9.into_push_pull_output(),
            gpioa.pa10.into_push_pull_output(),
            gpioa.pa11.into_push_pull_output(),
            gpioa.pa0.into_floating_input(),
            dp.TIM6.constrain(),
            &mut rcc,
        );

        let mut lidar_reader = lidar_reader::LidarReader::new(
            gpioa.pa2.into_alternate(),
            gpioa.pa3.into_alternate(),
            dp.USART2,
            &mut rcc,
        );

        debug_rprintln!("entering control loop");

        let env = Env::new(ticker);
        LocalExecutor::new(&env).run([
            pin!(panic_if_exited(host_usart.task())),
            pin!(panic_if_exited(lidar_reader.task())),
            pin!(panic_if_exited(laser_motor_control.task(ticker))),
            pin!(panic_if_exited(motor_control.task(Duration::from_secs(1)))),
        ]);

        unreachable!()
    }()
    .expect("error in main");

    unreachable!()
}
