use async_scheduler::sync::mailbox::Mailbox;
use firmware::distance_queue::Report;
use firmware::error::Error;
use stm32g0_hal::gpio::Alternate;
use stm32g0_hal::gpio::gpiob::{PB10, PB11};
use stm32g0_hal::pac::{Interrupt, NVIC, USART3, interrupt};
use stm32g0_hal::rcc::{Rcc, ResetEnable};

use crate::lidar_reader::DISTANCE_QUEUE;

pub struct HostUsart {
    usart: USART3,
}

impl HostUsart {
    pub fn new(
        _usart_tx: PB10<Alternate<4>>,
        _usart_rx: PB11<Alternate<4>>,
        usart: USART3,
        rcc: &mut Rcc,
    ) -> Self {
        Self::init_usart(&usart, rcc);

        Self { usart }
    }

    fn init_usart(usart: &USART3, rcc: &mut Rcc) {
        // USART for host communication
        USART3::enable(rcc);
        USART3::reset(rcc);

        // Set 8 bit word length, no parity
        usart
            .cr1()
            .write(|w| w.m1().clear_bit().m0().clear_bit().pce().disabled());
        // Set 1 stop bit
        usart.cr2().write(|w| w.stop().stop1());
        // Set bit rate to 230400, rounded to nearest integer.
        // Assume usart_presc=1, USART running on PCLK.
        let usart_div = (rcc.pclk().to_Hz() + 230400 / 2) / 230400;
        usart.brr().write(|w| w.brr().set(usart_div as u16));
        // Swap TX/RX - breakout board has TX and RX swapped on debug connector.
        usart.cr2().modify(|_, w| w.swap().set_bit());
        // Enable USART
        usart.cr1().modify(|_, w| w.ue().enabled());
        // Enable transmitter.
        usart.cr1().modify(|_, w| w.te().enabled());

        // Enable interrupts
        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::USART3_USART4_LPUART1);
        }
    }

    pub async fn task(&self) -> Result<(), Error> {
        loop {
            while let Some(report) =
                critical_section::with(|cs| DISTANCE_QUEUE.borrow_ref_mut(cs).read_for_host_usart())
            {
                let value = match report {
                    Report::Value(value) => value,
                    Report::ZeroMark => 0xFFFF,
                    Report::Unreliable => 0x0000,
                };
                self.write(value).await?;
            }

            HOST_DATA_READY.read().await?;
        }
    }

    async fn write(&self, value: u16) -> Result<(), Error> {
        for byte in value.to_le_bytes() {
            self.write_byte(byte).await?;
        }
        Ok(())
    }

    async fn write_byte(&self, byte: u8) -> Result<(), Error> {
        let wait_for_txe = critical_section::with(|_| {
            if self.usart.isr().read().txe().is_full() {
                let _ = HOST_TX_READY.try_read();
                self.usart.cr1().modify(|_, w| w.txeie().enabled());
                true
            } else {
                false
            }
        });

        if wait_for_txe {
            HOST_TX_READY.read().await?;
        }

        self.usart.tdr().write(|w| w.tdr().set(byte.into()));
        Ok(())
    }
}

pub static HOST_DATA_READY: Mailbox<()> = Mailbox::new();
static HOST_TX_READY: Mailbox<()> = Mailbox::new();

#[interrupt]
fn USART3_USART4_LPUART1() {
    #[allow(unsafe_code)]
    let usart = unsafe { USART3::steal() };

    if usart.cr1().read().txeie().is_enabled() && usart.isr().read().txe().is_not_full() {
        usart.cr1().modify(|_, w| w.txeie().disabled());
        HOST_TX_READY.post(());
    }
}
