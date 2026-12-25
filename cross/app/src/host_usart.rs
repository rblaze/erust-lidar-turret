use core::cell::RefCell;

use async_scheduler::sync::mailbox::Mailbox;
use critical_section::Mutex;
use firmware::distance_queue::Report;
use firmware::error::Error;
use stm32g0_hal::gpio::Analog;
use stm32g0_hal::gpio::gpiob::PB11;
use stm32g0_hal::pac::{Interrupt, NVIC, USART3, interrupt};
use stm32g0_hal::rcc::Rcc;
use stm32g0_hal::usart::{Config, NoTx, Tx, TxEvent, UsartExt};

use crate::lidar_reader::DISTANCE_QUEUE;

pub struct HostUsart {}

impl HostUsart {
    pub fn new(usart_rx: PB11<Analog>, usart: USART3, rcc: &mut Rcc) -> Result<Self, Error> {
        // Swap TX/RX: breakout board has TX and RX swapped on debug connector.
        let config = Config::new(230_400).swap_tx_rx(true).rx_enabled(false);
        let (tx, _rx) = usart
            .constrain(NoTx, usart_rx, &config, rcc)
            .map_err(|_| Error::InvalidConfig)?
            .split();

        critical_section::with(|cs| {
            *HOST_TX.borrow_ref_mut(cs) = Some(tx);
        });

        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::USART3_USART4_LPUART1);
        }

        Ok(Self {})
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
        loop {
            let written = critical_section::with(|cs| {
                let mut borrow = HOST_TX.borrow_ref_mut(cs);
                let tx = borrow.as_mut().expect("HOST_TX not initialized");
                if tx.try_write(byte) {
                    true
                } else {
                    let _ = HOST_TX_READY.try_read();
                    tx.listen(TxEvent::TxEmpty);
                    false
                }
            });
            if written {
                return Ok(());
            }
            HOST_TX_READY.read().await?;
        }
    }
}

static HOST_TX: Mutex<RefCell<Option<Tx<USART3>>>> = Mutex::new(RefCell::new(None));
pub static HOST_DATA_READY: Mailbox<()> = Mailbox::new();
static HOST_TX_READY: Mailbox<()> = Mailbox::new();

#[interrupt]
fn USART3_USART4_LPUART1() {
    let notify = critical_section::with(|cs| {
        let mut borrow = HOST_TX.borrow_ref_mut(cs);
        let Some(tx) = borrow.as_mut() else {
            return false;
        };
        if tx.is_listening(TxEvent::TxEmpty) && tx.is_pending(TxEvent::TxEmpty) {
            tx.unlisten(TxEvent::TxEmpty);
            true
        } else {
            false
        }
    });

    if notify {
        HOST_TX_READY.post(());
    }
}
