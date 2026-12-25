#[cfg(debug_assertions)]
use core::cell::Cell;
use core::cell::RefCell;

use async_scheduler::sync::mailbox::Mailbox;
use critical_section::{CriticalSection, Mutex};
use firmware::distance_queue::DistanceQueue;
use rtt_target::debug_rprintln;
use stm32g0_hal::gpio::gpioa::{PA2, PA3};
use stm32g0_hal::gpio::{Analog, Pull};
use stm32g0_hal::pac::{Interrupt, NVIC, USART2, interrupt};
use stm32g0_hal::rcc::Rcc;
use stm32g0_hal::rcc::usart::UsartClock;
use stm32g0_hal::usart::{
    Config, FifoConfig, FullUsartExt, Rx, RxEvent, RxFifoEvent, RxFifoThreshold, Tx,
};

use firmware::error::Error;
use firmware::time::{Duration, sleep};

use crate::host_usart::HOST_DATA_READY;

pub struct LidarReader {
    tx: Tx<USART2>,
}

impl LidarReader {
    pub fn new(
        usart_tx: PA2<Analog>,
        usart_rx: PA3<Analog>,
        usart: USART2,
        rcc: &mut Rcc,
    ) -> Result<Self, Error> {
        let config = Config::new(115_200).rx_enabled(false).rx_pull(Pull::PullUp);
        let fifo = FifoConfig::new().rx_threshold(RxFifoThreshold::Half);
        let (tx, rx) = usart
            .constrain_full(
                usart_tx,
                usart_rx,
                &config,
                UsartClock::Pclk,
                Some(fifo),
                rcc,
            )
            .map_err(|_| Error::InvalidConfig)?
            .split();

        critical_section::with(|cs| {
            *LIDAR_RX.borrow_ref_mut(cs) = Some(rx);
        });

        Ok(Self { tx })
    }

    fn enable_rx() {
        critical_section::with(|cs| {
            let mut borrow = LIDAR_RX.borrow_ref_mut(cs);
            let rx = borrow.as_mut().expect("LIDAR_RX not initialized");
            rx.clear_errors();
            rx.listen_fifo(RxFifoEvent::Threshold);
            rx.enable();
        });

        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::USART2);
        }
    }

    pub async fn task(&mut self) -> Result<(), Error> {
        // Allow TF-Luna to finish cold boot before configuring output frequency.
        sleep(Duration::from_millis(200)).await;
        debug_rprintln!("set freq");
        // Set output frequency to 250 Hz (checksum = 0x5a + 0x06 + 0x03 + 0xfa + 0x00 = 0x5d).
        self.tx.write_all(&[0x5a, 0x06, 0x03, 0xfa, 0x00, 0x5d]);
        self.tx.flush();
        Self::enable_rx();

        loop {
            let overruns = critical_section::with(|cs| {
                let mut queue = DISTANCE_QUEUE.borrow_ref_mut(cs);
                while queue.read_for_lidar().is_some() {
                    // TODO: use lidar data
                }
                take_overruns(cs)
            });
            if overruns > 0 {
                debug_rprintln!("lidar distance queue overruns: {}", overruns);
            }

            LIDAR_UPDATE_EVENT.read().await?;
        }
    }
}

static LIDAR_RX: Mutex<RefCell<Option<Rx<USART2>>>> = Mutex::new(RefCell::new(None));
pub static DISTANCE_QUEUE: Mutex<RefCell<DistanceQueue>> =
    Mutex::new(RefCell::new(DistanceQueue::new()));
pub static LIDAR_UPDATE_EVENT: Mailbox<()> = Mailbox::new();
#[cfg(debug_assertions)]
static QUEUE_OVERRUNS: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

#[cfg(debug_assertions)]
fn record_overrun(cs: CriticalSection) -> bool {
    let count = QUEUE_OVERRUNS.borrow(cs).get().wrapping_add(1);
    QUEUE_OVERRUNS.borrow(cs).set(count);
    count.is_multiple_of(64)
}

#[cfg(not(debug_assertions))]
fn record_overrun(_cs: CriticalSection) -> bool {
    false
}

#[cfg(debug_assertions)]
fn take_overruns(cs: CriticalSection) -> u32 {
    QUEUE_OVERRUNS.borrow(cs).replace(0)
}

#[cfg(not(debug_assertions))]
fn take_overruns(_cs: CriticalSection) -> u32 {
    0
}

fn drain_rx_fifo(
    rx: &mut Rx<USART2>,
    queue: &mut DistanceQueue,
    cs: CriticalSection,
) -> (bool, bool) {
    let mut pushed = false;
    let mut notify_overrun = false;

    loop {
        match rx.try_read() {
            Ok(Some(byte)) => match queue.push_byte(byte) {
                Ok(true) => pushed = true,
                Err(Error::QueueOverrun) => notify_overrun |= record_overrun(cs),
                Ok(false) | Err(_) => {}
            },
            Ok(None) => break,
            Err(_) => queue.reset_parser(),
        }
    }

    (pushed, notify_overrun)
}

#[interrupt]
fn USART2() {
    let (pushed, notify_overrun) = critical_section::with(|cs| {
        let mut rx_borrow = LIDAR_RX.borrow_ref_mut(cs);
        let Some(rx) = rx_borrow.as_mut() else {
            return (false, false);
        };
        if !rx.is_fifo_pending(RxFifoEvent::Threshold) && !rx.is_pending(RxEvent::Error) {
            return (false, false);
        }
        let mut queue = DISTANCE_QUEUE.borrow_ref_mut(cs);
        drain_rx_fifo(rx, &mut queue, cs)
    });

    if pushed || notify_overrun {
        LIDAR_UPDATE_EVENT.post(());
    }
    if pushed {
        HOST_DATA_READY.post(());
    }
}
