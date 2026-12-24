#[cfg(debug_assertions)]
use core::cell::Cell;
use core::cell::RefCell;

use async_scheduler::sync::mailbox::Mailbox;
use critical_section::{CriticalSection, Mutex};
use firmware::distance_queue::DistanceQueue;
use rtt_target::debug_rprintln;
use stm32g0_hal::gpio::Alternate;
use stm32g0_hal::gpio::gpioa::{PA2, PA3};
use stm32g0_hal::pac::{Interrupt, NVIC, USART2, interrupt};
use stm32g0_hal::rcc::{Rcc, ResetEnable};

use firmware::error::Error;
use firmware::time::{Duration, sleep};

use crate::host_usart::HOST_DATA_READY;

pub struct LidarReader {
    usart: USART2,
}

impl LidarReader {
    pub fn new(
        _usart_tx: PA2<Alternate<1>>,
        _usart_rx: PA3<Alternate<1>>,
        usart: USART2,
        rcc: &mut Rcc,
    ) -> Self {
        Self::init_usart(&usart, rcc);

        Self { usart }
    }

    fn init_usart(usart: &USART2, rcc: &mut Rcc) {
        // USART for communicating with LIDAR
        USART2::enable(rcc);
        USART2::reset(rcc);

        // Set 8 bit word length, no parity
        usart
            .cr1()
            .write(|w| w.m1().clear_bit().m0().clear_bit().pce().disabled());
        // Set 1 stop bit
        usart.cr2().write(|w| w.stop().stop1());
        // Set bit rate to 115200, rounded to nearest integer.
        // Assume usart_presc=1, USART running on PCLK.
        let usart_div = (rcc.pclk().to_Hz() + 115200 / 2) / 115200;
        usart.brr().write(|w| w.brr().set(usart_div as u16));
        // Enable RX FIFO with 1/2 threshold (4 bytes / ~347 us headroom before ORE).
        usart.cr1().modify(|_, w| w.fifoen().enabled());
        usart
            .cr3()
            .modify(|_, w| w.rxftie().enabled().rxftcfg().depth_1_2());
        // Enable USART and transmitter; defer receiver and IRQ until lidar config completes.
        usart.cr1().modify(|_, w| w.ue().enabled());
        usart.cr1().modify(|_, w| w.te().enabled());
    }

    fn enable_rx(usart: &USART2) {
        usart
            .icr()
            .write(|w| w.orecf().clear().fecf().clear().ncf().clear());
        usart.cr1().modify(|_, w| w.re().enabled());

        // Enable interrupts
        #[allow(unsafe_code)]
        unsafe {
            NVIC::unmask(Interrupt::USART2);
        }
    }

    fn send_lidar_command(usart: &USART2, cmd: &[u8]) {
        for b in cmd {
            while usart.isr().read().txe().is_full() {}
            usart.tdr().write(|w| w.tdr().set((*b).into()));
        }
        while usart.isr().read().tc().is_tx_not_complete() {}
    }

    fn init_lidar(usart: &USART2) {
        debug_rprintln!("set freq");
        // Set output frequency to 250 Hz (checksum = 0x5a + 0x06 + 0x03 + 0xfa + 0x00 = 0x5d).
        Self::send_lidar_command(usart, &[0x5a, 0x06, 0x03, 0xfa, 0x00, 0x5d]);
    }

    pub async fn task(&mut self) -> Result<(), Error> {
        // Allow TF-Luna to finish cold boot before configuring output frequency.
        sleep(Duration::from_millis(200)).await;
        Self::init_lidar(&self.usart);
        Self::enable_rx(&self.usart);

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

fn drain_rx_fifo(usart: &USART2, queue: &mut DistanceQueue, cs: CriticalSection) -> (bool, bool) {
    let mut pushed = false;
    let mut notify_overrun = false;

    loop {
        let isr = usart.isr().read();
        if !isr.rxne().is_data_ready() {
            break;
        }
        if isr.fe().bit_is_set() || isr.nf().bit_is_set() {
            usart.icr().write(|w| w.fecf().clear().ncf().clear());
            let _ = usart.rdr().read();
            queue.reset_parser();
            continue;
        }

        let byte = (usart.rdr().read().rdr().bits() & 0xff) as u8;
        match queue.push_byte(byte) {
            Ok(true) => pushed = true,
            Err(Error::QueueOverrun) => notify_overrun |= record_overrun(cs),
            Ok(false) | Err(_) => {}
        }
    }

    (pushed, notify_overrun)
}

#[interrupt]
fn USART2() {
    #[allow(unsafe_code)]
    let usart = unsafe { USART2::steal() };

    let isr = usart.isr().read();
    let overrun = isr.ore().bit_is_set();
    if !overrun && !isr.rxft().is_reached() {
        return;
    }
    if overrun {
        usart.icr().write(|w| w.orecf().clear());
    }

    let (pushed, notify_overrun) = critical_section::with(|cs| {
        let mut queue = DISTANCE_QUEUE.borrow_ref_mut(cs);
        if overrun {
            queue.reset_parser();
        }
        drain_rx_fifo(&usart, &mut queue, cs)
    });

    if pushed || notify_overrun {
        LIDAR_UPDATE_EVENT.post(());
    }
    if pushed {
        HOST_DATA_READY.post(());
    }
}
