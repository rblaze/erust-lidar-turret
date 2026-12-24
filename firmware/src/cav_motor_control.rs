use embedded_hal::pwm::SetDutyCycle;
use rtt_target::debug_rprintln;

use crate::error::Error;
use crate::time::{Duration, Instant, timeout};
use crate::types::EventWaiter;

fn bump_duty_for_stall(duty: u16, max_duty: u16) -> u16 {
    let step = (max_duty / 10).max(1);
    duty.saturating_add(step).min(max_duty)
}

fn get_next_duty(
    duty: u16,
    actual_interval: Duration,
    desired_interval: Duration,
    min_duty: u16,
    max_duty: u16,
) -> u16 {
    let actual = actual_interval.as_ticks();
    let desired = desired_interval.as_ticks();
    if desired == 0 {
        return duty.clamp(min_duty, max_duty);
    }

    // Clamp ratio actual / desired to [0.95, 1.05] in fixed-point (scale = 1000).
    let ratio_milli = ((actual.saturating_mul(1000) + desired / 2) / desired).clamp(950, 1050);
    let mut next = (u64::from(duty) * ratio_milli + 500) / 1000;
    // Guarantee upward progress at max +5% clamp even for very small duty values (< 10).
    if ratio_milli == 1050 && next == u64::from(duty) {
        next += 1;
    }
    (next as u16).clamp(min_duty, max_duty)
}

#[derive(Debug)]
pub struct CavMotorControl<SpeedControl, Mark> {
    desired_interval: Duration,
    stall_timeout: Duration,
    min_duty: u16,
    max_duty: u16,
    duty: u16,
    full_duty_stalls: u8,
    mark: Mark,
    speed_control: SpeedControl,
}

impl<SpeedControl, Mark> CavMotorControl<SpeedControl, Mark>
where
    SpeedControl: SetDutyCycle,
    Mark: EventWaiter,
    Error: From<SpeedControl::Error>,
{
    const ROTATIONS_TO_AVERAGE: u32 = 2;
    const MAX_FULL_DUTY_STALLS: u8 = 2;

    pub fn new(
        desired_interval: Duration,
        initial_duty: u16,
        mark: Mark,
        speed_control: SpeedControl,
    ) -> Self {
        let max_duty = speed_control.max_duty_cycle();
        let min_duty = (max_duty / 20).max(1);
        Self {
            desired_interval,
            stall_timeout: desired_interval * 3,
            min_duty,
            max_duty,
            duty: initial_duty.clamp(min_duty, max_duty),
            full_duty_stalls: 0,
            mark,
            speed_control,
        }
    }

    fn handle_stall(&mut self) -> Result<(), Error> {
        if self.duty >= self.max_duty {
            self.full_duty_stalls = self.full_duty_stalls.saturating_add(1);
            if self.full_duty_stalls >= Self::MAX_FULL_DUTY_STALLS {
                debug_rprintln!("motor stall unrecoverable at full duty, stopping");
                self.duty = 0;
                self.speed_control.set_duty_cycle(0)?;
                return Err(Error::MotorStall);
            }
        } else {
            self.full_duty_stalls = 0;
            self.duty = bump_duty_for_stall(self.duty, self.max_duty);
        }
        debug_rprintln!("motor stall timeout, raising duty to {}", self.duty);
        self.speed_control.set_duty_cycle(self.duty)?;
        Ok(())
    }

    async fn acquire_mark(&mut self) -> Result<Instant, Error> {
        loop {
            if let Some(mark_time) = timeout(self.stall_timeout, self.mark.wait()).await {
                self.full_duty_stalls = 0;
                return Ok(mark_time);
            }
            self.handle_stall()?;
        }
    }

    async fn measure_end_mark(&mut self) -> Option<Instant> {
        let mut mark_time = None;
        for _ in 0..Self::ROTATIONS_TO_AVERAGE {
            // Average ROTATIONS_TO_AVERAGE marks to reduce speed-measurement jitter.
            let t = timeout(self.stall_timeout, self.mark.wait()).await?;
            self.full_duty_stalls = 0;
            mark_time = Some(t);
        }
        mark_time
    }

    pub async fn run(&mut self) -> Result<(), Error> {
        self.speed_control.set_duty_cycle(self.duty)?;
        self.mark.drain();
        let mut last_mark_time = self.acquire_mark().await?;

        loop {
            let Some(mark_time) = self.measure_end_mark().await else {
                self.handle_stall()?;
                last_mark_time = self.acquire_mark().await?;
                continue;
            };

            let Some(elapsed) = mark_time.checked_duration_since(last_mark_time) else {
                last_mark_time = mark_time;
                continue;
            };
            let actual_interval = elapsed / Self::ROTATIONS_TO_AVERAGE;

            // Clamp changes to 5% to avoid overshooting and oscillation.
            self.duty = get_next_duty(
                self.duty,
                actual_interval,
                self.desired_interval,
                self.min_duty,
                self.max_duty,
            );

            debug_rprintln!(
                "actual: {}, desired: {}, duty: {}",
                actual_interval,
                self.desired_interval,
                self.duty
            );

            self.speed_control.set_duty_cycle(self.duty)?;

            // Wait one mark before measuring again to let motor speed stabilize.
            last_mark_time = self.acquire_mark().await?;
        }
    }
}

#[cfg(test)]
mod tests {
    use core::cell::{Cell, RefCell};
    use core::convert::Infallible;
    use core::pin::pin;
    use core::sync::atomic::{AtomicBool, AtomicI64, Ordering};

    use async_scheduler::executor::{Environment, LocalExecutor};
    use async_scheduler::sync::mailbox::Mailbox;
    use embedded_hal::pwm::ErrorType;

    use crate::time::sleep;

    use super::*;

    #[test]
    fn test_duty_increase() {
        let desired_interval = Duration::from_secs(1);
        let actual_interval = Duration::from_millis(1030);
        let duty = 10000;

        let next_duty = get_next_duty(duty, actual_interval, desired_interval, 1, 20000);
        assert_eq!(next_duty, 10300);
    }

    #[test]
    fn test_duty_decrease() {
        let desired_interval = Duration::from_secs(1);
        let actual_interval = Duration::from_millis(970);
        let duty = 10000;

        let next_duty = get_next_duty(duty, actual_interval, desired_interval, 1, 20000);
        assert_eq!(next_duty, 9700);
    }

    #[test]
    fn test_duty_no_change() {
        let desired_interval = Duration::from_secs(1);
        let actual_interval = Duration::from_millis(1000);
        let duty = 10000;

        let next_duty = get_next_duty(duty, actual_interval, desired_interval, 1, 20000);
        assert_eq!(next_duty, duty);

        // A 1% change on duty = 20 is 0.2, which rounds back to 20.
        assert_eq!(
            get_next_duty(20, Duration::from_millis(1010), desired_interval, 1, 20000),
            20
        );
    }

    #[test]
    fn test_duty_clamp() {
        let desired_interval = Duration::from_secs(1);
        let actual_interval = Duration::from_millis(835);
        let duty = 10000;

        let next_duty = get_next_duty(duty, actual_interval, desired_interval, 1, 20000);
        // Duty must change by 5% max.
        assert_eq!(next_duty, 9500);
    }

    #[test]
    fn test_duty_low_value_recovers_and_respects_floor() {
        let desired = Duration::from_secs(1);
        let slow = Duration::from_millis(1500);
        let fast = Duration::from_millis(500);

        assert_eq!(get_next_duty(10, slow, desired, 1, 1000), 11);
        assert_eq!(get_next_duty(1, slow, desired, 1, 1000), 2);
        assert_eq!(get_next_duty(10, fast, desired, 10, 1000), 10);
        assert_eq!(get_next_duty(1, fast, desired, 1, 1000), 1);
    }

    #[test]
    fn test_duty_rounding_symmetry() {
        let desired = Duration::from_secs(1);
        assert_eq!(
            get_next_duty(100, Duration::from_millis(1010), desired, 1, 1000),
            101
        );
        assert_eq!(
            get_next_duty(100, Duration::from_millis(990), desired, 1, 1000),
            99
        );
    }

    #[derive(Debug, Default)]
    struct SimEnv(AtomicI64);

    impl Environment for SimEnv {
        fn wait_for_event_with_deadline(
            &self,
            event: &AtomicBool,
            tick: Option<async_scheduler::time::Instant>,
        ) {
            if !event.load(Ordering::Acquire)
                && let Some(deadline) = tick
            {
                self.0.fetch_max(deadline.ticks(), Ordering::Relaxed);
            }
        }

        fn ticks(&self) -> async_scheduler::time::Instant {
            async_scheduler::time::Instant::new(self.0.load(Ordering::Relaxed))
        }
    }

    struct MockPwm<'a> {
        max_duty: u16,
        writes: &'a RefCell<[u16; 8]>,
        count: &'a Cell<usize>,
    }

    impl ErrorType for MockPwm<'_> {
        type Error = Infallible;
    }

    impl SetDutyCycle for MockPwm<'_> {
        fn max_duty_cycle(&self) -> u16 {
            self.max_duty
        }

        fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
            let idx = self.count.get();
            if idx < 8 {
                self.writes.borrow_mut()[idx] = duty;
            }
            self.count.set(idx + 1);
            Ok(())
        }
    }

    struct MockWaiter<'a> {
        mbox: &'a Mailbox<Instant>,
        drained: &'a Cell<usize>,
    }

    impl EventWaiter for MockWaiter<'_> {
        fn drain(&self) {
            self.drained.set(self.drained.get() + 1);
            let _ = self.mbox.try_read();
        }

        async fn wait(&self) -> Instant {
            self.mbox.read().await.expect("mock mark wait failed")
        }
    }

    #[test]
    fn test_control_loop_drains_stale_mark_and_recovers_from_stall() {
        let env = SimEnv::default();
        let mbox = Mailbox::new();
        // Pre-post a stale mark from before control_loop starts.
        mbox.post(Instant::from_ticks(1));

        let drained = Cell::new(0);
        let writes = RefCell::new([0u16; 8]);
        let count = Cell::new(0);

        {
            let pwm = MockPwm {
                max_duty: 1000,
                writes: &writes,
                count: &count,
            };
            let waiter = MockWaiter {
                mbox: &mbox,
                drained: &drained,
            };

            let mut ctrl_loop = CavMotorControl::new(Duration::from_secs(1), 500, waiter, pwm);

            let ctrl = pin!(async {
                let _ = timeout(Duration::from_secs(10), ctrl_loop.run()).await;
            });

            let producer = pin!(async {
                // First real mark at 500 ms after drain discards the stale mark at 10 ms.
                sleep(Duration::from_millis(500)).await;
                mbox.post(Instant::from_ticks(50));

                // Stall for 4 s (> 3 s timeout): control_loop must raise duty from 500 to 600.
                sleep(Duration::from_secs(4)).await;
                mbox.post(Instant::from_ticks(450));

                // Resume at exact 1 s period (duty must remain 600).
                sleep(Duration::from_secs(1)).await;
                mbox.post(Instant::from_ticks(550));
                sleep(Duration::from_secs(1)).await;
                mbox.post(Instant::from_ticks(650));
            });

            LocalExecutor::new(&env).run([ctrl, producer]);
        }

        assert_eq!(drained.get(), 1);
        assert!(count.get() >= 3);
        assert_eq!(writes.borrow()[0], 500);
        assert_eq!(writes.borrow()[1], 600);
        assert_eq!(writes.borrow()[2], 600);
    }

    #[test]
    fn test_control_loop_stops_motor_on_unrecoverable_stall() {
        let env = SimEnv::default();
        let mbox = Mailbox::new();
        let drained = Cell::new(0);
        let writes = RefCell::new([0u16; 8]);
        let count = Cell::new(0);
        let mut result = Ok(());

        {
            let pwm = MockPwm {
                max_duty: 1000,
                writes: &writes,
                count: &count,
            };
            let waiter = MockWaiter {
                mbox: &mbox,
                drained: &drained,
            };
            let mut ctrl_loop = CavMotorControl::new(Duration::from_secs(1), 800, waiter, pwm);
            let ctrl = pin!(async {
                result = ctrl_loop.run().await;
            });

            LocalExecutor::new(&env).run([ctrl]);
        }

        assert_eq!(result, Err(Error::MotorStall));
        assert_eq!(count.get(), 5);
        assert_eq!(writes.borrow()[..5], [800, 900, 1000, 1000, 0]);
    }
}
