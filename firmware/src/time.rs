use core::future::Future;
use core::pin::pin;
use core::task::Poll;

use fugit::{MonotonicTimerInstant, TimerDuration};

const TIMER_FREQ: u64 = 100;

pub type TimerTicks = u64;
pub type Instant = MonotonicTimerInstant<TimerTicks, TIMER_FREQ>;
pub type Duration = TimerDuration<TimerTicks, TIMER_FREQ>;

/// Sleeps for the specified duration.
pub async fn sleep(duration: Duration) {
    let ticks = i64::try_from(duration.as_ticks()).unwrap_or(i64::MAX);
    async_scheduler::sleep(async_scheduler::time::Duration::new(ticks)).await;
}

/// Runs `future` with a timeout, returning `None` if `duration` elapses first.
///
/// Polls `future` before `sleep` on each wake so an already-ready future wins on ties.
pub async fn timeout<F: Future>(duration: Duration, future: F) -> Option<F::Output> {
    let mut future = pin!(future);
    let mut timer = pin!(sleep(duration));

    core::future::poll_fn(|cx| {
        if let Poll::Ready(val) = future.as_mut().poll(cx) {
            return Poll::Ready(Some(val));
        }
        if timer.as_mut().poll(cx).is_ready() {
            return Poll::Ready(None);
        }
        Poll::Pending
    })
    .await
}

#[cfg(test)]
mod tests {
    use core::pin::pin;
    use core::sync::atomic::{AtomicBool, AtomicI64, Ordering};

    use async_scheduler::executor::{Environment, LocalExecutor};

    use super::*;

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

    #[test]
    fn timeout_completes_before_deadline() {
        let env = SimEnv::default();
        let mut result = None;
        {
            let task = pin!(async {
                result = timeout(Duration::from_millis(500), async {
                    sleep(Duration::from_millis(100)).await;
                    42
                })
                .await;
            });
            LocalExecutor::new(&env).run([task]);
        }
        assert_eq!(result, Some(42));
        assert_eq!(env.ticks(), async_scheduler::time::Instant::new(10));
    }

    #[test]
    fn timeout_expires_when_future_is_slower() {
        let env = SimEnv::default();
        let mut result = Some(0);
        {
            let task = pin!(async {
                result = timeout(Duration::from_millis(200), async {
                    sleep(Duration::from_millis(500)).await;
                    42
                })
                .await;
            });
            LocalExecutor::new(&env).run([task]);
        }
        assert_eq!(result, None);
        assert_eq!(env.ticks(), async_scheduler::time::Instant::new(20));
    }

    #[test]
    fn timeout_prefers_ready_future_with_zero_duration() {
        let env = SimEnv::default();
        let mut result = None;
        {
            let task = pin!(async {
                result = timeout(Duration::from_ticks(0), core::future::ready(7)).await;
            });
            LocalExecutor::new(&env).run([task]);
        }
        assert_eq!(result, Some(7));
        assert_eq!(env.ticks(), async_scheduler::time::Instant::new(0));
    }
}
