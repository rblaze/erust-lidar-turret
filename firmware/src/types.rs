use crate::time::Instant;

pub trait EventWaiter {
    /// Discards any latched event that arrived before the wait loop started.
    fn drain(&self);

    /// Waits for the next event and returns its capture timestamp.
    #[allow(async_fn_in_trait)]
    async fn wait(&self) -> Instant;
}
