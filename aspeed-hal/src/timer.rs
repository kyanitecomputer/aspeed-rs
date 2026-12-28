//! Microsecond delays from timer 3 of the timer controller.

/// The registers of timer 3.
#[cfg(not(feature = "ast2600"))]
mod t3 {
    use aspeed_pac as pac;

    /// Index in the per-timer register arrays.
    const T3: usize = 2;

    pub fn count() -> u32 {
        pac::TIMER.STATUS(T3).read().VALUE()
    }

    pub fn start(from: u32) {
        pac::TIMER.RELOAD(T3).write(|w| w.set_VALUE(from));
        pac::TIMER.CTRL().modify(|w| {
            w.set_T3_EN(true);
            w.set_T3_CLK_SEL(true);
        });
    }

    pub fn stop() {
        pac::TIMER.CTRL().modify(|w| {
            w.set_T3_EN(false);
            w.set_T3_CLK_SEL(false);
        });
    }
}

/// The registers of timer 3. Control bits have one register to set and one
/// to clear them.
#[cfg(feature = "ast2600")]
mod t3 {
    use aspeed_pac as pac;

    pub fn count() -> u32 {
        pac::TIMER.T3_STATUS().read().0
    }

    pub fn start(from: u32) {
        pac::TIMER
            .T3_RELOAD()
            .write_value(pac::timer_ast2600_v1::TIMER_VALUE32(from));
        pac::TIMER.CTRL().write(|w| {
            w.set_T3_EN(true);
            w.set_T3_CLK_SEL(true);
        });
    }

    pub fn stop() {
        pac::TIMER.CTRL_CLR().write(|w| {
            w.set_T3_EN(true);
            w.set_T3_CLK_SEL(true);
        });
    }
}

/// Timer 3 free-running down from `u32::MAX` on the 1 MHz clock.
///
/// Owns timer 3 and stops it on drop, so a payload finds it quiet. Keep one
/// at a time: dropping a second one stops the counter of the first.
pub struct Delay(());

impl Delay {
    /// Start timer 3.
    pub fn new() -> Self {
        t3::start(u32::MAX);
        Delay(())
    }

    /// Current counter value; it counts down by one per microsecond.
    pub fn now(&self) -> u32 {
        t3::count()
    }

    /// Microseconds elapsed since `start`, a value of [`Delay::now`].
    pub fn elapsed_us(&self, start: u32) -> u32 {
        start.wrapping_sub(self.now())
    }

    /// Busy-wait for at least `us` microseconds.
    pub fn delay_us(&self, us: u32) {
        let us = us.min(u32::MAX - 1);
        let start = self.now();
        while self.elapsed_us(start) <= us {
            core::hint::spin_loop();
        }
    }
}

impl Default for Delay {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Delay {
    fn drop(&mut self) {
        t3::stop();
    }
}
