//! State that several tasks share: the runtime struct, the config, the
//! calibration page (`main.rs` statics).
//!
//! Every task runs on the one thread-mode executor, and another task can
//! only run where the current one awaits. No interrupt handler touches this
//! state. So code that does not await has the state to itself, and
//! [`Shared::with`] hands out a `&mut T` only for such code: a closure,
//! which cannot await. No task keeps a reference across an await, so no two
//! references to the same state ever exist at once, which Rust requires
//! (a `&'static mut` per task, as before, broke that rule even where it
//! worked).
//!
//! The one way to get it wrong is to call `with` on the same `Shared` again
//! from inside the closure; that panics.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

/// A value shared between tasks (see the module docs).
#[repr(C)]
pub struct Shared<T> {
    value: UnsafeCell<T>,
    busy: AtomicBool,
}

// SAFETY: access only through `with`, which is never re-entered for one
// cell (checked) and never spans an await (a closure); one core, and no
// interrupt handler uses it.
unsafe impl<T: Send> Sync for Shared<T> {}

impl<T> Shared<T> {
    pub const fn new(value: T) -> Self {
        Self { value: UnsafeCell::new(value), busy: AtomicBool::new(false) }
    }

    /// Exclusive access for one synchronous step.
    ///
    /// Panics if called again for the same cell from inside `f`.
    ///
    /// The busy flag is a plain load and store, not a read-modify-write
    /// with barriers: it only catches re-entry on the one thread (no
    /// interrupt handler and no other core touches a `Shared`), so no
    /// ordering against other memory is needed. On thumbv7m the atomic
    /// `swap` (LDREXB/STREXB loop) and the Acquire/Release barriers (DMB)
    /// cost about 16 bytes at each of the ~190 inlined call sites.
    #[cfg(not(test))]
    #[inline(always)]
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        if self.busy.load(Ordering::Relaxed) {
            reentered();
        }
        self.busy.store(true, Ordering::Relaxed);
        // SAFETY: not re-entered (above); see the module docs.
        let r = f(unsafe { &mut *self.value.get() });
        self.busy.store(false, Ordering::Relaxed);
        r
    }

    /// The host tests' `with`: the test harness runs tests on several
    /// threads, and two tests that reach the same static cell (a report,
    /// the bank status) at once would otherwise take each other's step for
    /// a re-entry. Another thread's step is waited for; a re-entry on this
    /// thread still panics.
    #[cfg(test)]
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        std::thread_local! {
            static HELD: core::cell::RefCell<std::vec::Vec<usize>> = const { core::cell::RefCell::new(std::vec::Vec::new()) };
        }
        struct Release<'a>(&'a AtomicBool, usize);
        impl Drop for Release<'_> {
            fn drop(&mut self) {
                HELD.with(|h| h.borrow_mut().retain(|c| *c != self.1));
                self.0.store(false, Ordering::Release);
            }
        }
        let cell = self as *const Self as usize;
        if HELD.with(|h| h.borrow().contains(&cell)) {
            reentered();
        }
        while self.busy.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            std::thread::yield_now();
        }
        HELD.with(|h| h.borrow_mut().push(cell));
        let _release = Release(&self.busy, cell);
        // SAFETY: `busy` held by this thread, not re-entered (above).
        f(unsafe { &mut *self.value.get() })
    }

    /// A copy of the value.
    pub fn get(&self) -> T
    where
        T: Copy,
    {
        self.with(|v| *v)
    }

    /// Replaces the value.
    pub fn set(&self, value: T) {
        self.with(|v| *v = value)
    }
}

/// The re-entry panic, out of line: one copy instead of one per call site.
#[cold]
#[inline(never)]
fn reentered() -> ! {
    panic!("Shared::with re-entered")
}

/// Plain C-layout data: any byte pattern is a valid value, no padding
/// (`config::types` packed structs, byte arrays).
///
/// # Safety
/// Only for such types.
pub unsafe trait Plain: Sized {}

unsafe impl Plain for crate::config::types::BmsRuntimeState {}
unsafe impl Plain for crate::config::types::BmsConfig {}
unsafe impl<const N: usize> Plain for [u8; N] {}

/// The bytes of a plain value, for code that works on C offsets.
pub fn bytes<T: Plain>(v: &T) -> &[u8] {
    // SAFETY: `Plain`.
    unsafe { core::slice::from_raw_parts(v as *const T as *const u8, core::mem::size_of::<T>()) }
}

/// The bytes of a plain value, writable.
pub fn bytes_mut<T: Plain>(v: &mut T) -> &mut [u8] {
    // SAFETY: `Plain`: every byte pattern is a valid `T`.
    unsafe { core::slice::from_raw_parts_mut(v as *mut T as *mut u8, core::mem::size_of::<T>()) }
}

/// A plain value with every byte zero.
pub const fn zeroed<T: Plain>() -> T {
    // SAFETY: `Plain`: all zeros is a valid `T`.
    unsafe { core::mem::zeroed() }
}

/// A plain value from its bytes (memory order). Panics unless `b` is
/// exactly `size_of::<T>()` long.
pub fn from_bytes<T: Plain>(b: &[u8]) -> T {
    let mut v = zeroed::<T>();
    bytes_mut(&mut v).copy_from_slice(b);
    v
}

/// A future whose `poll` is never inlined into the caller's.
///
/// An `async fn` called from several places gets its whole state machine
/// inlined into each caller's poll (with fat LTO the optimizer sees one
/// type and many call sites, and inlines anyway at opt-level "s"). Wrapped,
/// there is one copy, called. For async helpers with several callers that
/// are not in a hot path (the EEPROM writes, the RTC). Behaviour is the
/// same: the same future, polled at the same points.
pub struct NoInline<F>(pub F);

impl<F: core::future::Future> core::future::Future for NoInline<F> {
    type Output = F::Output;

    #[inline(never)]
    fn poll(self: core::pin::Pin<&mut Self>, cx: &mut core::task::Context<'_>) -> core::task::Poll<F::Output> {
        // SAFETY: structural pinning: `F` is never moved out of `self`.
        unsafe { self.map_unchecked_mut(|s| &mut s.0) }.poll(cx)
    }
}

/// The host tests that set or check a process-wide static hold this: the
/// test harness runs tests on several threads, and a flag, a report or a
/// setting written by one test between another's write and its check
/// fails that one now and then (found 2026-12-06: a BMS pass taking
/// `discharge_counter::CLEAR_REQ` from its test, a 0x1800 write ending
/// the LCD's protocol query of `lcd_protocol_query`). One lock for all of
/// them, taken once per test (it does not nest).
#[cfg(test)]
pub fn test_statics() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two threads on one cell wait for each other (the host tests run in
    /// parallel); only a re-entry on one thread panics.
    #[test]
    fn threads_wait_for_each_other() {
        static S: Shared<u64> = Shared::new(0);
        let threads: std::vec::Vec<_> = (0..4)
            .map(|_| std::thread::spawn(|| for _ in 0..10_000 { S.with(|v| *v += 1) }))
            .collect();
        for t in threads {
            t.join().unwrap();
        }
        assert_eq!(S.get(), 40_000);
    }

    #[test]
    fn with_get_set() {
        let s = Shared::new(1u32);
        s.with(|v| *v += 1);
        assert_eq!(s.get(), 2);
        s.set(7);
        assert_eq!(s.with(|v| *v), 7);
        // Different cells nest.
        let t = Shared::new(0u8);
        s.with(|a| t.with(|b| *b = *a as u8));
        assert_eq!(t.get(), 7);
    }

    #[test]
    #[should_panic(expected = "re-entered")]
    fn reentry_panics() {
        let s = Shared::new(0u32);
        s.with(|_| s.with(|_| ()));
    }
}
