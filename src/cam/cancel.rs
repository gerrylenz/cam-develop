//! Cancelling a toolpath run („Abbrechen“ on the progress card), also inside
//! a long operation: the worker thread carries the flag of its run; the
//! carving, sampling and clearing loops call [`check`], which leaves the
//! running computation by unwinding with [`Cancelled`] (no panic message).
//! The session catches it and keeps the paths made so far.

use std::cell::RefCell;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

thread_local! {
    static FLAG: RefCell<Option<Arc<AtomicBool>>> = const { RefCell::new(None) };
}

/// Unwind payload of a cancelled run.
#[derive(Debug)]
pub struct Cancelled;

/// While alive, [`check`] on this thread looks at `flag`.
pub struct Scope(Option<Arc<AtomicBool>>);

impl Drop for Scope {
    fn drop(&mut self) {
        let prev = self.0.take();
        FLAG.with(|f| *f.borrow_mut() = prev);
    }
}

/// Bind `flag` to the current thread (`None`: no cancelling here).
pub fn scope(flag: Option<Arc<AtomicBool>>) -> Scope {
    Scope(FLAG.with(|f| std::mem::replace(&mut *f.borrow_mut(), flag)))
}

/// The flag of this thread, to hand to threads it starts.
pub fn token() -> Option<Arc<AtomicBool>> {
    FLAG.with(|f| f.borrow().clone())
}

/// Cancelling was asked for this thread's run.
pub fn requested() -> bool {
    FLAG.with(|f| f.borrow().as_ref().is_some_and(|a| a.load(Ordering::Relaxed)))
}

/// Leave the running computation when cancelling was asked.
#[inline]
pub fn check() {
    if requested() {
        std::panic::resume_unwind(Box::new(Cancelled));
    }
}

/// The unwind came from [`check`].
pub fn is_cancelled(payload: &(dyn std::any::Any + Send)) -> bool {
    payload.is::<Cancelled>()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn check_unwinds_only_when_asked_and_only_on_its_thread() {
        let flag = Arc::new(AtomicBool::new(false));
        let _s = scope(Some(Arc::clone(&flag)));
        check();
        flag.store(true, Ordering::Relaxed);
        let r = std::panic::catch_unwind(check);
        assert!(r.is_err_and(|p| is_cancelled(p.as_ref())));
        // Another thread without the flag runs on.
        assert!(std::thread::spawn(|| { check(); requested() }).join().is_ok_and(|r| !r));
        drop(_s);
        assert!(!requested());
    }
}
