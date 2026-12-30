//! Logging with the crates that the features select: `log`, `defmt`, both or none.

use core::fmt::{self, Debug, Display};

macro_rules! log_with {
    ($level:ident, $format:literal $(, $arg:expr)* $(,)?) => {{
        #[cfg(feature = "log")]
        ::log::$level!($format $(, $arg)*);
        #[cfg(feature = "defmt")]
        ::defmt::$level!($format $(, $arg)*);
        #[cfg(not(any(feature = "log", feature = "defmt")))]
        {
            $(let _ = &$arg;)*
        }
    }};
}

macro_rules! debug {
    ($($arg:tt)*) => { log_with!(debug, $($arg)*) };
}

macro_rules! info {
    ($($arg:tt)*) => { log_with!(info, $($arg)*) };
}

macro_rules! warn {
    ($($arg:tt)*) => { log_with!(warn, $($arg)*) };
}

macro_rules! error {
    ($($arg:tt)*) => { log_with!(error, $($arg)*) };
}

/// Shows a value's `Debug` output with hexadecimal numbers. It need not support `defmt`, which not every SPI error does.
pub(crate) struct Hex<T>(pub T);

impl<T: Debug> Display for Hex<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02X?}", self.0)
    }
}

/// Collects what the current thread logs, which with the usual test runner is one test.
#[cfg(all(test, feature = "log"))]
pub(crate) mod capture {
    use std::{cell::RefCell, string::String, string::ToString, thread_local, vec::Vec};

    thread_local! {
        static LINES: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
    }

    struct Logger;

    impl log::Log for Logger {
        fn enabled(&self, _: &log::Metadata<'_>) -> bool {
            true
        }

        fn log(&self, record: &log::Record<'_>) {
            LINES.with_borrow_mut(|lines| lines.push(record.args().to_string()));
        }

        fn flush(&self) {}
    }

    pub fn start() {
        // Fails if another test has done it
        let _ = log::set_logger(&Logger);
        log::set_max_level(log::LevelFilter::Info);
        take();
    }

    /// What was logged since the last call.
    pub fn take() -> Vec<String> {
        LINES.take()
    }
}

#[cfg(feature = "defmt")]
impl<T: Debug> defmt::Format for Hex<T> {
    fn format(&self, f: defmt::Formatter<'_>) {
        defmt::write!(f, "{}", defmt::Display2Format(self));
    }
}
