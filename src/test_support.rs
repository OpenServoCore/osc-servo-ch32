//! Test access to the whole control table.

use osc_servo_core::{ControlTable, ControlTableCell};

/// The whole table, borrowed through `as_ptr` for the length of `f`. Sound
/// in a test: the run is single-threaded and nothing else touches the table
/// while `f` runs.
pub(crate) trait WholeTable {
    fn with_table<R>(&self, f: impl FnOnce(&ControlTable) -> R) -> R;
    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R;
}

impl WholeTable for ControlTableCell {
    fn with_table<R>(&self, f: impl FnOnce(&ControlTable) -> R) -> R {
        // SAFETY: see the trait doc.
        f(unsafe { &*self.as_ptr() })
    }

    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R {
        // SAFETY: see the trait doc.
        f(unsafe { &mut *self.as_ptr() })
    }
}
