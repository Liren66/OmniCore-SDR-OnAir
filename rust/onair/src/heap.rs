// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use core::alloc::{GlobalAlloc, Layout};
use core::{mem, ptr};

extern "C" {
    fn malloc(size: usize) -> *mut u8;
    fn free(p: *mut u8);
}

struct Libc;

unsafe impl GlobalAlloc for Libc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if layout.align() <= mem::align_of::<usize>() {
            return malloc(layout.size());
        }
        // Leave space for the original malloc pointer before the aligned payload.
        let overhead = layout.align() - 1 + mem::size_of::<*mut u8>();
        let Some(size) = layout.size().checked_add(overhead) else {
            return ptr::null_mut();
        };
        let base = malloc(size);
        if base.is_null() {
            return base;
        }
        let start = base.add(mem::size_of::<*mut u8>());
        let aligned = start.add(start.align_offset(layout.align()));
        aligned.cast::<*mut u8>().sub(1).write(base);
        aligned
    }

    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        if layout.align() <= mem::align_of::<usize>() {
            free(p);
        } else {
            free(p.cast::<*mut u8>().sub(1).read());
        }
    }
}

#[global_allocator]
static ALLOCATOR: Libc = Libc;
