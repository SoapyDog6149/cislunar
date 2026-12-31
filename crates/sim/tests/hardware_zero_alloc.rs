//! Dedicated integration test with a custom `#[global_allocator]` counting allocator
//! proving STRICTLY ZERO heap allocations inside `HardwareGraphState::step()` across all 4 crafts,
//! plus printing per-craft CPU timing p95 breakdown (1 kHz / 200 Hz / 10 Hz / total).

use std::alloc::{GlobalAlloc, Layout, System};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use sim::craft::CraftPackage;
use sim::systems::hardware::{HardwareGraphState, HardwareStepInput};

struct CountingAlloc;

static TRACKING: AtomicBool = AtomicBool::new(false);
static ALLOC_COUNT: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if TRACKING.load(Ordering::Relaxed) {
            ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        if TRACKING.load(Ordering::Relaxed) {
            ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

#[test]
fn hardware_step_is_strictly_zero_alloc_and_under_budget_all_crafts() {
    let crafts_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("crafts");

    let crafts = ["nova_c_im3", "nova_c_im3_yocto", "apollo_lm_block2", "_test_probe"];
    let inp = HardwareStepInput::default();

    for cid in crafts {
        let pkg = CraftPackage::load_from_dir(&crafts_root.join(cid))
            .unwrap_or_else(|e| panic!("load {cid}: {e}"));
        let mut hw = HardwareGraphState::compile(&pkg.hardware);
        assert!(hw.enabled);

        // Warm-up 10 ticks
        for _ in 0..10 {
            hw.step(0.005, &inp);
        }

        // Measure 1000 ticks at 200 Hz + 100 ticks at 1000x warp with allocation tracking enabled
        let mut t_1khz = Vec::with_capacity(1000);
        let mut t_200hz = Vec::with_capacity(1000);
        let mut t_10hz = Vec::with_capacity(1000);
        let mut t_tot = Vec::with_capacity(1000);
        let mut t_warp = Vec::with_capacity(100);

        ALLOC_COUNT.store(0, Ordering::SeqCst);
        TRACKING.store(true, Ordering::SeqCst);
        for _ in 0..1000 {
            let _out = hw.step(0.005, &inp);
            // Note: Vec already has pre-reserved capacity 1000, so push does not allocate!
            t_1khz.push(hw.last_step_us_1khz);
            t_200hz.push(hw.last_step_us_200hz);
            t_10hz.push(hw.last_step_us_10hz);
            t_tot.push(hw.last_step_us_total);
        }
        for _ in 0..100 {
            let _out = hw.step(5.0, &inp);
            t_warp.push(hw.last_step_us_total);
        }
        TRACKING.store(false, Ordering::SeqCst);
        let allocs = ALLOC_COUNT.load(Ordering::SeqCst);

        assert_eq!(
            allocs, 0,
            "HardwareGraphState::step() for {cid} performed {allocs} heap allocations (must be 0)"
        );
        assert!(hw.all_finite(), "{cid} non-finite value after soak");

        let p95 = |v: &mut Vec<f64>| {
            v.sort_by(|a, b| a.total_cmp(b));
            v[(v.len() * 95) / 100]
        };
        let p95_1k = p95(&mut t_1khz);
        let p95_200 = p95(&mut t_200hz);
        let p95_10 = p95(&mut t_10hz);
        let p95_tot = p95(&mut t_tot);
        let p95_warp = p95(&mut t_warp);

        println!(
            "[HW_BENCH] {cid:18} allocs={allocs} | 200Hz p95: 1kHz={p95_1k:.2}us 200Hz={p95_200:.2}us 10Hz={p95_10:.2}us total={p95_tot:.2}us | 1000x p95={p95_warp:.2}us"
        );
        assert!(p95_tot < 750.0, "{cid} 200 Hz total p95 {p95_tot:.2} us >= 750 us");
        assert!(p95_warp < 750.0, "{cid} 1000x warp p95 {p95_warp:.2} us >= 750 us");
    }
}
