//! Dedicated integration test with a custom `#[global_allocator]` counting allocator
//! proving STRICTLY ZERO heap allocations inside `HardwareGraphState::step()` across all 4 crafts,
//! plus printing per-craft CPU timing p95 breakdown (1 kHz / 200 Hz / 10 Hz / total).

use std::alloc::{GlobalAlloc, Layout, System};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;

use sim::craft::CraftPackage;
use sim::systems::hardware::{HardwareGraphState, HardwareStepInput};

struct CountingAlloc;

static TRACKING: AtomicBool = AtomicBool::new(false);
static ALLOC_COUNT: AtomicUsize = AtomicUsize::new(0);
static TEST_LOCK: Mutex<()> = Mutex::new(());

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
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let crafts_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("crafts");

    let crafts = ["nova_c", "nova_c_yocto", "apollo_lm_block2", "apollo_cm_test", "_test_probe"];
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

#[test]
fn earth_proximity_step_200hz_is_zero_alloc_and_under_1ms() {
    let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    use sim::aero::AerothermalConfig;
    use sim::earth_env::{CislunarState, PrimaryBody, WGS84_A_M};
    use sim::ephemeris::DEFAULT_EPOCH_JD_UTC;
    use sim::pdi_sim::PdiDescentSim;
    use sim::systems::VehicleSystemsConfig;
    use sim::terrain_eval::{AnalyticHeightProvider, TerrainEval};

    let crafts_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("crafts");
    let pkg = CraftPackage::load_from_dir(&crafts_root.join("apollo_cm_test"))
        .expect("load apollo_cm_test");

    let te = TerrainEval::new(AnalyticHeightProvider { base_height_m: -1760.0 }, 7.5, -58.9, 8);
    let mut sim = PdiDescentSim::new(7.5, -58.9, te, Vec::new());
    sim.enable_vehicle_systems(VehicleSystemsConfig::default());

    let r_entry = WGS84_A_M + 60_000.0;
    let v_entry = 10_600.0;
    let gamma = -6.2_f64.to_radians();
    let entry_st = CislunarState {
        primary: PrimaryBody::Earth,
        pos_m: [r_entry, 0.0, 0.0],
        vel_mps: [v_entry * gamma.sin(), v_entry * gamma.cos(), 0.0],
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        t_s: 0.0,
    };
    sim.enable_earth_proximity_from_craft(entry_st, &pkg, AerothermalConfig::apollo_cm());
    // Seed 16 active debris fragments so DebrisPool::step_earth_eci runs every tick
    {
        let ep = sim.earth_proximity_mut().unwrap();
        for k in 0..16u16 {
            ep.debris.spawn(
                100 + k,
                [r_entry, 0.0, 0.0],
                [v_entry * gamma.sin(), v_entry * gamma.cos() - 20.0 * k as f64, 10.0 * k as f64],
                12.0,
                0.35,
                1.2,
                1_200.0,
                60.0,
                true,
            );
        }
    }

    // Warm up 20 ticks
    for _ in 0..20 {
        let _ = sim.step_200hz();
    }

    let mut flight_us = Vec::with_capacity(1000);
    let mut contact_us = Vec::with_capacity(400);

    ALLOC_COUNT.store(0, Ordering::SeqCst);
    TRACKING.store(true, Ordering::SeqCst);
    for _ in 0..1000 {
        let _ = sim.step_200hz();
        flight_us.push(sim.earth_proximity().unwrap().last_step_us);
    }
    // Also exercise 8x sub-stepped ocean contact inside step_200hz
    {
        let ep = sim.earth_proximity_mut().unwrap();
        ep.terrain_h_m_override = Some(-4_800.0);
        ep.cislunar.pos_m = [WGS84_A_M + 2.0, 0.0, 0.0];
        ep.cislunar.vel_mps = [-8.5, 465.1, 0.0];
        ep.surface_contact_active = false;
    }
    for _ in 0..400 {
        let _ = sim.step_200hz();
        contact_us.push(sim.earth_proximity().unwrap().last_step_us);
    }
    TRACKING.store(false, Ordering::SeqCst);
    let allocs = ALLOC_COUNT.load(Ordering::SeqCst);

    assert_eq!(
        allocs, 0,
        "PdiDescentSim::step_200hz (earth_proximity) performed {allocs} heap allocations (must be 0)"
    );
    assert!(!sim.any_non_finite, "non-finite state during earth_proximity step_200hz");

    let p95 = |v: &mut Vec<f64>| {
        v.sort_by(|a, b| a.total_cmp(b));
        v[(v.len() * 95) / 100]
    };
    let p95_flight = p95(&mut flight_us);
    let p95_contact = p95(&mut contact_us);
    println!(
        "[EARTH_STEP_BENCH] allocs={allocs} | entry+16debris p95={p95_flight:.2}us | 8x-ocean-contact p95={p95_contact:.2}us"
    );
    assert!(p95_flight < 1_000.0, "flight step_200hz p95 {p95_flight:.2} us >= 1000 us");
    assert!(p95_contact < 1_000.0, "contact step_200hz p95 {p95_contact:.2} us >= 1000 us");
}

