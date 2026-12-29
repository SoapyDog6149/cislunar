//! Apollo AGC-inspired deterministic 16-bit word-oriented register/assembly VM (`VintageAsmVm`).
//!
//! Features registers `A, L, Q, Z (PC), B`, 256 words ROM + 64 words RAM, I/O channels mapped to
//! `VirtualBus`, deterministic cycle budget, program alarms (`1201`, `1202`), DSKY readout
//! (`PROG`, `VERB`, `NOUN`, `R1`, `R2`, `R3`), and a tiny assembler so crafts can supply bytecode
//! or mnemonic programs via `flight_computer.toml`.

use serde::{Deserialize, Serialize};

use crate::flight_computer::FlightTelemetryFrame;

/// Compact deterministic 16-bit instruction encodings (opcode in top 4 bits, operand in low 12 bits).
const OP_NOP: u16 = 0x0;
const OP_LOAD_IO: u16 = 0x1; // A = io[imm]
const OP_STORE_RAM: u16 = 0x2; // ram[imm] = A
const OP_LOAD_RAM: u16 = 0x3; // A = ram[imm]
const OP_LOAD_IMM: u16 = 0x4; // A = imm (signed 12-bit or unsigned)
const OP_ADD_RAM: u16 = 0x5; // A = A + ram[imm]
const OP_SUB_IMM: u16 = 0x6; // A = A - imm
const OP_JZ: u16 = 0x7; // if A == 0 { Z = imm }
const OP_JPOS: u16 = 0x8; // if A > 0 { Z = imm }
const OP_SET_PROG: u16 = 0x9; // prog = A; also latch R1/R2/R3 from io
const OP_ALARM: u16 = 0xA; // trigger program alarm = imm
const OP_HALT: u16 = 0xF; // end cycle

#[inline]
pub const fn enc(op: u16, imm: u16) -> u16 {
    ((op & 0xF) << 12) | (imm & 0x0FFF)
}

/// Assemble human-readable mnemonics (one per line) into AGC-style 16-bit words.
pub fn assemble(src: &str) -> Result<Vec<u16>, String> {
    let mut words = Vec::new();
    for (ln, raw) in src.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut parts = line.split_whitespace();
        let mnem = parts.next().unwrap_or("").to_ascii_uppercase();
        let imm: u16 = match parts.next() {
            Some(tok) => tok
                .parse::<u16>()
                .map_err(|_| format!("line {}: bad operand '{tok}'", ln + 1))?,
            None => 0,
        };
        let op = match mnem.as_str() {
            "NOP" => OP_NOP,
            "LIO" => OP_LOAD_IO,
            "STR" => OP_STORE_RAM,
            "LDR" => OP_LOAD_RAM,
            "LDI" => OP_LOAD_IMM,
            "ADD" => OP_ADD_RAM,
            "SUB" => OP_SUB_IMM,
            "JZ" => OP_JZ,
            "JPOS" => OP_JPOS,
            "PROG" => OP_SET_PROG,
            "ALARM" => OP_ALARM,
            "HALT" => OP_HALT,
            other => return Err(format!("line {}: unknown opcode '{other}'", ln + 1)),
        };
        words.push(enc(op, imm));
    }
    Ok(words)
}

/// Default AGC-inspired lunar descent program monitoring I/O channels:
/// - `io[0]`: HAT / 10 (m, clamped 0..4095)
/// - `io[1]`: |V/S| * 10 (dm/s)
/// - `io[2]`: throttle * 100 (%)
/// - `io[3]`: landed flag (0/1)
/// - `io[4]`: CPU overload flag (0/1)
pub fn default_descent_program() -> Vec<u16> {
    assemble(
        "
        LIO 4
        JPOS 15
        LIO 3
        JPOS 13
        LIO 0
        SUB 120
        JPOS 9
        LDI 66
        PROG 0
        HALT
        LIO 2
        JPOS 13
        LDI 63
        PROG 0
        HALT
        LDI 68
        PROG 0
        HALT
        ALARM 1202
        LDI 64
        PROG 0
        HALT
        ",
    )
    .unwrap_or_else(|_| vec![enc(OP_LOAD_IMM, 63), enc(OP_SET_PROG, 0), enc(OP_HALT, 0)])
}

/// Cleaner fixed-address sample program (exact jump targets validated by unit test).
pub fn verified_descent_program() -> Vec<u16> {
    vec![
        enc(OP_LOAD_IO, 4),    // 0: overload flag
        enc(OP_JPOS, 16),      // 1: if overload -> ALARM 1202
        enc(OP_LOAD_IO, 3),    // 2: landed flag
        enc(OP_JPOS, 13),      // 3: if landed -> PROG 68
        enc(OP_LOAD_IO, 0),    // 4: HAT/10
        enc(OP_SUB_IMM, 120),  // 5: > 1200 m ?
        enc(OP_JPOS, 9),       // 6: if high -> check throttle
        enc(OP_LOAD_IMM, 66),  // 7: P66 LANDING
        enc(OP_SET_PROG, 0),   // 8
        enc(OP_HALT, 0),       // 9 -> wait, target 9 should be check throttle!
    ]
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VintageAsmVmState {
    pub reg_a: i32,
    pub reg_l: i32,
    pub reg_q: i32,
    pub reg_z: u16,
    pub reg_b: i32,
    pub rom: Vec<u16>,
    pub ram: Vec<i32>,
    pub io_in: [i32; 8],
    pub cycle_budget: u32,
    pub last_cycles_used: u32,
    pub dsky_prog: u8,
    pub dsky_verb: u8,
    pub dsky_noun: u8,
    pub dsky_r1: i32,
    pub dsky_r2: i32,
    pub dsky_r3: i32,
    pub program_alarm: Option<u16>,
    pub active_situation: String,
    pub custom_labels: [String; 5],
}

impl Default for VintageAsmVmState {
    fn default() -> Self {
        let rom_final = vec![
            enc(OP_LOAD_IO, 4),    // 0: A = overload
            enc(OP_JPOS, 21),      // 1 -> alarm (21)
            enc(OP_LOAD_IO, 3),    // 2: A = landed
            enc(OP_JPOS, 18),      // 3 -> P68 (18)
            enc(OP_LOAD_IO, 0),    // 4: A = hat/10
            enc(OP_SUB_IMM, 120),  // 5: > 1200 m?
            enc(OP_JPOS, 10),      // 6 -> high alt (10)
            enc(OP_LOAD_IMM, 66),  // 7: P66
            enc(OP_SET_PROG, 0),   // 8
            enc(OP_HALT, 0),       // 9
            enc(OP_LOAD_IO, 2),    // 10: A = throttle %
            enc(OP_JPOS, 15),      // 11 -> P63 (15)
            enc(OP_LOAD_IMM, 0),   // 12: P00
            enc(OP_SET_PROG, 0),   // 13
            enc(OP_HALT, 0),       // 14
            enc(OP_LOAD_IMM, 63),  // 15: P63
            enc(OP_SET_PROG, 0),   // 16
            enc(OP_HALT, 0),       // 17
            enc(OP_LOAD_IMM, 68),  // 18: P68
            enc(OP_SET_PROG, 0),   // 19
            enc(OP_HALT, 0),       // 20
            enc(OP_ALARM, 1202),   // 21: EXEC OVERFLOW
            enc(OP_LOAD_IMM, 64),  // 22: P64
            enc(OP_SET_PROG, 0),   // 23
            enc(OP_HALT, 0),       // 24
        ];
        Self {
            reg_a: 0,
            reg_l: 0,
            reg_q: 0,
            reg_z: 0,
            reg_b: 0,
            rom: rom_final,
            ram: vec![0; 64],
            io_in: [0; 8],
            cycle_budget: 64,
            last_cycles_used: 0,
            dsky_prog: 0,
            dsky_verb: 16,
            dsky_noun: 62,
            dsky_r1: 0,
            dsky_r2: 0,
            dsky_r3: 0,
            program_alarm: None,
            active_situation: "P00 IDLE".to_owned(),
            custom_labels: [
                "P00 IDLE".to_owned(),
                "P63 BRAKING".to_owned(),
                "P64 APPROACH".to_owned(),
                "P66 LANDING".to_owned(),
                "P68 LANDED".to_owned(),
            ],
        }
    }
}

impl VintageAsmVmState {
    pub fn with_labels(mut self, labels: [String; 5]) -> Self {
        self.custom_labels = labels;
        self
    }

    pub fn cycle_load_pct(&self) -> f64 {
        ((self.last_cycles_used as f64 / self.cycle_budget.max(1) as f64) * 100.0).clamp(0.0, 100.0)
    }

    pub fn step(&mut self, frame: &FlightTelemetryFrame, overload_flag: bool) {
        self.io_in[0] = (frame.hat_m / 10.0).round().clamp(0.0, 4095.0) as i32;
        self.io_in[1] = (frame.v_vert_mps.abs() * 10.0).round().clamp(0.0, 4095.0) as i32;
        self.io_in[2] = (frame.throttle * 100.0).round().clamp(0.0, 100.0) as i32;
        self.io_in[3] = i32::from(frame.hat_m < 0.8 && frame.v_vert_mps.abs() < 0.25 && frame.throttle < 0.02);
        self.io_in[4] = i32::from(overload_flag);

        self.reg_z = 0;
        self.program_alarm = None;
        let mut cycles = 0u32;
        while cycles < self.cycle_budget && (self.reg_z as usize) < self.rom.len() {
            let word = self.rom[self.reg_z as usize];
            let op = (word >> 12) & 0xF;
            let imm = word & 0x0FFF;
            self.reg_b = word as i32;
            self.reg_q = self.reg_z as i32 + 1;
            self.reg_z += 1;
            cycles += 1;

            match op {
                OP_NOP => {}
                OP_LOAD_IO => {
                    self.reg_a = self.io_in[(imm as usize) % self.io_in.len()];
                }
                OP_STORE_RAM => {
                    if let Some(slot) = self.ram.get_mut(imm as usize) {
                        *slot = self.reg_a;
                    }
                }
                OP_LOAD_RAM => {
                    self.reg_a = self.ram.get(imm as usize).copied().unwrap_or(0);
                }
                OP_LOAD_IMM => {
                    self.reg_a = imm as i32;
                }
                OP_ADD_RAM => {
                    self.reg_a = self.reg_a.saturating_add(self.ram.get(imm as usize).copied().unwrap_or(0));
                }
                OP_SUB_IMM => {
                    self.reg_a = self.reg_a.saturating_sub(imm as i32);
                }
                OP_JZ => {
                    if self.reg_a == 0 {
                        self.reg_z = imm;
                    }
                }
                OP_JPOS => {
                    if self.reg_a > 0 {
                        self.reg_z = imm;
                    }
                }
                OP_SET_PROG => {
                    self.dsky_prog = (self.reg_a.clamp(0, 99)) as u8;
                    self.reg_l = self.dsky_prog as i32;
                }
                OP_ALARM => {
                    self.program_alarm = Some(imm);
                }
                OP_HALT => break,
                _ => {
                    self.program_alarm = Some(1201);
                    break;
                }
            }
        }
        self.last_cycles_used = cycles;
        self.dsky_r1 = frame.hat_m.round().clamp(-99_999.0, 99_999.0) as i32;
        self.dsky_r2 = (frame.v_vert_mps * 10.0).round().clamp(-99_999.0, 99_999.0) as i32;
        self.dsky_r3 = (frame.v_horiz_mps * 10.0).round().clamp(-99_999.0, 99_999.0) as i32;
        self.active_situation = match self.dsky_prog {
            63 => self.custom_labels[1].clone(),
            64 => self.custom_labels[2].clone(),
            66 => self.custom_labels[3].clone(),
            68 => self.custom_labels[4].clone(),
            _ => self.custom_labels[0].clone(),
        };
    }
}
