// SPDX-License-Identifier: GPL-2.0-only
// Host harness for the GPU power settings aura takes from the ADT. The trees are synthetic.
#![allow(non_camel_case_types, dead_code)]

extern crate alloc;

use std::ffi::c_void;

type c_size_t = usize;

#[path = "../../rust/src/adt.rs"]
mod adt;
#[macro_use]
#[path = "../../rust/src/float.rs"]
mod float;
#[path = "../../rust/src/gpu/hw/mod.rs"]
mod hw;

use adt::ADTNode;

#[export_name = "adt"]
static mut ADT: *const c_void = std::ptr::null();
static mut ADT_SIZE: u32 = 0;

#[no_mangle]
extern "C" fn adt_get_size() -> u32 {
    unsafe { ADT_SIZE }
}

type Props<'a> = &'a [(&'a str, &'a [u8])];

fn emit(blob: &mut Vec<u8>, name: &str, props: Props, children: u32) {
    let name = [name.as_bytes(), b"\0"].concat();
    blob.extend((props.len() as u32 + 1).to_le_bytes());
    blob.extend(children.to_le_bytes());
    for (key, value) in std::iter::once(&("name", &name[..])).chain(props) {
        let mut field = key.as_bytes().to_vec();
        field.resize(32, 0);
        blob.extend(field);
        blob.extend((value.len() as u32).to_le_bytes());
        blob.extend_from_slice(value);
        blob.resize(blob.len().next_multiple_of(4), 0);
    }
}

/// Install a tree with /arm-io/sgx and, if given, /arm-io/disp0. It is leaked: the parser hands
/// out 'static references.
fn install(sgx: Props, disp0: Option<Props>) {
    let mut bytes = Vec::new();
    emit(&mut bytes, "device-tree", &[], 1);
    emit(&mut bytes, "arm-io", &[], 1 + disp0.is_some() as u32);
    emit(&mut bytes, "sgx", sgx, 0);
    if let Some(props) = disp0 {
        emit(&mut bytes, "disp0", props, 0);
    }
    let words: Vec<u32> = bytes
        .chunks_exact(4)
        .map(|word| u32::from_le_bytes(word.try_into().unwrap()))
        .collect();
    unsafe {
        ADT_SIZE = bytes.len() as u32;
        ADT = words.leak().as_ptr().cast();
    }
}

fn config(soc: &hw::HwConfig, sgx: Props) -> hw::HwConfig {
    install(sgx, None);
    soc.for_machine(&ADTNode::from_path("/arm-io/sgx").unwrap())
}

fn base_pstate(sgx: Props, disp0: Option<Props>) -> u32 {
    install(sgx, disp0);
    let disp0 = ADTNode::from_path("/arm-io/disp0").ok();
    hw::perf_base_pstate(&ADTNode::from_path("/arm-io/sgx").unwrap(), disp0.as_ref())
}

fn named(value: &[u8]) -> [(&str, &[u8]); 1] {
    [("gpu-perf-base-pstate", value)]
}

/// Every field, so that a change to one that must not change shows.
fn dump(cfg: &hw::HwConfig) -> String {
    format!("{cfg:?}")
}

fn main() {
    let soc = &hw::t602x::HWCONFIG_T6021;

    // An ADT without the settings leaves the SoC's configuration as it is.
    assert_eq!(dump(&config(soc, &[])), dump(soc));

    // Each setting comes from its own property, and nothing else changes.
    let machine = config(
        soc,
        &[
            ("gpu-idleoff-standby-timer", &3001u32.to_le_bytes()),
            ("gpu-avg-power-ki-only", &0.5f32.to_le_bytes()),
            ("gpu-avg-power-kp", &0.25f32.to_le_bytes()),
            ("gpu-avg-power-target-filter-tc", &3u32.to_le_bytes()),
            ("gpu-perf-boost-ce-step", &101u32.to_le_bytes()),
            ("gpu-perf-boost-min-util", &76u32.to_le_bytes()),
            ("gpu-perf-tgt-utilization", &71u32.to_le_bytes()),
            ("gpu-ppm-ki", &6.5f32.to_le_bytes()),
            ("gpu-ppm-kp", &0.375f32.to_le_bytes()),
        ],
    );
    let expected = hw::HwConfig {
        idle_off_standby_timer_default: 3001,
        avg_power_ki_only: f32!(0.5),
        avg_power_kp: f32!(0.25),
        avg_power_target_filter_tc: 3,
        perf_boost_ce_step: 101,
        perf_boost_min_util: 76,
        perf_tgt_utilization: 71,
        ppm_ki: f32!(6.5),
        ppm_kp: f32!(0.375),
        ..*soc
    };
    assert_eq!(dump(&machine), dump(&expected));

    // A property that is not one word is not a setting.
    let malformed = config(soc, &[("gpu-ppm-ki", &[0; 8]), ("gpu-perf-boost-ce-step", &[1, 0])]);
    assert_eq!(dump(&malformed), dump(soc));

    let external: Props = &[("external", &1u32.to_le_bytes())];
    let one = 1u32.to_le_bytes();
    let five = 5u32.to_le_bytes();
    // With a panel, or without disp0, the ADT decides.
    for disp0 in [Some(&[][..]), None] {
        assert_eq!(base_pstate(&[], disp0), 1);
        assert_eq!(base_pstate(&named(&one), disp0), 1);
        assert_eq!(base_pstate(&named(&five), disp0), 5);
    }
    // With an external disp0 the floor is 3, and a higher ADT value stands.
    assert_eq!(base_pstate(&[], Some(external)), 3);
    assert_eq!(base_pstate(&named(&one), Some(external)), 3);
    assert_eq!(base_pstate(&named(&five), Some(external)), 5);

    println!("gpu machine config: ok");
}
