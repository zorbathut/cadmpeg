// SPDX-License-Identifier: Apache-2.0

use super::exact_component_insert_construction;
use crate::records::feature::scope::DesignParameterScope;

fn tested_component_insert_construction(
    bytes: &[u8],
    records: &crate::metastream::IndexedRecordOffsets,
    scope: &DesignParameterScope,
) -> Option<crate::records::feature::assembly_features::DesignComponentInsertConstruction> {
    exact_component_insert_construction(bytes, records, scope).unwrap()
}

/// Each pair of state flags at `flags_at` leaves the construction of `scope`
/// as it is, and another byte there refuses it.
#[track_caller]
fn assert_state_flags_keep_the_construction(
    bytes: &[u8],
    scope: &DesignParameterScope,
    flags_at: usize,
) {
    let read = |flags: [u8; 2]| {
        let mut stored = bytes.to_vec();
        stored[flags_at..flags_at + 2].copy_from_slice(&flags);
        let records = crate::design::test_support::indexed_record_offsets_for_test(&stored);
        (
            tested_component_insert_construction(&stored, &records, scope),
            super::unresolved_component_insert_carrier(&stored, &records, scope),
        )
    };
    let active = read([0, 0]);
    assert!(active.0.is_some() && active.1.is_some());
    for flags in [[1, 0], [0, 1], [1, 1]] {
        assert_eq!(read(flags), active, "{flags:?}");
    }
    for flags in [[2, 0], [0, 2]] {
        assert_eq!(read(flags), (None, None), "{flags:?}");
    }
}
