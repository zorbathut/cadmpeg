// SPDX-License-Identifier: Apache-2.0
//! A version-5 `Assemble` scope without owners of its X and Y offsets, and one
//! with empty connector GUIDs.

use super::{
    assembly_v3, decoded_scopes, lp_utf16, push_reference_u64, translation, ADDITIONAL_TAIL,
    ADDITIONAL_TAIL_TYPE_GUID, CONNECTORS, HEIGHT, JOINT, LOCATORS, OWNER_GUID, SCOPE, TAIL,
};
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::test_support::indexed_header;
use cadmpeg_f3d_native::records::feature::assembly::DesignJointFrameSense;
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;

const ANGLE: u32 = 10;
const ALONG_Z: u32 = 13;
const ALONG_X: u32 = 16;
const ALONG_Y: u32 = 19;
const LIMITS: [u32; 2] = [22, 25];

/// A scope whose first connector stands at a height, with the nonnull
/// references `offsets` to the owners of the X and the Y offset.
fn scope(guid: &str, offsets: [Option<u32>; 2], limits: &[u32]) -> Vec<u8> {
    let mut bytes = Vec::new();
    let reference = |bytes: &mut Vec<u8>, target: u32| push_reference_u64(bytes, target.into());
    let count = |records: usize| u32::try_from(records).unwrap().to_le_bytes();
    indexed_header(&mut bytes, *b"276", SCOPE);
    bytes.extend([0; 9 + 1]);
    bytes.extend([1, 0, 0]);
    bytes.extend([0; 9]);
    reference(&mut bytes, CONNECTORS[0]);
    bytes.extend([0; 6 + 1]);
    for entry in translation(0.0, 0.0, HEIGHT).as_flattened() {
        bytes.extend(entry.to_le_bytes());
    }
    lp_utf16(&mut bytes, guid);
    reference(&mut bytes, CONNECTORS[1]);
    bytes.extend([0; 6]);
    bytes.push(1);
    lp_utf16(&mut bytes, guid);
    bytes.extend([0; 4]);
    reference(&mut bytes, ANGLE);
    bytes.extend([0; 2]);
    reference(&mut bytes, ALONG_Z);
    for offset in offsets {
        match offset {
            Some(owner) => reference(&mut bytes, owner),
            None => bytes.push(0),
        }
    }
    bytes.extend([0; 2]);
    bytes.extend(count(limits.len()));
    for &owner in limits {
        reference(&mut bytes, owner);
    }
    bytes.extend(2_u32.to_le_bytes());
    for record in [LOCATORS[0], LOCATORS[1], JOINT] {
        reference(&mut bytes, record);
    }
    lp_utf16(&mut bytes, OWNER_GUID);
    bytes.extend([0; 3]);
    let owners = owners(offsets, limits);
    bytes.extend(count(owners.len()));
    for owner in owners {
        reference(&mut bytes, owner);
    }
    bytes.extend(u32::MAX.to_le_bytes());
    lp_utf16(&mut bytes, "Assemble");
    bytes.extend(1_u32.to_le_bytes());
    bytes.extend([0; 8 + 4 + 3]);
    reference(&mut bytes, TAIL);
    reference(&mut bytes, ADDITIONAL_TAIL);
    bytes.extend(u32::MAX.to_le_bytes());
    bytes.extend(40_u32.to_le_bytes());
    bytes.extend(0.25_f64.to_le_bytes());
    bytes.extend(40_u32.to_le_bytes());
    reference(&mut bytes, TAIL);
    bytes.extend([1, 0, 0]);
    reference(&mut bytes, TAIL);
    bytes.extend([0; 2]);
    indexed_header(&mut bytes, *b"258", SCOPE);
    bytes
}

/// The owners of the scope in the order of their local ordinals.
fn owners(offsets: [Option<u32>; 2], limits: &[u32]) -> Vec<u32> {
    std::iter::once(ANGLE)
        .chain(offsets.into_iter().flatten())
        .chain([ALONG_Z])
        .chain(limits.iter().copied())
        .collect()
}

fn decoded(bytes: &[u8], owners: &[u32]) -> DesignParameterScope {
    let others = [&CONNECTORS[..], &LOCATORS, &[TAIL], owners].concat();
    let mut scopes = decoded_scopes(
        bytes,
        &[
            (assembly_v3::TYPE_GUID, 5, &[SCOPE]),
            (JOINT_TYPE_GUID, 6, &[JOINT]),
            (ADDITIONAL_TAIL_TYPE_GUID, 1, &[ADDITIONAL_TAIL]),
            (OWNER_GUID, 1, &others),
        ],
        owners,
    );
    assert_eq!(scopes.len(), 1);
    scopes.remove(0)
}

#[test]
fn a_version_five_scope_reads_with_null_offset_owners_and_with_empty_connector_guids() {
    let offsets = [Some(ALONG_X), Some(ALONG_Y)];
    let (none, both) = LIMITS.split_at(0);
    for (guid, offsets, limits, offset) in [
        (OWNER_GUID, offsets, none, [1.5, 2.5, 3.5]),
        (OWNER_GUID, [None; 2], none, [0.0, 0.0, 1.5]),
        (OWNER_GUID, [None; 2], both, [0.0, 0.0, 1.5]),
        ("", offsets, none, [1.5, 2.5, 3.5]),
        ("", [None; 2], none, [0.0, 0.0, 1.5]),
    ] {
        let name = format!("{guid:?} {offsets:?} {limits:?}");
        let owners = owners(offsets, limits);
        let scope = decoded(&scope(guid, offsets, limits), &owners);
        let alignment = scope.assembly_alignment().expect(&name);
        assert_eq!(
            alignment.frame_sense,
            Some(DesignJointFrameSense::Opposed),
            "{name}"
        );
        assert_eq!(alignment.angle(), 0.5, "{name}");
        assert_eq!(alignment.offset(), offset, "{name}");
        let frames = alignment.operand_frames().expect(&name);
        assert_eq!(
            frames.each_ref().map(|frame| frame.reference_record_index),
            CONNECTORS,
            "{name}"
        );
        assert_eq!(
            frames.map(|frame| frame.transform),
            [HEIGHT, 0.0].map(|height| translation(0.0, 0.0, height).try_into().unwrap()),
            "{name}"
        );
        let additional = alignment
            .additional_owner_run
            .iter()
            .flat_map(|run| &run.references);
        assert_eq!(
            additional.map(|owner| owner.value).collect::<Vec<_>>(),
            limits,
            "{name}"
        );
        assert_eq!(
            alignment.owners.len() + limits.len(),
            owners.len(),
            "{name}"
        );
    }
}

#[test]
fn a_version_five_scope_with_one_null_offset_owner_stays_unread() {
    for offsets in [[Some(ALONG_X), None], [None, Some(ALONG_Y)]] {
        let scope = decoded(&scope(OWNER_GUID, offsets, &[]), &owners(offsets, &[]));
        assert!(scope.assembly_alignment().is_none(), "{offsets:?}");
    }
}
