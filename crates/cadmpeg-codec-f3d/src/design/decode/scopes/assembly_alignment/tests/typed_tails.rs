// SPDX-License-Identifier: Apache-2.0
//! The tail forms of an `Assemble` and of a `Combine` scope with typed
//! references: a custom label, associated references and the closing reference.

use super::{
    assembly_v3, decoded_scopes, lp_utf16, typed_local_reference, CONNECTORS, JOINT, LOCATORS,
    OWNER_GUID, SCOPE, TAIL,
};
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::design::test_support::parse_scope_record;
use crate::test_support::indexed_header;
use cadmpeg_f3d_native::records::feature::assembly::DesignJointFrameSense;
use cadmpeg_f3d_native::records::feature::scope::{DesignFeatureKind, DesignParameterScope};

const OWNERS: [u32; 4] = [10, 13, 16, 19];
const PRECEDING_STATE: u32 = 6;

#[derive(Default)]
struct Tail {
    /// The owners of the scope that precede its alignment owners.
    placement: Vec<u32>,
    /// The owners that follow them.
    additional: Vec<u32>,
    label: &'static str,
    associated: Vec<u32>,
    closing: Option<u32>,
}

impl Tail {
    fn linked(label: &'static str) -> Self {
        Self {
            label,
            associated: vec![SCOPE, CONNECTORS[1]],
            closing: Some(SCOPE),
            ..Self::default()
        }
    }

    /// The scalar owners of the scope in the order of their local ordinals.
    fn owners(&self) -> Vec<u32> {
        [&self.placement[..], &OWNERS, &self.additional].concat()
    }
}

fn guid(record: u32) -> &'static str {
    match record {
        SCOPE => assembly_v3::TYPE_GUID,
        JOINT => JOINT_TYPE_GUID,
        _ => OWNER_GUID,
    }
}

fn reference(bytes: &mut Vec<u8>, target: u32) {
    typed_local_reference(bytes, target.into(), guid(target));
}

/// The reference table, the name and the tail of a scope, and its paired header.
fn close(bytes: &mut Vec<u8>, members: &[u32], kind: &str, tail: &Tail) {
    let count = |records: &[u32]| u32::try_from(records.len()).unwrap().to_le_bytes();
    bytes.extend(count(members));
    for &record in members {
        reference(bytes, record);
    }
    bytes.extend(7_u32.to_le_bytes());
    lp_utf16(bytes, kind);
    bytes.extend(1_u32.to_le_bytes());
    bytes.extend([0; 4]);
    lp_utf16(bytes, tail.label);
    bytes.extend(count(&tail.associated));
    for &record in &tail.associated {
        reference(bytes, record);
    }
    bytes.extend([0; 3]);
    reference(bytes, TAIL);
    bytes.extend(PRECEDING_STATE.to_le_bytes());
    bytes.extend(40_u32.to_le_bytes());
    bytes.extend(0.25_f64.to_le_bytes());
    bytes.extend(40_u32.to_le_bytes());
    reference(bytes, TAIL);
    bytes.extend([0; 2]);
    reference(bytes, TAIL);
    match tail.closing {
        Some(record) => reference(bytes, record),
        None => bytes.push(0),
    }
    bytes.push(0);
    indexed_header(bytes, *b"258", SCOPE);
}

/// A version-3 scope with opposed connectors, both at the identity.
fn assemble(tail: &Tail) -> Vec<u8> {
    let mut bytes = Vec::new();
    indexed_header(&mut bytes, *b"276", SCOPE);
    bytes.extend([0; 9 + 1]);
    bytes.extend([1, 0, 0]);
    for connector in CONNECTORS {
        reference(&mut bytes, connector);
        bytes.push(1);
    }
    bytes.extend([0; 4]);
    let [angle, x, y, z] = OWNERS;
    for owner in [angle, z, x, y] {
        reference(&mut bytes, owner);
    }
    bytes.extend([0; 2]);
    bytes.extend(u32::try_from(tail.additional.len()).unwrap().to_le_bytes());
    for &owner in &tail.additional {
        reference(&mut bytes, owner);
    }
    bytes.extend(2_u32.to_le_bytes());
    for record in [LOCATORS[0], LOCATORS[1], JOINT] {
        reference(&mut bytes, record);
    }
    lp_utf16(&mut bytes, OWNER_GUID);
    bytes.extend([0; 3]);
    close(&mut bytes, &tail.owners(), "Assemble", tail);
    bytes
}

fn decoded(tail: &Tail) -> Vec<DesignParameterScope> {
    let owners = tail.owners();
    let others = [&CONNECTORS[..], &LOCATORS, &owners, &[TAIL]].concat();
    decoded_scopes(
        &assemble(tail),
        &[
            (assembly_v3::TYPE_GUID, 3, &[SCOPE]),
            (JOINT_TYPE_GUID, 4, &[JOINT]),
            (OWNER_GUID, 1, &others),
        ],
        &owners,
    )
}

#[test]
fn a_typed_assemble_scope_reads_its_connectors_with_a_label_and_associated_references() {
    let plain = |label| Tail {
        label,
        ..Tail::default()
    };
    for tail in [
        plain(""),
        plain("Hinge"),
        Tail::linked(""),
        Tail::linked("Hinge"),
    ] {
        let name = format!("{:?} {:?}", tail.label, tail.associated);
        let scopes = decoded(&tail);
        let [scope] = scopes.as_slice() else {
            panic!("{name}: one scope: {scopes:#?}")
        };
        assert_eq!(scope.kind(), DesignFeatureKind::Assemble, "{name}");
        assert_eq!(
            scope
                .label
                .as_ref()
                .map_or("", |label| label.value.as_str()),
            tail.label,
            "{name}"
        );
        assert_eq!(
            scope.previous_history_state_id(),
            Some(PRECEDING_STATE.into()),
            "{name}"
        );
        assert!(
            scope.tail_flags.is_some_and(|flags| !flags.no_result),
            "{name}"
        );
        let alignment = scope.assembly_alignment().expect(&name);
        assert_eq!(
            alignment.frame_sense,
            Some(DesignJointFrameSense::Opposed),
            "{name}"
        );
        assert_eq!(alignment.angle(), 0.5, "{name}");
        assert_eq!(alignment.offset(), [1.5, 2.5, 3.5], "{name}");
        let frames = alignment.operand_frames().expect(&name);
        assert_eq!(
            frames.map(|frame| frame.reference_record_index),
            CONNECTORS,
            "{name}"
        );
        let links = alignment.tail_links.iter().flat_map(|run| &run.references);
        assert_eq!(
            links.map(|link| link.value).collect::<Vec<_>>(),
            tail.associated,
            "{name}"
        );
        let wire = cadmpeg_f3d_native::native::parameter_scope_to_json_value(scope).unwrap();
        let read = cadmpeg_f3d_native::native::parameter_scope_from_json_value(wire).unwrap();
        assert_eq!(&read, scope, "{name}");
    }
}

#[test]
fn a_typed_assemble_tail_whose_references_name_another_record_gives_no_scope() {
    for (associated, closing) in [
        (vec![TAIL, CONNECTORS[1]], Some(SCOPE)),
        (vec![SCOPE, CONNECTORS[1]], Some(TAIL)),
        (vec![SCOPE, CONNECTORS[1]], None),
        (vec![SCOPE], Some(SCOPE)),
        (Vec::new(), Some(SCOPE)),
    ] {
        let tail = Tail {
            associated,
            closing,
            ..Tail::default()
        };
        assert!(
            decoded(&tail).is_empty(),
            "{:?} {:?}",
            tail.associated,
            tail.closing
        );
    }
}

#[test]
fn a_typed_assemble_scope_whose_second_link_is_no_connector_has_no_alignment() {
    let scopes = decoded(&Tail {
        associated: vec![SCOPE, TAIL],
        closing: Some(SCOPE),
        ..Tail::default()
    });
    let [scope] = scopes.as_slice() else {
        panic!("one scope: {scopes:#?}")
    };
    assert!(scope.assembly_alignment().is_none());
}

#[test]
fn a_typed_assemble_scope_reads_additional_owners_without_a_slot_reference() {
    let (placement, additional) = (vec![40, 43], vec![46, 49]);
    for (placement, additional, angle) in [
        (Vec::new(), additional.clone(), 0.5),
        (placement, additional, 2.5),
    ] {
        let tail = Tail {
            placement,
            additional,
            ..Tail::default()
        };
        let scopes = decoded(&tail);
        let [scope] = scopes.as_slice() else {
            panic!("one scope: {scopes:#?}")
        };
        let alignment = scope.assembly_alignment().expect("an alignment");
        assert_eq!(alignment.angle(), angle);
        assert!(alignment.additional_tail_reference.is_none());
        let run = alignment.additional_owner_run.as_ref().expect("owners");
        assert_eq!(
            run.references
                .iter()
                .map(|owner| owner.value)
                .collect::<Vec<_>>(),
            tail.additional
        );
    }
}

#[test]
fn a_typed_combine_tail_reads_with_a_reference_to_its_own_scope() {
    for (kind, associated, label, reads) in [
        ("Combine", vec![SCOPE], "", true),
        ("Combine", vec![SCOPE], "Union", true),
        ("Combine", vec![TAIL], "", false),
        ("Draft", vec![SCOPE], "", false),
    ] {
        let mut bytes = Vec::new();
        indexed_header(&mut bytes, *b"276", SCOPE);
        bytes.extend([0; 10]);
        let tail = Tail {
            label,
            associated,
            closing: Some(SCOPE),
            ..Tail::default()
        };
        close(&mut bytes, &CONNECTORS, kind, &tail);
        let scope = parse_scope_record(&bytes, SCOPE, "276", 0);
        assert_eq!(scope.is_some(), reads, "{kind} {label:?}");
        if let Some(scope) = scope {
            assert_eq!(scope.kind(), DesignFeatureKind::Combine);
            assert_eq!(
                scope.previous_history_state_id(),
                Some(PRECEDING_STATE.into())
            );
            assert!(scope.tail_flags.is_some());
        }
    }
}
