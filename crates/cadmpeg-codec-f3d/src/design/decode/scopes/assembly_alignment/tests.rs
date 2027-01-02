// SPDX-License-Identifier: Apache-2.0
//! The counted owner run of an `Assemble` or `As-built` scope, and the choice
//! between the grammar and the fixed layout of a scope that both read.

use super::super::assembly_v3;
use super::super::axial_assembly::bind_joint_origin_frames_from_assemblies;
use super::super::parameter_scope::{
    decode_parameter_scopes, parse_parameter_scope_with_type_guid, ParameterScopeSources,
};
use super::{exact_assembly_alignment_with_types, read_owner_run};
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::design::decode::meta::StreamTypes;
use crate::design::test_support::{
    indexed_record_offsets_for_test, parameter_owner_wire, segment_type,
};
use crate::loss::F3dLossCode;
use crate::test_support::{
    indexed_header, lp_utf16, push_reference_u64, translation, typed_local_reference,
};
use cadmpeg_core::decode::View;
use cadmpeg_f3d_native::records::feature::assembly::DesignJointFrameSense;
use cadmpeg_f3d_native::records::feature::scope::{
    DesignFeatureKind, DesignJointOriginTransform, DesignParameterScope, DesignScopePayloadMut,
};
use cadmpeg_f3d_native::records::parameters::{DesignParameterOwner, DesignParameterOwnerWire};
use cadmpeg_f3d_native::records::sketch_placement::SketchPlacementMatrix;
use std::collections::HashSet;

mod plain_locators;
mod typed_tails;
mod version_five_owners;

const STREAM: &str = "f3d:Design/BulkStream.dat";
const OWNER_GUID: &str = "11111111-2222-4333-8444-555555555555";

fn run(typed: bool, count: u32) -> Option<Vec<u32>> {
    let mut bytes = count.to_le_bytes().to_vec();
    for owner in [7, 9] {
        if typed {
            typed_local_reference(&mut bytes, owner, OWNER_GUID);
        } else {
            push_reference_u64(&mut bytes, owner);
        }
    }
    read_owner_run(&mut View::over_retained(&bytes), typed)
        .map(|run| run.references.iter().map(|owner| owner.value).collect())
}

#[test]
fn an_owner_run_reads_both_reference_forms_within_its_record() {
    for typed in [false, true] {
        assert_eq!(run(typed, 2), Some(vec![7, 9]));
        assert_eq!(run(typed, 3), None);
        assert_eq!(run(typed, u32::MAX), None);
    }
}

const SCOPE: u32 = 90;
const JOINT: u32 = 89;
const CONNECTORS: [u32; 2] = [70, 71];
const LOCATORS: [u32; 2] = [72, 73];
const TAIL: u32 = 74;
const HEIGHT: f64 = 7.3;
const ADDITIONAL_TAIL: u32 = 75;
const ADDITIONAL_TAIL_TYPE_GUID: &str = "074F9459-89C2-4B7D-8AB4-DCE67AE944FE";

/// The scopes that a decode of an archive with the one Design stream `bytes`
/// gives, where `types` registers its records and `owners` holds the value
/// `n + 0.5` of the scalar owner with local ordinal `n`.
fn decoded_scopes(
    bytes: &[u8],
    types: &[(&str, u32, &[u32])],
    owners: &[u32],
) -> Vec<DesignParameterScope> {
    use std::io::{Cursor, Write};
    const ENTRY: &str = "FusionAssetName[Active]/Design1/BulkStream.dat";
    let stored = cadmpeg_container::member_options(zip::CompressionMethod::Stored);
    let mut zip = zip::ZipWriter::new(Cursor::new(Vec::new()));
    crate::test_support::manifest_fixture::write_synthetic_manifests(&mut zip, stored);
    zip.start_file(ENTRY, stored).unwrap();
    zip.write_all(bytes).unwrap();
    let archive = zip.finish().unwrap().into_inner();
    let types = types
        .iter()
        .zip(0_u64..)
        .map(|((guid, version, records), at)| {
            segment_type(
                format!("f3d:FusionAssetName[Active]/Design1/MetaStream.dat:design-type#{at}"),
                at,
                guid,
                *version,
                records.iter().copied().map(u64::from).collect(),
            )
        })
        .collect::<Vec<_>>();
    let owners = (0_u32..)
        .zip(owners)
        .map(|(local_ordinal, record)| {
            DesignParameterOwner::try_from(DesignParameterOwnerWire {
                local_ordinal,
                evaluated_value: cadmpeg_ir::scalar::FiniteReal::new(
                    f64::from(local_ordinal) + 0.5,
                )
                .unwrap(),
                ..parameter_owner_wire(&format!("f3d:{ENTRY}"), SCOPE, *record)
            })
            .unwrap()
        })
        .collect::<Vec<_>>();
    crate::test_support::zip_fixture::with_scan(&archive, |scan| {
        let ctx = cadmpeg_core::decode::test_support::service_decode_context();
        let sources = ParameterScopeSources {
            types: &types,
            parameter_owners: &owners,
            ..Default::default()
        };
        decode_parameter_scopes(&ctx, scan, &sources)
            .unwrap()
            .scopes
    })
}

/// A 604-byte version-3 scope that names the last four of its eight owners as
/// angle and offsets. Its second connector stands at the identity.
fn limited_scope(owners: [u32; 8]) -> Vec<u8> {
    let mut bytes = Vec::new();
    let reference = |bytes: &mut Vec<u8>, target: u32| push_reference_u64(bytes, target.into());
    indexed_header(&mut bytes, *b"276", SCOPE);
    bytes.extend([0; 9]);
    bytes.extend([0; 4]);
    reference(&mut bytes, CONNECTORS[0]);
    bytes.push(0);
    for entry in translation(0.0, 0.0, HEIGHT).as_flattened() {
        bytes.extend(entry.to_le_bytes());
    }
    reference(&mut bytes, CONNECTORS[1]);
    bytes.push(1);
    bytes.extend([0; 4]);
    let [.., angle, x, y, z] = owners;
    for owner in [angle, z, x, y] {
        reference(&mut bytes, owner);
    }
    bytes.extend([0; 2]);
    bytes.extend(0_u32.to_le_bytes());
    bytes.extend(2_u32.to_le_bytes());
    for record in [LOCATORS[0], LOCATORS[1], JOINT] {
        reference(&mut bytes, record);
    }
    lp_utf16(&mut bytes, OWNER_GUID);
    bytes.extend([0; 3]);
    bytes.extend(13_u32.to_le_bytes());
    for record in CONNECTORS
        .into_iter()
        .chain(LOCATORS)
        .chain([JOINT])
        .chain(owners)
    {
        reference(&mut bytes, record);
    }
    bytes.extend(4_u32.to_le_bytes());
    lp_utf16(&mut bytes, "Assemble");
    bytes.extend(1_u32.to_le_bytes());
    bytes.extend([0; 8 + 4 + 3]);
    reference(&mut bytes, TAIL);
    reference(&mut bytes, ADDITIONAL_TAIL);
    bytes.extend([0; 4 + 4 + 8 + 4]);
    reference(&mut bytes, TAIL);
    bytes.extend([0; 2]);
    reference(&mut bytes, TAIL);
    bytes.extend([0; 2]);
    assert_eq!(bytes.len(), 604);
    indexed_header(&mut bytes, *b"258", SCOPE);
    bytes
}

fn aligned_scope(bytes: &[u8], owners: [u32; 8]) -> DesignParameterScope {
    let offsets = indexed_record_offsets_for_test(bytes);
    let types = CONNECTORS
        .into_iter()
        .chain(LOCATORS)
        .map(|record| (u64::from(record), (OWNER_GUID, 1)))
        .chain([
            (u64::from(SCOPE), (assembly_v3::TYPE_GUID, 3)),
            (u64::from(JOINT), (JOINT_TYPE_GUID, 5)),
            (u64::from(ADDITIONAL_TAIL), (ADDITIONAL_TAIL_TYPE_GUID, 1)),
        ])
        .collect::<StreamTypes<'_>>();
    let mut scope = parse_parameter_scope_with_type_guid(
        bytes,
        &offsets,
        SCOPE,
        &"276".to_owned().try_into().unwrap(),
        0,
        Some(assembly_v3::TYPE_GUID),
    )
    .unwrap()
    .expect("a parameter scope");
    scope.id = format!("{STREAM}:design-parameter-scope#{SCOPE}");
    let owners = (0_u32..)
        .zip(owners)
        .map(|(local_ordinal, record)| {
            DesignParameterOwner::try_from(DesignParameterOwnerWire {
                local_ordinal,
                evaluated_value: cadmpeg_ir::scalar::FiniteReal::new(
                    f64::from(local_ordinal) + 1.0,
                )
                .unwrap(),
                ..parameter_owner_wire(STREAM, SCOPE, record)
            })
            .unwrap()
        })
        .collect::<Vec<_>>();
    let grammar = assembly_v3::parse(bytes, &scope, &types).expect("the grammar of version 3");
    let alignment = exact_assembly_alignment_with_types(
        bytes,
        &offsets,
        &scope,
        &owners,
        &types,
        Some(&grammar),
    );
    let DesignScopePayloadMut::Assemble(slot) = scope.payload_mut() else {
        panic!("an Assemble scope")
    };
    *slot = alignment;
    scope
}

fn joint_origin(frame: Option<[[f64; 4]; 4]>) -> DesignParameterScope {
    let mut scope = DesignParameterScope::try_empty(
        &format!("{STREAM}:design-parameter-scope#{}", CONNECTORS[1]),
        DesignFeatureKind::JointOrigin,
        CONNECTORS[1],
    )
    .unwrap();
    let DesignScopePayloadMut::JointOrigin(slot) = scope.payload_mut() else {
        panic!("a JointOrigin scope")
    };
    *slot = frame.map(|frame| DesignJointOriginTransform {
        joint_origin_transform: frame.try_into().unwrap(),
        joint_origin_transform_offset: 60,
        carrier: None,
        reference: None,
    });
    scope
}

const OWNERS: [u32; 8] = [10, 13, 16, 19, 22, 25, 28, 31];

#[test]
fn a_scope_that_the_grammar_reads_keeps_its_facing_and_its_connectors() {
    let bytes = limited_scope(OWNERS);
    let mut scopes = [aligned_scope(&bytes, OWNERS), joint_origin(None)];
    let mut losses = Vec::new();
    bind_joint_origin_frames_from_assemblies(&bytes, &mut scopes, &HashSet::new(), &mut losses);
    assert!(losses.is_empty(), "{losses:?}");
    let alignment = scopes[0].assembly_alignment().expect("an alignment");
    assert_eq!(alignment.angle(), 5.0);
    assert_eq!(alignment.offset(), [6.0, 7.0, 8.0]);
    assert_eq!(alignment.frame_sense, Some(DesignJointFrameSense::Aligned));
    let frames = alignment.operand_frames().expect("two connectors");
    assert_eq!(
        frames.each_ref().map(|frame| frame.reference_record_index),
        CONNECTORS
    );
    assert_eq!(
        frames.map(|frame| frame.transform),
        [HEIGHT, 0.0].map(|height| translation(0.0, 0.0, height).try_into().unwrap())
    );
    assert_eq!(
        scopes[1].joint_origin_transform(),
        Some(SketchPlacementMatrix::IDENTITY)
    );
}

#[test]
fn an_envelope_matrix_one_unit_in_the_last_place_away_is_the_frame_of_its_joint_origin() {
    let bytes = limited_scope(OWNERS);
    for (height, discarded) in [(HEIGHT.next_up(), false), (HEIGHT + 1.0, true)] {
        let mut envelope = aligned_scope(&bytes, OWNERS);
        let alignment = envelope.assembly_alignment_mut().expect("an alignment");
        alignment.form = None;
        alignment.frame_sense = None;
        let mut scopes = [envelope, joint_origin(Some(translation(0.0, 0.0, height)))];
        let direct = HashSet::from([scopes[1].byte_offset()]);
        let mut losses = Vec::new();
        bind_joint_origin_frames_from_assemblies(&bytes, &mut scopes, &direct, &mut losses);
        assert_eq!(
            losses
                .iter()
                .map(|loss| loss.code.clone())
                .collect::<Vec<_>>(),
            Vec::from_iter(
                discarded
                    .then(|| { F3dLossCode::AssemblyJointOriginEnvelopeMatrixDiscarded.kind() })
            ),
            "{height}"
        );
    }
}
