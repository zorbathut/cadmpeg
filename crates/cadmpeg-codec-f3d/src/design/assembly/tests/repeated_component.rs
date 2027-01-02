// SPDX-License-Identifier: Apache-2.0
//! A joint in a component that the design places several times.

use crate::design::assembly::project_assembly_joints_with_paths;
use crate::design::components::paths::LocalOccurrencePaths;
use crate::design::components::ComponentInserts;
use crate::loss::F3dLossCode;
use cadmpeg_core::json;
use cadmpeg_core::serde_erase::json::from_value;
use cadmpeg_f3d_native::records::feature::assembly::{
    DesignAssemblyAlignment, DesignAssemblyAlignmentForm, DesignAssemblyOperandFrame,
    DesignAssemblyOperandPath, DesignAssemblyOperandPathLink, DesignAssemblyOperandQualifier,
    TYPED_OCCURRENCE_PATH_TYPE_GUID,
};
use cadmpeg_f3d_native::records::feature::scope::{
    DesignFeatureKind, DesignParameterScope, DesignScopePayload,
};
use cadmpeg_f3d_native::records::feature::scope_joint::OperandContainer;
use cadmpeg_f3d_native::records::identity::Located;
use cadmpeg_f3d_native::records::xref::XrefReference;
use cadmpeg_ir::ids::OccurrenceId;
use cadmpeg_ir::products::Occurrence;
use cadmpeg_ir::transform::Transform;

const STREAM: &str = "f3d:Design/BulkStream.dat";
const BASE: &str = "aaaaaaaa-1111-4111-8111-aaaaaaaaaaaa";
const ARM: &str = "bbbbbbbb-2222-4222-8222-bbbbbbbbbbbb";
const IDENTITY: &str = "cccccccc-3333-4333-8333-cccccccccccc";

fn operand(record_index: u32, key: &str) -> DesignAssemblyOperandQualifier {
    let link = DesignAssemblyOperandPathLink {
        locator_reference_offset: 0,
        locator_record_index: record_index - 1,
        locator_class_tag: "337".to_owned().try_into().unwrap(),
        locator_byte_offset: 0,
        locator_scope_reference_offset: 0,
        wrapper_record_index: record_index + 1,
        wrapper_reference_offset: 0,
        wrapper_class_tag: "341".to_owned().try_into().unwrap(),
        wrapper_byte_offset: 0,
        path_reference_offset: 0,
    };
    let path = DesignAssemblyOperandPath::try_new_typed(
        link,
        record_index,
        "384".to_owned().try_into().unwrap(),
        Some(
            TYPED_OCCURRENCE_PATH_TYPE_GUID
                .to_owned()
                .try_into()
                .unwrap(),
        ),
        100,
        vec![Located {
            value: key.to_owned().try_into().unwrap(),
            offset: 200,
        }],
        (0..4)
            .map(|ordinal| Located {
                value: IDENTITY.to_owned().try_into().unwrap(),
                offset: 300 + ordinal,
            })
            .collect(),
    )
    .unwrap();
    DesignAssemblyOperandQualifier::OccurrencePath { path }
}

fn joint_scope() -> DesignParameterScope {
    let mut scope = DesignParameterScope::try_empty(
        &format!("{STREAM}:design-parameter-scope#3"),
        DesignFeatureKind::Assemble,
        3,
    )
    .unwrap();
    let frames = [10, 20].map(|index| DesignAssemblyOperandFrame {
        reference_record_index: index,
        reference_offset: 0,
        transform: Transform::identity().rows().try_into().unwrap(),
        transform_offset: 0,
    });
    let form =
        DesignAssemblyAlignmentForm::qualified(frames, [operand(11, BASE), operand(21, ARM)]);
    scope
        .try_edit(|draft| {
            draft.payload = DesignScopePayload::Assemble(Some(
                DesignAssemblyAlignment::try_new(0.0, [0.0; 3], Vec::new(), Some(form)).unwrap(),
            ));
        })
        .unwrap();
    scope
}

/// The native references of two holders, of a base and of an arm.
fn references() -> Vec<XrefReference> {
    [
        "dddddddd-4444-4444-8444-dddddddddddd",
        "eeeeeeee-5555-4555-8555-eeeeeeeeeeee",
        BASE,
        ARM,
        ARM,
    ]
    .into_iter()
    .enumerate()
    .map(|(ordinal, key)| {
        from_value(json!({
            "id": format!("f3d:xref:reference#{ordinal}"), "ordinal": ordinal,
            "from": "root.f3d", "relative_path": "part.f3d",
            "neutron_role": "role", "neutron_data": "",
            "placement_source": {
                "stream": STREAM, "carrier_record_index": 100 + ordinal,
                "occurrence_guid": key
            }
        }))
        .unwrap()
    })
    .collect()
}

/// The bindings of a design that places one component twice, where the
/// placements hold a base and the arms of the native references `arms`.
fn bindings(arms: [usize; 2]) -> (LocalOccurrencePaths, Vec<Occurrence>) {
    let references = references();
    let mut occurrences = [0, 1, 2, arms[0], 2, arms[1]]
        .into_iter()
        .enumerate()
        .map(|(index, native)| {
            let mut occurrence = Occurrence::new(
                OccurrenceId::mint(format!("f3d:model:occurrence#{index}")).unwrap(),
                crate::xref::document_definition_id("part.f3d"),
                Some(Transform::identity()),
            );
            occurrence.native_ref =
                cadmpeg_ir::native::native_record_id(references[native].id.clone());
            occurrence
        })
        .collect::<Vec<_>>();
    let parents = [None, None, Some(0), Some(0), Some(1), Some(1)];
    let definitions = crate::tree::owned_by(&mut occurrences, &parents);
    (
        LocalOccurrencePaths::new(&[], &references, &definitions, &occurrences, &[]),
        occurrences,
    )
}

#[test]
fn a_joint_in_a_component_placed_twice_names_the_occurrences_of_one_placement() {
    let (paths, occurrences) = bindings([3, 3]);
    let base = [BASE.to_owned()];
    assert!(paths.ambiguous(STREAM, &base));
    assert_eq!(paths.resolve(STREAM, &base), None);
    let projection = project_assembly_joints_with_paths(
        &[joint_scope()],
        &[],
        &ComponentInserts::default(),
        &[],
        &paths,
        &[],
    );
    let [joint] = projection.joints.as_slice() else {
        panic!("one joint: {:#?}", projection.losses)
    };
    for (connector, occurrence) in joint.connectors.iter().zip(&occurrences[2..4]) {
        assert!(
            matches!(
                &connector.operand.container,
                OperandContainer::Occurrence { occurrence: named, .. } if *named == occurrence.id
            ),
            "{:?}",
            connector.operand
        );
    }
}

#[test]
fn a_joint_whose_key_names_two_native_occurrences_stays_unprojected() {
    let (paths, _) = bindings([3, 4]);
    let projection = project_assembly_joints_with_paths(
        &[joint_scope()],
        &[],
        &ComponentInserts::default(),
        &[],
        &paths,
        &[],
    );
    assert!(projection.joints.is_empty());
    assert_eq!(
        crate::test_support::loss_codes(&projection.losses),
        [F3dLossCode::AssemblyJointUnprojected.kind()]
    );
}
