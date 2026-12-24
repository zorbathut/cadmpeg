// SPDX-License-Identifier: Apache-2.0
//! Offsets along the normals of faces where the profile sketch belongs to
//! another component than the extrusion.

use super::direction_to_target::with_plane;
use super::other_component::to_other_component;
use super::*;
use crate::design_v11::body::tests::scope_at;
use crate::records::feature::owner::DesignScopeOwner;
use crate::records::feature::scope::DesignFeatureKind;
use crate::records::identity::Located;
use crate::records::sketch_placement::SketchPlacementMatrix;
use crate::records::topology::construction::{
    DesignConstructionOperandFlag, DesignConstructionOperandTransform,
    DesignConstructionOperandTransformDraft,
};

const TARGET: F3dLossCode = F3dLossCode::FeatureExtrudeTargetOffsetAssumed;
const DIRECTION: F3dLossCode = F3dLossCode::FeatureExtrudeTargetDirectionAssumed;
const START: F3dLossCode = F3dLossCode::FeatureExtrudeStartOffsetDirectionAssumed;
const SKETCH: u32 = 60;

/// The placement of the sketch's component that the profile group names.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Placed {
    /// Turned by 180 degrees about x and moved along z.
    Turned,
    Aligned,
    /// The carrier states that the placement is not the identity, without the
    /// matrix.
    Unstated,
    /// The group names no placements.
    Absent,
}

/// `document` with its profile sketch in another component.
fn sketch_elsewhere(mut document: Document, placed: Placed) -> Document {
    let records = &mut document.records;
    let mut sketch = scope_at(DesignFeatureKind::Sketch, SKETCH);
    sketch.product_owner = Some(DesignScopeOwner::Document);
    records.design_parameter_scopes.push(sketch);
    records.design_sketch_placements[0].scope_record_index = Some(SKETCH);
    if placed == Placed::Absent {
        return document;
    }
    let frame = &mut records.design_construction_operand_groups[0].frame;
    frame.auxiliary_records = [(200, 36), (201, 47)]
        .map(|(value, offset)| Located { value, offset })
        .to_vec();
    if placed == Placed::Turned {
        frame.try_set_trailing_transforms(vec![turned()]).unwrap();
    } else {
        let flag = DesignConstructionOperandFlag {
            record_index: 210,
            byte_offset: 1_000,
            class_tag: "321".to_owned().try_into().unwrap(),
            value: placed == Placed::Aligned,
            value_offset: 1_022,
        };
        frame.try_set_trailing_flags(vec![flag]).unwrap();
    }
    document
}

fn turned() -> DesignConstructionOperandTransform {
    let transform = SketchPlacementMatrix::try_from([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, 2.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    DesignConstructionOperandTransform::try_new(DesignConstructionOperandTransformDraft {
        record_index: 210,
        byte_offset: 1_000,
        class_tag: "321".to_owned().try_into().unwrap(),
        transform: transform.unwrap(),
        transform_offset: 1_022,
        following_record_index: 211,
        following_byte_offset: 1_152,
        following_class_tag: "322".to_owned().try_into().unwrap(),
    })
    .unwrap()
}

/// An extrusion to 2 mm past the face whose outward normal is +Z or, `down`,
/// -Z in the frame of the bodies.
fn past_face(down: bool, reversed: bool, placed: Placed) -> Stated {
    let form = Form {
        reversed,
        ..to(DesignExtrudeExtent::OneSidedToFace)
    };
    let document = over_face(form, UP, down).groups([end(1, 120, 121)]);
    sketch_elsewhere(length(document, "Side1Offset", 2.0), placed).stated()
}

/// The profile normal +Z of the sketch is -Z in the frame of the bodies where
/// the component of the sketch is turned.
#[test]
fn a_target_offset_takes_the_profile_normal_in_the_frame_of_the_face() {
    for placed in [Placed::Turned, Placed::Aligned] {
        for down in [false, true] {
            for reversed in [false, true] {
                let stated = past_face(down, reversed, placed);
                let travels_down = reversed != (placed == Placed::Turned);
                let expected = if down == travels_down {
                    parameter(0)
                } else {
                    negated(0)
                };
                let case = format!("{placed:?} {down} {reversed}");
                assert_eq!(
                    target(limits(&stated).1).1,
                    Some(&LimitOffset::Distance(expected)),
                    "{case}"
                );
                assert!(stated.noted(TARGET), "{case}");
                assert!(stated.noted(DIRECTION), "{case}");
            }
        }
    }
}

#[test]
fn a_target_offset_without_the_placement_of_the_sketch_is_an_option() {
    for placed in [Placed::Unstated, Placed::Absent] {
        for down in [false, true] {
            let stated = past_face(down, false, placed);
            assert_eq!(target(limits(&stated).1).1, None, "{placed:?} {down}");
            assert_eq!(
                extrude(&stated).native_options[&cadmpeg_ir::codec_name!("f3d:Side1Offset")],
                NativeOption::Length(parameter(0))
            );
            assert!(!stated.noted(TARGET), "{placed:?} {down}");
            assert!(stated.noted(DIRECTION), "{placed:?} {down}");
        }
    }
}

/// A start face at an offset of 2 mm. Without the placement of the sketch, the
/// offset is a distance along the travel.
#[test]
fn a_start_offset_takes_the_profile_normal_in_the_frame_of_the_face() {
    let form = Form {
        start: DesignExtrudeStart::FromFace,
        ..DISTANCE
    };
    let inclined = Vector3::new(0.8, 0.0, 0.6);
    let literal = Dimension::Literal(Length::new(-2.0 / 0.6).unwrap());
    for (placed, normal, down, expected) in [
        (Placed::Turned, UP, false, negated(0)),
        (Placed::Turned, UP, true, parameter(0)),
        (Placed::Turned, inclined, false, literal),
        (Placed::Aligned, UP, false, parameter(0)),
        (Placed::Aligned, UP, true, negated(0)),
        (Placed::Absent, UP, false, parameter(0)),
        (Placed::Absent, UP, true, parameter(0)),
    ] {
        let start = faces(1, 120, 121, DesignExtrudeFaceRole::Start);
        let document = over_face(form, normal, down).groups([start]);
        let document = length(document, "ProfileOffset", 2.0);
        let document = length(document, "AlongDistance", 8.0);
        let stated = sketch_elsewhere(document, placed).stated();
        let Some(ExtrudeOrigin::Faces { offset, .. }) = &extrude(&stated).origin else {
            panic!("expected start faces")
        };
        assert_eq!(*offset, Some(expected), "{placed:?} {normal:?} {down}");
        assert!(stated.noted(START), "{placed:?} {normal:?} {down}");
    }
}

/// A start work plane faces along the travel only in the frame of the profile
/// sketch.
#[test]
fn the_offset_of_a_start_plane_of_another_component_is_charged() {
    let form = Form {
        start: DesignExtrudeStart::FromFace,
        ..DISTANCE
    };
    for elsewhere in [false, true] {
        let start = faces(1, 130, 131, DesignExtrudeFaceRole::Start);
        let mut document = over_face(form, UP, false)
            .groups([start])
            .entities([entity(131, 39, None)]);
        document
            .records
            .design_parameter_scopes
            .push(work_plane(40));
        let document = length(document, "ProfileOffset", 2.0);
        let mut document = length(document, "AlongDistance", 8.0);
        if elsewhere {
            document = sketch_elsewhere(document, Placed::Turned);
        }
        let stated = document.stated();
        assert!(matches!(
            extrude(&stated).origin,
            Some(ExtrudeOrigin::Plane(_))
        ));
        assert_eq!(stated.noted(START), elsewhere);
    }
}

/// The place of a target face does not give the direction through a turned
/// profile, also where the sketch and the extrusion name one owner.
#[test]
fn a_target_face_gives_no_direction_to_a_turned_profile() {
    for one_owner in [false, true] {
        for z in [8.0, -8.0] {
            for stored in [false, true] {
                let form = Form {
                    reversed: stored,
                    ..to(DesignExtrudeExtent::OneSidedToFace)
                };
                let document = over_face_at(z, form, UP, false).groups([end(1, 120, 121)]);
                let mut document = sketch_elsewhere(document, Placed::Turned);
                if one_owner {
                    document.records.design_parameter_scopes[0].product_owner =
                        Some(DesignScopeOwner::Document);
                }
                let stated = document.stated();
                assert_eq!(reversed(&stated), Some(stored), "{one_owner} {z}");
                assert!(stated.noted(DIRECTION), "{one_owner} {z} {stored}");
            }
        }
    }
}

/// A work plane of the component of the sketch has the frame of the profile.
#[test]
fn a_target_plane_beside_a_turned_profile_gives_the_direction() {
    let document = over_face(to(DesignExtrudeExtent::OneSidedToFace), UP, false);
    let mut document = with_plane(document, -12.0).groups([end(1, 130, 131)]);
    let plane = document.records.design_parameter_scopes.last_mut().unwrap();
    plane.product_owner = Some(DesignScopeOwner::Document);
    let stated = sketch_elsewhere(document, Placed::Turned).stated();
    assert_eq!(reversed(&stated), Some(true));
    assert!(!stated.noted(DIRECTION));
}

/// The target face of a third component faces -Z in the frame of the bodies,
/// and so does the turned profile.
#[test]
fn a_target_in_another_component_takes_its_offset_from_a_turned_profile() {
    for (placed, expected) in [
        (Placed::Turned, Some(parameter(0))),
        (Placed::Aligned, Some(negated(0))),
        (Placed::Absent, None),
    ] {
        let document = length(to_other_component(17.0), "Side1Offset", 2.0);
        let stated = sketch_elsewhere(document, placed).stated();
        let (selection, offset) = target(limits(&stated).1);
        let [pick] = picks(selection) else {
            panic!("one pick")
        };
        assert!(pick.context.is_some(), "{placed:?}");
        let expected = expected.map(LimitOffset::Distance);
        assert_eq!(offset, expected.as_ref(), "{placed:?}");
        assert_eq!(reversed(&stated), Some(false), "{placed:?}");
        assert!(stated.noted(DIRECTION), "{placed:?}");
        assert_eq!(stated.noted(TARGET), expected.is_some(), "{placed:?}");
    }
}
