// SPDX-License-Identifier: Apache-2.0
//! The profile of an Extrude that its stored step shows.

use cadmpeg_core::serde_erase::json;

use crate::validate::parameter_scopes::extrude_cap_profile_holds;
use cadmpeg_f3d_native::records::feature::extrude::cap_profile::DesignExtrudeCapProfile;
use cadmpeg_f3d_native::records::feature::scope::{
    DesignExtrudeScope, DesignFeatureKind, DesignParameterScope, DesignScopePayloadMut,
};
use cadmpeg_f3d_native::records::topology::sketch_profile::DesignSketchProfileOperand;

fn shown() -> DesignExtrudeCapProfile {
    json::from_value(cadmpeg_core::json!({
        "origin": {"x": 0.0, "y": 0.0, "z": 4.0},
        "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
        "u_axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "regions": [{"outer": [{"curve": {
            "kind": "circle", "value": {"center": {"u": 6.0, "v": 1.0}, "radius": 2.0}
        }}]}]
    }))
    .unwrap()
}

fn operand() -> DesignSketchProfileOperand {
    json::from_value(cadmpeg_core::json!({
        "scope_reference_ordinal": 0, "record_index": 101, "byte_offset": 0, "class_tag": "411",
        "asset_id": "00000000-0000-0000-0000-000000000001", "asset_id_offset": 1,
        "entity_id": "0_42", "entity_suffix": 42, "entity_reference_offset": 2,
        "paired_class_tag": "262", "paired_byte_offset": 3
    }))
    .unwrap()
}

fn holds(shown: DesignExtrudeCapProfile, operand: Option<DesignSketchProfileOperand>) -> bool {
    let mut scope =
        DesignParameterScope::try_empty("f3d:test:scope#42", DesignFeatureKind::Extrude, 42)
            .unwrap();
    let DesignScopePayloadMut::Extrude(payload) = scope.payload_mut() else {
        panic!("an Extrude scope");
    };
    *payload = Some(DesignExtrudeScope {
        extrude_profile: operand,
        extrude_cap_profile: Some(shown),
        ..DesignExtrudeScope::default()
    });
    extrude_cap_profile_holds(&scope)
}

#[test]
fn a_shown_profile_has_a_frame_and_regions_with_or_without_a_sketch_operand() {
    assert!(holds(shown(), None));
    assert!(holds(shown(), Some(operand())));
    for change in [
        |shown: &mut DesignExtrudeCapProfile| shown.regions.clear(),
        |shown: &mut DesignExtrudeCapProfile| shown.regions[0].outer.clear(),
        |shown: &mut DesignExtrudeCapProfile| shown.u_axis = shown.normal,
    ] {
        let mut changed = shown();
        change(&mut changed);
        assert!(!holds(changed, None));
    }
}
