// SPDX-License-Identifier: Apache-2.0
use super::super::state;
use super::super::tests::{
    block, corners, pierced, pocketed, rectangle, rings, step_history, Case, Face, Ring, STREAM,
};
use super::*;
use crate::design::extrude_travel::TravelEnd;
use crate::design::scope_histories::ScopeHistories;
use crate::design::sketches::SketchFrame;
use crate::design::test_support::empty_sketch;
use crate::test_support::extrusion::{extrusion, group};
use cadmpeg_f3d_native::records::feature::extrude::limit_face::DesignOccurrencePlace;
use cadmpeg_f3d_native::records::feature::extrude::profile_places::DesignProfilePlaces;
use cadmpeg_f3d_native::records::feature::extrude::DesignExtrudeOperation;
use cadmpeg_f3d_native::records::feature::scope::DesignScopePayloadMut;
use cadmpeg_f3d_native::records::sketch_placement::{
    DesignSketchFrame, DesignSketchFrameForm, SketchPlacementMatrix,
};
use cadmpeg_f3d_native::records::topology::construction::DesignConstructionOperandRole;
use cadmpeg_f3d_native::records::topology::sketch_profile::DesignSketchProfileOperand;
use cadmpeg_ir::math::{Point3, Vector3};
use DesignExtrudeOperation::{Cut, Join, NewBody};

const GROUP: u32 = 120;
const MEMBER: u32 = 130;
const SKETCH: u32 = 42;

/// An Extrude whose selection names a Sketch at the height `height`.
struct Held {
    case: Case,
    before: Vec<Face>,
    after: Vec<Face>,
    height: f64,
    /// The Sketch and the region groups of each member of the profile group.
    members: Vec<(u32, Vec<DesignProfileRegionGroup>)>,
    lost: bool,
    operand: Option<DesignSketchProfileOperand>,
    is_placed: bool,
    /// Whether a loss reports the profile as unread.
    is_reported: bool,
}

impl Held {
    fn new(case: Case, before: Vec<Face>, after: Vec<Face>, height: f64) -> Self {
        Self {
            case,
            before,
            after,
            height,
            members: vec![(SKETCH, rings(&[4]))],
            lost: false,
            operand: None,
            is_placed: false,
            is_reported: true,
        }
    }

    /// A new body of the height 6 over a rectangle in the plane at 3.
    fn body() -> Self {
        let after = block(10, [1, 5], [2, 4], [3, 9]);
        Self::new(Case::new(NewBody, 6.0, &[]), Vec::new(), after, 3.0)
    }

    fn with(self, members: &[(u32, Vec<DesignProfileRegionGroup>)]) -> Self {
        Self {
            members: members.to_vec(),
            ..self
        }
    }

    /// The height of the profile plane, the regions, and the message of the one
    /// loss that stays.
    fn read(&self) -> Option<(f64, Vec<Vec<Ring>>, String)> {
        let placements = [SKETCH, SKETCH + 1].map(placement);
        let sketches = [&placements[0], &placements[1]].map(|placement| {
            let mut sketch = empty_sketch(crate::record_ids::neutral_sketch_id(placement));
            sketch.frame = SketchFrame::new(
                Point3::new(3.0, -2.0, self.height),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap();
            sketch
        });
        let selections = (0..)
            .zip(&self.members)
            .map(|(ordinal, (owner, groups))| self.selection(ordinal, *owner, groups))
            .collect::<Vec<_>>();
        let members = selections
            .iter()
            .map(|selection| selection.record_index)
            .collect::<Vec<_>>();
        let role = DesignConstructionOperandRole::ExtrudeProfile;
        let groups = [group(10, GROUP, &members, role)];
        let mut scopes = [self.case.scope()];
        if let DesignScopePayloadMut::Extrude(Some(extrude)) = scopes[0].payload_mut() {
            extrude.extrude_profile.clone_from(&self.operand);
        }
        let histories = [step_history(&self.before, &self.after)];
        let (found, mut losses) = {
            let native = PlanarProfileRef::Native(groups[0].id.clone());
            let mut made = extrusion(&scopes[0], ProfileRef::Planar(native), self.case.travel());
            made.profile_places = self.is_placed.then(places);
            let unread = F3dLossCode::FeatureProfileRegionUnresolved
                .note("the profile stays native")
                .with_entity(made.feature.as_str());
            let losses = if self.is_reported {
                vec![unread]
            } else {
                Vec::new()
            };
            let inputs = Inputs {
                histories: &histories,
                scope_histories: &ScopeHistories::default(),
                linear_tolerance: 1.0e-6,
                angular_tolerance: 1.0e-9,
            };
            let sources = Sources {
                groups: &groups,
                selections: &selections,
                placements: &placements,
                sketches: &sketches,
            };
            let found = read(std::slice::from_ref(&made), &inputs, &sources, &losses);
            (found, losses)
        };
        let [profile] = found.as_slice() else {
            return None;
        };
        losses.retain(|loss| !profile.settles(loss));
        losses.extend(profile.losses());
        let [loss] = losses.as_slice() else {
            panic!("one loss: {losses:?}")
        };
        assert_eq!(
            loss.code,
            F3dLossCode::FeatureExtrudeProfileCapAssumed.kind()
        );
        let message = loss.message.clone();
        assert!(message.contains(sketches[0].id.as_str()), "{message}");
        let (height, regions) = corners(profile);
        state(&mut scopes, found);
        assert!(scopes[0].extrude_cap_profile().is_some());
        Some((height, regions, message))
    }

    fn selection(
        &self,
        ordinal: u32,
        owner: u32,
        groups: &[DesignProfileRegionGroup],
    ) -> DesignProfileCurveSelection {
        let record = MEMBER + 10 * ordinal;
        DesignProfileCurveSelection {
            id: format!("{STREAM}:design-profile-curve-selection#{record}"),
            scope_record_index: 10,
            group_record_index: GROUP,
            group_member_ordinal: ordinal,
            record_index: record,
            byte_offset: 0,
            owner_text: owner.to_string(),
            owner_text_offset: 0,
            sketch_scope_record_index: owner + 1,
            sketch_scope_offset: 0,
            scope_sketch_containers: Vec::new(),
            identity_record_offset: 0,
            identity_end_offset: 0,
            lost_reference_records: if self.lost { vec![900] } else { Vec::new() },
            groups: groups.to_vec(),
        }
    }
}

fn places() -> DesignProfilePlaces {
    let place = || DesignOccurrencePlace {
        keys: Vec::new(),
        placement: SketchPlacementMatrix::IDENTITY,
    };
    DesignProfilePlaces {
        group_record_index: GROUP,
        own: place(),
        source: place(),
    }
}

fn placement(entity: u32) -> DesignSketchPlacement {
    DesignSketchPlacement {
        id: format!("{STREAM}:design-sketch-placement#{entity}"),
        scope_record_index: None,
        entity_id: format!("Sketch_{entity}").try_into().unwrap(),
        display_name: None,
        visibility: None,
        class_tag: "400".to_owned().try_into().unwrap(),
        record_index: entity,
        paired_class_tag: "400".to_owned().try_into().unwrap(),
        frame: DesignSketchFrame::new(0, DesignSketchFrameForm::ScopeCompact).unwrap(),
    }
}

/// The Sketch-profile operand `MEMBER` that selects one region of the Sketch
/// `entity`, with an exterior ring of each of the sizes `outer`.
fn operand(entity: u32, outer: &[u32]) -> DesignSketchProfileOperand {
    let member = |curve: u32| {
        cadmpeg_core::json!({
            "kind": 3, "kind_offset": 0, "curve_primary_id": curve, "curve_primary_id_offset": 0,
            "incidence_words": [0, 0, 0, 0, 1, 1, 0, 0], "incidence_words_offset": 0
        })
    };
    let regions = outer
        .iter()
        .map(|size| {
            let members = (1..=*size).map(member).collect::<Vec<_>>();
            cadmpeg_core::json!({"member_count_offset": 0, "members": members})
        })
        .collect::<Vec<_>>();
    cadmpeg_core::serde_erase::json::from_value(cadmpeg_core::json!({
        "scope_reference_ordinal": 0, "record_index": MEMBER, "byte_offset": 0, "class_tag": "411",
        "asset_id": "00000000-0000-0000-0000-000000000001", "asset_id_offset": 1,
        "entity_id": format!("Sketch_{entity}"), "entity_suffix": entity,
        "entity_reference_offset": 2, "paired_class_tag": "262", "paired_byte_offset": 3,
        "region_selection": {
            "record_index": 4, "byte_offset": 0, "class_tag": "382", "region_count_offset": 0,
            "regions": regions, "companion_class_tag": "291", "companion_byte_offset": 0
        }
    }))
    .unwrap()
}

#[test]
fn the_step_shows_the_profile_that_its_sketch_no_longer_bounds() {
    let (height, regions, message) = Held::body().read().unwrap();
    assert_eq!(
        (height, regions),
        (3.0, vec![vec![rectangle([1.0, 5.0], [2.0, 4.0])]])
    );
    assert!(message.contains("gives no region"), "{message}");

    let whole = block(10, [0, 9], [0, 9], [0, 9]);
    let square = [vec![rectangle([2.0, 5.0], [2.0, 5.0])]];
    let hole = pierced(&[([2, 5], [2, 5])]);
    let through = Case::through(TravelEnd::ThroughAll, true, &[]);
    for (case, after) in [
        (Case::new(Cut, -4.0, &[]), pocketed(5)),
        (Case::new(Cut, -9.0, &[]), hole.clone()),
        (through, hole),
    ] {
        let read = Held::new(case, whole.clone(), after, 9.0).read().unwrap();
        assert_eq!((read.0, read.1.as_slice()), (9.0, &square[..]));
    }
}

#[test]
fn a_sketch_profile_operand_gives_its_regions_and_its_sketch() {
    for outer in [&[4][..], &[4, 4]] {
        let held = Held {
            operand: Some(operand(SKETCH, outer)),
            ..Held::body()
        };
        assert!(held.read().is_some(), "{outer:?}");
    }
    for (entity, outer) in [(SKETCH, &[4, 5][..]), (SKETCH + 9, &[4][..])] {
        let held = Held {
            operand: Some(operand(entity, outer)),
            ..Held::body()
        };
        assert!(held.read().is_none(), "{outer:?}");
    }
    let beside = Held {
        operand: Some(operand(SKETCH, &[4])),
        ..Held::body().with(&[(SKETCH, rings(&[4])), (SKETCH, rings(&[4]))])
    };
    assert!(beside.read().is_none());
}

#[test]
fn several_members_select_regions_of_one_sketch() {
    let after = [
        block(10, [1, 5], [2, 4], [3, 9]),
        block(30, [6, 8], [2, 4], [3, 9]),
    ]
    .concat();
    let two = |owners: [u32; 2]| {
        Held {
            after: after.clone(),
            ..Held::body()
        }
        .with(&owners.map(|owner| (owner, rings(&[4]))))
    };
    assert_eq!(two([SKETCH, SKETCH]).read().unwrap().1.len(), 2);
    assert!(two([SKETCH, SKETCH + 1]).read().is_none());
}

#[test]
fn a_step_that_contradicts_the_selection_shows_no_profile() {
    let refused: [(&str, Held); 7] = [
        (
            "a Sketch in another plane",
            Held {
                height: 4.0,
                ..Held::body()
            },
        ),
        (
            "another number of loops",
            Held::body().with(&[(SKETCH, rings(&[4, 4]))]),
        ),
        (
            "another number of regions",
            Held::body().with(&[(SKETCH, [rings(&[4]), rings(&[4])].concat())]),
        ),
        (
            "another operation",
            Held {
                case: Case::new(Join, 5.0, &[]),
                ..Held::body()
            },
        ),
        (
            "a profile with the places of two components",
            Held {
                is_placed: true,
                ..Held::body()
            },
        ),
        (
            "a lost member",
            Held {
                lost: true,
                ..Held::body()
            },
        ),
        (
            "a profile that is read",
            Held {
                is_reported: false,
                ..Held::body()
            },
        ),
    ];
    for (name, held) in refused {
        assert!(held.read().is_none(), "{name}");
    }
}
