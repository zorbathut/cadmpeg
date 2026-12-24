// SPDX-License-Identifier: Apache-2.0
//! The places of the targets of an extrusion along its profile normal.

use cadmpeg_ir::math::{Point3, Vector3};

use super::{in_profile_frame, starts_off_profile, Group, Measure, Measures, EPS_PARALLEL};
use crate::design::extrude_travel::LimitGroups;
use crate::design::profile_select::face_profile_sets::side_is_stated;
use crate::design_v11::body::Source;
use crate::records::feature::extrude::{
    DesignExtrudeExtent, DesignExtrudePrologue, DesignExtrudeStart,
};
use crate::records::topology::extrude_selection::DesignOperandRole;

/// Smallest distance in millimetres between a start plane and a target plane
/// that has a direction.
const EPS_TRAVEL_MM: f64 = 1e-6;

/// The direction from the start plane to a target plane.
pub(super) struct Toward {
    /// Whether it runs against the profile normal.
    pub(super) reversed: bool,
    /// Whether the target plane without its offset does not lie that way.
    pub(super) by_offset: bool,
}

/// The direction from the start plane to `target`, the target of the first
/// side. `None` where the target is not read as a plane that the whole profile
/// meets on one side of the start plane.
pub(super) fn toward(
    heights: &Heights,
    target: Option<&Group>,
    measures: &Measures,
    source: &Source<'_>,
) -> Option<Toward> {
    let (target, offset) = (target?, side_offset(measures, 0, source)?);
    let [bare, moved] = match heights.above_start(target, offset, source) {
        Some(places) => places.map(|height| (height.abs() > EPS_TRAVEL_MM).then_some(height < 0.0)),
        None => heights.inclined_target(target, offset, source)?,
    };
    moved.map(|reversed| Toward {
        reversed,
        by_offset: bare != Some(reversed),
    })
}

/// How the span between two target planes lies along the profile normal.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct Order {
    /// Whether the span runs against the profile normal.
    pub(super) reversed: bool,
    /// The side whose target ends the span: the first, or the one that is
    /// farther from the start where both lie on one side of it.
    pub(super) last: usize,
    /// Whether both targets lie on one side of the start.
    pub(super) same: bool,
}

impl Order {
    /// The order of the targets at two heights above the start.
    fn of([first, second]: [f64; 2]) -> Option<Self> {
        if (first - second).abs() <= EPS_TRAVEL_MM {
            return None;
        }
        let same = first.min(second) > EPS_TRAVEL_MM || first.max(second) < -EPS_TRAVEL_MM;
        Some(Self {
            reversed: if same { first < 0.0 } else { first < second },
            last: usize::from(same && first.abs() < second.abs()),
            same,
        })
    }
}

/// The order of the two targets of a two-sided extrusion, and whether their
/// planes without the offsets have another. `None` where the two targets are not
/// read as planes parallel to the profile plane, or coincide.
pub(super) fn between(
    heights: &Heights,
    targets: [Option<&Group>; 2],
    measures: &Measures,
    source: &Source<'_>,
) -> Option<(Order, bool)> {
    let place = |side: usize| {
        heights.above_start(targets[side]?, side_offset(measures, side, source)?, source)
    };
    let (first, second) = (place(0)?, place(1)?);
    let order = Order::of([first[1], second[1]])?;
    Some((order, Order::of([first[0], second[0]]) != Some(order)))
}

/// Whether the one target of a two-sided extrusion with another extent lies on
/// its own side of the start, with and without its offset: the first side runs
/// in the direction that `reversed` states, and the second side against it. An
/// extrusion of another form holds no such target.
pub(super) fn on_sides(
    reversed: bool,
    heights: Option<Heights>,
    prologue: DesignExtrudePrologue,
    measures: &Measures,
    faces: &LimitGroups<'_>,
    source: &Source<'_>,
) -> bool {
    use DesignExtrudeExtent as Form;
    let side = match prologue.extent() {
        Some(Form::TwoSidedTargetToDistanceOptionZero) => 0,
        Some(
            Form::TwoSidedDistanceToFace
            | Form::TwoSidedDistanceToFaceControlOne
            | Form::TwoSidedThroughAllToFace,
        ) => 1,
        _ => return true,
    };
    let sign = if reversed == (side == 0) { -1.0 } else { 1.0 };
    heights
        .zip(faces.end().zip(side_offset(measures, side, source)))
        .is_some_and(|(heights, (group, offset))| heights.lies_ahead(group, offset, sign, source))
}

/// The profile plane and the start of an extrusion, from which heights along
/// the profile normal are measured.
#[derive(Clone, Copy)]
pub(super) struct Heights {
    origin: Point3,
    normal: Vector3,
    /// The height of the start above the profile plane.
    start: f64,
}

impl Heights {
    /// `None` where the start is not read as a plane parallel to the profile
    /// plane.
    pub(super) fn read(
        prologue: DesignExtrudePrologue,
        measures: &Measures,
        faces: &LimitGroups<'_>,
        source: &Source<'_>,
    ) -> Option<Self> {
        let (origin, normal) = profile_plane(prologue, source)?;
        let mut heights = Self {
            origin,
            normal,
            start: 0.0,
        };
        let offset = measures.profile_offset.as_ref();
        heights.start = if prologue.start() == DesignExtrudeStart::ProfilePlane {
            0.0
        } else if starts_off_profile(prologue, faces) {
            offset?.value
        } else {
            let [group] = faces.start[..] else {
                return None;
            };
            let [_, moved] =
                heights.above_start(group, stored(offset, "ProfileOffset", source)?, source)?;
            moved
        };
        Some(heights)
    }

    /// Whether the plane that `group` selects is parallel to the profile plane
    /// and lies ahead of the start in the direction `sign`, with and without its
    /// `offset`.
    pub(super) fn lies_ahead(
        &self,
        group: &Group,
        offset: f64,
        sign: f64,
        source: &Source<'_>,
    ) -> bool {
        self.above_start(group, offset, source)
            .is_some_and(|places| places.iter().all(|place| place * sign > EPS_TRAVEL_MM))
    }

    /// Whether the profile meets the plane that `group` selects against the
    /// profile normal, without and with its `offset`. `None` where the
    /// start is not on one side of the plane in the whole profile sketch.
    fn inclined_target(
        &self,
        group: &Group,
        offset: f64,
        source: &Source<'_>,
    ) -> Option<[Option<bool>; 2]> {
        let (at, facing) = limit_plane(group, source)?;
        let along = facing.dot(self.normal);
        if along.abs() <= EPS_PARALLEL {
            return None;
        }
        let across = (1.0 - along * along).max(0.0).sqrt();
        let discs = source.read.profile_sketch_discs(source.scope)?;
        Some([0.0, offset].map(|offset| {
            let mut sides = discs.iter().map(|(centre, radius)| {
                let gap = at.vector_from(*centre).dot(facing) + offset - self.start * along;
                (gap.abs() > radius * across + EPS_TRAVEL_MM)
                    .then_some((gap < 0.0) != (along < 0.0))
            });
            let first = sides.next()??;
            sides.all(|side| side == Some(first)).then_some(first)
        }))
    }

    /// The heights above the start of the plane that `group` selects and of
    /// that plane moved by `offset` along its own normal.
    fn above_start(&self, group: &Group, offset: f64, source: &Source<'_>) -> Option<[f64; 2]> {
        let (at, facing) = limit_plane(group, source)?;
        let along = facing.dot(self.normal);
        let bare = at.vector_from(self.origin).dot(self.normal) - self.start;
        (1.0 - along.abs() <= EPS_PARALLEL).then(|| [bare, bare + along.signum() * offset])
    }
}

/// The target offset of `side`.
fn side_offset(measures: &Measures, side: usize, source: &Source<'_>) -> Option<f64> {
    const ROLES: [&str; 2] = ["Side1Offset", "Side2Offset"];
    stored(measures.offsets[side].as_ref(), ROLES[side], source)
}

/// A point and the profile normal of the profile plane: the plane of the
/// profile sketch, or of the one plane face that is the profile where the
/// prologue states that the profile normal is its outward normal.
fn profile_plane(
    prologue: DesignExtrudePrologue,
    source: &Source<'_>,
) -> Option<(Point3, Vector3)> {
    let (read, scope) = (source.read, source.scope);
    read.profile_plane(scope).or_else(|| {
        if !side_is_stated(Some(prologue), scope.byte_offset()) {
            return None;
        }
        read.plane_face(scope, read.group(scope, DesignOperandRole::PROFILE)?)
    })
}

/// The cosine between the normal of the plane that `group` selects and the
/// profile normal, where both are read in one frame and are not perpendicular.
pub(super) fn facing(
    group: &Group,
    prologue: DesignExtrudePrologue,
    source: &Source<'_>,
) -> Option<f64> {
    let (_, normal) = limit_plane(group, source)?;
    let (_, profile) = profile_plane(prologue, source)?;
    Some(normal.dot(profile)).filter(|cosine| cosine.abs() > EPS_PARALLEL)
}

/// The number of `role`: 0 where the extrusion does not hold it, and `None`
/// where it holds one that does not read.
fn stored(measure: Option<&Measure>, role: &'static str, source: &Source<'_>) -> Option<f64> {
    measure
        .map(|measure| measure.value)
        .or_else(|| source.held(role).is_empty().then_some(0.0))
}

/// A point and the normal of the construction plane that `group` selects, or a
/// point and the outward normal of the plane face that it selects, where it has
/// the frame of the profile sketch.
fn limit_plane(group: &Group, source: &Source<'_>) -> Option<(Point3, Vector3)> {
    let [member] = group.members() else {
        return None;
    };
    if !in_profile_frame(group, source) {
        return None;
    }
    match source.read.plane(source.scope, member.value) {
        Some(plane) => Some((plane.origin.get(), Vector3::from(plane.normal))),
        None => source.read.plane_face(source.scope, group),
    }
}
