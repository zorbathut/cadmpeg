// SPDX-License-Identifier: Apache-2.0
//! Take the stored profile normal of a selection into the component of its
//! Extrude, where the component stands once and an occurrence turns it, and drop
//! the selections whose component has no such place. The selections of lost
//! faces keep their normal. The normal has the frame of the root component, and
//! the B-rep states have the frame of the component. An Extrude that stores the
//! place of its component at the pick is compared with that place. A very small
//! turn is taken out of the normal where the stored one gives no profile.

use std::collections::BTreeSet;

use cadmpeg_core::CodecError;
use cadmpeg_ir::math::Vector3;

use super::super::{aligned, opposed_normal::turned};
use super::{SketchlessProfile, EPS_NORMAL};
use crate::container::ContainerScan;
use crate::design::decode::components::{decode_local_components, StreamComponents};
use crate::design::decode::scopes::component_context::scope_components;
use crate::design::extrusions::Extrusion;
use cadmpeg_f3d_native::ids::native_stream;
use cadmpeg_f3d_native::records::entity_header::SegmentType;
use cadmpeg_f3d_native::records::feature::assembly_features::DesignComponentOccurrence;
use cadmpeg_f3d_native::records::feature::extrude::profile_places::DesignProfilePlaces;
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;
use cadmpeg_f3d_native::records::recipes::DesignComponentNamingSpace;
use cadmpeg_f3d_native::records::sketch_placement::SketchPlacementMatrix;

pub(crate) struct Sources<'a> {
    pub(crate) extrusions: &'a [Extrusion<'a>],
    pub(crate) scopes: &'a [DesignParameterScope],
    pub(crate) types: &'a [SegmentType],
    pub(crate) naming_spaces: &'a [DesignComponentNamingSpace],
    pub(crate) occurrences: &'a [DesignComponentOccurrence],
}

pub(crate) fn drop_turned(
    scan: &ContainerScan<'_>,
    selections: &mut Vec<SketchlessProfile>,
    sources: &Sources<'_>,
) -> Result<(), CodecError> {
    let may_turn = |selection: &SketchlessProfile| {
        !sources.stores_a_place(selection)
            && sources.occurrences.iter().any(|occurrence| {
                native_stream(&occurrence.id) == native_stream(&selection.scope_id)
                    && turns(occurrence, selection.normal)
            })
    };
    if !selections.iter().any(may_turn) {
        return Ok(());
    }
    let owners = scope_components(scan, sources.scopes, sources.types)?;
    let streams = decode_local_components(scan, sources.naming_spaces)?;
    selections.retain_mut(|selection| {
        if !may_turn(selection) {
            return true;
        }
        let normal = native_stream(&selection.scope_id).and_then(|stream| {
            let component = owners.get(&selection.scope_id).copied().flatten()?;
            let components = streams.get(stream)?;
            let occurrences = sources
                .occurrences
                .iter()
                .filter(|held| native_stream(&held.id) == Some(stream))
                .collect::<Vec<_>>();
            let component = u64::from(component);
            if keeps(selection.normal, component, components, &occurrences) {
                return Some(selection.normal);
            }
            selection.is_turned = true;
            in_component(selection.normal, component, components, &occurrences)
        });
        if selection.cached_faces.is_some() {
            selection.is_turned |= normal.is_none();
            return true;
        }
        match normal {
            Some(normal) => {
                selection.normal = normal;
                true
            }
            None => false,
        }
    });
    Ok(())
}

/// The ones of `selections` that an occurrence turns by less than the bound of
/// [`drop_turned`] and by more than the angle `angular`, with the normal in the
/// component of their Extrude.
pub(crate) fn slightly_turned<'s>(
    scan: &ContainerScan<'_>,
    selections: impl Iterator<Item = &'s SketchlessProfile>,
    sources: &Sources<'_>,
    angular: f64,
) -> Result<Vec<SketchlessProfile>, CodecError> {
    let open = selections
        .filter(|selection| {
            !selection.is_turned
                && !sources.stores_a_place(selection)
                && sources.occurrences.iter().any(|occurrence| {
                    native_stream(&occurrence.id) == native_stream(&selection.scope_id)
                        && [
                            occurrence.transform().map(|placement| placement.value),
                            current_place(occurrence),
                        ]
                        .into_iter()
                        .flatten()
                        .any(|placement| {
                            let normal = turned(placement, selection.normal);
                            !aligned(normal, selection.normal, angular)
                        })
                })
        })
        .collect::<Vec<_>>();
    if open.is_empty() {
        return Ok(Vec::new());
    }
    let owners = scope_components(scan, sources.scopes, sources.types)?;
    let streams = decode_local_components(scan, sources.naming_spaces)?;
    let found = open.into_iter().filter_map(|selection| {
        let stream = native_stream(&selection.scope_id)?;
        let component = owners.get(&selection.scope_id).copied().flatten()?;
        let occurrences = sources
            .occurrences
            .iter()
            .filter(|held| native_stream(&held.id) == Some(stream))
            .collect::<Vec<_>>();
        let components = streams.get(stream)?;
        let normal = slightly_off(
            selection.normal,
            u64::from(component),
            components,
            &occurrences,
            angular,
        )?;
        Some(SketchlessProfile {
            normal,
            ..selection.clone()
        })
    });
    Ok(found.collect())
}

/// The place that `occurrence` has now in the root component, when the design
/// stores it apart from the place of its insertion.
fn current_place(occurrence: &DesignComponentOccurrence) -> Option<SketchPlacementMatrix> {
    match occurrence.current_pose.as_ref()?.transform {
        Some(transform) => transform.rows().try_into().ok(),
        None => Some(SketchPlacementMatrix::IDENTITY),
    }
}

/// The direction `normal` of the root component in the frame of `component`,
/// where it has nearly the same coordinates there. The present place of the
/// sole occurrence comes before the places of insertion.
fn slightly_off(
    normal: Vector3,
    component: u64,
    components: &StreamComponents,
    occurrences: &[&DesignComponentOccurrence],
    angular: f64,
) -> Option<Vector3> {
    let mut placed = occurrences
        .iter()
        .filter(|held| held.component_record_index == component);
    let now = match (placed.next(), placed.next()) {
        (Some(occurrence), None) => current_place(occurrence),
        _ => None,
    };
    let inside = match now {
        Some(placement) => turned_back(normal, placement),
        None => in_component(normal, component, components, occurrences)?,
    };
    (!aligned(inside, normal, angular) && normal.dot(normal) - inside.dot(normal) <= EPS_NORMAL)
        .then_some(inside)
}

impl Sources<'_> {
    /// Whether the Extrude of `selection` stores the place of its component at
    /// the pick.
    fn stores_a_place(&self, selection: &SketchlessProfile) -> bool {
        self.extrusions.iter().any(|extrusion| {
            extrusion.scope.id == selection.scope_id && extrusion.profile_places.is_some()
        })
    }
}

fn turns(occurrence: &DesignComponentOccurrence, normal: Vector3) -> bool {
    occurrence
        .transform()
        .is_some_and(|placement| moves_axis(placement.value, normal))
}

/// Whether the component of an Extrude was turned at the pick, so that `normal`
/// has another direction in it.
pub(super) fn is_turned(places: &DesignProfilePlaces, normal: Vector3) -> bool {
    moves_axis(places.own.placement, normal)
}

fn moves_axis(placement: SketchPlacementMatrix, axis: Vector3) -> bool {
    axis.dot(axis) - turned(placement, axis).dot(axis) > EPS_NORMAL
}

/// The direction `normal` of the root component in the frame of `component`,
/// where `component` and each one that holds it stand once.
fn in_component(
    normal: Vector3,
    component: u64,
    components: &StreamComponents,
    occurrences: &[&DesignComponentOccurrence],
) -> Option<Vector3> {
    let mut seen = BTreeSet::new();
    let mut placements = Vec::new();
    let mut component = component;
    while components.root_component? != component {
        if !seen.insert(component) {
            return None;
        }
        let mut placed = occurrences
            .iter()
            .filter(|held| held.component_record_index == component);
        let (Some(occurrence), None) = (placed.next(), placed.next()) else {
            return None;
        };
        placements.extend(occurrence.transform().map(|placement| placement.value));
        let (holder, _) = components
            .roots
            .iter()
            .find(|(_, definition)| definition.root_entity == occurrence.owner_entity)?;
        component = *holder;
    }
    Some(placements.into_iter().rev().fold(normal, turned_back))
}

/// The direction that `placement` turns into `axis`.
fn turned_back(axis: Vector3, placement: SketchPlacementMatrix) -> Vector3 {
    let rows = placement.rows();
    let [x, y, z] = [0, 1, 2]
        .map(|column| Vector3::new(rows[0][column], rows[1][column], rows[2][column]).dot(axis));
    Vector3::new(x, y, z)
}

/// Whether each occurrence of `component`, and each one that holds it, leaves
/// `normal` as it is.
fn keeps(
    normal: Vector3,
    component: u64,
    components: &StreamComponents,
    occurrences: &[&DesignComponentOccurrence],
) -> bool {
    let mut seen = BTreeSet::new();
    let mut open = vec![component];
    while let Some(component) = open.pop() {
        if !seen.insert(component) || components.root_component == Some(component) {
            continue;
        }
        let mut placed = false;
        for occurrence in occurrences
            .iter()
            .filter(|held| held.component_record_index == component)
        {
            placed = true;
            let holder = components
                .roots
                .iter()
                .find(|(_, definition)| definition.root_entity == occurrence.owner_entity);
            let Some((holder, _)) = holder.filter(|_| !turns(occurrence, normal)) else {
                return false;
            };
            open.push(*holder);
        }
        if !placed {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests;
