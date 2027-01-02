// SPDX-License-Identifier: Apache-2.0
//! Read the profile of an Extrude whose stored selection gives no region of the
//! Sketch that it names
//! ([spec §3.1](https://github.com/cadmpeg/cadmpeg/blob/main/docs/formats/f3d.md#31-design-metadata)).
//!
//! A Sketch that changed after the step can lack the picked curves. The stored
//! step still shows the profile, and the Sketch gives its plane.

use cadmpeg_f3d_native::ids::native_stream;
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;
use cadmpeg_f3d_native::records::feature::scope_layout::sole;
use cadmpeg_f3d_native::records::sketch_placement::DesignSketchPlacement;
use cadmpeg_f3d_native::records::topology::construction::DesignConstructionOperandGroup;
use cadmpeg_f3d_native::records::topology::entity_selection::{
    DesignProfileCurveSelection, DesignProfileRegionGroup,
};
use cadmpeg_ir::report::loss::LossNote;

use super::{record, CapProfile, Inputs, Source};
use crate::design::decode::operands::limit_places::selects_profile;
use crate::design::decode::operands::sketch_profiles::{region_groups, SketchlessProfile};
use crate::design::extrusions::Extrusion;
use crate::design::profile_select::selection_in_group;
use crate::design::profiles::{PlanarProfileRef, ProfileRef};
use crate::design::sketches::Sketch;
use crate::loss::F3dLossCode;

pub(crate) struct Sources<'a> {
    pub(crate) groups: &'a [DesignConstructionOperandGroup],
    pub(crate) selections: &'a [DesignProfileCurveSelection],
    pub(crate) placements: &'a [DesignSketchPlacement],
    pub(crate) sketches: &'a [Sketch],
}

/// The profiles of the `extrusions` that `losses` reports as unread.
pub(crate) fn read(
    extrusions: &[Extrusion<'_>],
    inputs: &Inputs<'_>,
    sources: &Sources<'_>,
    losses: &[LossNote],
) -> Vec<CapProfile> {
    let unresolved = F3dLossCode::FeatureProfileRegionUnresolved.kind();
    extrusions
        .iter()
        .filter(|extrusion| {
            matches!(
                extrusion.profile,
                ProfileRef::Planar(
                    PlanarProfileRef::Native(_) | PlanarProfileRef::SketchSelection { .. }
                )
            ) && extrusion.profile_places.is_none()
                && losses
                    .iter()
                    .any(|loss| loss.code == unresolved && loss.is_about(&extrusion.feature))
        })
        .filter_map(|extrusion| inputs.in_held_sketch(extrusion, sources))
        .collect()
}

impl Inputs<'_> {
    /// The profile that the step of `extrusion` shows in the plane of its
    /// Sketch.
    fn in_held_sketch(
        &self,
        extrusion: &Extrusion<'_>,
        sources: &Sources<'_>,
    ) -> Option<CapProfile> {
        let scope = extrusion.scope;
        let (groups, sketch) = sources.selected(scope)?;
        let plane = sketch.frame.unit()?;
        let selection = SketchlessProfile {
            scope_id: scope.id.clone(),
            asset_guid: String::new(),
            is_foreign: false,
            owner_text: String::new(),
            normal: plane.normal.get(),
            groups,
            cached_faces: None,
            is_turned: false,
        };
        let step = self.step(scope)?;
        let (shown, source) = self
            .end_faces(&selection, extrusion, &step)
            .map(|shown| {
                let met = shown.met;
                (shown, Source::EndFaces { met })
            })
            .or_else(|| {
                let shown = self.mouths(&selection, extrusion, &step)?;
                Some((shown, Source::Mouths))
            })
            .or_else(|| {
                let shown = self.feet(&selection, extrusion, &step)?;
                Some((shown, Source::Feet))
            })?;
        let off = shown
            .frame
            .origin
            .get()
            .vector_from(plane.origin.get())
            .dot(plane.normal.get());
        if !self.level(off, 0.0) {
            return None;
        }
        Some(CapProfile {
            scope_id: scope.id.clone(),
            feature: extrusion.feature.clone(),
            profile: record(&shown)?,
            source,
            foreign_asset: None,
            assumed_kind: None,
            from_cache: false,
            is_turned_back: false,
            held_sketch: Some(sketch.id.clone()),
        })
    }
}

impl<'a> Sources<'a> {
    /// The stored groups of the sole profile selection of `scope`, and the one
    /// planar Sketch that it names.
    fn selected(
        &self,
        scope: &DesignParameterScope,
    ) -> Option<(Vec<DesignProfileRegionGroup>, &'a Sketch)> {
        let stream = native_stream(&scope.id)?;
        if scope.extrude_native_profiles().is_some() {
            return None;
        }
        let profiles = self
            .groups
            .iter()
            .filter(|group| {
                selects_profile(group)
                    && group.scope_record_index == scope.record_index
                    && native_stream(&group.id) == Some(stream)
            })
            .collect::<Vec<_>>();
        let (groups, placement) = match (scope.extrude_profile(), profiles.as_slice()) {
            (Some(operand), groups)
                if groups
                    .iter()
                    .all(|group| group.holds_only(operand.record_index)) =>
            {
                let placement = DesignSketchPlacement::sole_of_sketch(
                    self.placements,
                    stream,
                    &operand.entity_id,
                )?;
                (region_groups(operand.planar_region_selection()?), placement)
            }
            (None, [group]) => self.of_members(group, stream)?,
            _ => return None,
        };
        let id = crate::record_ids::neutral_sketch_id(placement);
        let sketch = self.sketches.iter().find(|sketch| sketch.id == id)?;
        Some((
            groups.into_iter().map(without_repeated_rings).collect(),
            sketch,
        ))
    }

    /// The stored groups of the members of `group`, which all select curves of
    /// one Sketch.
    fn of_members(
        &self,
        group: &DesignConstructionOperandGroup,
        stream: &str,
    ) -> Option<(Vec<DesignProfileRegionGroup>, &'a DesignSketchPlacement)> {
        let members = group
            .members()
            .iter()
            .map(|member| {
                sole(self.selections.iter().filter(|selection| {
                    selection_in_group(selection, group) && selection.record_index == member.value
                }))
            })
            .collect::<Option<Vec<_>>>()?;
        let owner = members.first()?.owner_text.as_str();
        if members
            .iter()
            .any(|member| member.reference_lost() || member.owner_text != owner)
        {
            return None;
        }
        let suffix = owner.parse::<u64>().ok()?;
        let placement = DesignSketchPlacement::sole_of_suffix(self.placements, stream, suffix)?;
        let groups = members
            .iter()
            .flat_map(|member| member.groups.iter().cloned())
            .collect();
        Some((groups, placement))
    }
}

/// `group` with each exterior ring of its first region once. A stored region can
/// list one exterior ring twice.
fn without_repeated_rings(mut group: DesignProfileRegionGroup) -> DesignProfileRegionGroup {
    let mut exteriors = Vec::new();
    group.region.retain(|ring| {
        let curves = ring
            .entries
            .iter()
            .map(|entry| (entry.primary_id, entry.secondary_id))
            .collect::<Vec<_>>();
        if !ring.outer {
            return true;
        }
        let is_new = !exteriors.contains(&curves);
        exteriors.push(curves);
        is_new
    });
    group
}

#[cfg(test)]
mod tests;
