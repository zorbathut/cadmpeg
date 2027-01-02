// SPDX-License-Identifier: Apache-2.0
//! The face in the plane that an Extrude without a stored distance starts in.

use super::{End, Inputs, Shown, Step};
use crate::design::decode::operands::sketch_profiles::SketchlessProfile;
use crate::design::extrude_travel::{TravelEnd, TravelSides};
use crate::design::extrusions::Extrusion;
use crate::design::profile_select::cap_regions::HistoricalTopologyIndex;
use cadmpeg_f3d_native::records::feature::extrude::DesignExtrudeOperation;

impl Inputs<'_> {
    /// The profile that the faces in the start plane show, where the travel runs
    /// on one side to a target or through all. Its far end has no known plane. A
    /// Cut makes such a face where it starts in the body, and no point that it
    /// makes or removes lies before that plane or beside the profile. A face that
    /// takes the place of one with its outline is the end of a moved face.
    pub(super) fn starts(
        &self,
        selection: &SketchlessProfile,
        extrusion: &Extrusion<'_>,
        step: &Step,
    ) -> Option<Shown> {
        let travel = &extrusion.travel;
        let TravelSides::One(TravelEnd::Faces { .. } | TravelEnd::ThroughAll) = &travel.sides
        else {
            return None;
        };
        let start = travel.start_height()?;
        let ahead = travel.sign()?;
        let outward = match travel.operation {
            DesignExtrudeOperation::NewBody | DesignExtrudeOperation::Join => -ahead,
            DesignExtrudeOperation::Cut => ahead,
            DesignExtrudeOperation::Intersect => return None,
        };
        let end = End {
            outward,
            beyond: -ahead,
            from_profile: start,
        };
        let normal = selection.normal.unit()?;
        let after = HistoricalTopologyIndex::new(&step.after);
        let before = HistoricalTopologyIndex::new(&step.before);
        let shown = self.shown_at(&end, (step, &after, &before), normal, selection);
        let [shown] = <[Shown; 1]>::try_from(shown).ok()?;
        let gone = step
            .before
            .faces
            .iter()
            .copied()
            .filter(|face| !step.after.faces.contains(face))
            .collect::<Vec<_>>();
        let is_moved = self
            .parallel_faces(&step.before, &before, &gone, normal, outward)
            .into_iter()
            .filter_map(|(face, _)| self.region_of(shown.frame, &before, face))
            .any(|region| {
                let region = [region];
                let mut made = shown.regions.iter();
                made.any(|made| self.same_outline(std::slice::from_ref(made), &region))
            });
        if is_moved {
            return None;
        }
        let is_whole = travel.operation != DesignExtrudeOperation::Cut
            || self.is_whole_cut(&shown, step, [start, ahead * f64::INFINITY]);
        is_whole.then_some(shown)
    }
}
