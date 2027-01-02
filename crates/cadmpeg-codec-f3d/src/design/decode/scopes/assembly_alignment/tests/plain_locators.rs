// SPDX-License-Identifier: Apache-2.0
//! The operand paths behind version-2 locators with typed and with plain
//! references.

use super::{
    assembly_v3, decoded_scopes, lp_utf16, translation, CONNECTORS, JOINT, OWNER_GUID, SCOPE, TAIL,
};
use crate::design::assembly::OPERAND_PATH_LOCATOR_TYPE_GUID;
use crate::design::decode::joint_motion::JOINT_TYPE_GUID;
use crate::design::decode::occurrence_path::PATH_WRAPPER_TYPE_GUID;
use crate::test_support::position::push_path_record;
use crate::test_support::{indexed_header, optional_reference};
use cadmpeg_f3d_native::records::feature::assembly::{
    DesignAssemblyOperandPath, TYPED_OCCURRENCE_PATH_TYPE_GUID,
};
use cadmpeg_f3d_native::records::feature::scope::DesignParameterScope;

const OWNERS: [u32; 4] = [10, 13, 16, 19];
const LOCATORS: [u32; 2] = [100, 103];
const KEYS: [&str; 2] = [
    "aaaaaaaa-1111-4111-8111-aaaaaaaaaaaa",
    "bbbbbbbb-2222-4222-8222-bbbbbbbbbbbb",
];

/// A writer of references in one spelling.
#[derive(Clone, Copy)]
struct Spelling {
    typed: bool,
}

impl Spelling {
    fn reference(self, bytes: &mut Vec<u8>, target: u32) {
        let guid = match target {
            SCOPE => assembly_v3::TYPE_GUID,
            JOINT => JOINT_TYPE_GUID,
            _ if LOCATORS.contains(&target) => OPERAND_PATH_LOCATOR_TYPE_GUID,
            _ if LOCATORS.contains(&(target - 1)) => TYPED_OCCURRENCE_PATH_TYPE_GUID,
            _ if LOCATORS.contains(&(target - 2)) => PATH_WRAPPER_TYPE_GUID,
            _ => OWNER_GUID,
        };
        optional_reference(bytes, target.into(), self.typed.then_some(guid));
    }

    /// A version-3 scope, both of whose connectors stand at the identity.
    fn scope(self) -> Vec<u8> {
        let mut bytes = Vec::new();
        indexed_header(&mut bytes, *b"276", SCOPE);
        bytes.extend([0; 9 + 1 + 3]);
        for connector in CONNECTORS {
            self.reference(&mut bytes, connector);
            bytes.push(1);
        }
        bytes.extend([0; 4]);
        for owner in OWNERS {
            self.reference(&mut bytes, owner);
        }
        bytes.extend([0; 2]);
        bytes.extend(0_u32.to_le_bytes());
        bytes.extend(2_u32.to_le_bytes());
        for record in [LOCATORS[0], LOCATORS[1], JOINT] {
            self.reference(&mut bytes, record);
        }
        lp_utf16(&mut bytes, OWNER_GUID);
        bytes.extend([0; 3]);
        bytes.extend(4_u32.to_le_bytes());
        for owner in OWNERS {
            self.reference(&mut bytes, owner);
        }
        bytes.extend(u32::MAX.to_le_bytes());
        lp_utf16(&mut bytes, "Assemble");
        bytes.extend(1_u32.to_le_bytes());
        bytes.extend([0; 8 + 4 + 3]);
        self.reference(&mut bytes, TAIL);
        if !self.typed {
            bytes.push(0);
        }
        bytes.extend(u32::MAX.to_le_bytes());
        bytes.extend(40_u32.to_le_bytes());
        bytes.extend(0.25_f64.to_le_bytes());
        bytes.extend(40_u32.to_le_bytes());
        self.reference(&mut bytes, TAIL);
        bytes.extend([0; 2]);
        self.reference(&mut bytes, TAIL);
        bytes.extend([0; 2]);
        indexed_header(&mut bytes, *b"258", SCOPE);
        bytes
    }

    /// A locator with the record `path` and its wrapper.
    fn locator(self, record: u32, path: &[u8], construction: bool, pose: bool) -> Vec<u8> {
        let mut bytes = Vec::new();
        indexed_header(&mut bytes, *b"280", record);
        bytes.extend([0; 10]);
        if construction {
            self.reference(&mut bytes, TAIL);
        } else {
            bytes.push(0);
        }
        bytes.push(u8::from(!pose));
        if pose {
            for entry in translation(1.0, 2.0, 3.0).as_flattened() {
                bytes.extend(entry.to_le_bytes());
            }
        }
        self.reference(&mut bytes, SCOPE);
        self.reference(&mut bytes, record + 2);
        bytes.extend(2_u32.to_le_bytes());
        bytes.extend([0; 2]);
        bytes.extend(path);
        indexed_header(&mut bytes, *b"333", record + 2);
        bytes.extend([0; 10]);
        bytes.push(1);
        bytes.extend(1_u32.to_le_bytes());
        self.reference(&mut bytes, record + 1);
        bytes
    }

    fn decoded(self, version: u32, construction: bool, pose: bool) -> DesignParameterScope {
        let paths = [(LOCATORS[0], KEYS[0]), (LOCATORS[1], KEYS[1])].map(|(record, key)| {
            let mut path = Vec::new();
            push_path_record(&mut path, record + 1, &[key], &[]);
            path
        });
        self.decoded_with(version, &paths, construction, pose)
    }

    fn decoded_with(
        self,
        version: u32,
        paths: &[Vec<u8>; 2],
        construction: bool,
        pose: bool,
    ) -> DesignParameterScope {
        let mut bytes = self.scope();
        for (record, path) in LOCATORS.into_iter().zip(paths) {
            bytes.extend(self.locator(record, path, construction, pose));
        }
        indexed_header(&mut bytes, *b"300", TAIL);
        let others = [&CONNECTORS[..], &OWNERS, &[TAIL]].concat();
        let mut scopes = decoded_scopes(
            &bytes,
            &[
                (assembly_v3::TYPE_GUID, 3, &[SCOPE]),
                (JOINT_TYPE_GUID, 4, &[JOINT]),
                (OPERAND_PATH_LOCATOR_TYPE_GUID, version, &LOCATORS),
                (
                    TYPED_OCCURRENCE_PATH_TYPE_GUID,
                    4,
                    &LOCATORS.map(|record| record + 1),
                ),
                (
                    PATH_WRAPPER_TYPE_GUID,
                    1,
                    &LOCATORS.map(|record| record + 2),
                ),
                (OWNER_GUID, 1, &others),
            ],
            &OWNERS,
        );
        assert_eq!(scopes.len(), 1);
        scopes.remove(0)
    }
}

fn keys(scope: &DesignParameterScope) -> Option<Vec<String>> {
    let paths = scope.assembly_alignment()?.operand_path_refs()?;
    Some(
        paths
            .into_iter()
            .flat_map(DesignAssemblyOperandPath::occurrence_guids)
            .map(|key| key.value.as_str().to_owned())
            .collect(),
    )
}

#[test]
fn a_version_two_locator_gives_its_path_with_typed_and_with_plain_references() {
    for typed in [true, false] {
        for construction in [true, false] {
            for pose in [true, false] {
                let scope = Spelling { typed }.decoded(2, construction, pose);
                assert_eq!(
                    keys(&scope).as_deref(),
                    Some(&KEYS.map(str::to_owned)[..]),
                    "typed {typed}, construction {construction}, pose {pose}"
                );
            }
        }
    }
}

#[test]
fn a_version_three_locator_of_the_version_two_length_gives_no_path() {
    for pose in [true, false] {
        let scope = Spelling { typed: false }.decoded(3, true, pose);
        assert!(scope.assembly_alignment().is_some());
        assert_eq!(keys(&scope), None, "pose {pose}");
    }
}

/// The path record of the component that owns the scope, with a pair word.
fn root_path(record: u32, word: u32) -> Vec<u8> {
    let mut bytes = Vec::new();
    cadmpeg_test_support::bytes::push_lp(&mut bytes, "260");
    bytes.extend(u64::from(record).to_le_bytes());
    bytes.extend([0; 6 + 4]);
    lp_utf16(&mut bytes, "00000000-0000-0000-0000-000000000000");
    bytes.extend(0_u32.to_le_bytes());
    bytes.extend(1_u64.to_le_bytes());
    for _ in 0..2 {
        lp_utf16(&mut bytes, OWNER_GUID);
    }
    bytes.extend(2_u32.to_le_bytes());
    bytes.extend(word.to_le_bytes());
    bytes.extend([0; 4]);
    bytes
}

#[test]
fn a_root_path_reads_with_the_pair_word_zero_or_one() {
    for (word, words) in [(0, Some(vec![])), (1, Some(vec![1])), (2, None)] {
        let mut path = Vec::new();
        push_path_record(&mut path, LOCATORS[1] + 1, &[KEYS[1]], &[]);
        let paths = [root_path(LOCATORS[0] + 1, word), path];
        let scope = Spelling { typed: false }.decoded_with(2, &paths, true, true);
        let read = scope
            .assembly_alignment()
            .and_then(|alignment| alignment.operand_path_refs())
            .map(|[root, _]| {
                assert!(root.is_root());
                root.identity_pair_words()
                    .iter()
                    .map(|word| word.value)
                    .collect::<Vec<_>>()
            });
        assert_eq!(read, words, "pair word {word}");
    }
}
