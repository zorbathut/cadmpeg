// SPDX-License-Identifier: Apache-2.0

use crate::design::decode::body::decode_stream;
use crate::records::recipes::ConstructionRecipe;
use crate::test_support::lp_ascii;

type Entry<'a> = (&'a str, u32, &'a [u32]);

fn push(out: &mut Vec<u8>, words: &[u32]) {
    for word in words {
        out.extend_from_slice(&word.to_le_bytes());
    }
}

fn push_entries(out: &mut Vec<u8>, entries: &[Entry<'_>]) {
    push(out, &[u32::try_from(entries.len()).unwrap()]);
    for (identity, key, identities) in entries {
        lp_ascii(out, identity);
        push(out, &[*key, u32::try_from(identities.len()).unwrap()]);
        push(out, identities);
        push(out, &[0]);
    }
}

/// A recipe record of `entries` and the further items `items`, and the indexed
/// header of record 1739 after it.
fn recipe(entries: &[Entry<'_>], items: &[&[Entry<'_>]]) -> Vec<u8> {
    let mut out = Vec::new();
    push(&mut out, &[3]);
    out.extend_from_slice(b"409");
    push(&mut out, &[103]);
    out.extend_from_slice(&[0; 10]);
    push(&mut out, &[1, 3, 1]);
    push_entries(&mut out, entries);
    push(&mut out, &[u32::try_from(items.len()).unwrap()]);
    for item in items {
        push_entries(&mut out, item);
    }
    push(&mut out, &[16]);
    out.extend_from_slice(b"body_recipe_data");
    out.extend_from_slice(&[0; 8]);
    push(&mut out, &[3]);
    out.extend_from_slice(b"397");
    push(&mut out, &[1739]);
    out
}

fn decoded(bytes: &[u8]) -> Vec<ConstructionRecipe> {
    let mut recipes = Vec::new();
    decode_stream(bytes, "Design/BulkStream.dat", &mut recipes).unwrap();
    recipes.sort_by_key(|recipe| recipe.byte_offset);
    recipes
}

/// The Design id and the selector of `recipe`, checked at their offsets.
fn design(bytes: &[u8], recipe: &ConstructionRecipe) -> (String, u32) {
    let design = recipe.design.as_ref().unwrap();
    let selector = design.selector.unwrap();
    let id_at = usize::try_from(design.id.offset).unwrap();
    let selector_at = usize::try_from(selector.byte_offset).unwrap();
    assert_eq!(&bytes[id_at..selector_at], design.id.value.as_bytes());
    assert_eq!(
        bytes[selector_at..selector_at + 4],
        selector.value.to_le_bytes()
    );
    (design.id.value.clone(), selector.value)
}

#[test]
fn a_recipe_with_a_further_item_names_the_body_of_its_last_entry() {
    let entries: &[Entry<'_>] = &[("404", 7, &[]), ("409", 27, &[]), ("492", 12, &[])];
    let items: [&[Entry<'_>]; 4] = [
        &[("", 0, &[468])],
        &[("", 0, &[427, 428, 429, 430, 437, 439])],
        &[("", 0, &[531]), ("", 0, &[553])],
        &[("404", 7, &[]), ("409", 27, &[]), ("492", 12, &[])],
    ];
    for item in items {
        let bytes = recipe(entries, &[item]);
        let recipes = decoded(&bytes);
        assert_eq!(recipes.len(), 1);
        assert_eq!(
            design(&bytes, &recipes[0]),
            ("492".to_owned(), 12),
            "{item:?}"
        );
    }
}

#[test]
fn each_recipe_of_a_stream_reads_its_own_table() {
    let item: &[Entry<'_>] = &[("", 0, &[468])];
    let mut bytes = recipe(&[("404", 7, &[])], &[item]);
    bytes.extend_from_slice(&recipe(&[("425", 6, &[])], &[]));
    bytes.extend_from_slice(&recipe(&[("1861", 3, &[]), ("52", 9, &[])], &[item]));
    let designs = decoded(&bytes)
        .iter()
        .map(|recipe| design(&bytes, recipe))
        .collect::<Vec<_>>();
    assert_eq!(
        designs,
        [
            ("404".to_owned(), 7),
            ("425".to_owned(), 6),
            ("52".to_owned(), 9)
        ]
    );
}

#[test]
fn a_table_that_does_not_end_at_the_family_name_names_no_entry() {
    let item: &[Entry<'_>] = &[("", 0, &[468])];
    let mut bytes = recipe(&[("404", 7, &[])], &[item]);
    let name_at = bytes
        .windows(16)
        .position(|window| window == b"body_recipe_data")
        .unwrap();
    assert!(super::last_entry(&bytes, 0, name_at).is_some());
    assert!(super::last_entry(&bytes, 12, name_at).is_none());
    // The zero word that ends the entry of the further item.
    bytes[name_at - 8] = 1;
    assert!(super::last_entry(&bytes, 0, name_at).is_none());
}
