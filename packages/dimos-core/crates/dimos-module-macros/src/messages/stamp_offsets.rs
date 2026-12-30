// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! `stamp_offsets!()`: where each dimos message type keeps its stamp, as byte offsets into its LCM payload.
//!
//! An LCM payload is its type's 8-byte fingerprint, then the fields in declared order with
//! nested structs inline. So a stamp that only fixed-size fields come before sits at the same
//! byte in every message of the type, found by the fingerprint the payload starts with.

use std::collections::BTreeMap;

use proc_macro2::{Span, TokenStream as TokenStream2};
use quote::quote;

use super::{
    is_primitive, lcm_fingerprint, parse_source, primitive_size, qualified, LcmStruct, ALL_FILES,
};

const FINGERPRINT_BYTES: usize = std::mem::size_of::<u64>();
const TIME_TYPES: [&str; 2] = ["std_msgs.Time", "builtin_interfaces.Time"];
const HEADER: &str = "std_msgs.Header";
const COUNT_TYPE: &str = "int32_t";

type Structs = BTreeMap<String, LcmStruct>;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Stamp {
    seconds: usize,
    /// Where the length of the array holding the stamp is, when the stamp is in an array.
    count: Option<usize>,
}

impl Stamp {
    fn after(self, bytes: usize) -> Self {
        Self {
            seconds: self.seconds + bytes,
            count: self.count.map(|count| count + bytes),
        }
    }
}

pub fn expand(input: TokenStream2) -> syn::Result<TokenStream2> {
    if !input.is_empty() {
        return Err(syn::Error::new_spanned(
            input,
            "stamp_offsets! takes no arguments",
        ));
    }
    let structs = embedded_structs().map_err(|error| syn::Error::new(Span::call_site(), error))?;
    // Types laid out alike share a fingerprint, and their stamps are at the same bytes.
    let mut by_fingerprint = BTreeMap::new();
    for name in structs.keys() {
        if let Some(stamp) = first_stamp(&structs, name) {
            by_fingerprint
                .entry(lcm_fingerprint(&structs, name))
                .or_insert(stamp.after(FINGERPRINT_BYTES));
        }
    }
    let sample_headers = structs.iter().filter_map(|(name, owner)| {
        let header = "world_msgs.SampleHeader";
        let mut offset = FINGERPRINT_BYTES;
        if name != header {
            let mut fields = owner.members.iter();
            loop {
                let field = fields.next()?;
                let ty = member_type(owner, field);
                if field.dimensions.is_empty() && ty == header {
                    break;
                }
                offset += constant_count(field)? * fixed_size(&structs, &ty)?;
            }
        }
        let fingerprint = lcm_fingerprint(&structs, name);
        Some(quote!(#fingerprint => Some(#offset)))
    });
    let stamped = by_fingerprint.iter().map(|(fingerprint, stamp)| {
        let (seconds, count) = (stamp.seconds, option_tokens(stamp.count));
        quote!(#fingerprint => (#seconds, #count))
    });
    Ok(quote! {
        /// Offset of the SampleHeader's simulation nanoseconds, including the fingerprint.
        pub fn sample_time_offset(fingerprint: u64) -> Option<usize> {
            match fingerprint {
                #(#sample_headers,)*
                _ => None,
            }
        }

        /// Where a message type keeps its stamp, as byte offsets into its LCM payload.
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct StampOffset {
            /// The stamp's seconds, a big-endian int32. Its nanoseconds are the next int32.
            pub seconds: usize,
            /// The int32 length of the array whose first element holds the stamp, for a stamp in an array.
            pub count: Option<usize>,
        }

        /// The stamp of the LCM type whose payloads start with `fingerprint`, if every message of the type has one at the same place.
        pub fn stamp_offset(fingerprint: u64) -> Option<StampOffset> {
            let (seconds, count) = match fingerprint {
                #(#stamped,)*
                _ => return None,
            };
            Some(StampOffset { seconds, count })
        }
    })
}

fn option_tokens(value: Option<usize>) -> TokenStream2 {
    match value {
        Some(value) => quote!(Some(#value)),
        None => quote!(None),
    }
}

/// Every dimos message this crate embeds, by `pkg.Type`.
fn embedded_structs() -> Result<Structs, String> {
    let mut structs = Structs::new();
    for (file, source) in ALL_FILES {
        let parsed = parse_source(source).map_err(|error| format!("{file}.lcm: {error}"))?;
        for lcm_struct in parsed {
            structs.insert(lcm_struct.full_name(), lcm_struct);
        }
    }
    Ok(structs)
}

fn definition<'a>(structs: &'a Structs, ty: &str) -> &'a LcmStruct {
    structs
        .get(ty)
        .unwrap_or_else(|| panic!("packages/dimos-core/msgs does not define {ty}"))
}

/// The bytes a type takes in every message, or None when that depends on the message.
fn fixed_size(structs: &Structs, ty: &str) -> Option<usize> {
    if is_primitive(ty) {
        // A string, alone among the primitives, has no size of its own.
        return Some(primitive_size(ty)).filter(|size| *size > 0);
    }
    let owner = definition(structs, ty);
    let mut size = 0;
    for member in &owner.members {
        size += constant_count(member)? * fixed_size(structs, &member_type(owner, member))?;
    }
    Some(size)
}

fn member_type(owner: &LcmStruct, member: &super::LcmMember) -> String {
    if is_primitive(&member.ty) {
        member.ty.clone()
    } else {
        qualified(&member.ty, &owner.package)
    }
}

/// How many values a member holds, when its type says so.
fn constant_count(member: &super::LcmMember) -> Option<usize> {
    let mut count = 1;
    for dimension in &member.dimensions {
        count *= dimension.size.parse::<usize>().ok()?;
    }
    Some(count)
}

/// Whether a time field says when the message's data was captured: a header's `stamp`, or a
/// field called `timestamp` in the messages that have no header. Other times, such as the
/// stamp of the goal a status is about, say something else.
fn is_stamp(owner: &LcmStruct, field: &str) -> bool {
    (owner.full_name() == HEADER && field == "stamp") || field == "timestamp"
}

/// The first stamp in a type that only fixed-size fields come before, from the type's start.
fn first_stamp(structs: &Structs, ty: &str) -> Option<Stamp> {
    if is_primitive(ty) {
        return None;
    }
    let owner = definition(structs, ty);
    let mut offset = 0;
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for member in &owner.members {
        let ty = member_type(owner, member);
        let in_member = if TIME_TYPES.contains(&ty.as_str()) {
            is_stamp(owner, &member.name).then_some(Stamp {
                seconds: 0,
                count: None,
            })
        } else {
            first_stamp(structs, &ty)
        };
        let Some(count) = constant_count(member) else {
            // A variable-length array ends the fixed part. Its first element may hold the stamp.
            let [dimension] = member.dimensions.as_slice() else {
                return None;
            };
            let stamp = in_member.filter(|stamp| stamp.count.is_none())?;
            return Some(Stamp {
                seconds: offset + stamp.seconds,
                count: Some(*counts.get(dimension.size.as_str())?),
            });
        };
        if let (Some(stamp), true) = (in_member, count > 0) {
            return Some(stamp.after(offset));
        }
        if member.dimensions.is_empty() && ty == COUNT_TYPE {
            counts.insert(&member.name, offset);
        }
        offset += count * fixed_size(structs, &ty)?;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_first_stamp_behind_fixed_size_fields() {
        let mut structs = embedded_structs().unwrap();
        let loaded = "package p;
            struct Loaded { std_msgs.Time load_time; std_msgs.Header header; }
            struct Goal { std_msgs.Time stamp; double tolerance; }";
        for lcm_struct in parse_source(loaded).unwrap() {
            structs.insert(lcm_struct.full_name(), lcm_struct);
        }
        let stamp = |name| first_stamp(&structs, name).map(|stamp| (stamp.seconds, stamp.count));

        // The header's seq, then its stamp.
        assert_eq!(stamp("std_msgs.Header"), Some((4, None)));
        // Two array lengths ahead of the header.
        assert_eq!(stamp("sensor_msgs.PointCloud2"), Some((12, None)));
        // In the first transform, when transforms_length says there is one.
        assert_eq!(stamp("tf2_msgs.TFMessage"), Some((8, Some(0))));
        // load_time is a time but not a stamp, so the header's is the first.
        assert_eq!(stamp("p.Loaded"), Some((12, None)));
        // A stamp outside a header is some other time, here when the goal was set.
        assert_eq!(stamp("p.Goal"), None);
        assert_eq!(stamp("std_msgs.String"), None);
    }
}
