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
//! byte in every message of the type. The fingerprint comes with the offsets, since a payload
//! under a type's name is only laid out as the type when it starts with it.

use std::collections::BTreeMap;

use proc_macro2::{Span, TokenStream as TokenStream2};
use quote::quote;

use super::{is_primitive, parse_source, primitive_size, qualified, LcmStruct, ALL_FILES};

const FINGERPRINT_BYTES: usize = 8;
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
    let structs = embedded_structs().map_err(|e| syn::Error::new(Span::call_site(), e))?;
    let stamped = structs.keys().filter_map(|name| {
        let stamp = first_stamp(&structs, name)?.after(FINGERPRINT_BYTES);
        let fingerprint = fingerprint(&structs, name, &mut Vec::new());
        let (seconds, count) = (stamp.seconds, option_tokens(stamp.count));
        Some(quote!(#name => (#fingerprint, #seconds, #count)))
    });
    Ok(quote! {
        /// Where a message type keeps its stamp, as byte offsets into its LCM payload.
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct StampOffset {
            /// What a payload of the type starts with, as a big-endian integer.
            pub fingerprint: u64,
            /// The stamp's seconds, a big-endian int32. Its nanoseconds are the next int32.
            pub seconds: usize,
            /// The int32 length of the array whose first element holds the stamp, for a stamp in an array.
            pub count: Option<usize>,
        }

        /// The stamp of the LCM type `message_name` (`sensor_msgs.Image`), if every message of the type has one at the same place.
        pub fn stamp_offset(message_name: &str) -> Option<StampOffset> {
            let (fingerprint, seconds, count) = match message_name {
                #(#stamped,)*
                _ => return None,
            };
            Some(StampOffset { fingerprint, seconds, count })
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
        for s in parse_source(source).map_err(|e| format!("{file}.lcm: {e}"))? {
            structs.insert(s.full_name(), s);
        }
    }
    Ok(structs)
}

fn definition<'a>(structs: &'a Structs, ty: &str) -> &'a LcmStruct {
    structs
        .get(ty)
        .unwrap_or_else(|| panic!("dimos/messages does not define {ty}"))
}

/// The fingerprint a payload of the type starts with, which lcm-gen works out from the type's
/// own hash and those of the types nested in it. `parents` are the types being worked out.
fn fingerprint<'a>(structs: &'a Structs, ty: &str, parents: &mut Vec<&'a str>) -> u64 {
    let (name, s) = structs
        .get_key_value(ty)
        .unwrap_or_else(|| panic!("dimos/messages does not define {ty}"));
    if parents.contains(&name.as_str()) {
        return 0;
    }
    parents.push(name);
    let mut hash = s.hash;
    for member in s.members.iter().filter(|member| !is_primitive(&member.ty)) {
        hash = hash.wrapping_add(fingerprint(structs, &member_type(s, member), parents));
    }
    parents.pop();
    hash.rotate_left(1)
}

/// The bytes a type takes in every message, or None when that depends on the message.
fn fixed_size(structs: &Structs, ty: &str) -> Option<usize> {
    if is_primitive(ty) {
        // A string, alone among the primitives, has no size of its own.
        return Some(primitive_size(ty)).filter(|size| *size > 0);
    }
    let s = definition(structs, ty);
    let mut size = 0;
    for member in &s.members {
        size += constant_count(member)? * fixed_size(structs, &member_type(s, member))?;
    }
    Some(size)
}

fn member_type(s: &LcmStruct, member: &super::LcmMember) -> String {
    if is_primitive(&member.ty) {
        member.ty.clone()
    } else {
        qualified(&member.ty, &s.package)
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
    let s = definition(structs, ty);
    let mut offset = 0;
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for member in &s.members {
        let ty = member_type(s, member);
        let in_member = if TIME_TYPES.contains(&ty.as_str()) {
            is_stamp(s, &member.name).then_some(Stamp {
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
        for s in parse_source(loaded).unwrap() {
            structs.insert(s.full_name(), s);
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

    #[test]
    fn fingerprints_are_the_ones_payloads_start_with() {
        let structs = embedded_structs().unwrap();
        let fingerprint = |name| fingerprint(&structs, name, &mut Vec::new());
        // What the generated Python classes pack ahead of a message. A TFMessage nests three levels.
        assert_eq!(fingerprint("std_msgs.Header"), 0x2FDB11453BE64AF7);
        assert_eq!(fingerprint("tf2_msgs.TFMessage"), 0xC2B8A1C33A8923EC);
    }
}
