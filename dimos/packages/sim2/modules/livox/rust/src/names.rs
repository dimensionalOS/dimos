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

//! sim2's name resolution (dimos.packages.sim2.protocols.names.resolve): a namespaced frame found among a compiled world's (shortened) names.

/// The name `wanted` is among `names`, or None: itself, else the one name with its leaf under all its namespaces (else the longest front of them that holds just one), else the one name ending in it.
pub fn resolved<'a>(names: &'a [String], wanted: &str) -> Option<&'a str> {
    if let Some(found) = names.iter().find(|name| *name == wanted) {
        return Some(found);
    }
    let segments: Vec<&str> = wanted.split('/').collect();
    let (leaf, namespaces) = segments.split_last()?;
    for count in (1..=namespaces.len()).rev() {
        let under = &namespaces[..count];
        let mut owned = names.iter().filter(|name| {
            let parts: Vec<&str> = name.split('/').collect();
            parts.last() == Some(leaf) && is_under(under, &parts[..parts.len() - 1])
        });
        if let (Some(first), None) = (owned.next(), owned.next()) {
            return Some(first);
        }
    }
    let mut tail = names
        .iter()
        .filter(|name| name.rsplit('/').next() == Some(wanted));
    match (tail.next(), tail.next()) {
        (Some(first), None) => Some(first),
        _ => None,
    }
}

/// Whether each namespace is among `parents`, in order (each after the one before).
fn is_under(namespaces: &[&str], parents: &[&str]) -> bool {
    let mut remaining = parents.iter();
    namespaces
        .iter()
        .all(|namespace| remaining.any(|parent| parent == namespace))
}

#[cfg(test)]
mod tests {
    use super::resolved;

    fn names(list: &[&str]) -> Vec<String> {
        list.iter().map(|name| name.to_string()).collect()
    }

    #[test]
    fn a_namespaced_frame_is_the_one_name_under_its_namespaces() {
        let bodies = names(&[
            "/office/spawns/main/M20/base_link/front_lidar/airy/lidar_link",
            "/office/spawns/main/M20/base_link/rear_lidar/airy/lidar_link",
            "main/base_link",
        ]);
        assert_eq!(
            resolved(&bodies, "main/front_lidar/airy/lidar_link"),
            Some(bodies[0].as_str())
        );
        assert_eq!(resolved(&bodies, "main/base_link"), Some("main/base_link"));
        assert_eq!(resolved(&bodies, "base_link"), Some("main/base_link"));
        // Two lidar_links under main: neither is the one.
        assert_eq!(resolved(&bodies, "main/lidar_link"), None);
        assert_eq!(resolved(&bodies, "nothing"), None);
    }
}
