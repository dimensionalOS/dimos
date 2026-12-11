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

//! `messages!(dir = "<dimos/messages, relative to the crate>", pkg::Type, ...)`: Rust types for those .lcm files, byte-compatible with lcm-gen.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use proc_macro2::{Span, TokenStream as TokenStream2};
use syn::parse::{Parse, ParseStream, Parser};
use syn::punctuated::Punctuated;

pub mod stamp_offsets;

include!("dimos_module_messages.rs");

// DIMOS_MODULE_FILES: the <pkg>/<Type>.lcm files of DIMOS_MODULE_MESSAGES and what they include, embedded by build.rs.
include!(concat!(env!("OUT_DIR"), "/lcm_files.rs"));

// ALL_FILES: every <pkg>/<Type>.lcm under dimos/messages, embedded by build.rs.
include!(concat!(env!("OUT_DIR"), "/all_lcm_files.rs"));

fn dimos_module_source(package: &str, name: &str) -> Option<&'static str> {
    let key = format!("{package}/{name}");
    DIMOS_MODULE_FILES
        .binary_search_by(|(k, _)| k.cmp(&key.as_str()))
        .ok()
        .map(|i| DIMOS_MODULE_FILES[i].1)
}

/// One `messages!` argument: `dir = "..."` (where dimos/messages is), a dimos type name, or a path to one of the calling crate's own .lcm files.
enum Request {
    Dir(syn::LitStr),
    Name(syn::Path),
    File(syn::LitStr),
}

impl Parse for Request {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        if input.peek(syn::Ident) && input.peek2(syn::Token![=]) {
            let key: syn::Ident = input.parse()?;
            if key != "dir" {
                return Err(syn::Error::new_spanned(
                    key,
                    "the only `key = value` argument is `dir`",
                ));
            }
            input.parse::<syn::Token![=]>()?;
            Ok(Request::Dir(input.parse()?))
        } else if input.peek(syn::LitStr) {
            Ok(Request::File(input.parse()?))
        } else {
            Ok(Request::Name(input.parse()?))
        }
    }
}

/// `messages!` for a module crate, or dimos-module's own call (which generates everything).
pub fn expand(input: TokenStream2, dimos_module_itself: bool) -> syn::Result<TokenStream2> {
    let requests = Punctuated::<Request, syn::Token![,]>::parse_terminated.parse2(input)?;
    let mut requested = Vec::new();
    let mut registry = Registry::new();
    let mut local_paths = Vec::new();
    for request in &requests {
        if let Request::Dir(lit) = request {
            let manifest_dir = std::env::var("CARGO_MANIFEST_DIR").map_err(|_| {
                syn::Error::new_spanned(
                    lit,
                    "CARGO_MANIFEST_DIR is not set, so `dir` has nothing to be relative to",
                )
            })?;
            registry.messages_dir = Ok(resolve_local_path(Path::new(&manifest_dir), &lit.value()));
        }
    }
    for request in &requests {
        match request {
            Request::Dir(_) => {}
            Request::Name(path) => {
                let segments: Vec<String> =
                    path.segments.iter().map(|s| s.ident.to_string()).collect();
                if segments.len() != 2 || path.leading_colon.is_some() {
                    return Err(syn::Error::new_spanned(
                        path,
                        "expected `package::Type` or a \"path/to/File.lcm\", e.g. `geometry_msgs::PoseStamped`",
                    ));
                }
                requested.push((format!("{}.{}", segments[0], segments[1]), path));
            }
            Request::File(lit) => {
                let manifest_dir = std::env::var("CARGO_MANIFEST_DIR").map_err(|_| {
                    syn::Error::new_spanned(lit, "CARGO_MANIFEST_DIR is not set, so a relative .lcm path has nothing to be relative to")
                })?;
                let path = resolve_local_path(Path::new(&manifest_dir), &lit.value());
                let structs =
                    read_local_file(&path).map_err(|e| syn::Error::new_spanned(lit, e))?;
                for s in structs {
                    registry
                        .add_local(s, &path)
                        .map_err(|e| syn::Error::new_spanned(lit, e))?;
                }
                local_paths.push(path);
            }
        }
    }

    for (full_name, path) in &requested {
        registry
            .load(full_name)
            .map_err(|e| syn::Error::new_spanned(path, e))?;
    }
    registry
        .load_locals()
        .map_err(|e| syn::Error::new(Span::call_site(), e))?;

    let shared: BTreeSet<String> = if dimos_module_itself {
        let mut asked: Vec<&str> = requested.iter().map(|(n, _)| n.as_str()).collect();
        asked.sort();
        if asked != DIMOS_MODULE_MESSAGES || !local_paths.is_empty() {
            return Err(syn::Error::new(
                Span::call_site(),
                format!(
                    "dimos-module's messages must match DIMOS_MODULE_MESSAGES in dimos-module-macros: {DIMOS_MODULE_MESSAGES:?}"
                ),
            ));
        }
        BTreeSet::new()
    } else {
        let mut shared_registry = Registry::new();
        for name in DIMOS_MODULE_MESSAGES {
            shared_registry
                .load(name)
                .map_err(|e| syn::Error::new(Span::call_site(), e))?;
        }
        shared_registry.structs.into_keys().collect()
    };

    // Rebuild when a .lcm file it read changes.
    let mut out = String::new();
    for path in local_paths.iter().chain(&registry.read_files) {
        writeln!(
            out,
            "const _: &[u8] = include_bytes!({:?});",
            path.display().to_string()
        )
        .unwrap();
    }
    let mut tokens: TokenStream2 = out.parse().expect("include_bytes! line does not tokenize");
    tokens.extend(registry.generate(&shared));
    Ok(tokens)
}

/// A `messages!` file path: relative to the calling crate's manifest dir, or absolute.
fn resolve_local_path(manifest_dir: &Path, path: &str) -> PathBuf {
    let joined = manifest_dir.join(path);
    joined.canonicalize().unwrap_or(joined)
}

/// Every struct a local .lcm file defines; errors name the file (and line).
fn read_local_file(path: &Path) -> Result<Vec<LcmStruct>, String> {
    let source = std::fs::read_to_string(path)
        .map_err(|e| format!("cannot read message file {}: {e}", path.display()))?;
    let structs = parse_source(&source).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(s) = structs.iter().find(|s| s.package.is_empty()) {
        return Err(format!(
            "{}: struct {} has no package; add e.g. `package my_robot_msgs;`",
            path.display(),
            s.name
        ));
    }
    if structs.is_empty() {
        return Err(format!("{} defines no struct", path.display()));
    }
    Ok(structs)
}

// ── AST ──────────────────────────────────────────────────────────────────────

#[derive(Debug, Clone)]
struct LcmDimension {
    size: String,
    is_constant: bool,
}

#[derive(Debug, Clone)]
struct LcmMember {
    ty: String,
    name: String,
    dimensions: Vec<LcmDimension>,
}

#[derive(Debug, Clone)]
struct LcmConstant {
    ty: String,
    name: String,
    value: String,
}

#[derive(Debug, Clone)]
struct LcmStruct {
    package: String,
    name: String,
    members: Vec<LcmMember>,
    constants: Vec<LcmConstant>,
    hash: u64,
}

impl LcmStruct {
    fn full_name(&self) -> String {
        format!("{}.{}", self.package, self.name)
    }
}

// ── Tokenizer ────────────────────────────────────────────────────────────────

/// Tokens, each with its 1-based line.
fn tokenize(source: &str) -> Result<Vec<(String, usize)>, String> {
    let chars: Vec<char> = source.chars().collect();
    let mut tokens = Vec::new();
    let mut i = 0;
    let mut line = 1;
    while i < chars.len() {
        let c = chars[i];
        let start_line = line;
        if c == '\n' {
            line += 1;
            i += 1;
        } else if c.is_whitespace() {
            i += 1;
        } else if c == '/' && chars.get(i + 1) == Some(&'/') {
            while i < chars.len() && chars[i] != '\n' {
                i += 1;
            }
        } else if c == '/' && chars.get(i + 1) == Some(&'*') {
            i += 2;
            while i < chars.len() && !(chars[i] == '*' && chars.get(i + 1) == Some(&'/')) {
                if chars[i] == '\n' {
                    line += 1;
                }
                i += 1;
            }
            i += 2;
        } else if c.is_ascii_alphabetic() || c == '_' {
            let start = i;
            while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                i += 1;
            }
            tokens.push((chars[start..i].iter().collect(), start_line));
        } else if c == '0' && matches!(chars.get(i + 1), Some('x') | Some('X')) {
            let start = i;
            i += 2;
            while i < chars.len() && chars[i].is_ascii_hexdigit() {
                i += 1;
            }
            tokens.push((chars[start..i].iter().collect(), start_line));
        } else if c.is_ascii_digit() {
            let start = i;
            while i < chars.len() && chars[i].is_ascii_digit() {
                i += 1;
            }
            if chars.get(i) == Some(&'.') {
                i += 1;
                while i < chars.len() && chars[i].is_ascii_digit() {
                    i += 1;
                }
            }
            if matches!(chars.get(i), Some('e') | Some('E')) {
                let mut j = i + 1;
                if matches!(chars.get(j), Some('+') | Some('-')) {
                    j += 1;
                }
                if chars.get(j).is_some_and(|d| d.is_ascii_digit()) {
                    i = j;
                    while i < chars.len() && chars[i].is_ascii_digit() {
                        i += 1;
                    }
                }
            }
            tokens.push((chars[start..i].iter().collect(), start_line));
        } else if "{}[];,=.-".contains(c) {
            tokens.push((c.to_string(), start_line));
            i += 1;
        } else {
            return Err(format!("line {line}: unexpected character {c:?}"));
        }
    }
    Ok(tokens)
}

struct Tokens {
    tokens: Vec<(String, usize)>,
    pos: usize,
}

impl Tokens {
    fn peek(&self) -> Option<&str> {
        self.tokens.get(self.pos).map(|(t, _)| t.as_str())
    }

    fn next(&mut self) -> Result<String, String> {
        let (tok, _) = self
            .tokens
            .get(self.pos)
            .cloned()
            .ok_or_else(|| "unexpected end of file".to_string())?;
        self.pos += 1;
        Ok(tok)
    }

    /// Line of the token just read, where a parse error is.
    fn line(&self) -> usize {
        let i = self
            .pos
            .saturating_sub(1)
            .min(self.tokens.len().saturating_sub(1));
        self.tokens.get(i).map_or(1, |(_, line)| *line)
    }

    fn expect(&mut self, expected: &str) -> Result<(), String> {
        let tok = self.next()?;
        if tok != expected {
            return Err(format!("expected '{expected}', got '{tok}'"));
        }
        Ok(())
    }
}

// ── Parser ───────────────────────────────────────────────────────────────────

fn parse_qualified_name(tok: &mut Tokens) -> Result<String, String> {
    let mut name = tok.next()?;
    while tok.peek() == Some(".") {
        tok.next()?;
        name += ".";
        name += &tok.next()?;
    }
    Ok(name)
}

fn parse_member(tok: &mut Tokens) -> Result<LcmMember, String> {
    let ty = parse_qualified_name(tok)?;
    let name = tok.next()?;
    let mut dimensions = Vec::new();
    while tok.peek() == Some("[") {
        tok.next()?;
        let size = tok.next()?;
        tok.expect("]")?;
        let is_constant = !size.is_empty() && size.chars().all(|c| c.is_ascii_digit());
        dimensions.push(LcmDimension { size, is_constant });
    }
    tok.expect(";")?;
    Ok(LcmMember {
        ty,
        name,
        dimensions,
    })
}

fn parse_constants(tok: &mut Tokens) -> Result<Vec<LcmConstant>, String> {
    let ty = tok.next()?;
    let mut constants = Vec::new();
    loop {
        let name = tok.next()?;
        tok.expect("=")?;
        let mut value = tok.next()?;
        if value == "-" {
            value = format!("-{}", tok.next()?);
        }
        constants.push(LcmConstant {
            ty: ty.clone(),
            name,
            value,
        });
        if tok.peek() != Some(",") {
            break;
        }
        tok.next()?;
    }
    tok.expect(";")?;
    Ok(constants)
}

fn parse_struct(tok: &mut Tokens, package: &str) -> Result<LcmStruct, String> {
    let name = tok.next()?;
    tok.expect("{")?;
    let mut members = Vec::new();
    let mut constants = Vec::new();
    while tok.peek() != Some("}") {
        if tok.peek().is_none() {
            return Err(format!("struct {name} is missing its closing '}}'"));
        }
        if tok.peek() == Some("const") {
            tok.next()?;
            constants.extend(parse_constants(tok)?);
        } else {
            members.push(parse_member(tok)?);
        }
    }
    tok.expect("}")?;
    let mut s = LcmStruct {
        package: package.to_string(),
        name,
        members,
        constants,
        hash: 0,
    };
    s.hash = compute_struct_hash(&s);
    Ok(s)
}

fn parse_source(source: &str) -> Result<Vec<LcmStruct>, String> {
    let mut tok = Tokens {
        tokens: tokenize(source)?,
        pos: 0,
    };
    parse_items(&mut tok).map_err(|e| format!("line {}: {e}", tok.line()))
}

fn parse_items(tok: &mut Tokens) -> Result<Vec<LcmStruct>, String> {
    let mut package = String::new();
    let mut structs = Vec::new();
    while tok.peek().is_some() {
        let token = tok.next()?;
        match token.as_str() {
            "package" => {
                package = tok.next()?;
                tok.expect(";")?;
            }
            "struct" => structs.push(parse_struct(tok, &package)?),
            // No enums in the current .lcm files; skip one like lcm_rust_gen.py did.
            "enum" => {
                parse_struct(tok, &package)?;
            }
            other => return Err(format!("unexpected token: {other}")),
        }
    }
    Ok(structs)
}

// lcm-gen's fingerprint, in signed i64 arithmetic (arithmetic right shift).

const LCM_PRIMITIVES: &[&str] = &[
    "int8_t", "int16_t", "int32_t", "int64_t", "float", "double", "string", "boolean", "byte",
];

fn is_primitive(t: &str) -> bool {
    LCM_PRIMITIVES.contains(&t)
}

fn hash_update(v: i64, c: i64) -> i64 {
    ((v << 8) ^ (v >> 55)).wrapping_add(c)
}

fn hash_string_update(mut v: i64, s: &str) -> i64 {
    v = hash_update(v, s.len() as i64);
    for ch in s.chars() {
        v = hash_update(v, ch as i64);
    }
    v
}

fn compute_struct_hash(s: &LcmStruct) -> u64 {
    let mut v: i64 = 0x12345678;
    for member in &s.members {
        v = hash_string_update(v, &member.name);
        if is_primitive(&member.ty) {
            v = hash_string_update(v, &member.ty);
        }
        v = hash_update(v, member.dimensions.len() as i64);
        for dim in &member.dimensions {
            v = hash_update(v, if dim.is_constant { 0 } else { 1 });
            v = hash_string_update(v, &dim.size);
        }
    }
    v as u64
}

/// The fingerprint a payload of the type starts with: the type's own hash and the fingerprints
/// of the types nested in it. The generated `hash_recursive` works out the same at run time.
fn lcm_fingerprint(structs: &BTreeMap<String, LcmStruct>, ty: &str) -> u64 {
    fn nested<'a>(
        structs: &'a BTreeMap<String, LcmStruct>,
        ty: &str,
        parents: &mut Vec<&'a str>,
    ) -> u64 {
        let (name, s) = structs
            .get_key_value(ty)
            .unwrap_or_else(|| panic!("dimos/messages does not define {ty}"));
        if parents.contains(&name.as_str()) {
            return 0;
        }
        parents.push(name);
        let mut hash = s.hash;
        for member in s.members.iter().filter(|m| !is_primitive(&m.ty)) {
            let member_type = qualified(&member.ty, &s.package);
            hash = hash.wrapping_add(nested(structs, &member_type, parents));
        }
        parents.pop();
        hash.rotate_left(1)
    }
    nested(structs, ty, &mut Vec::new())
}

// ── Loading ──────────────────────────────────────────────────────────────────

struct Registry {
    structs: BTreeMap<String, LcmStruct>,
    /// Structs from the calling crate's own .lcm files, with the file each came from.
    local: BTreeMap<String, (LcmStruct, PathBuf)>,
    /// Where dimos messages are read from: the calling crate's checkout (see the module docs).
    messages_dir: Result<PathBuf, String>,
    /// The dimos .lcm files read from `messages_dir`.
    read_files: Vec<PathBuf>,
}

impl Registry {
    fn new() -> Self {
        Self {
            structs: BTreeMap::new(),
            local: BTreeMap::new(),
            messages_dir: Err("messages! needs `dir = \"...\"`, the dimos/messages folder relative to this crate's Cargo.toml".into()),
            read_files: Vec::new(),
        }
    }

    /// The source of dimos message `package.name`: dimos-module's own copy, else the file in `messages_dir`.
    fn dimos_source(&mut self, package: &str, name: &str) -> Result<(String, String), String> {
        let file = format!("{package}/{name}.lcm");
        if let Some(source) = dimos_module_source(package, name) {
            return Ok((source.to_string(), format!("dimos-module's {file}")));
        }
        #[cfg(test)]
        if let Some(source) = tests::all_source(package, name) {
            return Ok((source.to_string(), file));
        }
        let dir = self
            .messages_dir
            .as_ref()
            .map_err(|e| format!("no message `{package}::{name}`: {e}"))?;
        let path = dir.join(&file);
        let source = std::fs::read_to_string(&path).map_err(|_| {
            format!("no message `{package}::{name}`: {} does not exist (a Nix build has to add {file} there)", path.display())
        })?;
        self.read_files.push(path.clone());
        Ok((source, path.display().to_string()))
    }

    /// Register a struct from a local file; it may not shadow a dimos message or another local one.
    fn add_local(&mut self, s: LcmStruct, path: &Path) -> Result<(), String> {
        let full_name = s.full_name();
        if let Ok((_, dimos_file)) = self.dimos_source(&s.package, &s.name) {
            return Err(format!(
                "{} defines {full_name}, which dimos already defines in {dimos_file}; rename it or use another package",
                path.display()
            ));
        }
        if let Some((_, other)) = self.local.get(&full_name) {
            return Err(format!(
                "{full_name} is defined in both {} and {}",
                other.display(),
                path.display()
            ));
        }
        self.local.insert(full_name, (s, path.to_path_buf()));
        Ok(())
    }

    /// Load every local struct and what it includes.
    fn load_locals(&mut self) -> Result<(), String> {
        let names: Vec<String> = self.local.keys().cloned().collect();
        for name in names {
            self.load(&name)?;
        }
        Ok(())
    }

    /// Load `pkg.Name` (a local struct, else a dimos message) and every type it includes.
    fn load(&mut self, full_name: &str) -> Result<(), String> {
        if self.structs.contains_key(full_name) {
            return Ok(());
        }
        let (package, name) = full_name
            .split_once('.')
            .ok_or_else(|| format!("message type `{full_name}` has no package"))?;
        let found = if let Some((s, _)) = self.local.get(full_name) {
            s.clone()
        } else {
            let (source, path) = self.dimos_source(package, name)?;
            let parsed = parse_source(&source).map_err(|e| format!("{path}: {e}"))?;
            parsed
                .into_iter()
                .find(|s| s.package == package && s.name == name)
                .ok_or_else(|| {
                    format!("{path} does not define struct {name} in package {package}")
                })?
        };
        let deps: Vec<String> = found
            .members
            .iter()
            .filter(|m| !is_primitive(&m.ty))
            .map(|m| qualified(&m.ty, package))
            .collect();
        let source_file = self
            .local
            .get(full_name)
            .map(|(_, p)| p.display().to_string());
        self.structs.insert(full_name.to_string(), found);
        for dep in deps {
            self.load(&dep).map_err(|e| match &source_file {
                Some(file) => format!("{file}: {full_name} uses {dep}: {e}"),
                None => e,
            })?;
        }
        Ok(())
    }

    /// `pub mod lcm_msgs` holding a `pub mod <pkg>` per loaded package; `shared` types are re-exported from `::dimos_module::lcm_msgs`.
    fn generate(&self, shared: &BTreeSet<String>) -> TokenStream2 {
        let mut packages: BTreeMap<&str, Vec<&LcmStruct>> = BTreeMap::new();
        for s in self.structs.values() {
            packages.entry(s.package.as_str()).or_default().push(s);
        }
        let mut out = String::from("pub mod lcm_msgs {\n");
        for (package, structs) in &packages {
            writeln!(
                out,
                "#[allow(non_snake_case, non_camel_case_types, non_upper_case_globals, dead_code, unused_imports, clippy::all)]\npub mod {package} {{"
            ).unwrap();
            for s in structs {
                if shared.contains(&s.full_name()) {
                    writeln!(
                        out,
                        "pub use ::dimos_module::lcm_msgs::{package}::{};",
                        s.name
                    )
                    .unwrap();
                    continue;
                }
                let snake = to_snake_case(&s.name);
                writeln!(out, "mod {snake} {{\n{}\n}}", gen_struct(s)).unwrap();
                writeln!(out, "pub use self::{snake}::{};", s.name).unwrap();
            }
            out.push_str("}\n");
        }
        out.push_str("}\n");
        out.parse()
            .expect("dimos_module::messages! generated code that does not tokenize")
    }
}

/// `pkg.Name` for a member type, which may name a type in its own package without one.
fn qualified(member_type: &str, current_pkg: &str) -> String {
    if member_type.contains('.') {
        member_type.to_string()
    } else {
        format!("{current_pkg}.{member_type}")
    }
}

// ── Rust code generation (the structs lcm_rust_gen.py used to emit) ─────────

const RUST_KEYWORDS: &[&str] = &[
    "as", "async", "await", "break", "const", "continue", "crate", "dyn", "else", "enum", "extern",
    "false", "fn", "for", "if", "impl", "in", "let", "loop", "match", "mod", "move", "mut", "pub",
    "ref", "return", "self", "Self", "static", "struct", "super", "trait", "true", "type",
    "unsafe", "use", "where", "while", "yield", "box",
];

fn rust_field_name(name: &str) -> String {
    if RUST_KEYWORDS.contains(&name) {
        format!("r#{name}")
    } else {
        name.to_string()
    }
}

fn to_snake_case(name: &str) -> String {
    // ([A-Z]+)([A-Z][a-z]) -> \1_\2, then ([a-z0-9])([A-Z]) -> \1_\2, then lowercase.
    let chars: Vec<char> = name.chars().collect();
    let mut out = String::new();
    for (i, &c) in chars.iter().enumerate() {
        if i > 0 && c.is_ascii_uppercase() {
            let prev = chars[i - 1];
            let next_lower = chars.get(i + 1).is_some_and(|n| n.is_ascii_lowercase());
            if prev.is_ascii_lowercase()
                || prev.is_ascii_digit()
                || (prev.is_ascii_uppercase() && next_lower)
            {
                out.push('_');
            }
        }
        out.push(c.to_ascii_lowercase());
    }
    out
}

fn rust_type(lcm_type: &str) -> &str {
    match lcm_type {
        "int8_t" => "i8",
        "int16_t" => "i16",
        "int32_t" => "i32",
        "int64_t" => "i64",
        "float" => "f32",
        "double" => "f64",
        "string" => "::std::string::String",
        "boolean" => "bool",
        "byte" => "u8",
        other => other,
    }
}

fn primitive_size(lcm_type: &str) -> usize {
    match lcm_type {
        "int8_t" | "byte" | "boolean" => 1,
        "int16_t" => 2,
        "int32_t" | "float" => 4,
        "int64_t" | "double" => 8,
        _ => 0,
    }
}

/// Path to a struct type from inside its generated `mod <snake>` (two levels below the caller).
fn struct_ref_type(member_type: &str, current_pkg: &str) -> String {
    let full = qualified(member_type, current_pkg);
    let (pkg, name) = full.rsplit_once('.').unwrap();
    format!("super::super::{pkg}::{name}")
}

fn member_rust_type(member: &LcmMember, pkg: &str) -> String {
    let mut result = if is_primitive(&member.ty) {
        rust_type(&member.ty).to_string()
    } else {
        struct_ref_type(&member.ty, pkg)
    };
    for dim in member.dimensions.iter().rev() {
        result = if dim.is_constant {
            format!("[{result}; {}]", dim.size)
        } else {
            format!("::std::vec::Vec<{result}>")
        };
    }
    result
}

fn find_length_fields(s: &LcmStruct) -> BTreeSet<String> {
    s.members
        .iter()
        .flat_map(|m| m.dimensions.iter())
        .filter(|d| !d.is_constant)
        .map(|d| d.size.clone())
        .collect()
}

fn gen_struct(s: &LcmStruct) -> String {
    let mut l: Vec<String> = Vec::new();
    let length_fields = find_length_fields(s);

    l.push(
        "use ::dimos_module::__private::byteorder::{BigEndian, ReadBytesExt, WriteBytesExt};"
            .into(),
    );
    l.push("use ::std::io::{self, Read, Write, Cursor};".into());
    l.push("use ::std::sync::OnceLock;".into());
    // Default is written out: `[T; N]` only derives it up to N = 32.
    l.push("#[derive(Debug, Clone, PartialEq)]".into());
    l.push(format!("pub struct {} {{", s.name));
    for m in &s.members {
        if length_fields.contains(&m.name) {
            continue;
        }
        l.push(format!(
            "    pub {}: {},",
            rust_field_name(&m.name),
            member_rust_type(m, &s.package)
        ));
    }
    l.push("}".into());

    l.push(format!("impl Default for {} {{", s.name));
    l.push("    fn default() -> Self {".into());
    l.push("        Self {".into());
    for m in &s.members {
        if length_fields.contains(&m.name) {
            continue;
        }
        l.push(format!(
            "            {}: {},",
            rust_field_name(&m.name),
            gen_default_value(m, &s.package)
        ));
    }
    l.push("        }".into());
    l.push("    }".into());
    l.push("}".into());

    l.push(format!("impl {} {{", s.name));
    l.push(format!(
        "    pub const HASH: i64 = 0x{:016X}u64 as i64;",
        s.hash
    ));
    l.push(format!("    pub const NAME: &str = \"{}\";", s.full_name()));
    for c in &s.constants {
        l.push(format!(
            "    pub const {}: {} = {};",
            c.name,
            rust_type(&c.ty),
            c.value
        ));
    }
    l.push("    fn packed_fingerprint() -> u64 {".into());
    l.push("        static CACHE: OnceLock<u64> = OnceLock::new();".into());
    l.push(
        "        *CACHE.get_or_init(|| Self::hash_recursive(&mut ::std::vec::Vec::new()))".into(),
    );
    l.push("    }".into());
    gen_hash_recursive(&mut l, s, &length_fields);
    gen_encode(&mut l);
    gen_decode(&mut l);
    gen_encode_one(&mut l, s, &length_fields);
    gen_decode_one(&mut l, s, &length_fields);
    gen_encoded_size(&mut l, s, &length_fields);
    l.push("}".into());
    l.join("\n")
}

fn primitive_zero(lcm_type: &str) -> &'static str {
    match lcm_type {
        "int8_t" => "0i8",
        "int16_t" => "0i16",
        "int32_t" => "0i32",
        "int64_t" => "0i64",
        "float" => "0.0f32",
        "double" => "0.0f64",
        "byte" => "0u8",
        "boolean" => "false",
        "string" => "::std::string::String::new()",
        _ => "Default::default()",
    }
}

fn gen_default_value(m: &LcmMember, pkg: &str) -> String {
    if m.dimensions.iter().any(|d| !d.is_constant) {
        return "::std::vec::Vec::new()".into();
    }
    let mut result = if is_primitive(&m.ty) {
        primitive_zero(&m.ty).to_string()
    } else {
        format!("<{}>::default()", struct_ref_type(&m.ty, pkg))
    };
    for _ in &m.dimensions {
        result = format!("::std::array::from_fn(|_| {result})");
    }
    result
}

fn gen_hash_recursive(l: &mut Vec<String>, s: &LcmStruct, length_fields: &BTreeSet<String>) {
    let nested: Vec<String> = s
        .members
        .iter()
        .filter(|m| !length_fields.contains(&m.name) && !is_primitive(&m.ty))
        .map(|m| struct_ref_type(&m.ty, &s.package))
        .collect();
    l.push("    #[doc(hidden)]".into());
    l.push("    pub fn hash_recursive(parents: &mut ::std::vec::Vec<u64>) -> u64 {".into());
    l.push("        let self_hash = Self::HASH as u64;".into());
    l.push("        if parents.contains(&self_hash) {".into());
    l.push("            return 0;".into());
    l.push("        }".into());
    l.push("        parents.push(self_hash);".into());
    if nested.is_empty() {
        l.push("        let tmphash = self_hash;".into());
    } else {
        l.push("        let mut tmphash = self_hash;".into());
        for nt in nested {
            l.push(format!(
                "        tmphash = tmphash.wrapping_add({nt}::hash_recursive(parents));"
            ));
        }
    }
    l.push("        parents.pop();".into());
    l.push("        tmphash.rotate_left(1)".into());
    l.push("    }".into());
}

fn gen_encode(l: &mut Vec<String>) {
    l.push("    pub fn encode(&self) -> ::std::vec::Vec<u8> {".into());
    l.push("        let mut buf = ::std::vec::Vec::with_capacity(8 + self.encoded_size());".into());
    l.push("        buf.write_u64::<BigEndian>(Self::packed_fingerprint()).unwrap();".into());
    l.push("        self.encode_one(&mut buf).unwrap();".into());
    l.push("        buf".into());
    l.push("    }".into());
}

fn gen_decode(l: &mut Vec<String>) {
    l.push("    pub fn decode(data: &[u8]) -> io::Result<Self> {".into());
    l.push("        let mut cursor = Cursor::new(data);".into());
    l.push("        let hash = cursor.read_u64::<BigEndian>()?;".into());
    l.push("        let expected = Self::packed_fingerprint();".into());
    l.push("        if hash != expected {".into());
    l.push("            return Err(io::Error::new(io::ErrorKind::InvalidData,".into());
    l.push("                format!(\"Hash mismatch: expected {:016x}, got {:016x}\", expected, hash)));".into());
    l.push("        }".into());
    l.push("        Self::decode_one(&mut cursor)".into());
    l.push("    }".into());
}

fn gen_encode_one(l: &mut Vec<String>, s: &LcmStruct, length_fields: &BTreeSet<String>) {
    let buf_name = if s.members.is_empty() { "_buf" } else { "buf" };
    l.push(format!(
        "    pub fn encode_one<W: Write>(&self, {buf_name}: &mut W) -> io::Result<()> {{"
    ));
    for m in &s.members {
        if length_fields.contains(&m.name) {
            let vec_member = s.members.iter().find(|v| {
                v.dimensions
                    .iter()
                    .any(|d| !d.is_constant && d.size == m.name)
            });
            if let Some(v) = vec_member {
                l.push(format!(
                    "        buf.write_i32::<BigEndian>(self.{}.len() as i32)?;",
                    rust_field_name(&v.name)
                ));
            }
            continue;
        }
        let accessor = format!("self.{}", rust_field_name(&m.name));
        if m.dimensions.is_empty() {
            gen_encode_primitive(l, &m.ty, &accessor, 2);
        } else {
            gen_encode_array(l, m, &accessor, 2, 0);
        }
    }
    l.push("        Ok(())".into());
    l.push("    }".into());
}

fn gen_encode_primitive(l: &mut Vec<String>, lcm_type: &str, source: &str, indent: usize) {
    let ind = "    ".repeat(indent);
    match lcm_type {
        "int8_t" => l.push(format!("{ind}buf.write_i8({source})?;")),
        "byte" => l.push(format!("{ind}buf.write_u8({source})?;")),
        "boolean" => l.push(format!(
            "{ind}buf.write_i8(if {source} {{ 1 }} else {{ 0 }})?;"
        )),
        "int16_t" => l.push(format!("{ind}buf.write_i16::<BigEndian>({source})?;")),
        "int32_t" => l.push(format!("{ind}buf.write_i32::<BigEndian>({source})?;")),
        "int64_t" => l.push(format!("{ind}buf.write_i64::<BigEndian>({source})?;")),
        "float" => l.push(format!("{ind}buf.write_f32::<BigEndian>({source})?;")),
        "double" => l.push(format!("{ind}buf.write_f64::<BigEndian>({source})?;")),
        "string" => {
            l.push(format!("{ind}{{"));
            l.push(format!("{ind}    let bytes = {source}.as_bytes();"));
            l.push(format!(
                "{ind}    buf.write_u32::<BigEndian>((bytes.len() + 1) as u32)?;"
            ));
            l.push(format!("{ind}    buf.write_all(bytes)?;"));
            l.push(format!("{ind}    buf.write_u8(0)?;"));
            l.push(format!("{ind}}}"));
        }
        _ => l.push(format!("{ind}{source}.encode_one(buf)?;")),
    }
}

fn gen_encode_array(
    l: &mut Vec<String>,
    m: &LcmMember,
    source: &str,
    indent: usize,
    dim_idx: usize,
) {
    let ind = "    ".repeat(indent);
    let is_last = dim_idx == m.dimensions.len() - 1;
    let loop_var = format!("v{dim_idx}");
    if m.ty == "byte" && is_last {
        l.push(format!("{ind}buf.write_all(&{source}[..])?;"));
        return;
    }
    l.push(format!("{ind}for {loop_var} in {source}.iter() {{"));
    if is_last {
        if is_primitive(&m.ty) && m.ty != "string" {
            gen_encode_primitive(l, &m.ty, &format!("*{loop_var}"), indent + 1);
        } else {
            gen_encode_primitive(l, &m.ty, &loop_var, indent + 1);
        }
    } else {
        gen_encode_array(l, m, &loop_var, indent + 1, dim_idx + 1);
    }
    l.push(format!("{ind}}}"));
}

fn gen_decode_one(l: &mut Vec<String>, s: &LcmStruct, length_fields: &BTreeSet<String>) {
    let buf_name = if s.members.is_empty() { "_buf" } else { "buf" };
    l.push(format!(
        "    pub fn decode_one<R: Read>({buf_name}: &mut R) -> io::Result<Self> {{"
    ));
    for m in &s.members {
        if length_fields.contains(&m.name) {
            l.push(format!(
                "        let {} = buf.read_i32::<BigEndian>()? as usize;",
                m.name
            ));
        } else {
            let var = rust_field_name(&m.name);
            if m.dimensions.is_empty() {
                gen_decode_primitive(l, &m.ty, &var, &s.package, 2);
            } else {
                gen_decode_array(l, m, &s.package, &var, 2, 0);
            }
        }
    }
    l.push("        Ok(Self {".into());
    for m in &s.members {
        if !length_fields.contains(&m.name) {
            l.push(format!("            {},", rust_field_name(&m.name)));
        }
    }
    l.push("        })".into());
    l.push("    }".into());
}

fn gen_decode_primitive(l: &mut Vec<String>, lcm_type: &str, var: &str, pkg: &str, indent: usize) {
    let ind = "    ".repeat(indent);
    match lcm_type {
        "int8_t" => l.push(format!("{ind}let {var} = buf.read_i8()?;")),
        "byte" => l.push(format!("{ind}let {var} = buf.read_u8()?;")),
        "boolean" => l.push(format!("{ind}let {var} = buf.read_i8()? != 0;")),
        "int16_t" => l.push(format!("{ind}let {var} = buf.read_i16::<BigEndian>()?;")),
        "int32_t" => l.push(format!("{ind}let {var} = buf.read_i32::<BigEndian>()?;")),
        "int64_t" => l.push(format!("{ind}let {var} = buf.read_i64::<BigEndian>()?;")),
        "float" => l.push(format!("{ind}let {var} = buf.read_f32::<BigEndian>()?;")),
        "double" => l.push(format!("{ind}let {var} = buf.read_f64::<BigEndian>()?;")),
        "string" => {
            l.push(format!("{ind}let {var} = {{"));
            l.push(format!(
                "{ind}    let len = buf.read_u32::<BigEndian>()? as usize;"
            ));
            l.push(format!("{ind}    let mut bytes = ::std::vec![0u8; len];"));
            l.push(format!("{ind}    buf.read_exact(&mut bytes)?;"));
            l.push(format!(
                "{ind}    ::std::string::String::from_utf8(bytes[..len - 1].to_vec())"
            ));
            l.push(format!(
                "{ind}        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?"
            ));
            l.push(format!("{ind}}};"));
        }
        other => l.push(format!(
            "{ind}let {var} = {}::decode_one(buf)?;",
            struct_ref_type(other, pkg)
        )),
    }
}

fn gen_decode_array(
    l: &mut Vec<String>,
    m: &LcmMember,
    pkg: &str,
    var: &str,
    indent: usize,
    dim_idx: usize,
) {
    let ind = "    ".repeat(indent);
    let dim = &m.dimensions[dim_idx];
    let is_last = dim_idx == m.dimensions.len() - 1;
    // A constant size, or the local holding the length field.
    let size = &dim.size;

    if m.ty == "byte" && is_last {
        l.push(format!("{ind}let {var} = {{"));
        if dim.is_constant {
            l.push(format!("{ind}    let mut arr = [0u8; {size}];"));
            l.push(format!("{ind}    buf.read_exact(&mut arr)?;"));
            l.push(format!("{ind}    arr"));
        } else {
            l.push(format!("{ind}    let mut v = ::std::vec![0u8; {size}];"));
            l.push(format!("{ind}    buf.read_exact(&mut v)?;"));
            l.push(format!("{ind}    v"));
        }
        l.push(format!("{ind}}};"));
        return;
    }

    let elem_var = format!("_elem_{dim_idx}");
    if dim.is_constant {
        let inner = format!("_arr_{dim_idx}");
        l.push(format!("{ind}let {var} = {{"));
        if is_last && is_primitive(&m.ty) && m.ty != "string" {
            l.push(format!(
                "{ind}    let mut {inner} = [{}; {size}];",
                primitive_zero(&m.ty)
            ));
            l.push(format!("{ind}    for elem in {inner}.iter_mut() {{"));
            gen_decode_primitive_assign(l, &m.ty, "elem", indent + 2);
            l.push(format!("{ind}    }}"));
            l.push(format!("{ind}    {inner}"));
        } else {
            l.push(format!(
                "{ind}    let mut {inner} = ::std::vec::Vec::with_capacity({size});"
            ));
            l.push(format!("{ind}    for _ in 0..{size} {{"));
            if is_last {
                gen_decode_primitive(l, &m.ty, &elem_var, pkg, indent + 2);
            } else {
                gen_decode_array(l, m, pkg, &elem_var, indent + 2, dim_idx + 1);
            }
            l.push(format!("{ind}        {inner}.push({elem_var});"));
            l.push(format!("{ind}    }}"));
            l.push(format!(
                "{ind}    <[_; {size}]>::try_from({inner}).unwrap()"
            ));
        }
        l.push(format!("{ind}}};"));
    } else {
        l.push(format!("{ind}let {var} = {{"));
        l.push(format!(
            "{ind}    let mut v = ::std::vec::Vec::with_capacity({size});"
        ));
        l.push(format!("{ind}    for _ in 0..{size} {{"));
        if is_last {
            gen_decode_primitive(l, &m.ty, &elem_var, pkg, indent + 2);
        } else {
            gen_decode_array(l, m, pkg, &elem_var, indent + 2, dim_idx + 1);
        }
        l.push(format!("{ind}        v.push({elem_var});"));
        l.push(format!("{ind}    }}"));
        l.push(format!("{ind}    v"));
        l.push(format!("{ind}}};"));
    }
}

fn gen_decode_primitive_assign(l: &mut Vec<String>, lcm_type: &str, target: &str, indent: usize) {
    let ind = "    ".repeat(indent);
    let read = match lcm_type {
        "int8_t" => "buf.read_i8()?",
        "byte" => "buf.read_u8()?",
        "boolean" => "buf.read_i8()? != 0",
        "int16_t" => "buf.read_i16::<BigEndian>()?",
        "int32_t" => "buf.read_i32::<BigEndian>()?",
        "int64_t" => "buf.read_i64::<BigEndian>()?",
        "float" => "buf.read_f32::<BigEndian>()?",
        "double" => "buf.read_f64::<BigEndian>()?",
        _ => return,
    };
    l.push(format!("{ind}*{target} = {read};"));
}

fn gen_encoded_size(l: &mut Vec<String>, s: &LcmStruct, length_fields: &BTreeSet<String>) {
    l.push("    pub fn encoded_size(&self) -> usize {".into());
    if s.members.is_empty() {
        l.push("        0".into());
        l.push("    }".into());
        return;
    }
    l.push("        let mut size = 0usize;".into());
    for m in &s.members {
        if length_fields.contains(&m.name) {
            l.push("        size += 4;".into());
            continue;
        }
        let accessor = format!("self.{}", rust_field_name(&m.name));
        if !m.dimensions.is_empty() {
            gen_encoded_size_array(l, m, &accessor, 2, 0);
        } else if m.ty == "string" {
            l.push(format!("        size += 4 + {accessor}.len() + 1;"));
        } else if is_primitive(&m.ty) {
            l.push(format!("        size += {};", primitive_size(&m.ty)));
        } else {
            l.push(format!("        size += {accessor}.encoded_size();"));
        }
    }
    l.push("        size".into());
    l.push("    }".into());
}

fn gen_encoded_size_array(
    l: &mut Vec<String>,
    m: &LcmMember,
    source: &str,
    indent: usize,
    dim_idx: usize,
) {
    let ind = "    ".repeat(indent);
    let is_last = dim_idx == m.dimensions.len() - 1;
    if is_last && m.ty == "string" {
        let s = format!("s{dim_idx}");
        l.push(format!("{ind}for {s} in {source}.iter() {{"));
        l.push(format!("{ind}    size += 4 + {s}.len() + 1;"));
        l.push(format!("{ind}}}"));
    } else if is_last && m.ty == "byte" {
        l.push(format!("{ind}size += {source}.len();"));
    } else if is_last && is_primitive(&m.ty) {
        l.push(format!(
            "{ind}size += {source}.len() * {};",
            primitive_size(&m.ty)
        ));
    } else if is_last {
        let v = format!("v{dim_idx}");
        l.push(format!("{ind}for {v} in {source}.iter() {{"));
        l.push(format!("{ind}    size += {v}.encoded_size();"));
        l.push(format!("{ind}}}"));
    } else {
        let v = format!("v{dim_idx}");
        l.push(format!("{ind}for {v} in {source}.iter() {{"));
        gen_encoded_size_array(l, m, &v, indent + 1, dim_idx + 1);
        l.push(format!("{ind}}}"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use quote::quote;

    pub(super) fn all_source(package: &str, name: &str) -> Option<&'static str> {
        let key = format!("{package}/{name}");
        ALL_FILES
            .binary_search_by(|(k, _)| k.cmp(&key.as_str()))
            .ok()
            .map(|i| ALL_FILES[i].1)
    }

    fn load(name: &str) -> LcmStruct {
        let mut registry = Registry::new();
        registry.load(name).unwrap();
        registry.structs[name].clone()
    }

    #[test]
    fn fingerprints_match_lcm_gen() {
        // HASH constants lcm_rust_gen.py emitted, which match lcm-gen's.
        assert_eq!(load("std_msgs.Header").hash, 0xDBB33F5B4C19B8EA);
        assert_eq!(load("geometry_msgs.PoseStamped").hash, 0xE10FEEBEC5C97663);
        assert_eq!(load("control_msgs.ControlValues").hash, 0x98D9F64B18D5A4CF);
        assert_eq!(load("sensor_msgs.CameraInfo").hash, 0xB4EA6258BC6D0702);
        assert_eq!(load("std_msgs.String").hash, 0x90DF9B84CDCEAF0A);

        // What the generated Python classes pack ahead of a message. A TFMessage nests three levels.
        let mut registry = Registry::new();
        registry.load("tf2_msgs.TFMessage").unwrap();
        let fingerprint = |name| lcm_fingerprint(&registry.structs, name);
        assert_eq!(fingerprint("std_msgs.Header"), 0x2FDB11453BE64AF7);
        assert_eq!(fingerprint("tf2_msgs.TFMessage"), 0xC2B8A1C33A8923EC);
    }

    #[test]
    fn loads_included_types() {
        let mut registry = Registry::new();
        registry.load("geometry_msgs.PoseStamped").unwrap();
        let names: Vec<&str> = registry.structs.keys().map(String::as_str).collect();
        assert_eq!(
            names,
            [
                "geometry_msgs.Point",
                "geometry_msgs.Pose",
                "geometry_msgs.PoseStamped",
                "geometry_msgs.Quaternion",
                "std_msgs.Header",
                "std_msgs.Time",
            ]
        );
    }

    #[test]
    fn negative_constants_keep_their_sign() {
        let s = load("sensor_msgs.NavSatStatus");
        let no_fix = s
            .constants
            .iter()
            .find(|c| c.name == "STATUS_NO_FIX")
            .unwrap();
        assert_eq!(no_fix.value, "-1");
    }

    #[test]
    fn a_missing_type_names_its_path() {
        let mut registry = Registry::new();
        registry.messages_dir = Ok(PathBuf::from("dimos/messages"));
        let err = registry.load("geometry_msgs.NoSuchType").unwrap_err();
        assert!(err.contains("NoSuchType.lcm"), "{err}");
    }

    #[test]
    fn snake_case_matches_the_python_generator() {
        assert_eq!(to_snake_case("PoseStamped"), "pose_stamped");
        assert_eq!(to_snake_case("TFMessage"), "tf_message");
        assert_eq!(to_snake_case("UInt8MultiArray"), "u_int8_multi_array");
        assert_eq!(to_snake_case("PointCloud2"), "point_cloud2");
        assert_eq!(to_snake_case("CANopenState"), "ca_nopen_state");
    }

    #[test]
    fn every_message_generates_tokens() {
        let mut registry = Registry::new();
        for (key, _) in ALL_FILES {
            registry.load(&key.replace('/', ".")).unwrap();
        }
        syn::parse2::<syn::File>(registry.generate(&BTreeSet::new())).unwrap();
    }

    #[test]
    fn build_rs_embeds_exactly_what_dimos_module_messages_include() {
        let mut registry = Registry::new();
        for name in DIMOS_MODULE_MESSAGES {
            registry.load(name).unwrap();
        }
        let needed: Vec<String> = registry
            .structs
            .keys()
            .map(|k| k.replace('.', "/"))
            .collect();
        let embedded: Vec<&str> = DIMOS_MODULE_FILES.iter().map(|(k, _)| *k).collect();
        assert_eq!(needed, embedded);
    }

    #[test]
    fn requests_parse_as_package_and_type() {
        assert!(expand(
            quote!(geometry_msgs::PoseStamped, nav_msgs::Odometry),
            false
        )
        .is_ok());
        assert!(expand(quote!(PoseStamped), false).is_err());
        assert!(expand(quote!(geometry_msgs::Missing), false).is_err());
    }

    #[test]
    fn packages_land_under_lcm_msgs() {
        let file =
            syn::parse2::<syn::File>(expand(quote!(geometry_msgs::PoseStamped), false).unwrap())
                .unwrap();
        // Besides the module: one include_bytes! per .lcm file read, so cargo rebuilds when it changes.
        let mods: Vec<&syn::ItemMod> = file
            .items
            .iter()
            .filter_map(|item| match item {
                syn::Item::Mod(m) => Some(m),
                _ => None,
            })
            .collect();
        let [lcm_msgs] = mods.as_slice() else {
            panic!("expected one top-level module");
        };
        assert_eq!(lcm_msgs.ident, "lcm_msgs");
        let packages: Vec<String> = lcm_msgs
            .content
            .as_ref()
            .unwrap()
            .1
            .iter()
            .filter_map(|item| match item {
                syn::Item::Mod(m) => Some(m.ident.to_string()),
                _ => None,
            })
            .collect();
        assert_eq!(packages, ["geometry_msgs", "std_msgs"]);
    }

    /// A fresh dir under the system temp dir with `files` written into it.
    fn temp_dir_with(test_name: &str, files: &[(&str, &str)]) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "dimos_messages_macro_{test_name}_{}",
            std::process::id()
        ));
        if dir.exists() {
            std::fs::remove_dir_all(&dir).unwrap();
        }
        std::fs::create_dir_all(&dir).unwrap();
        for (name, body) in files {
            std::fs::write(dir.join(name), body).unwrap();
        }
        dir
    }

    #[test]
    fn local_paths_resolve_against_the_manifest_dir() {
        let dir = temp_dir_with("resolve", &[("A.lcm", "package p; struct A { int8_t x; }")]);
        let canonical = dir.canonicalize().unwrap();
        assert_eq!(resolve_local_path(&dir, "A.lcm"), canonical.join("A.lcm"));
        let absolute = canonical.join("A.lcm");
        assert_eq!(
            resolve_local_path(Path::new("/elsewhere"), absolute.to_str().unwrap()),
            absolute
        );
    }

    #[test]
    fn a_missing_local_file_names_its_absolute_path() {
        let path = resolve_local_path(Path::new("/no/such/crate"), "msgs/Missing.lcm");
        let err = read_local_file(&path).unwrap_err();
        assert!(err.contains("/no/such/crate/msgs/Missing.lcm"), "{err}");
    }

    #[test]
    fn a_local_parse_error_names_file_and_line() {
        let dir = temp_dir_with(
            "parse_error",
            &[("Bad.lcm", "package p;\n\nstruct Bad {\n    int32_t x\n}\n")],
        );
        let err = read_local_file(&dir.join("Bad.lcm")).unwrap_err();
        assert!(err.contains("Bad.lcm: line 5:"), "{err}");
    }

    #[test]
    fn local_files_reference_each_other_and_dimos_types() {
        let dir = temp_dir_with(
            "cross_refs",
            &[
                ("Leg.lcm", "package my_robot_msgs;\nstruct Leg { std_msgs.Header header; double angle; }"),
                ("Body.lcm", "package my_robot_msgs;\nstruct Body { int32_t n; Leg legs[n]; geometry_msgs.Pose pose; }"),
            ],
        );
        let mut registry = Registry::new();
        for name in ["Body.lcm", "Leg.lcm"] {
            let path = dir.join(name);
            for s in read_local_file(&path).unwrap() {
                registry.add_local(s, &path).unwrap();
            }
        }
        registry.load_locals().unwrap();
        for name in [
            "my_robot_msgs.Body",
            "my_robot_msgs.Leg",
            "std_msgs.Header",
            "geometry_msgs.Pose",
        ] {
            assert!(registry.structs.contains_key(name), "{name} not loaded");
        }
        syn::parse2::<syn::File>(registry.generate(&BTreeSet::new())).unwrap();
    }

    #[test]
    fn a_local_type_may_not_shadow_a_dimos_type() {
        let dir = temp_dir_with(
            "collision",
            &[(
                "Header.lcm",
                "package std_msgs;\nstruct Header { int32_t seq; }",
            )],
        );
        let path = dir.join("Header.lcm");
        let mut registry = Registry::new();
        let s = read_local_file(&path).unwrap().remove(0);
        let err = registry.add_local(s, &path).unwrap_err();
        assert!(
            err.contains("Header.lcm defines std_msgs.Header")
                && err.contains("std_msgs/Header.lcm"),
            "{err}"
        );
    }

    #[test]
    fn an_unknown_reference_in_a_local_file_names_the_file() {
        let dir = temp_dir_with(
            "unknown_ref",
            &[("A.lcm", "package p;\nstruct A { Nope b; }")],
        );
        let path = dir.join("A.lcm");
        let mut registry = Registry::new();
        registry
            .add_local(read_local_file(&path).unwrap().remove(0), &path)
            .unwrap();
        let err = registry.load_locals().unwrap_err();
        assert!(err.contains("A.lcm: p.A uses p.Nope"), "{err}");
    }
}
