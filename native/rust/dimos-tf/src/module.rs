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

//! The `TfModule` launch trait, and how a module's `Tf` and `Frames` fields are built.

use std::any::Any;
use std::io;

use dimos_module::{
    serde_json, Builder, FromBuilder, FromBuilderWithHandler, LaunchTrait, Module, TraitRuntime,
    TraitStart,
};

use crate::tf::{Frames, Tf, TfDecl};

/// A module whose Python wrapper is a `TfModule`: its `Frames` field and its tf checks come from the launch's `tf` section.
///
/// ```
/// use dimos_module::Module;
/// use dimos_tf::{Frames, Tf, TfModule};
///
/// #[derive(Module)]
/// #[module(traits(TfModule))]
/// struct Odom {
///     #[from_builder]
///     tf: Tf,
///     #[from_builder]
///     frames: Frames,
/// }
/// ```
///
/// A `Tf` or `Frames` field does not compile in a module without the trait:
///
/// ```compile_fail,E0277
/// use dimos_module::Module;
/// use dimos_tf::Tf;
///
/// #[derive(Module)]
/// struct Odom {
///     #[from_builder]
///     tf: Tf,
/// }
/// ```
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not a tf module",
    note = "add `TfModule` to its `#[module(traits(...))]`"
)]
pub trait TfModule: Module {
    const LAUNCH_TRAIT: LaunchTrait = LaunchTrait {
        name: "tf",
        runtime: declared,
    };
}

fn declared(section: &serde_json::Value) -> io::Result<Box<dyn TraitRuntime>> {
    let decl: TfDecl = serde_json::from_value(section.clone()).map_err(|e| {
        io::Error::new(io::ErrorKind::InvalidData, format!("bad 'tf' section: {e}"))
    })?;
    Ok(Box::new(decl))
}

impl TraitRuntime for TfDecl {
    fn prepare(&mut self, builder: &mut Builder) {
        builder.shared(|_| self.clone());
    }

    fn claim(self: Box<Self>, builder: &mut Builder) -> TraitStart {
        // Held until teardown, so a module with no Tf field still takes the tf port and fills its graph.
        let tf = Tf::shared(builder).clone();
        Box::pin(async move { Ok(Box::new(tf) as Box<dyn Any + Send>) })
    }
}

impl<M: TfModule> FromBuilder<M> for Tf {
    fn from_builder(builder: &mut Builder) -> Self {
        Tf::shared(builder).clone()
    }
}

impl<M: TfModule> FromBuilderWithHandler<M> for Tf {
    fn from_builder_with_handler(builder: &mut Builder) -> Self {
        Tf::port_with_handler(builder)
    }
}

impl<M: TfModule> FromBuilder<M> for Frames {
    fn from_builder(builder: &mut Builder) -> Self {
        Frames::declared(builder)
    }
}
