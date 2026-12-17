# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "c2c9c592366a1c3bbb504b667a058377670f4f69";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-IVZuUPyueUegcqnfFj0eZiqwu6lW2vVlhwAAx/8QjY8=";
    "Cargo.lock" = "sha256-nOWxQpbTTksDRZ1bAR5+jwur777QKDOCj0UTU8OfV1E=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-xA+4xN/o+Ht/pmeW4SG3VMQaNVuI78Ximn9MOMynFaA=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-XGWwtvZyjDy2TbUUgw15yimEy4dpRetIrtaqZCEXP8k=";
}
