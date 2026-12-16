# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "668c063b0753171a75e8e48dd6c495a9d1bc1ed4";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-IVZuUPyueUegcqnfFj0eZiqwu6lW2vVlhwAAx/8QjY8=";
    "Cargo.lock" = "sha256-nOWxQpbTTksDRZ1bAR5+jwur777QKDOCj0UTU8OfV1E=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-1ZlvILLbHcKdV+n6z0Ux60jEMvawlubd+JGCtmhKbEs=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-cQputiYUX2Fz3y/5p+VbbDDAiPXLFVrHgK+5K0JrdY8=";
}
