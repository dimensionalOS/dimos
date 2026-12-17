# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "d22b910d97161cd5106637951c0c4c39bd822aed";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-IVZuUPyueUegcqnfFj0eZiqwu6lW2vVlhwAAx/8QjY8=";
    "Cargo.lock" = "sha256-nOWxQpbTTksDRZ1bAR5+jwur777QKDOCj0UTU8OfV1E=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-LSjMOZvN/azAO1HrPHmaPFEWh+yGs4rExeF+cPSA/UA=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-CvAlQArrOWuJmNFACwN4swEjWjJ6C78IdQeGQ6PZc8Q=";
}
