# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "1a8e534fcdab5a928754e5cd65e90d95cbb78f4c";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-+3ByoU+5VQhgsy8wG4iAVjaWzLhP2pfi9RNFnoxuVLk=";
    "Cargo.lock" = "sha256-Hm/kJ21JVZYtE4thVOBVW8MKWceFFKcy3z4Ssp4E8bU=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-mgmZmCcglnEwoms6cnATEVIyKb8OXMBmZFTDyZQlvLg=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-R+k/nx0Xrjni4v/FPomV7dW9QeVjZ2QiGdE9aCOFZk8=";
}
