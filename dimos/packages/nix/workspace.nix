# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "b1a93cab0eb9610c74024dec068ed81f13a11cc8";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-W6GUwl1AsrGUhLst/UKQK0XWn2YwTBA5kCEzXQOKLhY=";
    "Cargo.lock" = "sha256-rF7XGuNFkeNMJC71TrQhxz4r/n3Eugbg/rnmvrBH/fE=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-IIBNeH4Zebddm8eHOL+J1o8iWbJ7jZF8nf/KLyA5QiA=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-EOHavF9De5BzA1J1llnJ1uKQplUf1fFtN7SebTQsbKo=";
}
