# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "1875a311c0841972bb2580eb6ae3b8c04d03f83a";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-D/3E5Kq+aWzzA5pPYW5KZTEgYPW3uwSCwZz8k6n4/TQ=";
    "Cargo.lock" = "sha256-/5gfIIxCBcrrE5YzEoqJkmPC3J9xlMfXGhw1+GeVzKs=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-vYRtu2QoBn0ZiCRpX/5NOztpsNbE/5GxbcW71RUpDZM=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-13DFrrMhfoH9TnrTVggkHg/XJ5qLnOPEIMmCizaBJX4=";
}
