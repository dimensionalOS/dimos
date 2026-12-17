# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "9c605b373d4c6e564fbb39f7db9bcfd6c56ac8fc";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-D/3E5Kq+aWzzA5pPYW5KZTEgYPW3uwSCwZz8k6n4/TQ=";
    "Cargo.lock" = "sha256-/5gfIIxCBcrrE5YzEoqJkmPC3J9xlMfXGhw1+GeVzKs=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-y5RjWl5jKQmlQP5N5TOvLXdLUTsxr48ZyGZapntkC0w=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-gyG+nbeoQof3Tzi/29D1B8uvBpJSlfsM8z4+8gruV5c=";
}
