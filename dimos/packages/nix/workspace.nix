# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "93df273db9772d4afc41cbfec38ee934c4773ca1";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-dYL5JftvJoahOywuijG7UZwS5efgoBhGRl3Tlr0+NEU=";
    "Cargo.lock" = "sha256-RitdEf7Ckc+Z62gPMRUymc8wOb+sj2F97RY0hzaEIEA=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-IIBNeH4Zebddm8eHOL+J1o8iWbJ7jZF8nf/KLyA5QiA=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-8rQ5qctoR9y5vSucBJ0Bv8T+0GGCNJraNB4MYdwmy6I=";
}
