# The commit of dimensionalOS/dimos on GitHub whose workspace files the package flakes build against.
# Re-pin (commit and every hash) when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "939448d68486a275d3bd2dde2632d351a8340b66";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-+3ByoU+5VQhgsy8wG4iAVjaWzLhP2pfi9RNFnoxuVLk=";
    "Cargo.lock" = "sha256-Hm/kJ21JVZYtE4thVOBVW8MKWceFFKcy3z4Ssp4E8bU=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-fjh8jLsZwkDJtrxk0c3V+TmyQmlZB9VP341Wd+BGK0Y=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-TsGggrGVIZqwJc/b5syib8xZP1HwbRtgkC/o6FNwoiw=";
}
