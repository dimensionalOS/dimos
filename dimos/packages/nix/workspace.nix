# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "1de945a108c83ba661bee1c89b382f5408736425";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-/kRs7niXO/ecHwWzF+TgeqU5IMRVcEXW6MHaTBOdxIA=";
    "Cargo.lock" = "sha256-JmqqUQUe/A8T1SqO6crs/VMxWEn52B+wxjgi4CL04lc=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-mgmZmCcglnEwoms6cnATEVIyKb8OXMBmZFTDyZQlvLg=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-qpi4EsqnV1RvlIj2u+W7+W8/TaCxEXhwUcdzKEdfSdw=";
}
