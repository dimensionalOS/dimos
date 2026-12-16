# The dimensionalOS/dimos commit whose workspace files the package flakes build against; re-pin it and every hash when Cargo.toml, Cargo.lock, crate-hashes.json, uv.lock, native/rust or dimos/messages change.
{
  commit = "b530fd0f8e05a20ecadc84c6dcf27995638f3234";
  # fetchurl of https://raw.githubusercontent.com/dimensionalOS/dimos/<commit>/<file>
  files = {
    "Cargo.toml" = "sha256-W6GUwl1AsrGUhLst/UKQK0XWn2YwTBA5kCEzXQOKLhY=";
    "Cargo.lock" = "sha256-rF7XGuNFkeNMJC71TrQhxz4r/n3Eugbg/rnmvrBH/fE=";
    "crate-hashes.json" = "sha256-H0xGrDn+7tGic31FvxxfAgw8DxUnM13RUF5dkXVQcEU=";
    "uv.lock" = "sha256-472bEIAR0NyXFujQv77PvReBQIpQcICcpRHqf7y/dOs=";
  };
  # the workspace members' folders, native/rust and dimos/messages at the commit (a sparse checkout)
  members = "sha256-bYXAtSmnzJD4tL8IyP2HTSrv65gaIddnolQgE95H+fQ=";
}
