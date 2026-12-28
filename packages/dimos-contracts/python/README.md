# dimos-contracts

What the packages of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics, share with each other: Spec protocols, value types and small
helpers. An agent skill names the navigation Spec from here, so it works with any package
that brings a navigator. No file here belongs to one robot or needs a heavy library.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`. A file keeps the import path of the package it is a contract of, such
as `dimos.navigation.spec`. See the [documentation](https://docs.dimensional.org/) to get
started.
