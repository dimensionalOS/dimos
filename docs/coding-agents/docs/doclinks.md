When writing or editing markdown documentation, use `doclinks` tool to resolve file references.

Full documentation if needed: [`cli/doclinks.md`](/packages/dimos-core/python/dimos/cli/doclinks.md)

## Syntax


| Pattern     | Example                                                                 |
|-------------|-------------------------------------------------------------------------|
| Code file   | `[`service/spec.py`](/packages/dimos-core/python/dimos/protocol/service/spec.py#L29)` → resolves path |
| With symbol | `Configurable` in `[`service/spec.py`](/packages/dimos-core/python/dimos/protocol/service/spec.py#L25)` → adds `#L<line>` |
| Doc link    | `[Configuration](/packages/dimos-core/docs/usage/configuration.md)` → resolves to doc       |


## Usage

```bash
doclinks docs/guide.md           # single file
doclinks docs/                   # directory
doclinks docs/ packages/*/docs   # every folder of pages
doclinks --dry-run ...           # preview only
```
