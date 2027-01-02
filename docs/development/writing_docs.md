---
description: "Where dimOS docs live across docs/ and package folders, and how to render Pikchr diagrams, run md-babel-py examples, and update links with bin/doclinks."
---

# Writing Docs

1. Where to put your docs:
    - A page about one [package](/docs/development/packages.md) goes into the `docs/` folder of that package, such as `packages/dimos-core/docs/`. A package without a folder below `packages/` keeps its pages in the root `docs/` until it has one
    - A page about no single package goes into the root `docs/`: the quick start, installation, development, the pages for coding agents
    - The site is the root `docs/` with the `docs/` folder of every package laid over it. The path of a page below its `docs/` folder is its path on the site: `packages/dimos-core/docs/usage/modules.md` is `/usage/modules/`. So a page keeps its URL when it moves to its package, and the same path in two folders fails the build
    - If it only matters to people who contribute to dimos (like this doc), put them in `docs/development`
    - Otherwise put them below `usage/`
    - The web stack (`packages/dimos-web/docs/web`) is the exception: its user, hosting and contributor pages live together, because one reader moves between them
2. Diagrams are [pikchr](https://pikchr.org/home/doc/trunk/doc/userman.md) blocks, rendered to SVG with `bin/gen-diagrams docs/path/page.md` (it needs the `pikchr` binary, so run it as `nix shell nixpkgs#pikchr -c uv run bin/gen-diagrams docs/path/page.md` when the binary is not installed). The fence syntax is in [Code Blocks](/docs/coding-agents/docs/index.md#pikchr). md-babel writes the image line as `![output](...)`, so put the descriptive alt text back after regenerating. The site does not render mermaid.
3. Use [md-babel-py](https://github.com/leshy/md-babel-py/) (`md-babel-py run thing.md`) to make sure your code examples work.
4. Link a page or a file by its path from the repository root, such as `/packages/dimos-core/docs/usage/modules.md`. After a page moves, `bin/doclinks docs/ packages/*/docs` rewrites the links to it. See [doclinks](/docs/coding-agents/docs/doclinks.md).
