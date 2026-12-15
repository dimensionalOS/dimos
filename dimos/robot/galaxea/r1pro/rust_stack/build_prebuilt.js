#!/usr/bin/env -S deno run --allow-all
// Cross-builds r1pro-rust's native binaries for the R1's Orin and stages them on the robot (`--help` for usage).
import { $ } from "https://esm.sh/dax-sh@0.42.0"
import { Command } from "jsr:@cliffy/command@1.0.0-rc.7"
import { parse as parseToml } from "jsr:@std/toml@1.0.11"

const repo = (await $`git rev-parse --show-toplevel`.cwd(import.meta.dirname).text()).trim()
const stackDir = `${repo}/dimos/robot/galaxea/r1pro/rust_stack`
// The robot's glibc, recorded by `sysroot`: binaries link against no newer symbol versions than it has.
const targetFor = (out) => `aarch64-unknown-linux-gnu.${Deno.readTextFileSync(`${out}/sysroot/glibc_version`).trim()}`

// What every crate builds from besides its own folder: the workspace manifest and lock, and dimos-module with the messages it embeds.
const sharedInputs = ["Cargo.toml", "Cargo.lock", ".cargo", "native/rust", "dimos/messages"]
const inputsOf = (binary) => [binary.crate, ...sharedInputs]
// cargo reads every member's manifest, so a builder gets them all.
const workspaceMembers = parseToml(Deno.readTextFileSync(`${repo}/Cargo.toml`)).workspace.members

// Each binary: its crate, and the robot libraries it links against (sysroot entries below), if any.
const binaries = [
    { name: "r1pro_canfd", crate: "dimos/robot/galaxea/r1pro/canfd/rust" },
    { name: "r1pro_h264_camera", crate: "dimos/robot/galaxea/r1pro/rust_stack/h264_camera/rust" },
    { name: "mid360_native", crate: "dimos/hardware/sensors/lidar/livox/rust" },
    { name: "pointlio_native", crate: "dimos/hardware/sensors/lidar/pointlio/rust" },
    { name: "realsense_native", crate: "dimos/hardware/sensors/camera/realsense/rust", sysroot: ["realsense"] },
    // The JPEG cameras (--choice R1ProCameras=jpeg).
    { name: "v4l2_camera", crate: "dimos/hardware/sensors/camera/v4l2/rust", sysroot: ["jetson"] },
    // `--record mcap`'s recorder; staged into the checkout where dimos looks for it (RustRecorderConfig).
    { name: "dimos-memory-recorder", crate: "dimos/experimental/memory/rust", sysroot: ["sqlite"] },
]

// Robot files copied into the sysroot: [library name the robot's ldconfig resolves, or a directory, sysroot path].
const sysrootFiles = {
    realsense: [["librealsense2.so", "realsense/lib/librealsense2.so"]],
    jetson: [
        // A tarball: it holds both nvbufsurface.h and NvBufSurface.h, which the Mac's disk would fold into one.
        ["/usr/src/jetson_multimedia_api/include", "jetson/include.tar"],
        ["libnvbufsurface.so", "jetson/lib/libnvbufsurface.so"],
        ["libnvbufsurftransform.so", "jetson/lib/libnvbufsurftransform.so"],
    ],
    sqlite: [["libsqlite3.so", "sqlite/lib/libsqlite3.so"]],
}

/** Environment a crate's build needs from a sysroot at `sysroot` on the build machine. */
const sysrootEnv = (sysroot, parts) => {
    const env = {}
    if (parts.includes("realsense")) {
        // LIBDIR, not PATH: the build machine's own (x86) librealsense must never be found.
        Object.assign(env, { PKG_CONFIG_LIBDIR: `${sysroot}/realsense`, PKG_CONFIG_ALLOW_CROSS: "1" })
    }
    if (parts.includes("jetson")) {
        Object.assign(env, { JETSON_MULTIMEDIA_API: `${sysroot}/jetson/include`, JETSON_LIBS: `${sysroot}/jetson/lib` })
    }
    if (parts.includes("sqlite")) {
        env.SQLITE3_LIB_DIR = `${sysroot}/sqlite/lib`
    }
    return env
}

/** The realsense2.pc beside the robot's copy of the library, valid wherever the sysroot is copied to. */
const writeRealsensePc = (sysroot, version) => {
    Deno.writeTextFileSync(
        `${sysroot}/realsense/realsense2.pc`,
        `prefix=\${pcfiledir}\nlibdir=\${prefix}/lib\nincludedir=\${prefix}/include\n\nName: realsense2\nDescription: robot copy\nVersion: ${version}\nLibs: -L\${libdir} -lrealsense2\nCflags: -I\${includedir}\n`,
    )
}

// The cross toolchain besides rustup's cargo: the same on the Mac and on a remote builder.
const nixTools = ["nixpkgs#zig", "nixpkgs#cargo-zigbuild", "nixpkgs#sccache"]

/** Runs a bash script here, or on `builder` over ssh. */
const runOn = (builder, script) => builder ? $`ssh ${builder} bash -s`.stdinText(script) : $`bash -s`.stdinText(script)

/** The commit the binaries come from: dimos HEAD, refused when a crate has uncommitted changes. */
const dimosSha = async (crates) => {
    const dirty = (await $`git status --porcelain -- ${crates}`.cwd(repo).text()).trim()
    if (dirty) {
        throw new Error(`uncommitted changes in the crates (commit first, every binary must trace to a sha):\n${dirty}`)
    }
    return (await $`git rev-parse --short=10 HEAD`.cwd(repo).text()).trim()
}

const pinnedRev = (crate, url) => {
    if (!Deno.readTextFileSync(`${repo}/${crate}/Cargo.toml`).includes(url)) {
        return undefined
    }
    const lock = Deno.readTextFileSync(`${repo}/Cargo.lock`)
    return lock.match(new RegExp(`source = "git\\+${url.replaceAll("/", "\\/")}\\?rev=[0-9a-f]+#([0-9a-f]+)"`))?.[1]
}

/** Links in binaries from earlier builds whose crates have not changed since, so `--only x` still makes a full set. */
const carryOver = async (out, sha, bin, manifest, names) => {
    const earlier = [...Deno.readDirSync(out)]
        .map((entry) => $.path(`${out}/${entry.name}/manifest.json`))
        .filter((path) => path.parentOrThrow().basename() != sha && path.existsSync())
        .sort((a, b) => b.statSync().mtime - a.statSync().mtime)
    for (const binary of binaries.filter((binary) => !names.includes(binary.name) && !manifest.binaries[binary.name])) {
        for (const path of earlier) {
            const old = path.readJsonSync()
            const entry = old.binaries[binary.name]
            const unchanged = entry &&
                (await $`git diff --quiet ${old.dimos_sha} ${sha} -- ${inputsOf(binary)}`.cwd(repo).noThrow()).code == 0
            if (unchanged) {
                Deno.linkSync(
                    path.parentOrThrow().join("bin", binary.name).toString(),
                    bin.join(binary.name).toString(),
                )
                manifest.binaries[binary.name] = { ...entry, carried_from: entry.carried_from ?? old.dimos_sha }
                console.log(`${binary.name}: unchanged since ${old.dimos_sha}, linked from there`)
                break
            }
        }
    }
}

const command = new Command()
    .name("build_prebuilt.js")
    .description("Cross-build and stage the R1 Pro all-Rust stack's native binaries")
    .globalOption("--out <dir:string>", "where builds land", { required: true })
    .globalOption("--host <host:string>", "the robot, e.g. nvidia@r1-pro-0219", { required: true })

command.command("sysroot", "copy the robot's link-time libraries and headers (only reads the robot)").action(
    async ({ out, host }) => {
        $.path(`${out}/sysroot`).mkdirSync({ recursive: true })
        const glibc = (await $`ssh ${host} ${"getconf GNU_LIBC_VERSION"}`.text()).trim().split(" ")[1]
        Deno.writeTextFileSync(`${out}/sysroot/glibc_version`, glibc)
        for (const [name, local] of Object.values(sysrootFiles).flat()) {
            // A library name becomes the real file behind it on the robot, whatever version is installed there.
            const robotPath = name.startsWith("/") ? name : (await $`ssh ${host} ${
                `readlink -f "$(ldconfig -p | awk 'index($1, "${name}") == 1 { print $NF; exit }')"`
            }`.text()).trim()
            const dest = $.path(`${out}/sysroot/${local}`)
            dest.parentOrThrow().mkdirSync({ recursive: true })
            await $`rm -rf ${dest}`
            if (name === "librealsense2.so") {
                writeRealsensePc(`${out}/sysroot`, robotPath.replace(/.*\.so\./, ""))
            }
            if (local.endsWith(".tar")) {
                await $`ssh ${host} ${`tar -c -C ${robotPath} .`} > ${dest}`
            } else {
                await $`scp -rq ${host}:${robotPath} ${dest}`
            }
            console.log(`${robotPath} -> ${dest}`)
        }
    },
)

command
    .command("build", "cross-build every binary (or --only some) with debug info, here or on --builder")
    .option("--only <names:string[]>", "binaries to build (the rest are linked from an earlier build when unchanged)")
    .option("--skip <names:string[]>", "binaries not to build")
    .option("--builder <host:string>", "build over ssh on this machine instead of here")
    .option("--local-git <pairs:string[]>", "git dependencies built from local checkouts: <url>=<dir>,...")
    .option("--min-free-gb <gb:number>", "stop before a build when the build machine has less free", { default: 0 })
    .action(async ({ out, only, skip, builder, localGit: localGitPairs, minFreeGb }) => {
        const localGit = Object.fromEntries((localGitPairs ?? []).map((pair) => pair.split("=", 2)))
        const chosen = binaries.filter((binary) =>
            (!only || only.includes(binary.name)) && !skip?.includes(binary.name)
        )
        const sha = await dimosSha(chosen.flatMap(inputsOf))
        const bin = $.path(`${out}/${sha}/bin`)
        bin.mkdirSync({ recursive: true })
        const target = targetFor(out)
        const manifestPath = bin.parentOrThrow().join("manifest.json")
        const manifest = manifestPath.existsSync()
            ? manifestPath.readJsonSync()
            : { dimos_sha: sha, target, binaries: {} }
        // Where things live on the build machine.
        const root = builder ? "$HOME/.cache/r1pro_rust_stack" : out
        const src = builder ? `${root}/src/${sha}` : repo
        const gitDeps = Object.fromEntries(
            Object.entries(localGit).map((
                [url, path],
            ) => [url, builder ? `${root}/git/${$.path(path).basename()}.git` : path]),
        )
        // The same, relative to the builder's home, for ssh and rsync.
        const remoteRoot = ".cache/r1pro_rust_stack"
        if (builder) {
            console.log(`== sending sources @${sha}, sysroot and local git deps to ${builder}`)
            await $`ssh ${builder} ${`mkdir -p ${remoteRoot}/git && rm -rf ${remoteRoot}/src/${sha} && mkdir -p ${remoteRoot}/src/${sha}`}`
            await $`git archive ${sha} ${[...sharedInputs, ...workspaceMembers]} | ssh ${builder} ${`tar -x -C ${remoteRoot}/src/${sha}`}`.cwd(repo)
            await $`rsync -a --delete ${out}/sysroot/ ${builder}:${remoteRoot}/sysroot/`
        }
        // Tarred sysroot directories unpacked on the build machine (needs a case-sensitive disk: not a Mac's).
        for (const [, local] of Object.values(sysrootFiles).flat().filter(([, local]) => local.endsWith(".tar"))) {
            const dir = `${root}/sysroot/${local.replace(/\.tar$/, "")}`
            await runOn(builder, `rm -rf "${dir}" && mkdir -p "${dir}" && tar -x -C "${dir}" -f "${dir}.tar"`)
        }
        if (builder) {
            for (const path of Object.values(localGit)) {
                const bare = `${remoteRoot}/git/${$.path(path).basename()}.git`
                await $`ssh ${builder} ${`test -d ${bare} || git init -q --bare ${bare}`}`
                // Every committed ref, so whichever rev a Cargo.lock pins is there.
                await $`git push -q --mirror ${builder}:${bare}`.cwd(path)
            }
        }
        const gitEnv = {
            GIT_CONFIG_COUNT: `${Object.keys(gitDeps).length}`,
            CARGO_NET_GIT_FETCH_WITH_CLI: "true",
            ...Object.fromEntries(
                Object.entries(gitDeps).flatMap((
                    [url, path],
                    i,
                ) => [[`GIT_CONFIG_KEY_${i}`, `url.file://${path}.insteadOf`], [`GIT_CONFIG_VALUE_${i}`, url]]),
            ),
        }
        const preamble = `set -euo pipefail\nexport PATH="$HOME/.cargo/bin:$PATH"\n`
        manifest.toolchain = (await runOn(
            builder,
            `${preamble}nix shell ${
                nixTools.join(" ")
            } -c bash -c 'echo "$(rustc -V), zig $(zig version), $(cargo-zigbuild -V)"'`,
        ).text()).trim()
        // One target dir for the whole build (dependencies shared across crates, sccache keys stable), deleted after.
        const targetDir = `${root}/target`
        try {
            for (const binary of chosen) {
                const free = Number((await runOn(builder, `df -Pk "$HOME" | tail -1`).text()).trim().split(/\s+/)[3]) /
                    1024 / 1024
                if (free < minFreeGb) {
                    throw new Error(
                        `${free.toFixed(1)} GB free on ${
                            builder ?? "this machine"
                        }, under ${minFreeGb}: stopping before ${binary.name}`,
                    )
                }
                const env = {
                    ...gitEnv,
                    ...sysrootEnv(`${root}/sysroot`, binary.sysroot ?? []),
                    CARGO_TARGET_DIR: targetDir,
                    // Full debug info kept in the binary: a crash on the robot symbolizes with nothing else.
                    CARGO_PROFILE_RELEASE_DEBUG: "true",
                    CARGO_PROFILE_RELEASE_STRIP: "none",
                    CARGO_PROFILE_RELEASE_SPLIT_DEBUGINFO: "off",
                    // Dependencies compiled once across crates and rebuilds; the target dirs are deleted after each.
                    RUSTC_WRAPPER: "sccache",
                    SCCACHE_DIR: `${root}/sccache`,
                    // zlib-compressed debug sections: the same info (gdb, addr2line, backtraces read it) at about a third the size.
                    RUSTFLAGS: "-C link-arg=-Wl,--compress-debug-sections=zlib",
                }
                if (binary.sysroot) {
                    // The robot's own copies of the linked libraries reference the rest of its driver stack.
                    env.RUSTFLAGS += " -C link-arg=-Wl,--allow-shlib-undefined"
                }
                const built = `${targetDir}/aarch64-unknown-linux-gnu/release/${binary.name}`
                console.log(
                    `== ${binary.name} (${binary.crate}) on ${builder ?? "this machine"}, ${free.toFixed(1)} GB free`,
                )
                await runOn(
                    builder,
                    `${preamble}${
                        Object.entries(env).map(([key, value]) => `export ${key}="${value}"\n`).join("")
                    }cd "${src}/${binary.crate}"\nnix shell ${
                        nixTools.join(" ")
                    } -c cargo zigbuild --release --locked --target ${target} --bin ${binary.name}\n`,
                )
                // The newest glibc symbol version it needs (at most the robot's) and its shared libraries.
                const elf = (await runOn(
                    builder,
                    `command -v readelf >/dev/null || exit 0\nreadelf -W --dyn-syms "${built}" | grep -o 'GLIBC_[0-9.]*' | sort -uV | tail -1\nreadelf -d "${built}" | sed -n 's/.*(NEEDED).*\\[\\(.*\\)\\]/\\1/p'\n`,
                ).lines()).filter((line) => line)
                const dest = bin.join(binary.name)
                if (dest.existsSync()) {
                    dest.removeSync()
                }
                if (builder) {
                    await $`scp -q ${builder}:${built.replace("$HOME/", "")} ${dest}`
                } else {
                    $.path(built).copyFileSync(dest)
                }
                manifest.binaries[binary.name] = {
                    crate: binary.crate,
                    crate_sha: (await $`git log -1 --format=%h ${sha} -- ${inputsOf(binary)}`.cwd(repo).text()).trim(),
                    git_deps: Object.fromEntries(
                        Object.keys(localGit).map((url) => [url, pinnedRev(binary.crate, url)]).filter(([, rev]) =>
                            rev
                        ),
                    ),
                    bytes: dest.statSync().size,
                    sha256: (await $`shasum -a 256 ${dest}`.text()).split(" ")[0],
                    glibc_max: elf[0],
                    needed: elf.slice(1),
                    built_on: builder ?? "local",
                }
                manifestPath.writeJsonPrettySync(manifest)
            }
        } finally {
            // Only the final binaries are kept (and the sccache).
            await runOn(builder, `rm -rf "${targetDir}"`)
        }
        await carryOver(out, sha, bin, manifest, chosen.map((binary) => binary.name))
        manifestPath.writeJsonPrettySync(manifest)
        await runOn(
            builder,
            `${preamble}nix shell nixpkgs#sccache -c sccache --stop-server >/dev/null 2>&1 || true\n${
                builder ? `rm -rf "${src}"` : ""
            }`,
        )
        await $`ls -l ${bin}`
    })

command
    .command("stage", "copy a build and this checkout to the robot; nothing starts")
    .option("--sha <sha:string>", "the build to stage (default: HEAD's)")
    .option("--dry-run", "print what would run on each side, change nothing")
    .action(async ({ out, host, sha, dryRun }) => {
        sha ??= (await $`git rev-parse --short=10 HEAD`.cwd(repo).text()).trim()
        const build = `${out}/${sha}`
        const remote = `.dimos/rust_stack/${sha}`
        const missing = binaries.filter((binary) => !$.path(`${build}/bin/${binary.name}`).existsSync()).map((binary) =>
            binary.name
        )
        if (missing.length && !dryRun) {
            throw new Error(`${build} lacks ${missing.join(", ")}: run build first`)
        }
        const run = async (description, step) => {
            console.log(`${dryRun ? "[dry run] " : ""}${description}`)
            if (!dryRun) {
                await step()
            }
        }
        const onRobot = (script) => run(`ssh ${host}: ${script}`, () => $`ssh ${host} ${script}`)
        await onRobot(`mkdir -p ${remote}/dimos`)
        await run(`rsync ${build}/ -> ${host}:${remote}/`, () => $`rsync -a ${build}/ ${host}:${remote}/`)
        // The python side at exactly the binaries' commit, with its own venv (never a shared one).
        await run(
            `git archive ${sha} | ssh ${host} tar -x -C ${remote}/dimos`,
            () => $`git archive ${sha} | ssh ${host} tar -x -C ${remote}/dimos`.cwd(repo),
        )
        // No dimos.yaml, so Desktop doesn't move its gateway onto this tree.
        await onRobot(`rm -f ${remote}/dimos/dimos.yaml`)
        // A .git makes dimos use this tree as its project root, so it runs the staged recorder, not a clone's.
        await onRobot(
            `cd ${remote}/dimos && git init -q && git -c user.name=stage -c user.email=stage@localhost commit -q --allow-empty -m "staged ${sha} (files untracked)"`,
        )
        await onRobot(`cd ${remote}/dimos && ~/.local/bin/uv sync --frozen`)
        const recorder = "dimos/experimental/memory/rust/result/bin"
        await onRobot(
            `mkdir -p ${remote}/dimos/${recorder} && ln -sfn ~/${remote}/bin/dimos-memory-recorder ${remote}/dimos/${recorder}/dimos-memory-recorder`,
        )
        await onRobot(`ln -sfn ${sha} .dimos/rust_stack/current`)
        await onRobot(`ls -l .dimos/rust_stack/current/bin && cat .dimos/rust_stack/current/manifest.json | head -5`)
    })

await command.parse(Deno.args)
