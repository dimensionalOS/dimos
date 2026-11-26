#!/usr/bin/env -S deno run --allow-all
// Cross-builds every native binary r1pro-rust needs for the R1's Orin (glibc 2.31 floor, release with full debug info,
// nothing stripped), and stages them on the robot. Run on the Mac, from anywhere in the dimos checkout.
//   build_prebuilt.js sysroot                 copy the robot's link-time libraries here (read-only on the robot)
//   build_prebuilt.js build [--only a,b]      build into <out>/<sha>/bin with a manifest.json
//   build_prebuilt.js stage [--dry-run]       copy <out>/<sha> to the robot's ~/.dimos/rust_stack/<sha>, point `current` at it
// The blueprint runs them with R1PRO_RUST_STACK_BIN=~/.dimos/rust_stack/current/bin (r1_rust_on does that).
import { $ } from "https://esm.sh/dax-sh@0.42.0"
import { Command } from "jsr:@cliffy/command@1.0.0-rc.7"

const repo = (await $`git rev-parse --show-toplevel`.cwd(import.meta.dirname).text()).trim()
const stackDir = `${repo}/dimos/robot/galaxea/r1pro/rust_stack`
const home = Deno.env.get("HOME")
const target = "aarch64-unknown-linux-gnu.2.31"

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

// Unpublished git dependencies, built from these local checkouts at the revs the Cargo.locks pin.
const localGit = {
    "https://github.com/jeff-hykin/r1-canfd-rust": `${home}/repos/r1-canfd-rust`,
    "https://github.com/jeff-hykin/jetson-h264": `${home}/repos/jetson-h264`,
}

// Robot files copied into the sysroot: [robot path, sysroot path].
const sysrootFiles = {
    realsense: [["/usr/local/lib/librealsense2.so.2.57.5", "realsense/lib/librealsense2.so"]],
    jetson: [
        ["/usr/src/jetson_multimedia_api/include", "jetson/include"],
        ["/usr/lib/aarch64-linux-gnu/nvidia/libnvbufsurface.so.1.0.0", "jetson/lib/libnvbufsurface.so"],
        ["/usr/lib/aarch64-linux-gnu/nvidia/libnvbufsurftransform.so.1.0.0", "jetson/lib/libnvbufsurftransform.so"],
    ],
    sqlite: [["/usr/lib/aarch64-linux-gnu/libsqlite3.so.0.8.6", "sqlite/lib/libsqlite3.so"]],
}

/** Environment a crate's build needs from the sysroot. */
const sysrootEnv = (sysroot, parts) => {
    const env = {}
    if (parts.includes("realsense")) {
        Deno.writeTextFileSync(
            `${sysroot}/realsense/realsense2.pc`,
            `prefix=${sysroot}/realsense\nlibdir=\${prefix}/lib\nincludedir=\${prefix}/include\n\nName: realsense2\nDescription: robot copy\nVersion: 2.57.5\nLibs: -L\${libdir} -lrealsense2\nCflags: -I\${includedir}\n`,
        )
        Object.assign(env, { PKG_CONFIG_PATH: `${sysroot}/realsense`, PKG_CONFIG_ALLOW_CROSS: "1" })
    }
    if (parts.includes("jetson")) {
        Object.assign(env, { JETSON_MULTIMEDIA_API: `${sysroot}/jetson/include`, JETSON_LIBS: `${sysroot}/jetson/lib` })
    }
    if (parts.includes("sqlite")) {
        env.SQLITE3_LIB_DIR = `${sysroot}/sqlite/lib`
    }
    return env
}

/** Free GB on the Mac's data volume. */
const freeGb = async () => {
    const line = (await $`df -k /System/Volumes/Data`.lines()).at(-1).trim().split(/\s+/)
    return Number(line[3]) / 1024 / 1024
}

/** The commit the binaries come from: dimos HEAD, refused when a crate has uncommitted changes. */
const dimosSha = async (crates) => {
    const dirty = (await $`git status --porcelain -- ${crates}`.cwd(repo).text()).trim()
    if (dirty) {
        throw new Error(`uncommitted changes in the crates (commit first, every binary must trace to a sha):\n${dirty}`)
    }
    return (await $`git rev-parse --short=10 HEAD`.cwd(repo).text()).trim()
}

const pinnedRev = (crate, url) => {
    const lock = Deno.readTextFileSync(`${repo}/${crate}/Cargo.lock`)
    return lock.match(new RegExp(`source = "git\\+${url.replaceAll("/", "\\/")}\\?rev=[0-9a-f]+#([0-9a-f]+)"`))?.[1]
}

const command = new Command()
    .name("build_prebuilt.js")
    .description("Cross-build and stage the R1 Pro all-Rust stack's native binaries")
    .globalOption("--out <dir:string>", "where builds land", { default: `${home}/.cache/r1pro_rust_stack` })
    .globalOption("--host <host:string>", "the robot", { default: "nvidia@r1-pro-0219" })

command.command("sysroot", "copy the robot's link-time libraries and headers (only reads the robot)").action(
    async ({ out, host }) => {
        for (const [robotPath, local] of Object.values(sysrootFiles).flat()) {
            const dest = $.path(`${out}/sysroot/${local}`)
            dest.parentOrThrow().mkdirSync({ recursive: true })
            await $`rm -rf ${dest}`
            await $`scp -rq ${host}:${robotPath} ${dest}`
            console.log(`${robotPath} -> ${dest}`)
        }
    },
)

command
    .command("build", "cross-build every binary (or --only some) with debug info")
    .option("--only <names:string[]>", "binaries to build")
    .option("--min-free-gb <gb:number>", "stop before a build when the Mac has less free", { default: 50 })
    .action(async ({ out, only, minFreeGb }) => {
        const chosen = binaries.filter((binary) => !only || only.includes(binary.name))
        const sha = await dimosSha(chosen.map((binary) => binary.crate))
        const bin = $.path(`${out}/${sha}/bin`)
        bin.mkdirSync({ recursive: true })
        const manifestPath = bin.parentOrThrow().join("manifest.json")
        const manifest = manifestPath.existsSync()
            ? manifestPath.readJsonSync()
            : { dimos_sha: sha, target, binaries: {} }
        const rewrites = Object.entries(localGit)
        const gitEnv = {
            GIT_CONFIG_COUNT: `${rewrites.length}`,
            CARGO_NET_GIT_FETCH_WITH_CLI: "true",
            ...Object.fromEntries(
                rewrites.flatMap((
                    [url, path],
                    i,
                ) => [[`GIT_CONFIG_KEY_${i}`, `url.file://${path}.insteadOf`], [`GIT_CONFIG_VALUE_${i}`, url]]),
            ),
        }
        for (const binary of chosen) {
            const free = await freeGb()
            if (free < minFreeGb) {
                throw new Error(`${free.toFixed(1)} GB free, under ${minFreeGb}: stopping before ${binary.name}`)
            }
            const targetDir = `${out}/target/${binary.name}`
            const env = {
                ...gitEnv,
                ...sysrootEnv(`${out}/sysroot`, binary.sysroot ?? []),
                CARGO_TARGET_DIR: targetDir,
                // Full debug info kept in the binary: a crash on the robot symbolizes with nothing else.
                CARGO_PROFILE_RELEASE_DEBUG: "true",
                CARGO_PROFILE_RELEASE_STRIP: "none",
                CARGO_PROFILE_RELEASE_SPLIT_DEBUGINFO: "off",
            }
            if (binary.sysroot) {
                // The robot's own copies of the linked libraries reference the rest of its driver stack.
                env.RUSTFLAGS = "-C link-arg=-Wl,--allow-shlib-undefined"
            }
            console.log(`== ${binary.name} (${binary.crate}), ${free.toFixed(1)} GB free`)
            try {
                await $`cargo zigbuild --release --locked --target ${target} --bin ${binary.name}`.cwd(
                    `${repo}/${binary.crate}`,
                ).env(env)
                const built = $.path(`${targetDir}/aarch64-unknown-linux-gnu/release/${binary.name}`)
                built.copyFileSync(bin.join(binary.name))
                manifest.binaries[binary.name] = {
                    crate: binary.crate,
                    crate_sha: (await $`git log -1 --format=%h -- ${binary.crate}`.cwd(repo).text()).trim(),
                    git_deps: Object.fromEntries(
                        Object.keys(localGit).map((url) => [url, pinnedRev(binary.crate, url)]).filter(([, rev]) =>
                            rev
                        ),
                    ),
                    bytes: bin.join(binary.name).statSync().size,
                    sha256: (await $`shasum -a 256 ${bin.join(binary.name)}`.text()).split(" ")[0],
                }
                manifestPath.writeJsonPrettySync(manifest)
            } finally {
                // Only the final binaries are kept.
                await $`rm -rf ${targetDir}`
            }
        }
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
        await onRobot(`cd ${remote}/dimos && ~/.local/bin/uv sync --frozen`)
        const recorder = "dimos/experimental/memory/rust/result/bin"
        await onRobot(
            `mkdir -p ${remote}/dimos/${recorder} && ln -sfn ~/${remote}/bin/dimos-memory-recorder ${remote}/dimos/${recorder}/dimos-memory-recorder`,
        )
        await onRobot(`ln -sfn ${sha} .dimos/rust_stack/current`)
        await onRobot(`ls -l .dimos/rust_stack/current/bin && cat .dimos/rust_stack/current/manifest.json | head -5`)
    })

await command.parse(Deno.args)
