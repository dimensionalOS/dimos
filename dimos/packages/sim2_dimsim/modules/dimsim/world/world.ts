// DimSim's Rapier physics as a sim2 backend, stepped only when asked: one JSON request per stdin line, one reply per stdout line (see backend.py).

import RAPIER from "@dimforge/rapier3d-compat"

// DimSim's agent character controller settings (misc/DimSim/cli/bridge/physics.ts), so a dimsim robot moves as it does there.
const CONTROLLER_OFFSET = 0.05
const GRAVITY = -9.81
const MAX_STEP_HEIGHT = 0.25
const AUTOSTEP_MIN_WIDTH = 0.15
const GROUND_SNAP = 0.5
const MAX_SLOPE_DEG = 45

type V3 = [number, number, number]
type Q = [number, number, number, number]
interface Geom {
    name: string
    type: string
    size: number[]
    pos: V3
    quat: Q
    mesh?: string
}
interface Body {
    name: string
    pos: V3
    quat: Q
    geoms: Geom[]
    mass?: number
}
interface Mesh {
    vertices: string
    faces: string
}
interface Robot {
    id: string
    pos: V3 // the root body's
    yaw: number
    halfExtents: V3
    center: V3 // the box's center from the root body
    mass: number
    planar: boolean // its height is no servo's, so it keeps the one it starts at
}

// MuJoCo's cylinders and capsules run along z; Rapier's along y.
const Y_TO_Z = { x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 }

await RAPIER.init()
let world = new RAPIER.World({ x: 0, y: 0, z: GRAVITY })
let time = 0
const named = new Map<string, any>() // entity -> rigid body
const robots = new Map<
    string,
    { body: any; collider: any; controller: any; yaw: number; linear: V3; angular: V3; planar: boolean }
>()
const motions = new Map<string, { velocity: number[]; acceleration: number[] }>() // entity -> its motion after the last timestep
const awake = new Set<string>() // the entities the last reply held awake
const STILL = [0, 0, 0, 0, 0, 0]

// The OS headers' values: macOS <mach/thread_policy.h>, Linux <linux/prctl.h> and <sched.h>.
const THREAD_TIME_CONSTRAINT_POLICY = 2
const PR_SET_TIMERSLACK = 29
const SCHED_FIFO = 1

// Puts this (the stepping) thread under real-time scheduling for a step every `period` seconds using `cpuShare` of it, as realtime.py does Python's; returns what it got.
function requestRealtime(period: number, cpuShare: number): string {
    try {
        if (Deno.build.os === "darwin") {
            const system = Deno.dlopen("/usr/lib/libSystem.B.dylib", {
                mach_timebase_info: { parameters: ["buffer"], result: "i32" },
                mach_thread_self: { parameters: [], result: "u32" },
                thread_policy_set: { parameters: ["u32", "i32", "buffer", "u32"], result: "i32" },
            })
            const timebase = new Uint32Array(2)
            system.symbols.mach_timebase_info(timebase)
            // Mach absolute time counts ticks of numer/denom nanoseconds.
            const ticks = Math.round((period * 1e9 * timebase[1]) / timebase[0])
            // period, computation, constraint, preemptible (in integer_t words, its count): past its computation the kernel only drops it to normal priority.
            const policy = new Uint32Array([ticks, Math.round(ticks * cpuShare), ticks, 1])
            const result = system.symbols.thread_policy_set(system.symbols.mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY, policy, policy.length)
            return result === 0
                ? `time-constraint (period ${period * 1e3} ms, computation ${period * cpuShare * 1e3} ms)`
                : `none (thread_policy_set returned ${result})`
        }
        if (Deno.build.os === "linux") {
            const libc = Deno.dlopen("libc.so.6", {
                prctl: { parameters: ["i32", "u64", "u64", "u64", "u64"], result: "i32" },
                sched_setscheduler: { parameters: ["i32", "i32", "buffer"], result: "i32" },
                sched_get_priority_min: { parameters: ["i32"], result: "i32" },
            })
            // The lowest SCHED_FIFO priority: above every normal thread, below anything the system made real-time on purpose.
            const priority = libc.symbols.sched_get_priority_min(SCHED_FIFO)
            const slack = libc.symbols.prctl(PR_SET_TIMERSLACK, 1n, 0n, 0n, 0n) === 0 ? "timer slack 1 ns" : "default timer slack"
            // pid 0 is the calling thread on Linux, not the whole process.
            const fifo = libc.symbols.sched_setscheduler(0, SCHED_FIFO, new Int32Array([priority])) === 0
            return fifo ? `SCHED_FIFO ${priority}, ${slack}` : `SCHED_OTHER, ${slack} (SCHED_FIFO refused)`
        }
        return "none (unsupported OS)"
    } catch (error) {
        return `none (${error})`
    }
}

const floats = (b64: string) => {
    const raw = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0))
    return new Float32Array(raw.buffer, raw.byteOffset, raw.byteLength / 4)
}
const uints = (b64: string) => {
    const raw = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0))
    return new Uint32Array(raw.buffer, raw.byteOffset, raw.byteLength / 4)
}
const quat = (q: Q) => ({ x: q[0], y: q[1], z: q[2], w: q[3] })
const multiply = (a: any, b: any) => ({
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
})

function shape(geom: Geom, meshes: Record<string, Mesh>): any | null {
    const [a, b, c] = geom.size
    switch (geom.type) {
        case "plane":
            // Everything below the plane is solid, as in MuJoCo.
            return new RAPIER.ColliderDesc(new RAPIER.HalfSpace({ x: 0, y: 0, z: 1 }))
        case "box":
            return RAPIER.ColliderDesc.cuboid(a, b, c)
        case "sphere":
            return RAPIER.ColliderDesc.ball(a)
        case "capsule":
            return RAPIER.ColliderDesc.capsule(b, a)
        case "cylinder":
            return RAPIER.ColliderDesc.cylinder(b, a)
        case "mesh": {
            const mesh = geom.mesh ? meshes[geom.mesh] : undefined
            return mesh ? RAPIER.ColliderDesc.trimesh(floats(mesh.vertices), uints(mesh.faces)) : null
        }
        default:
            return null
    }
}

function addBody(body: Body, meshes: Record<string, Mesh>): void {
    const dynamic = (body.mass ?? 0) > 0
    const desc = (dynamic ? RAPIER.RigidBodyDesc.dynamic() : RAPIER.RigidBodyDesc.fixed())
        .setTranslation(...body.pos)
        .setRotation(quat(body.quat))
    const rigid = world.createRigidBody(desc)
    const colliders = body.geoms.map((geom) => [geom, shape(geom, meshes)] as const).filter(([, d]) => d)
    for (const [geom, desc] of colliders) {
        let rotation = quat(geom.quat)
        if (geom.type === "capsule" || geom.type === "cylinder") {
            rotation = multiply(rotation, Y_TO_Z)
        }
        const [x, y, z] = geom.pos
        desc.setTranslation(x, y, z).setRotation(rotation)
        if (dynamic) {
            desc.setMass(body.mass! / colliders.length)
        }
        world.createCollider(desc, rigid)
    }
    named.set(body.name, rigid)
}

function addRobot(robot: Robot): void {
    const body = world.createRigidBody(
        RAPIER.RigidBodyDesc.kinematicPositionBased()
            .setTranslation(...robot.pos)
            .setRotation({ x: 0, y: 0, z: Math.sin(robot.yaw / 2), w: Math.cos(robot.yaw / 2) }),
    )
    const collider = world.createCollider(
        RAPIER.ColliderDesc.cuboid(...robot.halfExtents).setTranslation(...robot.center),
        body,
    )
    const controller = world.createCharacterController(CONTROLLER_OFFSET)
    controller.setUp({ x: 0, y: 0, z: 1 })
    if (!robot.planar) {
        controller.enableAutostep(MAX_STEP_HEIGHT, AUTOSTEP_MIN_WIDTH, true)
        controller.enableSnapToGround(GROUND_SNAP)
    }
    controller.setSlideEnabled(true)
    controller.setMaxSlopeClimbAngle((MAX_SLOPE_DEG * Math.PI) / 180)
    // Walking into a dynamic body pushes it, as hard as a body this heavy would.
    controller.setApplyImpulsesToDynamicBodies(true)
    controller.setCharacterMass(robot.mass)
    robots.set(robot.id, {
        body,
        collider,
        controller,
        yaw: robot.yaw,
        linear: [0, 0, 0],
        angular: [0, 0, 0],
        planar: robot.planar,
    })
    named.set(robot.id, body)
}

function moveRobots(dt: number): void {
    for (const robot of robots.values()) {
        robot.yaw += robot.angular[2] * dt
        const [vx, vy, vz] = robot.linear
        const desired = { x: vx * dt, y: vy * dt, z: robot.planar ? 0 : vz * dt + GRAVITY * dt * dt * 0.5 }
        robot.controller.computeColliderMovement(
            robot.collider,
            desired,
            RAPIER.QueryFilterFlags.EXCLUDE_SENSORS,
        )
        const moved = robot.controller.computedMovement()
        const at = robot.body.translation()
        robot.body.setNextKinematicTranslation({
            x: at.x + moved.x,
            y: at.y + moved.y,
            z: robot.planar ? at.z : at.z + moved.z,
        })
        robot.body.setNextKinematicRotation({
            x: 0,
            y: 0,
            z: Math.sin(robot.yaw / 2),
            w: Math.cos(robot.yaw / 2),
        })
    }
}

const conjugate = (q: any) => ({ w: q.w, x: -q.x, y: -q.y, z: -q.z })
const rotate = (q: any, v: any) => {
    const p = multiply(multiply(q, { w: 0, x: v.x, y: v.y, z: v.z }), conjugate(q))
    return { x: p.x, y: p.y, z: p.z }
}

// Rapier's velocity, which is its center of mass's, moved to the body's origin: v + w x (origin - com).
function velocityAtOrigin(body: any): number[] {
    const v = body.linvel()
    const w = body.angvel()
    // From its local center of mass: worldCom() is stale on a kinematic body, which Rapier never re-masses.
    const offset = rotate(body.rotation(), body.localCom())
    const r = { x: -offset.x, y: -offset.y, z: -offset.z }
    return [v.x + w.y * r.z - w.z * r.y, v.y + w.z * r.x - w.x * r.z, v.z + w.x * r.y - w.y * r.x, w.x, w.y, w.z]
}

// Each moving body's velocity, and its change over this timestep, after a step.
function measureMotions(dt: number): void {
    for (const [name, body] of named) {
        if (body.isFixed() || body.isSleeping()) {
            motions.delete(name)
            continue
        }
        const velocity = velocityAtOrigin(body)
        const before = motions.get(name)?.velocity ?? STILL
        motions.set(name, { velocity, acceleration: velocity.map((value, i) => (value - before[i]) / dt) })
    }
}

function state(awakeOnly: boolean): unknown {
    const entities: Record<string, unknown> = {}
    const nowAwake = new Set<string>()
    for (const [name, body] of named) {
        if (body.isFixed()) {
            continue
        }
        const sleeping = body.isSleeping() && !robots.has(name)
        if (!sleeping) {
            nowAwake.add(name)
        }
        // One that fell asleep since the last reply is told once more, still.
        if (awakeOnly && sleeping && !awake.has(name)) {
            continue
        }
        const p = body.translation()
        const q = body.rotation()
        const motion = sleeping ? undefined : motions.get(name)
        entities[name] = {
            pos: [p.x, p.y, p.z],
            quat: [q.x, q.y, q.z, q.w],
            velocity: motion?.velocity ?? STILL,
            acceleration: motion?.acceleration ?? STILL,
            ...(robots.has(name) ? { yaw: robots.get(name)!.yaw } : {}),
        }
    }
    awake.clear()
    for (const name of nowAwake) {
        awake.add(name)
    }
    return { time, entities }
}

function handle(request: any): unknown {
    switch (request.op) {
        case "init": {
            world = new RAPIER.World({ x: 0, y: 0, z: GRAVITY })
            world.timestep = request.timestep
            named.clear()
            robots.clear()
            motions.clear()
            awake.clear()
            time = 0
            for (const body of request.bodies) {
                addBody(body, request.meshes ?? {})
            }
            for (const robot of request.robots) {
                addRobot(robot)
            }
            // A step of no time builds the broad phase, which costs a big scene hundreds of ms, before the clock runs.
            world.timestep = 0
            world.step()
            world.timestep = request.timestep
            const g = world.gravity
            const scheduling = request.realtime ? requestRealtime(...(request.realtime as [number, number])) : "normal"
            return { ...(state(false) as object), gravity: [g.x, g.y, g.z], scheduling }
        }
        case "velocity": {
            const robot = robots.get(request.entity)
            if (!robot) {
                return { error: `no robot ${request.entity}` }
            }
            robot.linear = request.linear
            robot.angular = request.angular
            return {}
        }
        case "step": {
            for (let i = 0; i < (request.steps ?? 1); i++) {
                moveRobots(world.timestep)
                world.step()
                measureMotions(world.timestep)
                time += world.timestep
            }
            return state(true)
        }
        default:
            return { error: `unknown op ${request.op}` }
    }
}

// Read and written synchronously, so a request wakes the stepping thread itself rather than a pool thread that then wakes it.
const encoder = new TextEncoder()
const decoder = new TextDecoder()
const chunk = new Uint8Array(1 << 16)
let buffered = ""
for (let read; (read = Deno.stdin.readSync(chunk)) !== null; ) {
    buffered += decoder.decode(chunk.subarray(0, read), { stream: true })
    let newline
    while ((newline = buffered.indexOf("\n")) >= 0) {
        const line = buffered.slice(0, newline)
        buffered = buffered.slice(newline + 1)
        if (!line.trim()) {
            continue
        }
        let reply: unknown
        try {
            reply = handle(JSON.parse(line))
        } catch (error) {
            reply = { error: String(error) }
        }
        // A write may take only part of a long reply, so it goes on until all of it is out.
        const bytes = encoder.encode(JSON.stringify(reply) + "\n")
        for (let written = 0; written < bytes.length; ) {
            written += Deno.stdout.writeSync(bytes.subarray(written))
        }
    }
}
