// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// DimSim's Rapier world as a sim2 backend: one JSON request per stdin line (init, velocity, place, step), one JSON reply per stdout line.

import RAPIER from "npm:@dimforge/rapier3d-compat@0.14.0"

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
}

// The character controller's settings, from the init request (DimSimControllerConfig).
type Controller = {
    offset_m: number
    max_slope_deg: number
    turn_check_deg: number
}
let settings: Controller
// MuJoCo's cylinders and capsules run along z; Rapier's along y.
const Y_TO_Z = { x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 }

await RAPIER.init()
let world: any = null // made by the init request
let time = 0
const named = new Map<string, any>() // entity -> rigid body
const robots = new Map<
    string,
    { body: any; collider: any; controller: any; center: V3; halfExtents: V3; yaw: number; linear: V3; angular: V3 }
>()
const motions = new Map<string, { velocity: number[]; acceleration: number[] }>() // entity -> its motion after the last timestep
const awake = new Set<string>() // the entities the last reply held awake
const STILL = [0, 0, 0, 0, 0, 0]

const floats = (b64: string) => {
    const raw = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0))
    return new Float32Array(raw.buffer, raw.byteOffset, raw.byteLength / Float32Array.BYTES_PER_ELEMENT)
}
const uints = (b64: string) => {
    const raw = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0))
    return new Uint32Array(raw.buffer, raw.byteOffset, raw.byteLength / Uint32Array.BYTES_PER_ELEMENT)
}
const quat = (q: Q) => ({ x: q[0], y: q[1], z: q[2], w: q[3] })
const multiply = (a: any, b: any) => ({
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
})

function shape(geom: Geom, meshes: Record<string, Mesh>): any | null {
    switch (geom.type) {
        case "plane":
            // MuJoCo collides with a plane as infinite whatever its size, so the solid side is a half-space.
            return new RAPIER.ColliderDesc(new RAPIER.HalfSpace({ x: 0, y: 0, z: 1 }))
        case "box": {
            const [halfX, halfY, halfZ] = geom.size
            return RAPIER.ColliderDesc.cuboid(halfX, halfY, halfZ)
        }
        case "sphere":
            return RAPIER.ColliderDesc.ball(geom.size[0])
        case "capsule": {
            const [radius, halfHeight] = geom.size
            return RAPIER.ColliderDesc.capsule(halfHeight, radius)
        }
        case "cylinder": {
            const [radius, halfHeight] = geom.size
            return RAPIER.ColliderDesc.cylinder(halfHeight, radius)
        }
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
    const controller = world.createCharacterController(settings.offset_m)
    controller.setUp({ x: 0, y: 0, z: 1 })
    controller.setSlideEnabled(true)
    controller.setMaxSlopeClimbAngle((settings.max_slope_deg * Math.PI) / 180)
    // Walking into a dynamic body pushes it, as hard as a body this heavy would.
    controller.setApplyImpulsesToDynamicBodies(true)
    controller.setCharacterMass(robot.mass)
    robots.set(robot.id, {
        body,
        collider,
        controller,
        center: robot.center,
        halfExtents: robot.halfExtents,
        yaw: robot.yaw,
        linear: [0, 0, 0],
        angular: [0, 0, 0],
    })
    named.set(robot.id, body)
}

type Placed = { center: any; rotation: any }

// Whether a robot's box at this pose overlaps another robot's box where that robot will be.
function hitsRobot(robot: any, center: any, rotation: any, placed: Map<any, Placed>): boolean {
    return [...placed].some(([other, at]) =>
        other !== robot &&
        robot.collider.shape.intersectsShape(center, rotation, other.collider.shape, at.center, at.rotation)
    )
}

const yawRotation = (yaw: number) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) })
const boxCenter = (robot: any, at: any, rotation: any) => {
    const offset = rotate(rotation, { x: robot.center[0], y: robot.center[1], z: robot.center[2] })
    return { x: at.x + offset.x, y: at.y + offset.y, z: at.z + offset.z }
}

// Robots move one at a time against where the others will be, as Rapier's queries see only pre-step poses.
function moveRobots(dt: number): void {
    const placed = new Map<any, Placed>()
    for (const robot of robots.values()) {
        const rotation = yawRotation(robot.yaw)
        placed.set(robot, { center: boxCenter(robot, robot.body.translation(), rotation), rotation })
    }
    const robotColliders = new Set([...robots.values()].map((robot) => robot.collider.handle))
    const notRobot = (collider: any) => !robotColliders.has(collider.handle)
    for (const robot of robots.values()) {
        const [vx, vy] = robot.linear
        // A robot's height is no servo's, so it keeps the one it starts at.
        const desired = { x: vx * dt, y: vy * dt, z: 0 }
        robot.controller.computeColliderMovement(
            robot.collider,
            desired,
            RAPIER.QueryFilterFlags.EXCLUDE_SENSORS,
            undefined,
            notRobot,
        )
        const shift = robot.controller.computedMovement()
        const at = robot.body.translation()
        const z = at.z
        const facing = yawRotation(robot.yaw)
        // Blocked by another robot, it slides along it: the shift's x part alone, else its y part, else it stays.
        const slides = [
            { x: at.x + shift.x, y: at.y + shift.y, z },
            { x: at.x + shift.x, y: at.y, z },
            { x: at.x, y: at.y + shift.y, z },
        ]
        // Other robots are checked along the way, at most a box's smallest half extent apart, so a fast robot can't pass through one.
        const spacing = Math.min(...robot.halfExtents)
        const pathHitsRobot = (candidate: { x: number; y: number; z: number }) => {
            const span = Math.hypot(candidate.x - at.x, candidate.y - at.y, candidate.z - at.z)
            const samples = Math.max(1, Math.ceil(span / spacing))
            for (let sample = 1; sample <= samples; sample++) {
                const fraction = sample / samples
                const point = {
                    x: at.x + (candidate.x - at.x) * fraction,
                    y: at.y + (candidate.y - at.y) * fraction,
                    z: at.z + (candidate.z - at.z) * fraction,
                }
                if (hitsRobot(robot, boxCenter(robot, point, facing), facing, placed)) return true
            }
            return false
        }
        const next = slides.find((candidate, index) => {
            const center = boxCenter(robot, candidate, facing)
            // The full shift is already clear of the world; a part of it is checked again.
            const hitsWorld = index > 0 && world.intersectionWithShape(
                center, facing, robot.collider.shape, RAPIER.QueryFilterFlags.EXCLUDE_SENSORS,
                undefined, robot.collider, undefined, notRobot,
            )
            return !hitsWorld && !pathHitsRobot(candidate)
        }) ?? { x: at.x, y: at.y, z: at.z }
        robot.body.setNextKinematicTranslation(next)
        // The character controller sweeps translation only, so check the box at its new location as it turns.
        const turn = robot.angular[2] * dt
        const arc = Math.min(Math.abs(turn), 2 * Math.PI) * Math.sign(turn)
        const steps = Math.ceil(Math.abs(arc) / ((settings.turn_check_deg * Math.PI) / 180))
        const start = robot.yaw
        for (let step = 1; step <= steps; step++) {
            const yaw = start + arc * (step / steps)
            const rotation = yawRotation(yaw)
            const center = boxCenter(robot, next, rotation)
            if (world.intersectionWithShape(
                center, rotation, robot.collider.shape, RAPIER.QueryFilterFlags.EXCLUDE_SENSORS,
                undefined, robot.collider, undefined, notRobot,
            ) || hitsRobot(robot, center, rotation, placed)) break
            robot.yaw = step === steps ? start + turn : yaw
            robot.body.setNextKinematicRotation(yawRotation(robot.yaw))
        }
        const rotation = yawRotation(robot.yaw)
        placed.set(robot, { center: boxCenter(robot, next, rotation), rotation })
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
        if (awakeOnly && body.isFixed()) {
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
            world?.free()
            settings = request.controller
            const [x, y, z] = request.gravity
            world = new RAPIER.World({ x, y, z })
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
            world.updateSceneQueries()
            return state(false)
        }
        case "place": {
            const body = named.get(request.name)
            if (!body?.isDynamic()) return { error: "only a free body can be placed" }
            const [x, y, z] = request.pose
            body.setTranslation({ x, y, z }, true)
            body.setRotation(quat(request.pose.slice(3)), true)
            body.setLinvel({ x: 0, y: 0, z: 0 }, true)
            body.setAngvel({ x: 0, y: 0, z: 0 }, true)
            motions.delete(request.name)
            world.propagateModifiedBodyPositionsToColliders()
            world.updateSceneQueries()
            return state(false)
        }
        case "velocity": {
            for (const command of request.commands) {
                if (!robots.has(command.entity)) return { error: `no robot ${command.entity}` }
            }
            for (const command of request.commands) {
                const robot = robots.get(command.entity)!
                robot.linear = command.linear
                robot.angular = command.angular
            }
            return {}
        }
        case "step": {
            moveRobots(world.timestep)
            world.step()
            measureMotions(world.timestep)
            time += world.timestep
            return state(true)
        }
        default:
            return { error: `unknown op ${request.op}` }
    }
}

const encoder = new TextEncoder()
let buffered = ""
for await (const chunk of Deno.stdin.readable.pipeThrough(new TextDecoderStream())) {
    buffered += chunk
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
        // A pipe write can take only part of a large reply, so write until all of it is out.
        const bytes = encoder.encode(JSON.stringify(reply) + "\n")
        for (let written = 0; written < bytes.length;) {
            written += await Deno.stdout.write(bytes.subarray(written))
        }
    }
}
