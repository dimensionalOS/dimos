// A sensor's rays cast through the GPU's ray queries: the scene's triangles in one TLAS (the static mesh and each moving body's mesh as instances), MuJoCo's planes and rounded geoms tested analytically as mj_ray tests them. WORKGROUP is replaced with the configured workgroup size before this is compiled.
enable wgpu_ray_query;

const INFINITY: f32 = 3.0e38;
// mjMINVAL: below it a quantity counts as zero.
const MIN_VALUE: f32 = 1e-15;
const PLANE: u32 = 0u;
const SPHERE: u32 = 2u;
const CAPSULE: u32 = 3u;
const ELLIPSOID: u32 = 4u;
const CYLINDER: u32 = 5u;

struct Params {
    // Rays of this dispatch: first and count; total rays of the whole call.
    first_ray: u32,
    ray_count: u32,
    total_rays: u32,
    // Planes and rounded geoms, each posed per bucket after the sensor's pose.
    shape_count: u32,
    has_triangles: u32,
    // The sweep's pattern: beams a step.
    beams: u32,
    seed_a: u32,
    seed_b: u32,
    seed_c: u32,
    // Whether the return model (dropout, range noise) applies.
    has_returns: u32,
    knot_count: u32,
    _pad: u32,
    // The farthest a ray reaches.
    reach: f32,
    blind_range: f32,
    model_max_range: f32,
    noise_floor_m: f32,
    noise_per_m: f32,
    incidence_exponent: f32,
    range_std: f32,
    min_range: f32,
    max_range: f32,
    // The grazing incidence cosine below which the range noise stops growing (the ReturnModel's).
    min_cos_incidence: f32,
    _pad3: f32,
    _pad4: f32,
}

// A plane's or rounded geom's kind, MuJoCo size and bounding radius.
struct Shape {
    kind: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
    size_radius: vec4<f32>,
}

// A pose: position and row-major rotation, 12 floats.
struct Pose {
    position: vec3<f32>,
    rotation: mat3x3<f32>,
}

// One kept step of a sweep: its first row in the pattern's table, its pose bucket, its offset from the sweep's start (ns).
struct Step {
    row: u32,
    bucket: u32,
    offset_ns: u32,
    _pad: u32,
}

// One point as PointCloud2 carries it: x, y, z, intensity, offset_time, then tag and line bytes (24 bytes, 2 padding).
struct Point {
    x: f32,
    y: f32,
    z: f32,
    intensity: f32,
    offset_time: u32,
    tag_line: u32,
}

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var tlas: acceleration_structure;
@group(0) @binding(2) var<storage, read> vertices: array<f32>;
@group(0) @binding(3) var<storage, read> indices: array<u32>;
// Each mesh's first vertex and first index.
@group(0) @binding(4) var<storage, read> meshes: array<vec2<u32>>;
@group(0) @binding(5) var<storage, read> shapes: array<Shape>;
// Per bucket: the sensor's pose, then each shape's.
@group(0) @binding(6) var<storage, read> poses: array<f32>;
// cast: world directions, 3 floats a ray.
@group(0) @binding(7) var<storage, read> directions: array<f32>;
// cast: distance (-1 on a miss) and normal of each ray.
@group(0) @binding(8) var<storage, read_write> hits: array<vec4<f32>>;
// sweep: the pattern's sensor-frame directions, 3 floats a row.
@group(0) @binding(9) var<storage, read> pattern: array<f32>;
@group(0) @binding(10) var<storage, read> steps: array<Step>;
// sweep: the incidence knots (degrees, chance of a return).
@group(0) @binding(11) var<storage, read> knots: array<vec2<f32>>;
@group(0) @binding(12) var<storage, read_write> scratch: array<Point>;
@group(0) @binding(13) var<storage, read_write> kept: array<u32>;
@group(0) @binding(14) var<storage, read_write> block_sums: array<u32>;
@group(0) @binding(15) var<storage, read_write> points: array<Point>;
@group(0) @binding(16) var<storage, read_write> point_count: array<u32>;

fn pose_at(slot: u32) -> Pose {
    let base = slot * 12u;
    let row0 = vec3<f32>(poses[base + 3u], poses[base + 4u], poses[base + 5u]);
    let row1 = vec3<f32>(poses[base + 6u], poses[base + 7u], poses[base + 8u]);
    let row2 = vec3<f32>(poses[base + 9u], poses[base + 10u], poses[base + 11u]);
    // WGSL matrices are column major: the transpose of the rows makes m * v the row-major product.
    return Pose(vec3<f32>(poses[base], poses[base + 1u], poses[base + 2u]), transpose(mat3x3<f32>(row0, row1, row2)));
}

fn sensor_pose(bucket: u32) -> Pose {
    return pose_at(bucket * (1u + params.shape_count));
}

fn shape_pose(bucket: u32, shape: u32) -> Pose {
    return pose_at(bucket * (1u + params.shape_count) + 1u + shape);
}

// mat' * vector: a world vector in the frame `mat` rotates to the world.
fn to_local(mat: mat3x3<f32>, vector: vec3<f32>) -> vec3<f32> {
    return transpose(mat) * vector;
}

fn unit(vector: vec3<f32>) -> vec3<f32> {
    let length = sqrt(dot(vector, vector));
    if length < MIN_VALUE {
        return vec3<f32>(0.0);
    }
    return vector / length;
}

struct Roots {
    smallest: f32,
    both: vec2<f32>,
}

// Where start + t * toward is sqrt(radius_sqr) from the origin: the smallest t >= 0 (-1 if none) and both t, as MuJoCo's ray_quad finds them.
fn chord(start: vec3<f32>, toward: vec3<f32>, radius_sqr: f32) -> Roots {
    let none = Roots(-1.0, vec2<f32>(-1.0, -1.0));
    let length_sqr = dot(toward, toward);
    if length_sqr < MIN_VALUE {
        return none;
    }
    // The perpendicular distance is taken before subtracting: in f32 a 5 mm radius squared vanishes from 30 m squared.
    let along = -dot(start, toward) / length_sqr;
    let perpendicular = start + along * toward;
    let chord_sqr = radius_sqr - dot(perpendicular, perpendicular);
    if chord_sqr < MIN_VALUE {
        return none;
    }
    let half_chord = sqrt(chord_sqr / length_sqr);
    let both = vec2<f32>(along - half_chord, along + half_chord);
    var smallest = -1.0;
    if both.x >= 0.0 {
        smallest = both.x;
    } else if both.y >= 0.0 {
        smallest = both.y;
    }
    return Roots(smallest, both);
}

// MuJoCo's ray_sphere: the distance along `direction` to the sphere of squared radius `radius_sqr`, -1 on a miss.
fn sphere_distance(pos: vec3<f32>, radius_sqr: f32, origin: vec3<f32>, direction: vec3<f32>) -> f32 {
    return chord(origin - pos, direction, radius_sqr).smallest;
}

// The plane through the pose with normal its z axis, hit from its front only, within its half sizes where positive.
fn plane(pose: Pose, size: vec3<f32>, origin: vec3<f32>, direction: vec3<f32>) -> vec4<f32> {
    let point = to_local(pose.rotation, origin - pose.position);
    let toward = to_local(pose.rotation, direction);
    let normal = pose.rotation * vec3<f32>(0.0, 0.0, 1.0);
    if toward.z >= -MIN_VALUE {
        return vec4<f32>(-1.0, normal);
    }
    let dist = -point.z / toward.z;
    if dist < 0.0 {
        return vec4<f32>(-1.0, normal);
    }
    if (size.x > 0.0 && abs(point.x + dist * toward.x) > size.x) || (size.y > 0.0 && abs(point.y + dist * toward.y) > size.y) {
        return vec4<f32>(-1.0, normal);
    }
    return vec4<f32>(dist, normal);
}

// The distance to a capsule's or cylinder's round side about its z axis (radius_sqr squared radius), on the side's length or not.
fn round_side(lpnt: vec3<f32>, lvec: vec3<f32>, radius_sqr: f32) -> f32 {
    return chord(vec3<f32>(lpnt.xy, 0.0), vec3<f32>(lvec.xy, 0.0), radius_sqr).smallest;
}

// Distance (-1 on a miss) and outward normal of a rounded geom, as mj_ray finds them.
fn rounded(kind: u32, pose: Pose, size: vec3<f32>, origin: vec3<f32>, direction: vec3<f32>) -> vec4<f32> {
    let miss = vec4<f32>(-1.0, 0.0, 0.0, 0.0);
    let mat = pose.rotation;
    let pos = pose.position;
    if kind == SPHERE {
        let dist = sphere_distance(pos, size.x * size.x, origin, direction);
        if dist < 0.0 {
            return miss;
        }
        return vec4<f32>(dist, unit(origin + dist * direction - pos));
    }
    let lpnt = to_local(mat, origin - pos);
    let lvec = to_local(mat, direction);
    if kind == CAPSULE {
        let bound = size.x + size.y;
        if sphere_distance(pos, bound * bound, origin, direction) < 0.0 {
            return miss;
        }
        var nearest = -1.0;
        let radius_sqr = size.x * size.x;
        let side = round_side(lpnt, lvec, radius_sqr);
        if side >= 0.0 && abs(lpnt.z + side * lvec.z) <= size.y {
            nearest = side;
        }
        // The caps: each sphere's half beyond its end of the segment.
        for (var cap = 0u; cap < 2u; cap++) {
            let end = select(-1.0, 1.0, cap == 0u);
            let ldif = vec3<f32>(lpnt.x, lpnt.y, lpnt.z - end * size.y);
            let roots = chord(ldif, lvec, radius_sqr).both;
            for (var which = 0u; which < 2u; which++) {
                let root = roots[which];
                if root >= 0.0 && end * (lpnt.z + root * lvec.z) >= size.y && (nearest < 0.0 || root < nearest) {
                    nearest = root;
                }
            }
        }
        if nearest < 0.0 {
            return miss;
        }
        let hit = lpnt + nearest * lvec;
        let along = clamp(hit.z, -size.y, size.y);
        return vec4<f32>(nearest, unit(mat * vec3<f32>(hit.x, hit.y, hit.z - along)));
    }
    if kind == ELLIPSOID {
        // In axes scaled by its radii the ellipsoid is the unit sphere.
        let dist = chord(lpnt / size, lvec / size, 1.0).smallest;
        if dist < 0.0 {
            return miss;
        }
        return vec4<f32>(dist, unit(mat * ((lpnt + dist * lvec) / (size * size))));
    }
    // A cylinder.
    if sphere_distance(pos, size.x * size.x + size.y * size.y, origin, direction) < 0.0 {
        return miss;
    }
    var nearest = -1.0;
    var normal = vec3<f32>(0.0);
    if abs(lvec.z) > MIN_VALUE {
        for (var cap = 0u; cap < 2u; cap++) {
            let end = select(1.0, -1.0, cap == 0u);
            let flat_hit = (end * size.y - lpnt.z) / lvec.z;
            if flat_hit >= 0.0 {
                let across = lpnt.xy + flat_hit * lvec.xy;
                if dot(across, across) <= size.x * size.x && (nearest < 0.0 || flat_hit < nearest) {
                    nearest = flat_hit;
                    normal = vec3<f32>(0.0, 0.0, end);
                }
            }
        }
    }
    let side = round_side(lpnt, lvec, size.x * size.x);
    if side >= 0.0 && abs(lpnt.z + side * lvec.z) <= size.y && (nearest < 0.0 || side < nearest) {
        nearest = side;
        normal = vec3<f32>(lpnt.xy + side * lvec.xy, 0.0);
    }
    if nearest < 0.0 {
        return miss;
    }
    return vec4<f32>(nearest, unit(mat * normal));
}

// The nearest hit within the reach (-1 on a miss) and its unit normal facing the ray, posed as `bucket` holds the shapes.
fn trace(origin: vec3<f32>, direction: vec3<f32>, bucket: u32) -> vec4<f32> {
    var best = vec4<f32>(INFINITY, 0.0, 0.0, 0.0);
    if params.has_triangles != 0u {
        var rq: ray_query;
        // 0x01: every triangle opaque, so the committed hit is the closest.
        rayQueryInitialize(&rq, tlas, RayDesc(0x01u, 0xFFu, 0.0, params.reach, origin, direction));
        while rayQueryProceed(&rq) {
        }
        let hit = rayQueryGetCommittedIntersection(&rq);
        if hit.kind == RAY_QUERY_INTERSECTION_TRIANGLE {
            let mesh = meshes[hit.instance_custom_data];
            let first = mesh.y + 3u * hit.primitive_index;
            let i0 = (mesh.x + indices[first]) * 3u;
            let i1 = (mesh.x + indices[first + 1u]) * 3u;
            let i2 = (mesh.x + indices[first + 2u]) * 3u;
            let v0 = vec3<f32>(vertices[i0], vertices[i0 + 1u], vertices[i0 + 2u]);
            let v1 = vec3<f32>(vertices[i1], vertices[i1 + 1u], vertices[i1 + 2u]);
            let v2 = vec3<f32>(vertices[i2], vertices[i2 + 1u], vertices[i2 + 2u]);
            let local = cross(v0 - v1, v2 - v0);
            let world = (hit.object_to_world * vec4<f32>(local, 0.0)).xyz;
            best = vec4<f32>(hit.t, unit(world));
        }
    }
    for (var index = 0u; index < params.shape_count; index++) {
        let shape = shapes[index];
        let pose = shape_pose(bucket, index);
        var hit: vec4<f32>;
        if shape.kind == PLANE {
            hit = plane(pose, shape.size_radius.xyz, origin, direction);
        } else {
            // Bound the unit ray by its perpendicular distance to the center.
            let center = pose.position - origin;
            let along = dot(center, direction);
            let perpendicular = center - along * direction;
            let radius = shape.size_radius.w;
            if along < -radius || dot(perpendicular, perpendicular) > radius * radius {
                continue;
            }
            hit = rounded(shape.kind, pose, shape.size_radius.xyz, origin, direction);
        }
        if hit.x >= 0.0 && hit.x < best.x {
            best = hit;
        }
    }
    // A miss keeps the INFINITY it started at, which an unlimited (infinite) reach would otherwise let through.
    if best.x >= INFINITY || best.x > params.reach {
        return vec4<f32>(-1.0, 0.0, 0.0, 0.0);
    }
    // The normal faces the ray, as Open3D's RaycastingScene's did.
    let facing = dot(best.yzw, direction);
    return vec4<f32>(best.x, best.yzw * -sign(facing));
}

@compute @workgroup_size(WORKGROUP)
fn cast_rays(@builtin(global_invocation_id) id: vec3<u32>) {
    if id.x >= params.ray_count {
        return;
    }
    let ray = params.first_ray + id.x;
    let direction = vec3<f32>(directions[ray * 3u], directions[ray * 3u + 1u], directions[ray * 3u + 2u]);
    hits[ray] = trace(sensor_pose(0u).position, direction, 0u);
}

// A 32-bit hash (lowbias32) for counter-based random numbers.
fn hash(word: u32) -> u32 {
    var mixed = word;
    mixed ^= mixed >> 16u;
    mixed *= 0x7feb352du;
    mixed ^= mixed >> 15u;
    mixed *= 0x846ca68bu;
    mixed ^= mixed >> 16u;
    return mixed;
}

// A uniform number in [0, 1) for this sweep's ray and draw.
fn uniform01(ray: u32, draw: u32) -> f32 {
    let mixed = hash(hash(hash(hash(params.seed_a ^ hash(draw)) ^ params.seed_b) ^ params.seed_c) ^ ray);
    return f32(mixed >> 8u) * (1.0 / 16777216.0);
}

// A standard normal number (Box-Muller) for this sweep's ray and draw pair.
fn normal01(ray: u32, draw: u32) -> f32 {
    let u1 = max(uniform01(ray, draw), 1.0 / 16777216.0);
    let u2 = uniform01(ray, draw + 1u);
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

// numpy's interp over the incidence knots.
fn p_return(incidence: f32) -> f32 {
    let last = params.knot_count - 1u;
    if incidence <= knots[0].x {
        return knots[0].y;
    }
    if incidence >= knots[last].x {
        return knots[last].y;
    }
    for (var knot = 0u; knot < last; knot++) {
        let below = knots[knot];
        let above = knots[knot + 1u];
        if incidence < above.x {
            return below.y + (above.y - below.y) * (incidence - below.x) / (above.x - below.x);
        }
    }
    return knots[last].y;
}

// One sweep's rays: cast from their bucket's pose, kept by the return model, as sensor-frame points.
@compute @workgroup_size(WORKGROUP)
fn sweep(@builtin(global_invocation_id) id: vec3<u32>) {
    if id.x >= params.ray_count {
        return;
    }
    let ray = params.first_ray + id.x;
    let step = steps[ray / params.beams];
    let beam = ray % params.beams;
    let row = (step.row + beam) * 3u;
    let local = vec3<f32>(pattern[row], pattern[row + 1u], pattern[row + 2u]);
    let pose = sensor_pose(step.bucket);
    let direction = pose.rotation * local;
    let hit = trace(pose.position, direction, step.bucket);
    var dist = hit.x;
    var keep = dist >= 0.0;
    var intensity = 0.0;
    if keep && params.has_returns != 0u {
        let cosine = clamp(abs(dot(direction, hit.yzw)), 0.0, 1.0);
        keep = dist > params.blind_range && dist <= params.model_max_range;
        keep = keep && uniform01(ray, 0u) < p_return(degrees(acos(cosine)));
        let sigma = sqrt(params.noise_floor_m * params.noise_floor_m + params.noise_per_m * params.noise_per_m * dist * dist)
            / pow(max(cosine, params.min_cos_incidence), params.incidence_exponent);
        dist += normal01(ray, 1u) * sigma;
        keep = keep && dist >= 0.0;
    }
    if keep {
        dist += normal01(ray, 3u) * params.range_std;
        keep = dist >= params.min_range && dist <= params.max_range;
    }
    let point = local * dist;
    scratch[ray] = Point(point.x, point.y, point.z, intensity, step.offset_ns, beam << 8u);
    kept[ray] = select(0u, 1u, keep);
}

var<workgroup> shared_sums: array<u32, WORKGROUP>;

// Each block's count of kept rays.
@compute @workgroup_size(WORKGROUP)
fn count_blocks(@builtin(global_invocation_id) id: vec3<u32>, @builtin(local_invocation_index) lane: u32, @builtin(workgroup_id) block: vec3<u32>) {
    shared_sums[lane] = select(0u, kept[id.x], id.x < params.total_rays);
    workgroupBarrier();
    for (var stride = WORKGROUPu / 2u; stride > 0u; stride /= 2u) {
        if lane < stride {
            shared_sums[lane] += shared_sums[lane + stride];
        }
        workgroupBarrier();
    }
    if lane == 0u {
        block_sums[block.x] = shared_sums[0];
    }
}

// The blocks' counts as exclusive offsets, and the total: one workgroup, each lane a run of blocks.
@compute @workgroup_size(WORKGROUP)
fn scan_blocks(@builtin(local_invocation_index) lane: u32) {
    let blocks = (params.total_rays + WORKGROUPu - 1u) / WORKGROUPu;
    let run = (blocks + WORKGROUPu - 1u) / WORKGROUPu;
    let first = min(lane * run, blocks);
    let last = min(first + run, blocks);
    var total = 0u;
    for (var block = first; block < last; block++) {
        total += block_sums[block];
    }
    shared_sums[lane] = total;
    workgroupBarrier();
    // Hillis-Steele inclusive scan of the lanes' totals.
    for (var stride = 1u; stride < WORKGROUPu; stride *= 2u) {
        var add = 0u;
        if lane >= stride {
            add = shared_sums[lane - stride];
        }
        workgroupBarrier();
        shared_sums[lane] += add;
        workgroupBarrier();
    }
    var offset = shared_sums[lane] - total;
    for (var block = first; block < last; block++) {
        let count = block_sums[block];
        block_sums[block] = offset;
        offset += count;
    }
    if lane == WORKGROUPu - 1u {
        point_count[0] = shared_sums[lane];
    }
}

// The kept points, in ray order, packed from the start of `points`.
@compute @workgroup_size(WORKGROUP)
fn scatter(@builtin(global_invocation_id) id: vec3<u32>, @builtin(local_invocation_index) lane: u32, @builtin(workgroup_id) block: vec3<u32>) {
    let mine = select(0u, kept[id.x], id.x < params.total_rays);
    shared_sums[lane] = mine;
    workgroupBarrier();
    for (var stride = 1u; stride < WORKGROUPu; stride *= 2u) {
        var add = 0u;
        if lane >= stride {
            add = shared_sums[lane - stride];
        }
        workgroupBarrier();
        shared_sums[lane] += add;
        workgroupBarrier();
    }
    if mine != 0u {
        points[block_sums[block.x] + shared_sums[lane] - 1u] = scratch[id.x];
    }
}
