//! Solid construction and deformation on top of the manifold kernel.
use crate::mesh::Mesh;
use manifold_rust::cross_section::CrossSection;
use manifold_rust::linalg::{Mat3x4, Vec2, Vec3};
use manifold_rust::types::{Error, MeshGL64};

pub use manifold_rust::manifold::Manifold as Solid;
pub type R<T> = Result<T, String>;

pub fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 { a.x * b.x + a.y * b.y + a.z * b.z }
pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    v(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}
pub(crate) fn unit(a: Vec3) -> Vec3 { a * (1.0 / dot(a, a).sqrt()) }
pub fn get(p: Vec3, axis: usize) -> f64 { [p.x, p.y, p.z][axis] }

/// Turn the kernel's quiet "empty with a status" into a real error.
pub fn ok(s: Solid, what: &str) -> R<Solid> {
    match s.status() {
        Error::NoError if s.is_empty() => Err(format!("{what} produced nothing")),
        Error::NoError => Ok(s),
        e => Err(format!("{what} failed in the geometry kernel ({e:?})")),
    }
}

pub fn bounds(s: &Solid) -> (Vec3, Vec3) {
    let b = s.bounding_box();
    (b.min, b.max)
}

pub fn from_tris(pos: &[Vec3], tri: Vec<[usize; 3]>, what: &str) -> R<Solid> {
    let gl = MeshGL64 {
        num_prop: 3,
        vert_properties: pos.iter().flat_map(|p| [p.x, p.y, p.z]).collect(),
        tri_verts: tri.into_iter().flatten().map(|i| i as _).collect(),
        ..Default::default()
    };
    ok(Solid::from_mesh_gl64(&gl), what)
}

/// Final single-precision mesh, exactly what gets checked and exported.
pub fn to_mesh(s: &Solid) -> Mesh {
    let gl = s.get_mesh_gl(0);
    let np = gl.num_prop as usize;
    Mesh {
        pos: gl.vert_properties.chunks(np).map(|c| [c[0], c[1], c[2]]).collect(),
        tri: gl.tri_verts.chunks(3).map(|t| [t[0], t[1], t[2]]).collect(),
    }.weld().sorted()
}

/// Kernel solids are built along +Z; turn that axis (and the profile plane) to `axis`.
/// x: profile (z,y)  y: profile (x,z)  z: profile (x,y)
fn along(s: Solid, axis: usize) -> Solid {
    let (x, y, z) = (v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.));
    let m = match axis {
        0 => (z, y, x),
        1 => (x, z, y),
        _ => return s,
    };
    s.transform(&Mat3x4::from_cols(m.0, m.1, m.2, v(0., 0., 0.)))
}

pub fn auto_sides(r: f64) -> i32 {
    match r { r if r < 0.25 => 12, r if r < 0.75 => 16, r if r < 2.5 => 24, r if r < 8.0 => 32, _ => 48 }
}

pub fn cuboid(w: f64, h: f64, d: f64) -> R<Solid> { ok(Solid::cube(v(w, h, d), true), "box") }

/// Radii reach the corners of the polygon. Up to 8 sides a flat face looks front.
pub fn cyl(r0: f64, r1: f64, h: f64, sides: i32, axis: usize) -> R<Solid> {
    let (lo, hi, flip) = if r0 > 0.0 { (r0, r1, false) } else { (r1, r0, true) };
    let mut s = Solid::cylinder_centered(h, lo, hi.max(0.0), sides, true);
    if hi == 0.0 {
        // The kernel reads radius_high = 0 as a proper cone tip, negative as "same as low".
        s = Solid::cylinder_centered(h, lo, 0.0, sides, true);
    }
    if flip { s = s.mirror(v(0., 0., 1.)); }
    if sides <= 8 { s = s.rotate(0., 0., 90.0 + 180.0 / sides as f64); }
    ok(along(s, axis), "cylinder")
}

pub fn sphere(r: f64, sides: i32) -> R<Solid> { ok(Solid::sphere(r, sides), "sphere") }

/// Box with spherical corners.
pub fn round_box(w: f64, h: f64, d: f64, r: f64, sides: i32) -> R<Solid> {
    let m = w.min(h).min(d) / 2.0;
    if r >= m { return Err(format!("round {r} is too big: must be under half the smallest side ({m})")); }
    let ball = Solid::sphere(r, sides);
    let c: Vec<Solid> = (0..8).map(|i| {
        let g = |bit: i32, e: f64| if i & bit == 0 { r - e / 2.0 } else { e / 2.0 - r };
        ball.translate(v(g(1, w), g(2, h), g(4, d)))
    }).collect();
    ok(Solid::hull_manifolds(&c), "round box")
}

pub fn capsule(r: f64, h: f64, sides: i32, axis: usize) -> R<Solid> {
    let half = h / 2.0 - r;
    if half < 0.0 { return Err(format!("capsule height {h} must be at least twice its radius {r}")); }
    let b = Solid::sphere(r, sides);
    ok(along(Solid::hull_manifolds(&[b.translate(v(0., 0., half)), b.translate(v(0., 0., -half))]), axis), "capsule")
}

pub fn torus(big: f64, r: f64, sides: i32, ring: i32, axis: usize) -> R<Solid> {
    if r >= big { return Err(format!("torus tube radius {r} must be smaller than ring radius {big}")); }
    let c = Solid::cross_section_circle(r, sides).translate(Vec2::new(big, 0.0));
    ok(along(Solid::revolve(&c.to_polygons(), ring, 360.0), axis), "torus")
}

/// Ramp: full height at the back (+Z), zero at the front.
pub fn wedge(w: f64, h: f64, d: f64) -> R<Solid> {
    extrude(&[[-d / 2., -h / 2.], [d / 2., -h / 2.], [d / 2., h / 2.]], w, 0, 0.0, 1.0)
}

pub(crate) fn profile(pts: &[[f64; 2]]) -> R<Vec<Vec<Vec2>>> {
    if pts.len() < 3 { return Err(format!("a profile needs at least 3 points like 0,0 2,0 1,1 (got {})", pts.len())); }
    let mut p: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    let area = (0..p.len()).map(|i| {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        a.x * b.y - b.x * a.y
    }).sum::<f64>() / 2.0;
    if area < 0.0 { p.reverse(); }
    let clean = CrossSection::new(vec![p.clone()]).area();
    if area.abs() < 1e-9 || (clean - area.abs()).abs() > area.abs() * 1e-3 {
        return Err("profile outline crosses itself or has no area; list the points in order around the outline".into());
    }
    Ok(vec![p])
}

/// Extrude centred along the axis; profile coordinates are kept.
/// Round every corner of a closed outline by up to `soft`. A lathe keeps the corners on its axis.
pub fn soften(p: &[[f64; 2]], soft: f64, lathe: bool) -> Vec<[f64; 2]> {
    if soft <= 0.0 { return p.to_vec(); }
    let n = p.len();
    let mut out = vec![];
    for i in 0..n {
        let (a, c, b) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        let toward = |q: [f64; 2]| {
            let d = [q[0] - c[0], q[1] - c[1]];
            let l = d[0].hypot(d[1]).max(1e-12);
            let k = soft.min(l * 0.49) / l;
            [c[0] + d[0] * k, c[1] + d[1] * k]
        };
        if lathe && c[0] <= 0.0 { out.push(c); continue; }
        let (a, b) = (toward(a), toward(b));
        for k in 0..=4 {
            let t = k as f64 / 4.0;
            let q = |j: usize| a[j] * (1. - t) * (1. - t) + c[j] * 2. * t * (1. - t) + b[j] * t * t;
            out.push([q(0), q(1)]);
        }
    }
    out
}

/// What is left of `s` below the underside of `roof`.
pub fn under(s: &Solid, roof: &Solid) -> R<Solid> {
    let ((lo, hi), top) = (bounds(s), bounds(s).1.y.max(bounds(roof).1.y) + 1.0);
    let above: Vec<Solid> = corners(roof).into_iter().filter_map(|t| {
        let n = cross(t[1] - t[0], t[2] - t[0]);
        let out = |f: fn(&Vec3) -> f64, lo: f64, hi: f64| t.iter().all(|p| f(p) <= lo) || t.iter().all(|p| f(p) >= hi);
        if n.y > -1e-9 || t.iter().all(|p| p.y >= hi.y) || out(|p| p.x, lo.x, hi.x) || out(|p| p.z, lo.z, hi.z) { return None; }
        Some(Solid::hull(&[t[0], t[1], t[2], v(t[0].x, top, t[0].z), v(t[1].x, top, t[1].z), v(t[2].x, top, t[2].z)]))
    }).collect();
    let r = s.difference(&Solid::batch_boolean(&above, manifold_rust::types::OpType::Add));
    if above.is_empty() || r.volume() > s.volume() * (1.0 - 1e-9) { return Err(format!("the shape does not reach it (shape top is y {:.2}); make it taller, or drop the word", hi.y)); }
    if r.is_empty() { return Err("nothing is left below it".into()); }
    ok(r, "under")
}

pub fn extrude(pts: &[[f64; 2]], h: f64, axis: usize, twist: f64, top: f64) -> R<Solid> {
    let div = (twist.abs() / 12.0).ceil() as i32;
    let s = Solid::extrude(&profile(pts)?, h, div, twist, Vec2::new(top, top));
    ok(along(s.translate(v(0., 0., -h / 2.0)), axis), "extrude")
}

/// Whether a ball of radius r gets into every arm of the outline, so that rounding takes off corners only.
pub fn keeps(pts: &[[f64; 2]], r: f64) -> bool {
    let Ok(p) = profile(pts) else { return false };
    let core = CrossSection::new(p.clone()).offset(-r).to_polygons();
    let ([core], p) = (&core[..], &p[0]) else { return false };
    let n = p.len();
    (0..n).all(|i| {
        let (a, b) = (p[(i + n - 1) % n] - p[i], p[(i + 1) % n] - p[i]);
        // The sharper a corner, the further the ball stays from its tip.
        let cos = (a.x * b.x + a.y * b.y) / (a.x.hypot(a.y) * b.x.hypot(b.y)).max(1e-12);
        let tip = 1.1 / ((1.0 - cos) / 2.0).max(1e-4).sqrt();
        let far = (0..core.len()).map(|k| {
            let (q, w) = (core[k], core[(k + 1) % core.len()] - core[k]);
            let d = p[i] - q;
            let t = ((d.x * w.x + d.y * w.y) / (w.x * w.x + w.y * w.y).max(1e-18)).clamp(0.0, 1.0);
            (d.x - w.x * t).hypot(d.y - w.y * t)
        }).fold(f64::INFINITY, f64::min);
        far <= r * tip.max(2.05)
    })
}

/// An extrusion with every outside edge rounded: a ball of radius r rolled along the inside of it.
/// Works on curves tighter than r, where a bevel would have to skip edges.
pub fn round_extrude(pts: &[[f64; 2]], h: f64, axis: usize, r: f64) -> R<Solid> {
    if r * 2.0 >= h { return Err(format!("round {r} is too big: must be under half the thickness ({})", h / 2.0)); }
    let outline = CrossSection::new(profile(pts)?);
    let core = outline.offset(-r).to_polygons();
    let core = Solid::extrude(&core, h - 2.0 * r, 0, 0.0, Vec2::new(1.0, 1.0));
    let ball: Vec<Vec3> = corners(&Solid::sphere(r, 12)).into_iter().flatten().collect();
    let bits: Vec<Solid> = corners(&core).iter().filter(|t| t.iter().all(|p| p.z.abs() < 1e-9)).map(|t| {
        let all: Vec<Vec3> = t.iter().flat_map(|p| [*p, v(p.x, p.y, h - 2.0 * r)]).flat_map(|p| ball.iter().map(move |b| p + *b)).collect();
        Solid::hull(&all)
    }).collect();
    let s = Solid::batch_boolean(&bits, manifold_rust::types::OpType::Add);
    // A place narrower than the ball would vanish.
    if s.is_empty() || s.decompose().len() > 1 || s.volume() < outline.area() * h * 0.75 {
        return Err(format!("round {r} is too big for this outline; it must be under half its narrowest place"));
    }
    ok(along(s.translate(v(0., 0., r - h / 2.0)), axis), "round extrude")
}

/// Spin an (r,height) outline about the axis.
pub fn lathe(pts: &[[f64; 2]], sides: i32, axis: usize, angle: f64) -> R<Solid> {
    if pts.iter().any(|p| p[0] < 0.0) { return Err("lathe points are radius,height; radius can not be negative".into()); }
    ok(along(Solid::revolve(&profile(pts)?, sides, angle), axis), "lathe")
}

pub fn hull(pts: &[[f64; 3]]) -> R<Solid> {
    let p: Vec<Vec3> = pts.iter().map(|p| v(p[0], p[1], p[2])).collect();
    if p.len() < 4 { return Err("hull needs at least 4 points like 0,0,0".into()); }
    ok(Solid::hull(&p), "hull").and_then(|s| if s.volume() > 1e-9 { Ok(s) } else { Err("hull points are all in one plane".into()) })
}

/// How many degrees a path turns at b.
pub(crate) fn turned(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let (x, y) = (unit(b - a), unit(c - b));
    dot(x, y).clamp(-1.0, 1.0).acos().to_degrees()
}
/// Catmull-Rom between p[1] at time `at[0]` and p[2] at `at[1]`; p[0] is at 0 and p[3] at `at[2]`.
pub(crate) fn spline([a, b, c, d]: [Vec3; 4], [t1, t2, t3]: [f64; 3], t: f64) -> Vec3 {
    let mix = |x: Vec3, y: Vec3, s: f64, e: f64| x * ((e - t) / (e - s)) + y * ((t - s) / (e - s));
    let (x, y, z) = (mix(a, b, 0.0, t1), mix(b, c, t1, t2), mix(c, d, t2, t3));
    mix(mix(x, y, 0.0, t2), mix(y, z, t1, t3), t1, t2)
}

/// A smooth curve through all the points (centripetal Catmull-Rom, which never loops back on itself).
fn through(p: &[[f64; 3]]) -> R<Vec<[f64; 3]>> {
    let p: Vec<Vec3> = p.iter().map(|p| v(p[0], p[1], p[2])).collect();
    if p.len() < 3 { return Err("curve=1 needs at least 3 points".into()); }
    let n = p.len();
    let gap = |a: Vec3, b: Vec3| dot(b - a, b - a).sqrt().sqrt();
    if let Some(i) = (1..n).find(|&i| gap(p[i - 1], p[i]) < 1e-6) { return Err(format!("pipe points {i} and {} are the same", i + 1)); }
    let mut out = vec![p[0]];
    for i in 0..n - 1 {
        let (b, c) = (p[i], p[i + 1]);
        let a = if i > 0 { p[i - 1] } else { b * 2.0 - c };
        let d = if i + 2 < n { p[i + 2] } else { c * 2.0 - b };
        let (t1, t2) = (gap(a, b), gap(a, b) + gap(b, c));
        let t3 = t2 + gap(c, d);
        // More steps where it turns more.
        let steps = (((turned(a, b, c) + turned(b, c, d)) / 7.0).ceil() as usize).clamp(1, 16);
        for k in 1..=steps {
            out.push(spline([a, b, c, d], [t1, t2, t3], t1 + (t2 - t1) * k as f64 / steps as f64));
        }
    }
    Ok(out.iter().map(|p| [p.x, p.y, p.z]).collect())
}

/// Tube along a polyline with mitred joints. `soft` rounds the joints.
pub fn pipe(path: &[[f64; 3]], r0: f64, r1: f64, sides: usize, soft: f64, curve: bool, mend: bool) -> R<Solid> {
    let bent = if curve { through(path)? } else { vec![] };
    let path = if curve { &bent } else { path };
    let raw: Vec<Vec3> = path.iter().map(|p| v(p[0], p[1], p[2])).collect();
    if raw.len() < 2 { return Err("pipe needs at least 2 points like 0,0,0 0,2,0".into()); }
    let mut p = vec![raw[0]];
    for i in 1..raw.len() {
        let d = raw[i] - raw[i - 1];
        if dot(d, d) < 1e-12 { return Err(format!("pipe points {i} and {} are the same", i + 1)); }
        if soft > 0.0 && i + 1 < raw.len() {
            let (a, b) = (raw[i - 1] - raw[i], raw[i + 1] - raw[i]);
            let (la, lb) = (dot(a, a).sqrt(), dot(b, b).sqrt());
            let s = soft.min(la * 0.49).min(lb * 0.49);
            let (a, b) = (raw[i] + a * (s / la), raw[i] + b * (s / lb));
            for k in 0..=4 {
                let t = k as f64 / 4.0;
                p.push(a * ((1. - t) * (1. - t)) + raw[i] * (2. * t * (1. - t)) + b * (t * t));
            }
        } else { p.push(raw[i]); }
    }
    let dir: Vec<Vec3> = p.windows(2).map(|w| unit(w[1] - w[0])).collect();
    let up = if dir[0].y.abs() < 0.9 { v(0., 1., 0.) } else { v(0., 0., 1.) };
    let a = unit(cross(up, dir[0]));
    let b = cross(dir[0], a);
    let half = if sides <= 8 { std::f64::consts::PI / sides as f64 } else { 0.0 };
    let mut ring: Vec<Vec3> = (0..sides).map(|k| {
        let t = half + k as f64 / sides as f64 * std::f64::consts::TAU;
        a * t.cos() + b * t.sin()
    }).collect();
    let n = p.len();
    let mut pos = Vec::with_capacity(n * sides + 2);
    for i in 0..n {
        let r = r0 + (r1 - r0) * i as f64 / (n - 1) as f64;
        if i == 0 || i == n - 1 {
            pos.extend(ring.iter().map(|q| p[i] + *q * r));
            continue;
        }
        let (d, e) = (dir[i - 1], dir[i]);
        let m = d + e;
        if dot(m, m) < 0.03 { return Err(format!("pipe doubles back on itself at point {},{},{}", p[i].x, p[i].y, p[i].z)); }
        let m = unit(m);
        // Slide the ring along the segment onto the mitre plane, then flatten to the next segment.
        for q in ring.iter_mut() {
            let on = *q - d * (dot(*q, m) / dot(d, m));
            pos.push(p[i] + on * r);
            *q = on - e * dot(on, e);
        }
    }
    let mut tri = Vec::new();
    for i in 0..n - 1 {
        for k in 0..sides {
            let (a, b) = (i * sides + k, i * sides + (k + 1) % sides);
            tri.push([a, b, b + sides]);
            tri.push([a, b + sides, a + sides]);
        }
    }
    for k in 1..sides - 1 {
        tri.push([0, k + 1, k]);
        let e = (n - 1) * sides;
        tri.push([e, e + k, e + k + 1]);
    }
    let s = from_tris(&pos, tri, "pipe")?;
    if !mend || sound(&s) { return Ok(s); }
    // Bends tighter than the pipe is thick: joined from its straight pieces, which can not fold.
    let bits = (0..n - 1).map(|i| Solid::hull(&pos[i * sides..(i + 2) * sides])).collect();
    let r = fine(Solid::batch_boolean(&snapped(bits), manifold_rust::types::OpType::Add));
    if sound(&r) { return Ok(r); }
    let u = unfold(s);
    Ok(if sound(&u) { u } else { r })
}

/// For a part that failed its check: a sweep that runs through itself becomes one plain solid again, everything it covers.
pub fn unfold(s: Solid) -> Solid {
    if sound(&s) { return s; }
    let r = fine(s.rebuild_solid(manifold_rust::types::WindingRule::Positive));
    if r.is_empty() || !(0.9..1.01).contains(&(r.volume() / s.volume())) { s } else { r }
}

pub(crate) fn sound(s: &Solid) -> bool { crate::check::check(&to_mesh(s)).errors.is_empty() }
/// Without the needles along seams, far too fine to see. Taking one away can bare the next, so not only once.
pub(crate) fn fine(s: Solid) -> Solid {
    let (lo, hi) = bounds(&s);
    let d = hi - lo;
    let most = (d.x.max(d.y).max(d.z) * 1e-3).min(1e-3);
    let mut r = s.clone();
    for k in 0..8 {
        r = if k % 4 == 0 { s.simplify(most / (1 + k) as f64) } else { r.simplify(most) };
        if sound(&r) { return r; }
    }
    s.simplify(most)
}

/// For a part that failed its check: places that are the same but for rounding become exactly the same, so that a
/// boolean joins faces that meet instead of leaving a gap or a sheet between them.
pub fn snapped(all: Vec<Solid>) -> Vec<Solid> {
    let far = all.iter().map(bounds).flat_map(|(a, b)| [a, b]).fold(1.0, |m, p| p.x.abs().max(p.y.abs()).max(p.z.abs()).max(m));
    let tol = 2e-6 * far;
    let mut seen: [Vec<f64>; 3] = Default::default();
    all.into_iter().map(|s| {
        let to: Vec<Vec3> = s.as_impl().vert_pos.iter().map(|p| {
            let c: [f64; 3] = std::array::from_fn(|k| {
                let (c, m) = (get(*p, k), &mut seen[k]);
                let i = m.partition_point(|x| *x < c - tol);
                if let Some(x) = m.get(i).filter(|x| **x <= c + tol) { return *x; }
                m.insert(i, c);
                c
            });
            v(c[0], c[1], c[2])
        }).collect();
        if to.iter().zip(&s.as_impl().vert_pos).all(|(a, b)| a.x == b.x && a.y == b.y && a.z == b.z) { return s; }
        let tri = s.as_impl().halfedge.chunks(3).map(|h| [h[0].start_vert as usize, h[1].start_vert as usize, h[2].start_vert as usize]).collect();
        from_tris(&to, tri, "snap").unwrap_or(s)
    }).collect()
}

/// Which edges a bevel touches.
#[derive(Clone, Copy, PartialEq)]
pub enum Edges { All, Top, Bottom, Along(usize) }

/// Chamfer (seg 1) or round (seg > 1) every sharp convex edge by cutting a wedge along it.
/// Returns the solid and how many edges were too short to take the bevel.
fn bevel_now(s: &Solid, r: f64, seg: usize, edges: Edges) -> R<(Solid, Option<(usize, Vec3)>)> {
    if r <= 0.0 { return Err("bevel size must be above 0".into()); }
    let imp = s.as_impl();
    let p = &imp.vert_pos;
    let he = &imp.halfedge;
    let (lo, hi) = bounds(s);
    let vert = |h: usize| he[h].start_vert as usize;
    let next = |h: usize| if h % 3 == 2 { h - 2 } else { h + 1 };
    let normal = |t: usize| {
        let (a, b, c) = (p[vert(t * 3)], p[vert(t * 3 + 1)], p[vert(t * 3 + 2)]);
        cross(b - a, c - a)
    };
    struct Edge { a: usize, b: usize, e: Vec3, n1: Vec3, n2: Vec3, theta: f64, len: f64 }
    let mut list: Vec<Edge> = Vec::new();
    // Per vertex: unit directions leaving along sharp edges.
    let mut star: std::collections::HashMap<usize, Vec<Vec3>> = Default::default();
    for h in 0..he.len() {
        let pair = he[h].paired_halfedge;
        if pair < 0 || (pair as usize) < h { continue; }
        let (a, b) = (vert(h), vert(next(h)));
        let (n1, n2) = (normal(h / 3), normal(pair as usize / 3));
        let d = p[b] - p[a];
        let len = dot(d, d).sqrt();
        if len < 1e-9 || dot(n1, n1) == 0.0 || dot(n2, n2) == 0.0 { continue; }
        let (n1, n2, e) = (unit(n1), unit(n2), d * (1.0 / len));
        let theta = dot(n1, n2).clamp(-1.0, 1.0).acos();
        if theta < 40f64.to_radians() || dot(cross(n1, n2), e) <= 0.0 { continue; }
        star.entry(a).or_default().push(e);
        star.entry(b).or_default().push(e * -1.0);
        let tol = 1e-4 * (1.0 + (hi.y - lo.y));
        let at = |y: f64| (p[a].y - y).abs() < tol && (p[b].y - y).abs() < tol;
        let want = match edges {
            Edges::All => true,
            Edges::Top => at(hi.y),
            Edges::Bottom => at(lo.y),
            Edges::Along(k) => get(e, k).abs() > 0.999,
        };
        if want { list.push(Edge { a, b, e, n1, n2, theta, len }); }
    }
    if list.is_empty() {
        return Err(if star.is_empty() { "bevel found no sharp outside edges".into() }
            else { "bevel found sharp edges, but none where edges= points; if the shape is turned, put bevel before rot".into() });
    }
    let mut skipped: Option<(usize, Vec3)> = None;
    let mut cutters = Vec::with_capacity(list.len());
    for g in &list {
        let set = if seg > 1 { r * (g.theta / 2.0).tan() } else { r };
        let (d1, d2) = (cross(g.n1, g.e), cross(g.e, g.n2));
        let out = r * 0.05;
        // Cross-section, relative to the edge line. Point 0 sees all others.
        let mut q = vec![(g.n1 + g.n2) * (out / (1.0 + dot(g.n1, g.n2)).max(0.05)), d1 * set + g.n1 * out, d1 * set];
        for k in 1..seg {
            let t = g.theta * k as f64 / seg as f64;
            let nn = (g.n1 * (g.theta - t).sin() + g.n2 * t.sin()) * (1.0 / g.theta.sin());
            q.push(d1 * set - g.n1 * r + nn * r);
        }
        q.push(d2 * set);
        q.push(d2 * set + g.n2 * out);
        // End planes: mitre where exactly one other sharp edge continues, square otherwise.
        let plane = |vi: usize, fwd: Vec3| {
            let st = &star[&vi];
            if st.len() == 2 {
                let other = if dot(st[0], fwd) < -0.9999 { st[1] } else { st[0] };
                let m = fwd + other;
                if dot(m, m) > 1e-9 {
                    let m = unit(m);
                    if dot(m, fwd) > 0.5 { return m; }
                }
            }
            fwd
        };
        // At b the edge arrives travelling +e; the other star direction leaves b.
        let (ma, mb) = (plane(g.a, g.e * -1.0), plane(g.b, g.e));
        let slide = |q: Vec3, m: Vec3| -dot(q, m) / dot(g.e, m);
        if q.iter().any(|c| g.len + slide(*c, mb) - slide(*c, ma) < g.len * 1e-3) { skipped = Some((skipped.map_or(1, |k| k.0 + 1), (p[g.a] + p[g.b]) * 0.5)); continue; }
        let k = q.len();
        let pos: Vec<Vec3> = q.iter().map(|c| p[g.a] + *c + g.e * slide(*c, ma))
            .chain(q.iter().map(|c| p[g.b] + *c + g.e * slide(*c, mb))).collect();
        let mut tri = Vec::new();
        for i in 0..k {
            let j = (i + 1) % k;
            tri.push([i, i + k, j + k]);
            tri.push([i, j + k, j]);
            if i > 0 && j > 0 { tri.push([0, i, j]); tri.push([k, j + k, i + k]); }
        }
        let c = from_tris(&pos, tri, "bevel cutter")?;
        cutters.push(if c.volume() < 0.0 { return Err("bevel cutter inverted".into()) } else { c });
    }
    if cutters.is_empty() { return Err(format!("bevel {r} is bigger than the edges it should cut; use a smaller size")); }
    // Wedges with separate boxes can not interact, so each such batch is one boolean, not many.
    let mut batches: Vec<(Vec<Solid>, Vec<(Vec3, Vec3)>)> = vec![];
    for c in cutters {
        let b = bounds(&c);
        let hits = |o: &(Vec3, Vec3)| (0..3).all(|k| get(b.0, k) <= get(o.1, k) + 1e-6 && get(o.0, k) <= get(b.1, k) + 1e-6);
        match batches.iter_mut().find(|g| !g.1.iter().any(hits)) {
            Some(g) => { g.0.push(c); g.1.push(b); }
            None => batches.push((vec![c], vec![b])),
        }
    }
    let mut all = vec![s.clone()];
    all.extend(batches.iter().map(|g| Solid::compose(&g.0)));
    let out = ok(Solid::batch_boolean(&all, manifold_rust::types::OpType::Subtract), "bevel")?;
    if out.decompose().len() > s.decompose().len() || out.volume() < s.volume() * 0.3 {
        return Err(format!("bevel {r} eats through the shape; use a smaller size"));
    }
    Ok((out, skipped))
}

/// Flat regions as single polygons where they have one simple outline, else as triangles.
fn polygons(s: &Solid) -> Vec<Vec<usize>> {
    let imp = s.as_impl();
    let (p, he) = (&imp.vert_pos, &imp.halfedge);
    let vert = |h: usize| he[h].start_vert as usize;
    let next = |h: usize| if h % 3 == 2 { h - 2 } else { h + 1 };
    let n: Vec<Vec3> = (0..he.len() / 3).map(|t| {
        let (a, b, c) = (p[vert(t * 3)], p[vert(t * 3 + 1)], p[vert(t * 3 + 2)]);
        let n = cross(b - a, c - a);
        if dot(n, n) > 0.0 { unit(n) } else { n }
    }).collect();
    let mut group = vec![usize::MAX; n.len()];
    let mut faces = vec![];
    for seed in 0..n.len() {
        if group[seed] != usize::MAX { continue; }
        group[seed] = seed;
        let (mut all, mut i) = (vec![seed], 0);
        while i < all.len() {
            for h in all[i] * 3..all[i] * 3 + 3 {
                let o = he[h].paired_halfedge as usize / 3;
                if group[o] == usize::MAX && dot(n[o], n[seed]) > 1.0 - 1e-9 { group[o] = seed; all.push(o); }
            }
            i += 1;
        }
        // Walk the outline: from each rim edge to the next one around its end vertex.
        let rim = |h: usize| group[he[h].paired_halfedge as usize / 3] != seed;
        let edges: Vec<usize> = all.iter().flat_map(|t| t * 3..t * 3 + 3).filter(|h| rim(*h)).collect();
        let (mut ring, mut h) = (vec![], edges[0]);
        loop {
            ring.push(vert(h));
            h = next(h);
            while !rim(h) { h = next(he[h].paired_halfedge as usize); }
            if h == edges[0] || ring.len() > edges.len() { break; }
        }
        let mut uniq = ring.clone();
        uniq.sort();
        uniq.dedup();
        if ring.len() == edges.len() && uniq.len() == ring.len() { faces.push(ring); }
        else { faces.extend(all.iter().map(|t| (t * 3..t * 3 + 3).map(vert).collect::<Vec<_>>())); }
    }
    faces
}

/// Catmull-Clark subdivision, like Blender's Subdivision Surface. Edges sharper than
/// `keep` degrees stay sharp.
pub fn smooth(s: &Solid, levels: usize, keep: f64) -> R<Solid> {
    use std::collections::{HashMap, HashSet};
    let mut pos = s.as_impl().vert_pos.clone();
    let mut faces = polygons(s);
    let key = |a: usize, b: usize| (a.min(b), a.max(b));
    let mut sharp: HashSet<(usize, usize)> = HashSet::new();
    for level in 0..levels {
        let nv = pos.len();
        let mut edge: HashMap<(usize, usize), (usize, Vec3, u32)> = HashMap::new();
        let mut order = vec![];
        let mut normal: HashMap<(usize, usize), Vec3> = HashMap::new();
        for face in &faces {
            let c = face.iter().fold(v(0., 0., 0.), |a, i| a + pos[*i]) * (1.0 / face.len() as f64);
            let mut nn = v(0., 0., 0.);
            for k in 0..face.len() { nn = nn + cross(pos[face[k]] - c, pos[face[(k + 1) % face.len()]] - c); }
            for k in 0..face.len() {
                let e = key(face[k], face[(k + 1) % face.len()]);
                let x = edge.entry(e).or_insert_with(|| { order.push(e); (nv + faces.len() + order.len() - 1, v(0., 0., 0.), 0) });
                x.1 = x.1 + c;
                x.2 += 1;
                if level == 0 {
                    if let Some(m) = normal.insert(e, nn) {
                        if dot(m, nn) < keep.to_radians().cos() * (dot(m, m) * dot(nn, nn)).sqrt() - 1e-9 { sharp.insert(e); }
                    }
                }
            }
        }
        let mut out = pos.clone();
        out.extend(faces.iter().map(|f| f.iter().fold(v(0., 0., 0.), |a, i| a + pos[*i]) * (1.0 / f.len() as f64)));
        // Per vertex: valence, sum of edge midpoints, sum of face centres, sharp count and neighbours.
        let z = v(0., 0., 0.);
        let mut acc = vec![(0u32, z, z, 0u32, z); nv];
        let mut next_sharp = HashSet::new();
        for e in &order {
            let (id, fsum, _) = edge[e];
            let (a, b) = (pos[e.0], pos[e.1]);
            let is = sharp.contains(e);
            out.push(if is { (a + b) * 0.5 } else { (a + b + fsum) * 0.25 });
            if is { next_sharp.insert(key(e.0, id)); next_sharp.insert(key(e.1, id)); }
            for (i, o) in [(e.0, b), (e.1, a)] {
                let x = &mut acc[i];
                x.0 += 1;
                x.1 = x.1 + (a + b) * 0.5;
                if is { x.3 += 1; x.4 = x.4 + o; }
            }
        }
        for (f, face) in faces.iter().enumerate() { for i in face { acc[*i].2 = acc[*i].2 + out[nv + f]; } }
        for (i, (n, mid, fc, ns, nb)) in acc.into_iter().enumerate() {
            if n == 0 || ns > 2 { continue; }
            out[i] = if ns == 2 { (pos[i] * 6.0 + nb) * 0.125 } else {
                let n = n as f64;
                (fc * (1.0 / n) + mid * (2.0 / n) + pos[i] * (n - 3.0)) * (1.0 / n)
            };
        }
        let mut quads = Vec::with_capacity(faces.len() * 4);
        for (f, face) in faces.iter().enumerate() {
            let l = face.len();
            for k in 0..l { quads.push(vec![face[k], edge[&key(face[k], face[(k + 1) % l])].0, nv + f, edge[&key(face[(k + l - 1) % l], face[k])].0]); }
        }
        (pos, faces, sharp) = (out, quads, next_sharp);
    }
    // Drop vertices no face uses (inner points of merged flat regions).
    let mut id = vec![usize::MAX; pos.len()];
    let mut used = vec![];
    for i in faces.iter_mut().flatten() {
        if id[*i] == usize::MAX { id[*i] = used.len(); used.push(pos[*i]); }
        *i = id[*i];
    }
    let gap = |a: usize, b: usize| { let d = used[a] - used[b]; dot(d, d) };
    let tri = faces.iter().flat_map(|q| if gap(q[0], q[2]) <= gap(q[1], q[3]) * (1.0 + 1e-9) {
        [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] } else { [[q[0], q[1], q[3]], [q[1], q[2], q[3]]] }).collect();
    from_tris(&used, tri, "smooth")
}

fn hash(p: Vec3, seed: u64) -> [f64; 3] {
    let mut h = seed.wrapping_mul(0x9E3779B97F4A7C15) ^ 0x1234_5678;
    for c in [p.x, p.y, p.z] {
        h = (h ^ ((c * 4096.0).round() as i64 as u64)).wrapping_mul(0xBF58476D1CE4E5B9);
        h ^= h >> 29;
    }
    std::array::from_fn(|_| {
        h = h.wrapping_mul(0x94D049BB133111EB).wrapping_add(0x632BE5AB);
        h ^= h >> 31;
        (h >> 11) as f64 / (1u64 << 53) as f64
    })
}
pub fn rand(a: f64, b: f64) -> f64 { hash(v(a, b, 0.5), 7)[1] }

/// Push every vertex around randomly by up to `amount` (repeatable per seed).
pub fn jitter(s: &Solid, amount: f64, seed: u64) -> R<Solid> {
    let o = bounds(s).0;
    ok(s.warp(|p| {
        let h = hash(*p - o, seed);
        *p = *p + v(h[0] * 2. - 1., h[1] * 2. - 1., h[2] * 2. - 1.) * amount;
    }), "jitter")
}

/// Cut long edges along `axis` so a bend or twist has something to bend.
fn slices(s: &Solid, axis: usize, n: usize) -> R<Solid> {
    let (lo, hi) = bounds(s);
    let (a, b) = (get(lo, axis), get(hi, axis));
    let mut nrm = [0.0; 3];
    nrm[axis] = 1.0;
    let nrm = v(nrm[0], nrm[1], nrm[2]);
    // Insert vertices by splitting triangles at each plane without changing the surface.
    let imp = s.as_impl();
    let mut pos = imp.vert_pos.clone();
    let mut tri: Vec<[usize; 3]> = imp.halfedge.chunks(3)
        .map(|h| [h[0].start_vert as usize, h[1].start_vert as usize, h[2].start_vert as usize]).collect();
    for k in 1..n {
        let c = a + (b - a) * k as f64 / n as f64;
        let tol = (b - a) * 1e-6;
        let mut mid: std::collections::HashMap<(usize, usize), usize> = Default::default();
        let mut out = Vec::with_capacity(tri.len() * 2);
        for t in tri {
            let side = t.map(|i| {
                let d = dot(pos[i], nrm) - c;
                if d.abs() < tol { 0 } else if d > 0.0 { 1 } else { -1 }
            });
            let mut cut = |i: usize, j: usize| {
                *mid.entry((i.min(j), i.max(j))).or_insert_with(|| {
                    let (p, q) = (pos[i.min(j)], pos[i.max(j)]);
                    let t = (c - dot(p, nrm)) / (dot(q, nrm) - dot(p, nrm));
                    pos.push(p + (q - p) * t);
                    pos.len() - 1
                })
            };
            if !(side.contains(&1) && side.contains(&-1)) { out.push(t); continue; }
            if let Some(z) = side.iter().position(|s| *s == 0) {
                let (z, i, j) = (t[z], t[(z + 1) % 3], t[(z + 2) % 3]);
                let m = cut(i, j);
                out.push([z, i, m]);
                out.push([z, m, j]);
            } else {
                // The corner alone on its side.
                let l = (0..3).find(|&i| side[i] != side[(i + 1) % 3] && side[i] != side[(i + 2) % 3]).unwrap();
                let (l, i, j) = (t[l], t[(l + 1) % 3], t[(l + 2) % 3]);
                let (m, w) = (cut(l, i), cut(l, j));
                out.extend([[l, m, w], [m, i, j], [m, j, w]]);
            }
        }
        tri = out;
    }
    from_tris(&pos, tri, "slicing")
}

/// Twist by `deg` from bottom to top along `axis`.
pub fn twist(s: &Solid, deg: f64, axis: usize) -> R<Solid> {
    let s = slices(s, axis, ((deg.abs() / 12.0).ceil() as usize).max(2))?;
    let (lo, hi) = bounds(&s);
    let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
    let c = (lo + hi) * 0.5;
    ok(s.warp(|p| {
        let t = (get(*p, axis) - get(lo, axis)) / (get(hi, axis) - get(lo, axis)) * deg.to_radians();
        let (a, b) = (get(*p, i) - get(c, i), get(*p, j) - get(c, j));
        let mut o = [p.x, p.y, p.z];
        o[i] = get(c, i) + a * t.cos() - b * t.sin();
        o[j] = get(c, j) + a * t.sin() + b * t.cos();
        *p = v(o[0], o[1], o[2]);
    }), "twist")
}

/// Scale the cross-section linearly from 1 at the bottom to `top` at the top.
pub fn taper(s: &Solid, top: f64, axis: usize) -> R<Solid> {
    if top <= 0.0 { return Err("taper must be above 0 (use a cone for a point)".into()); }
    let (lo, hi) = bounds(s);
    let c = (lo + hi) * 0.5;
    ok(s.warp(|p| {
        let k = 1.0 + (top - 1.0) * (get(*p, axis) - get(lo, axis)) / (get(hi, axis) - get(lo, axis));
        let mut o = [p.x, p.y, p.z];
        for i in 0..3 { if i != axis { o[i] = get(c, i) + (o[i] - get(c, i)) * k; } }
        *p = v(o[0], o[1], o[2]);
    }), "taper")
}

/// Bend an upright shape by `deg` toward +X (or +Z); the bottom stays in place.
pub fn bend(s: &Solid, deg: f64, toward: usize) -> R<Solid> {
    if deg == 0.0 { return Ok(s.clone()); }
    if toward == 1 { return Err("bend goes toward x or z".into()); }
    let s = slices(s, 1, ((deg.abs() / 10.0).ceil() as usize).max(2))?;
    let (lo, hi) = bounds(&s);
    let c = get((lo + hi) * 0.5, toward);
    let rad = (hi.y - lo.y) / deg.to_radians();
    if (get(hi, toward) - get(lo, toward)) / 2.0 >= rad.abs() {
        return Err(format!("bend {deg} is too tight for this thickness; the inside would fold over"));
    }
    ok(s.warp(|p| {
        let t = (p.y - lo.y) / rad;
        let off = rad - (get(*p, toward) - c);
        p.y = lo.y + off * t.sin();
        let x = c + rad - off * t.cos();
        if toward == 0 { p.x = x } else { p.z = x }
    }), "bend")
}

/// Volume that is negative for an inside-out surface, such as the wall of a hollow.
pub fn signed(s: &Solid) -> f64 { corners(s).iter().map(|[a, b, c]| dot(*a, cross(*b, *c))).sum::<f64>() / 6.0 }

fn corners(s: &Solid) -> Vec<[Vec3; 3]> {
    let m = s.get_mesh_gl64(0);
    let at = |i: u64| { let k = i as usize * m.num_prop as usize; v(m.vert_properties[k], m.vert_properties[k + 1], m.vert_properties[k + 2]) };
    m.tri_verts.chunks_exact(3).map(|q| [at(q[0]), at(q[1]), at(q[2])]).collect()
}

/// The planes around a solid (outward normal, distance), or None if it has dents deeper than `dent`.
fn faces(s: &Solid, dent: f64) -> Option<Vec<(Vec3, f64)>> {
    let hull = corners(&s.convex_hull());
    let mut planes: Vec<(Vec3, f64)> = vec![];
    for [a, b, c] in hull {
        let n = cross(b - a, c - a);
        let len = dot(n, n).sqrt();
        if len < 1e-12 { continue; }
        let n = n * (1.0 / len);
        if !planes.iter().any(|p| dot(p.0, n) > 1.0 - 1e-9) { planes.push((n, dot(n, a))); }
    }
    // Edge middles as well: the bottom of a groove can start and end on the outside.
    let deep = |p: Vec3| planes.iter().all(|(n, d)| d - dot(*n, p) > dent);
    if corners(s).iter().any(|q| (0..3).any(|k| deep(q[k]) || deep((q[k] + q[(k + 1) % 3]) * 0.5))) { return None; }
    Some(planes)
}

/// Round every edge and corner of a solid without dents, as if a ball of radius r had rolled along the inside.
pub fn round(s: &Solid, r: f64) -> R<Solid> {
    let (lo, hi) = bounds(s);
    let d = hi - lo;
    let most = d.x.min(d.y).min(d.z) / 2.0;
    if r <= 0.0 { return Err(format!("round {r} must be between 0 and {most}")); }
    if r >= most { return Err(format!("round {r} is too big: must be under {most}")); }
    let Some(planes) = faces(s, r * 0.12) else {
        return Err("only works on a shape without dents; round each piece before joining or cutting, or use extrude ... round=".into());
    };
    let core = within(s, &planes.iter().map(|(n, d)| (*n, d - r)).collect::<Vec<_>>());
    let core = if core.is_empty() || s.as_impl().is_convex() { core } else { core.intersection(s) };
    if core.is_empty() { return Err(format!("round {r} is too big for this shape")); }
    let ball: Vec<Vec3> = corners(&Solid::sphere(r, 16)).into_iter().flatten().collect();
    let all: Vec<Vec3> = corners(&core).iter().flatten().flat_map(|p| ball.iter().map(move |b| *p + *b)).collect();
    ok(Solid::hull(&all), "round")
}

/// The solid with every wall moved inwards by t.
pub fn inset(s: &Solid, t: f64) -> R<Solid> { once(s, [1.0, t, 0., 0.], || inset_now(s, t)) }
pub fn bevel(s: &Solid, r: f64, seg: usize, edges: Edges) -> R<(Solid, Option<(usize, Vec3)>)> {
    let e = match edges { Edges::All => 0, Edges::Top => 1, Edges::Bottom => 2, Edges::Along(k) => 3 + k };
    once(s, [2.0, r, seg as f64, e as f64], || bevel_now(s, r, seg, edges))
}
/// The same work on the same surface is done once per run: scripts call one def many times.
fn once<T: Clone + Send + 'static>(s: &Solid, how: [f64; 4], f: impl FnOnce() -> R<T>) -> R<T> {
    use std::{any::Any, collections::HashMap, sync::Mutex};
    type Key = (Vec<[u64; 3]>, Vec<i32>, [u64; 4]);
    static DONE: Mutex<Option<HashMap<Key, Box<dyn Any + Send>>>> = Mutex::new(None);
    let imp = s.as_impl();
    let key: Key = (imp.vert_pos.iter().map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect(),
        imp.halfedge.iter().map(|h| h.start_vert as i32).collect(), how.map(f64::to_bits));
    if let Some(x) = DONE.lock().unwrap().get_or_insert_with(HashMap::new).get(&key).and_then(|x| x.downcast_ref::<R<T>>()) { return x.clone(); }
    let r = f();
    DONE.lock().unwrap().as_mut().unwrap().insert(key, Box::new(r.clone()));
    r
}
fn inset_now(s: &Solid, t: f64) -> R<Solid> {
    let (lo, hi) = bounds(s);
    let size = hi - lo;
    let m = size.x.min(size.y).min(size.z) / 2.0;
    if t <= 0.0 || t >= m { return Err(format!("inset {t} must be between 0 and {m}")); }
    let Some(planes) = faces(s, t * 0.12) else { return shrink(s, t) };
    let core = within(s, &planes.iter().map(|(n, d)| (*n, d - t)).collect::<Vec<_>>());
    // Shallow dents may still reach in; a convex solid is its own hull.
    let r = if core.is_empty() || s.as_impl().is_convex() { core } else { core.intersection(s) };
    ok(r, "inset")
}

/// The convex solid n.p <= d for all planes, which must lie inside the convex solid `s`.
/// Its corners are the faces of the hull of the planes seen as points (their duals), so this is one small hull and no booleans.
fn within(s: &Solid, planes: &[(Vec3, f64)]) -> Solid {
    let slow = || planes.iter().fold(s.clone(), |k, (n, d)| k.trim_by_plane(*n * -1.0, -d));
    let (lo, hi) = bounds(s);
    let mid = (lo + hi) * 0.5;
    let eps = 1e-9 * (1.0 + dot(hi - lo, hi - lo).sqrt());
    if planes.iter().any(|(n, d)| d - dot(*n, mid) < 1e-3) { return slow(); }
    let dual: Vec<Vec3> = planes.iter().map(|(n, d)| *n * (1.0 / (d - dot(*n, mid)))).collect();
    let mut at: Vec<Vec3> = vec![];
    for [a, b, c] in corners(&Solid::hull(&dual)) {
        let n = cross(b - a, c - a);
        let k = dot(n, a);
        if dot(n, n) == 0.0 || k <= 0.0 { return slow(); }
        let p = mid + n * (1.0 / k);
        if planes.iter().any(|(n, d)| dot(*n, p) - d > eps) { return slow(); }
        if !at.iter().any(|q| dot(*q - p, *q - p) < eps * eps) { at.push(p); }
    }
    Solid::hull(&at)
}

/// Inwards by at least t, exactly t for walls along the axes; a round tool would thin the corners.
/// This is erosion by a cube, exactly: the box around x fits in `s` when it fits in the hull (a plane test, so one small
/// convex solid) and touches none of the surface that lies below the hull (a hull per such face, not per triangle).
fn shrink(s: &Solid, t: f64) -> R<Solid> {
    let hull = s.convex_hull();
    let (lo, hi) = bounds(s);
    let eps = 1e-9 * (1.0 + dot(hi - lo, hi - lo).sqrt());
    let mut planes: Vec<(Vec3, f64)> = vec![];
    for [a, b, c] in corners(&hull) {
        let n = cross(b - a, c - a);
        if dot(n, n) < 1e-24 { continue; }
        let n = unit(n);
        if !planes.iter().any(|p| dot(p.0, n) > 1.0 - 1e-12) { planes.push((n, dot(n, a))); }
    }
    let imp = s.as_impl();
    // Flat convex faces, so that a quad is one piece.
    let mut dents: Vec<Vec<Vec3>> = vec![];
    let mut todo = polygons(s);
    while let Some(f) = todo.pop() {
        let q: Vec<Vec3> = f.iter().map(|i| imp.vert_pos[*i]).collect();
        if planes.iter().any(|(n, d)| q.iter().all(|p| d - dot(*n, *p) < eps)) { continue; }
        let mut nn = v(0., 0., 0.);
        for i in 1..q.len() - 1 { nn = nn + cross(q[i] - q[0], q[i + 1] - q[0]); }
        let k = q.len();
        let convex = (0..k).all(|i| dot(cross(q[(i + 1) % k] - q[i], q[(i + 2) % k] - q[(i + 1) % k]), nn) >= 0.0);
        if convex { dents.push(q); continue; }
        let on: std::collections::HashSet<usize> = f.iter().copied().collect();
        let nn = unit(nn);
        for h in imp.halfedge.chunks(3) {
            let i = [h[0].start_vert as usize, h[1].start_vert as usize, h[2].start_vert as usize];
            if !i.iter().all(|k| on.contains(k)) { continue; }
            let [a, b, c] = i.map(|k| imp.vert_pos[k]);
            let m = cross(b - a, c - a);
            if dot(m, m) > 0.0 && dot(unit(m), nn) > 1.0 - 1e-6 { dents.push(vec![a, b, c]); }
        }
    }
    let reach = |n: Vec3| t * (n.x.abs() + n.y.abs() + n.z.abs());
    let core = within(&hull, &planes.iter().map(|(n, d)| (*n, d - reach(*n))).collect::<Vec<_>>());
    if core.is_empty() { return ok(core, "inset"); }
    if dents.is_empty() { return ok(core, "inset"); }
    // Pieces near each other go together; the corners do not meet, so they can be done at the same time.
    let mid = (lo + hi) * 0.5;
    let mut near: Vec<Vec<&Vec<Vec3>>> = vec![vec![]; 8];
    for q in &dents {
        let c = q.iter().fold(v(0., 0., 0.), |a, p| a + *p) * (1.0 / q.len() as f64);
        near[(c.x > mid.x) as usize + 2 * (c.y > mid.y) as usize + 4 * (c.z > mid.z) as usize].push(q);
    }
    near.retain(|g| !g.is_empty());
    let grow = |q: &Vec<Vec3>| {
        let c: Vec<Vec3> = q.iter().flat_map(|p| (0..8).map(move |i| {
            let g = |b: i32| if i & b == 0 { -t } else { t };
            *p + v(g(1), g(2), g(4))
        })).collect();
        Solid::hull(&c)
    };
    let mut all = vec![core];
    all.extend(crate::app::parallel(&near, |g| {
        let u = Solid::batch_boolean(&g.iter().map(|q| grow(q)).collect::<Vec<_>>(), manifold_rust::types::OpType::Add);
        u.num_tri();
        u
    }));
    let r = Solid::batch_boolean(&all, manifold_rust::types::OpType::Subtract);
    // A box that fits wholly inside a dent touches none of its surface.
    let r = r.intersection(s);
    // Faces of one plane came from many pieces; make them one again, so later cuts can merge them.
    let r = r.as_original().simplify(0.0);
    r.num_tri();
    ok(r, "inset")
}
/// Rest the bottom centre of `s` on the highest point of `ground` at x, z, leaning with the slope there.
pub fn drop(s: &Solid, ground: &Solid, x: f64, z: f64, sink: f64, tilt: f64) -> R<(Solid, Vec3)> {
    let (lo, hi) = bounds(ground);
    let hits = ground.ray_cast(v(x, hi.y + 1.0, z), v(x, lo.y - 1.0, z));
    let Some(hit) = hits.first() else {
        return Err(format!("nothing to land on at x {x} z {z}; the part spans x {:.2}..{:.2} z {:.2}..{:.2}", lo.x, hi.x, lo.z, hi.z));
    };
    let n = hit.normal * tilt + v(0., 1. - tilt, 0.);
    let n = n * (1.0 / (n.x * n.x + n.y * n.y + n.z * n.z).sqrt());
    // The shortest turn that takes straight up to n.
    let k = 1.0 / (1.0 + n.y).max(1e-6);
    let turn = Mat3x4::from_cols(v(1. - n.x * n.x * k, -n.x, -n.x * n.z * k), n, v(-n.x * n.z * k, -n.z, 1. - n.z * n.z * k), v(0., 0., 0.));
    let (a, b) = bounds(s);
    let at = hit.position - n * sink;
    Ok((s.translate(v(-(a.x + b.x) / 2., -a.y, -(a.z + b.z) / 2.)).transform(&turn).translate(at), at))
}

/// How far `s`, coming from outside, has to go along `axis` until it touches `to`. `way` is the side it ends up on:
/// -1 below, 1 above. None when it would pass by. Exact: two flat faces come closest at a corner of where they overlap.
pub fn slide(s: &Solid, to: &[Solid], axis: usize, way: f64) -> Option<f64> {
    let (u, w) = ((axis + 1) % 3, (axis + 2) % 3);
    // Only faces that look at the other one count, in (u, w, height towards the other).
    let faces = |s: &Solid, up: f64| corners(s).into_iter().filter_map(|t| {
        let p = t.map(|p| [get(p, u), get(p, w), get(p, axis)]);
        let n = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0]);
        (n * up > 1e-12).then(|| if n > 0.0 { p } else { [p[0], p[2], p[1]] })
    }).map(|p| {
        let r = |k: usize| (p.iter().map(|q| q[k]).fold(f64::MAX, f64::min), p.iter().map(|q| q[k]).fold(f64::MIN, f64::max));
        (p, [r(0), r(1), r(2)])
    }).collect::<Vec<_>>();
    let (a, b) = (faces(s, -way), to.iter().flat_map(|t| faces(t, way)).collect::<Vec<_>>());
    let high = |t: &[[f64; 3]; 3], x: f64, y: f64| {
        let (e, f) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
        let d = e[0] * f[1] - e[1] * f[0];
        let (x, y) = (x - t[0][0], y - t[0][1]);
        t[0][2] + ((x * f[1] - y * f[0]) * e[2] + (e[0] * y - e[1] * x) * f[2]) / d
    };
    let mut best: Option<f64> = None; // clearance once `s` is at height 0 on its side; the smallest one stops it
    for (p, r) in &a { for (q, z) in &b {
        if r[0].0 >= z[0].1 - 1e-9 || z[0].0 >= r[0].1 - 1e-9 || r[1].0 >= z[1].1 - 1e-9 || z[1].0 >= r[1].1 - 1e-9 { continue; }
        let least = if way < 0.0 { z[2].0 - r[2].1 } else { r[2].0 - z[2].1 };
        if best.is_some_and(|b| least >= b) { continue; }
        let mut poly: Vec<[f64; 2]> = p.iter().map(|p| [p[0], p[1]]).collect();
        for k in 0..3 {
            let (c, d) = (q[k], q[(k + 1) % 3]);
            let side = |x: &[f64; 2]| (d[0] - c[0]) * (x[1] - c[1]) - (d[1] - c[1]) * (x[0] - c[0]);
            let mut cut = vec![];
            for i in 0..poly.len() {
                let (x, y) = (poly[i], poly[(i + 1) % poly.len()]);
                let (sx, sy) = (side(&x), side(&y));
                if sx >= 0.0 { cut.push(x); }
                if sx * sy < 0.0 { let t = sx / (sx - sy); cut.push([x[0] + (y[0] - x[0]) * t, x[1] + (y[1] - x[1]) * t]); }
            }
            poly = cut;
        }
        // Edges that only meet are passing by.
        let size: f64 = (1..poly.len().max(2) - 1).map(|i| (poly[i][0] - poly[0][0]) * (poly[i + 1][1] - poly[0][1]) - (poly[i][1] - poly[0][1]) * (poly[i + 1][0] - poly[0][0])).sum();
        if size < 1e-12 { continue; }
        for x in poly {
            let d = (high(p, x[0], x[1]) - high(q, x[0], x[1])) * way;
            if best.is_none_or(|b| d < b) { best = Some(d); }
        }
    } }
    best.map(|d| -d * way)
}

/// Up to n copies resting on `ground` at random places, each turned at random, centres at least `gap` apart.
/// `area`: only this width and depth around the ground's middle. Steep places and holes are passed over.
pub fn scatter(s: &Solid, ground: &Solid, n: usize, gap: f64, area: Option<[f64; 2]>, sink: f64, tilt: f64, lean: f64, seed: f64) -> R<(Solid, usize)> {
    let (lo, hi) = bounds(ground);
    let mid = (lo + hi) * 0.5;
    let [w, d] = area.unwrap_or([hi.x - lo.x, hi.z - lo.z]);
    let mut at: Vec<Vec3> = vec![];
    let mut out = vec![];
    for k in 0..n * 30 {
        if out.len() == n { break; }
        let r = |j: usize| rand((k * 5 + j) as f64, seed);
        let (x, z) = (mid.x + (r(0) - 0.5) * w, mid.z + (r(1) - 0.5) * d);
        match ground.ray_cast(v(x, hi.y + 1.0, z), v(x, lo.y - 1.0, z)).first() { Some(h) if h.normal.y > 0.35 => {} _ => continue }
        let c = s.rotate(0., r(2) * 360., 0.).rotate((r(3) * 2. - 1.) * lean, 0., (r(4) * 2. - 1.) * lean);
        let (c, p) = drop(&c, ground, x, z, sink, tilt)?;
        if at.iter().any(|q| dot(*q - p, *q - p) < gap * gap) { continue; }
        at.push(p);
        out.push(c);
    }
    if out.is_empty() { return Err("found no place to land; is there an upward surface in that area?".into()); }
    let placed = out.len();
    Ok((ok(Solid::batch_boolean(&out, manifold_rust::types::OpType::Add), "scatter")?, placed))
}

/// Hollow out a shape, leaving walls of `t`. `open`: remove the wall on that side (axis, positive side).
pub fn shell(s: &Solid, t: f64, open: Option<(usize, bool)>) -> R<Solid> {
    let (lo, hi) = bounds(s);
    let size = hi - lo;
    let m = size.x.min(size.y).min(size.z) / 2.0;
    if t <= 0.0 || t >= m { return Err(format!("shell thickness {t} must be between 0 and {m}")); }
    let mut inner = shrink(s, t)?;
    if let Some((axis, pos)) = open {
        // Stretch the hollow out through the open side.
        let mut d = [0.0; 3];
        d[axis] = if pos { t * 2.0 } else { -t * 2.0 };
        let d = v(d[0], d[1], d[2]);
        let convex = inner.convex_hull().volume() <= inner.volume() * (1.0 + 1e-6);
        inner = if convex { Solid::hull_manifolds(&[inner.clone(), inner.translate(d)]) } else {
            let steps: Vec<Solid> = (0..=4).map(|k| inner.translate(d * (k as f64 / 4.0))).collect();
            Solid::batch_boolean(&steps, manifold_rust::types::OpType::Add)
        };
        inner = ok(inner, "shell opening")?;
    }
    ok(s.difference(&inner), "shell")
}
