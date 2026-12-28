//! One closed solid through cross-sections: a pipe whose shape and size change on the way.
use crate::shapes::{cross, dot, fine, from_tris, get, profile, snapped, sound, spline, to_mesh, turned, unfold, unit, v, Solid, R};
use manifold_rust::linalg::{Vec2, Vec3};
use manifold_rust::types::OpType;

#[derive(Clone, Debug)]
pub enum Section {
    /// Full width and height, or with `r` a radius in `w` (then `h` is not looked at). Size 0 is a tip.
    /// (`w` and `h` keep what was typed: a radius is not doubled by the caller.)
    Sized { p: [f64; 3], w: f64, h: f64, r: bool },
    /// The section's own points in order round, or one point for a tip.
    Ring(Vec<[f64; 3]>),
}

/// Everything but `curve` and `mend` is for sized sections only.
#[derive(Clone, Debug)]
pub struct How {
    pub sides: usize,
    /// Degrees, from w towards h. The turned outline is fitted to w x h, so sizes stay true.
    pub turn: f64,
    pub curve: bool,
    pub outline: Option<Vec<[f64; 2]>>,
    pub axis: Option<usize>,
    pub mend: bool,
}
impl Default for How {
    fn default() -> How { How { sides: 8, turn: 0.0, curve: false, outline: None, axis: None, mend: false } }
}

/// All rings have equally many points, a tip the same one many times.
type Rings = Vec<Vec<Vec3>>;
const AXES: [&str; 3] = ["x", "y", "z"];
fn len(a: Vec3) -> f64 { dot(a, a).sqrt() }

pub fn loft(s: &[Section], how: &How) -> R<Solid> {
    if s.len() < 2 { return Err(format!("loft needs at least 2 sections (got {})", s.len())); }
    let rings = match s[0] {
        Section::Sized { .. } => sized(s, how)?,
        Section::Ring(_) => own(s, how.curve)?,
    };
    let all = skin(&rings, s.len())?;
    if sound(&all) { return Ok(all); }
    if let Section::Ring(_) = s[0] { tangled(s)?; }
    if !how.mend { return Ok(all); }
    // Bends tighter than the loft is thick: joined from the stretches between sections. One that folds on its own is
    // joined from convex pieces, which can not; if that leaves a seam, all are.
    let joined = |plain: bool| {
        let mut bits = vec![];
        for w in rings.windows(2) {
            if let Some(b) = skin(w, 2).ok().filter(|b| plain && sound(b)) { bits.push(b); continue; }
            let hull = |on: &[usize]| Solid::hull(&w.iter().flat_map(|r| on.iter().map(|k| r[*k])).collect::<Vec<_>>());
            let split = |r: &Vec<Vec3>| { let on = distinct(r); cap(&on.iter().map(|k| r[*k]).collect::<Vec<_>>(), 0.0).map(|t| t.iter().map(|t| t.map(|k| on[k])).collect::<Vec<_>>()) };
            match split(&w[0]).or_else(|| split(&w[1])) {
                Some(tri) if !w.iter().all(|r| convex(r)) => bits.extend(tri.iter().map(|t| hull(t))),
                _ => bits.push(hull(&(0..w[0].len()).collect::<Vec<_>>())),
            }
        }
        bits.retain(|b| !b.is_empty());
        fine(Solid::batch_boolean(&snapped(bits), OpType::Add))
    };
    let r = joined(true);
    if one(&r) { return Ok(r); }
    let u = unfold(all);
    if one(&u) { return Ok(u); }
    let h = joined(false);
    Ok(if one(&h) || r.is_empty() { h } else { r })
}
/// Sound and in one piece.
fn one(s: &Solid) -> bool { let r = crate::check::check(&to_mesh(s)); r.errors.is_empty() && r.solids == 1 }

/// The shape of a section, -0.5 to 0.5 across its own box, and for radii as a part of twice the radius.
fn outline(how: &How) -> R<(Vec<[f64; 2]>, Vec<[f64; 2]>)> {
    let (sin, cos) = how.turn.to_radians().sin_cos();
    let turn = |p: [f64; 2]| [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos];
    let pts: Vec<[f64; 2]> = match &how.outline {
        Some(o) => { profile(o)?; o.iter().map(|p| turn(*p)).collect() }
        None => {
            let n = how.sides;
            if n < 3 { return Err(format!("loft needs sides=3 or more (got {n})")); }
            // The same left and right for every count; odd ones stand on a flat side.
            let half = if n % 2 == 1 { 90.0 } else if n <= 8 { 180.0 / n as f64 } else { 0.0 };
            (0..n).map(|k| { let t = (half + 360.0 * k as f64 / n as f64).to_radians(); turn([t.cos(), t.sin()]) }).collect()
        }
    };
    let side = |k: usize| pts.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p[k]), b.max(p[k])));
    let b = [side(0), side(1)];
    // Without the last digits of sines, so that left is exactly right mirrored.
    let clean = |x: f64| (x * 1e12).round() / 1e12;
    let unit: Vec<[f64; 2]> = pts.iter().map(|p| [0, 1].map(|k| clean((p[k] - (b[k].0 + b[k].1) / 2.0) / (b[k].1 - b[k].0)))).collect();
    let by_r = if how.outline.is_some() { unit.clone() } else { pts.iter().map(|p| p.map(|c| clean(c / 2.0))).collect() };
    Ok((unit, by_r))
}

/// Curved between two known values without ever passing them, so sizes stay above 0 and widths true (monotone cubic).
fn eased(x: &[f64], y: &[f64], i: usize, f: f64) -> f64 {
    let n = x.len();
    let gap = |i: usize| x[i + 1] - x[i];
    let rise = |i: usize| (y[i + 1] - y[i]) / gap(i);
    let end = |i: usize, j: usize| {
        let (a, b) = (rise(i), rise(j));
        let s = ((2.0 * gap(i) + gap(j)) * a - gap(i) * b) / (gap(i) + gap(j));
        if s * a <= 0.0 { 0.0 } else if a * b <= 0.0 && s.abs() > 3.0 * a.abs() { 3.0 * a } else { s }
    };
    let slope = |i: usize| {
        if n == 2 { return rise(0); }
        if i == 0 { return end(0, 1); }
        if i == n - 1 { return end(n - 2, n - 3); }
        let (a, b) = (rise(i - 1), rise(i));
        if a * b <= 0.0 { return 0.0; }
        let (p, q) = (2.0 * gap(i) + gap(i - 1), gap(i) + 2.0 * gap(i - 1));
        (p + q) / (p / a + q / b)
    };
    let (g, u) = (1.0 - f, f * f * (3.0 - 2.0 * f));
    y[i] * (1.0 - u) + y[i + 1] * u + gap(i) * f * g * (slope(i) * g - slope(i + 1) * f)
}

/// The points around span i; past an end it goes straight on.
fn around(p: &[Vec3], i: usize) -> [Vec3; 4] {
    let (b, c) = (p[i], p[i + 1]);
    [if i > 0 { p[i - 1] } else { b * 2.0 - c }, b, c, if i + 2 < p.len() { p[i + 2] } else { c * 2.0 - b }]
}
/// Steps for a span: more where it turns more, as in a pipe.
fn steps(q: [Vec3; 4]) -> usize {
    let turn = |a, b, c| { let t = turned(a, b, c); if t.is_finite() { t } else { 0.0 } };
    ((turn(q[0], q[1], q[2]) + turn(q[1], q[2], q[3])) / 7.0).ceil().clamp(1.0, 16.0) as usize
}

fn sized(s: &[Section], how: &How) -> R<Rings> {
    let (unit_box, by_r) = outline(how)?;
    let (last, mut p, mut size, mut round) = (s.len() - 1, vec![], [vec![], vec![]], vec![]);
    for (i, s) in s.iter().enumerate() {
        let n = i + 1;
        let Section::Sized { p: at, w, h, r } = s else { return Err(format!("section {n} is a list of points and section 1 a point with a size; use one kind for the whole loft")) };
        let (w, h) = if *r { (2.0 * w, 2.0 * w) } else { (*w, *h) };
        if !at.iter().chain([&w, &h]).all(|c| c.is_finite()) { return Err(format!("section {n} has a number that is not finite")); }
        if w < 0.0 || h < 0.0 { return Err(format!("section {n} has a size below 0; make it above 0")); }
        if (w == 0.0) != (h == 0.0) { return Err(format!("section {n} has only one size 0, which is flat; make both 0 for a tip, or the {} 0.05 or more", if w == 0.0 { "width" } else { "height" })); }
        if w == 0.0 && i > 0 && i < last { return Err(format!("section {n} has size 0 in the middle; only the first and last can be a tip")); }
        p.push(v(at[0], at[1], at[2]));
        size[0].push(w);
        size[1].push(h);
        round.push(*r);
        if i > 0 && len(p[i] - p[i - 1]) < 1e-6 { return Err(format!("sections {i} and {n} are at the same point; move one or leave it out")); }
        if let (Some(k), true) = (how.axis, i > 0) {
            let (a, b, way) = (get(p[i - 1], k), get(p[i], k), get(p[1], k) - get(p[0], k));
            if (b - a) * way.signum() < 1e-6 { return Err(format!("section {n} is out of order: with axis={0} every section must lie further along {0} than the one before, but {0} goes from {a} to {b}", AXES[k])); }
        }
    }
    if last == 1 && size[0].iter().all(|w| *w == 0.0) { return Err("both sections have size 0; put one with a size between the tips".into()); }

    // Between a radius and a width the shape changes with them: 1 is all radius.
    let mut kind: Vec<f64> = round.iter().map(|r| *r as u8 as f64).collect();
    // A tip has no shape of its own.
    if size[0][0] == 0.0 { kind[0] = kind[1]; }
    if size[0][last] == 0.0 { kind[last] = kind[last - 1]; }
    // Where each cross-section stands, its sizes, and which section it comes from.
    let mut at: Vec<(Vec3, [f64; 2], f64, usize)> = vec![(p[0], [size[0][0], size[1][0]], kind[0], 1)];
    let mut far = vec![0.0];
    for i in 0..last { far.push(far[i] + how.axis.map_or(len(p[i + 1] - p[i]), |k| (get(p[i + 1], k) - get(p[i], k)).abs())); }
    let along: [Vec<f64>; 3] = std::array::from_fn(|k| p.iter().map(|p| get(*p, k)).collect());
    for i in 0..last {
        let q = around(&p, i);
        let half = |k: usize| { let l: Vec<Vec3> = (0..=last).map(|j| v(far[j], size[k][j] / 2.0, 0.0)).collect(); steps(around(&l, i)) };
        let n = if how.curve { steps(q).max(half(0)).max(half(1)) } else { 1 };
        let g = |a: Vec3, b: Vec3| len(b - a).sqrt();
        let t1 = g(q[0], q[1]);
        let t = [t1, t1 + g(q[1], q[2]), t1 + g(q[1], q[2]) + g(q[2], q[3])];
        let to: Vec<(Vec3, f64)> = (1..=n).map(|k| {
            let f = k as f64 / n as f64;
            if k == n { return (p[i + 1], 1.0); }
            // Flat sections stay in order along the axis only if that goes evenly.
            if how.axis.is_some() { let c = [0, 1, 2].map(|k| eased(&far, &along[k], i, f)); return (v(c[0], c[1], c[2]), f); }
            (spline(q, t, t[0] + (t[1] - t[0]) * f), f)
        }).collect();
        // Sizes go by the way covered, so that a straight cone stays one.
        let mut way = vec![0.0];
        for (k, (a, _)) in to.iter().enumerate() { way.push(way[k] + len(*a - if k == 0 { p[i] } else { to[k - 1].0 })); }
        for (k, (a, f)) in to.iter().enumerate() {
            let f = if how.axis.is_some() || k + 1 == n { *f } else { way[k + 1] / way[n] };
            let of = |y: &Vec<f64>| if k + 1 == n { y[i + 1] } else { eased(&far, y, i, f) };
            at.push((*a, [of(&size[0]), of(&size[1])], kind[i] + (kind[i + 1] - kind[i]) * f, i + if f < 0.5 { 1 } else { 2 }));
        }
    }
    let dir: Vec<Vec3> = at.windows(2).map(|w| unit(w[1].0 - w[0].0)).collect();
    // w and h of the first section.
    let (x, y, z) = (v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.));
    let (mut across, mut up) = match how.axis {
        Some(0) => (z, y),
        Some(1) => (x, z),
        Some(_) => (x, y),
        None => {
            let d = dir[0];
            let h = if d.y.abs() < 0.9 { y } else { z };
            let h = unit(h - d * dot(h, d));
            let w = cross(h, d);
            // To +x or +z, whichever way the path is walked.
            (if (if w.x.abs() > w.z.abs() - 1e-9 { w.x } else { w.z }) < 0.0 { w * -1.0 } else { w }, h)
        }
    };
    let mut out = vec![];
    for (i, (c, [w, h], kind, from)) in at.iter().enumerate() {
        let (mut a, mut b) = (across, up);
        if how.axis.is_none() && i > 0 && i + 1 < at.len() {
            // Slid along the path onto the mitre plane, then flattened to the next stretch, as in a pipe.
            let (d, e) = (dir[i - 1], dir[i]);
            let m = d + e;
            // Past about 145 degrees the mitre would be a long spike.
            if dot(m, m) < 0.35 { return Err(format!("loft doubles back on itself at section {from}; put the sections in order along the body, or bend it less sharply there")); }
            let m = unit(m);
            for (q, on) in [(&mut across, &mut a), (&mut up, &mut b)] {
                *on = *q - d * (dot(*q, m) / dot(d, m));
                *q = *on - e * dot(*on, e);
            }
        }
        out.push(unit_box.iter().zip(&by_r).map(|(u, r)| {
            let f = |k: usize| u[k] * (1.0 - kind) + r[k] * kind;
            *c + a * (f(0) * w) + b * (f(1) * h)
        }).collect());
    }
    Ok(out)
}

fn own(s: &[Section], curve: bool) -> R<Rings> {
    let (last, mut n, mut first) = (s.len() - 1, 0, 0);
    let mut out: Rings = vec![];
    for (i, s) in s.iter().enumerate() {
        let Section::Ring(p) = s else { return Err(format!("section {} is a point with a size and section 1 a list of points; use one kind for the whole loft", i + 1)) };
        let k = i + 1;
        if !p.iter().flatten().all(|c| c.is_finite()) { return Err(format!("section {k} has a number that is not finite")); }
        if p.len() == 1 && i > 0 && i < last { return Err(format!("section {k} is a single point in the middle; only the first and last can be a tip")); }
        if p.len() == 0 || p.len() == 2 { return Err(format!("section {k} has {} points; give it 3 or more, or 1 for a tip at an end", p.len())); }
        if p.len() > 1 {
            if n == 0 { (n, first) = (p.len(), k); }
            if p.len() != n { return Err(format!("section {k} has {} points but section {first} has {n}; give every section equally many, in the same order round", p.len())); }
        }
        out.push(p.iter().map(|p| v(p[0], p[1], p[2])).collect());
    }
    if n == 0 { return Err("both sections are single points; put one with 3 or more points between them".into()); }
    for r in out.iter_mut() { if r.len() == 1 { *r = vec![r[0]; n]; } }
    for (i, w) in out.windows(2).enumerate() {
        if (0..n).all(|k| len(w[1][k] - w[0][k]) < 1e-6) { return Err(format!("sections {} and {} are the same; move one or leave it out", i + 1, i + 2)); }
        // Seen along the way from one to the next both must go round alike, else the sides cross.
        let mid = |r: &[Vec3]| r.iter().fold(v(0., 0., 0.), |a, p| a + *p) * (1.0 / n as f64);
        let way = mid(&w[1]) - mid(&w[0]);
        let [a, b] = [0, 1].map(|j| dot(normal(&w[j]), way) / (len(normal(&w[j])) * len(way)));
        if a * b < 0.0 && a.abs().min(b.abs()) > 0.3 { return Err(format!("section {} goes round the other way than section {}; list its points in the same order", i + 2, i + 1)); }
    }
    if !curve { return Ok(out); }
    let rows: Vec<Vec<Vec3>> = (0..n).map(|k| out.iter().map(|r| r[k]).collect()).collect();
    let gap = |i: usize| (rows.iter().map(|r| len(r[i + 1] - r[i])).sum::<f64>() / n as f64).sqrt();
    let mut bent = vec![out[0].clone()];
    for i in 0..last {
        let g = gap(i);
        let t1 = if i > 0 { gap(i - 1) } else { g };
        let t = [t1, t1 + g, t1 + g + if i + 1 < last { gap(i + 1) } else { g }];
        let m = rows.iter().map(|r| steps(around(r, i))).max().unwrap_or(1);
        for j in 1..m {
            // Points that two sections share stay where they are.
            bent.push(rows.iter().map(|r| if len(r[i + 1] - r[i]) < 1e-9 { r[i] } else { spline(around(r, i), t, t1 + g * j as f64 / m as f64) }).collect());
        }
        bent.push(out[i + 1].clone());
    }
    Ok(bent)
}

/// What is wrong with own sections whose surface runs through itself, if it is their order.
fn tangled(s: &[Section]) -> R<()> {
    let r: Vec<Vec<Vec3>> = s.iter().map(|s| match s { Section::Ring(p) => p.iter().map(|p| v(p[0], p[1], p[2])).collect(), _ => vec![] }).collect();
    let mid: Vec<Vec3> = r.iter().map(|r| r.iter().fold(v(0., 0., 0.), |a, p| a + *p) * (1.0 / r.len().max(1) as f64)).collect();
    for (i, w) in r.windows(2).enumerate() {
        let n = w[0].len();
        if n < 3 || w[1].len() != n { continue; }
        let far = |by: usize| (0..n).map(|k| { let d = (w[1][(k + by) % n] - mid[i + 1]) - (w[0][k] - mid[i]); dot(d, d) }).sum::<f64>();
        let best = (0..n).min_by(|a, b| far(*a).total_cmp(&far(*b))).unwrap_or(0);
        if far(best) < 0.25 * far(0) { return Err(format!("section {} starts at another corner than section {}, which twists the loft; begin its list with its point {best}", i + 2, i + 1)); }
    }
    for i in 1..mid.len() - 1 {
        let (a, b) = (mid[i] - mid[i - 1], mid[i + 1] - mid[i]);
        if dot(a, b) < -0.8 * len(a) * len(b) { return Err(format!("loft doubles back through itself at section {}; put the sections in order along the body", i + 1)); }
    }
    Ok(())
}

/// Twice the area of a closed outline, as a vector across it.
fn normal(r: &[Vec3]) -> Vec3 {
    (0..r.len()).fold(v(0., 0., 0.), |n, k| n + cross(r[k] - r[0], r[(k + 1) % r.len()] - r[0]))
}
/// The outline seen along its normal, going round anticlockwise.
fn flat(r: &[Vec3]) -> Option<Vec<[f64; 2]>> {
    let n = normal(r);
    let long = r.iter().map(|p| len(*p - r[0])).fold(0.0, f64::max);
    if len(n) < 1e-9 * long * long || long == 0.0 { return None; }
    let n = unit(n);
    // Laid out along the axis it is most square to, so that mirrored outlines are laid out alike.
    let x = unit(cross(if n.y.abs() < 0.9 { v(0., 1., 0.) } else { v(0., 0., 1.) }, n));
    let y = cross(n, x);
    Some(r.iter().map(|p| [dot(*p - r[0], x), dot(*p - r[0], y)]).collect())
}
fn turn2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 { (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) }
/// Flat and without dents, or a tip.
fn convex(r: &[Vec3]) -> bool {
    let r: Vec<Vec3> = distinct(r).iter().map(|k| r[*k]).collect();
    let Some(q) = flat(&r) else { return true };
    let (n, m, area) = (unit(normal(&r)), r.len(), len(normal(&r)));
    (0..m).all(|k| dot(r[k] - r[0], n).abs() < 1e-6 * area.sqrt() && turn2(q[k], q[(k + 1) % m], q[(k + 2) % m]) > -1e-9 * area)
}
/// Which points of a ring are not the same as the one before.
fn distinct(r: &[Vec3]) -> Vec<usize> {
    let on: Vec<usize> = (0..r.len()).filter(|k| len(r[*k] - r[(k + r.len() - 1) % r.len()]) > 1e-9).collect();
    if on.is_empty() { vec![0] } else { on }
}

/// Triangles that close an outline, wound as it is. Of all ways the one with the widest corners (Delaunay), for looks
/// and because it is the same for a mirrored outline; where that is a tie, the one that bulges to `out` (1 or -1 along
/// the normal). None if the outline has no area or crosses itself.
fn cap(r: &[Vec3], out: f64) -> Option<Vec<[usize; 3]>> {
    let q = flat(r)?;
    profile(&q).ok()?;
    let poly = vec![q.iter().map(|p| Vec2::new(p[0], p[1])).collect()];
    let mut tri: Vec<[usize; 3]> = manifold_rust::polygon::triangulate(&poly, -1.0, false).iter().map(|t| [t.x as usize, t.y as usize, t.z as usize]).collect();
    if tri.len() + 2 != r.len() { return None; }
    let n = unit(normal(r));
    let area = len(normal(r));
    for _ in 0..r.len() * 4 {
        let mut same = true;
        for i in 0..tri.len() {
            for j in i + 1..tri.len() {
                // Across the edge a-b lie c and d.
                let Some((x, y)) = (0..9).map(|k| (k / 3, k % 3)).find(|(x, y)| tri[i][*x] == tri[j][(y + 1) % 3] && tri[i][(x + 1) % 3] == tri[j][*y]) else { continue };
                let (a, b, c, d) = (tri[i][x], tri[i][(x + 1) % 3], tri[i][(x + 2) % 3], tri[j][(y + 2) % 3]);
                let (s, t) = (turn2(q[c], q[a], q[d]), turn2(q[d], q[b], q[c]));
                if s < 1e-9 * area || t < 1e-9 * area { continue; }
                // Sine of the two corners' sum, by their sides.
                let e = |a: usize, b: usize| [q[b][0] - q[a][0], q[b][1] - q[a][1]];
                let dot2 = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
                let corner = |c: usize, a: usize, b: usize| (dot2(e(c, a), e(c, b)), turn2(q[c], q[a], q[b]));
                let ((cc, sc), (cd, sd)) = (corner(c, a, b), corner(d, b, a));
                let sum = (sc * cd + cc * sd) / (cc.hypot(sc) * cd.hypot(sd));
                // How far c-d passes above a-b.
                let over = dot(cross(r[b] - r[a], r[d] - r[c]), r[c] - r[a]) * dot(cross(r[b] - r[a], r[d] - r[c]), n).signum() * out;
                if sum < -1e-9 || sum < 1e-9 && over > 1e-9 * area.powf(1.5) {
                    tri[i] = [c, a, d];
                    tri[j] = [d, b, c];
                    same = false;
                }
            }
        }
        if same { break; }
    }
    Some(tri)
}

/// The closed surface around rings; `count` is the number of the last section.
fn skin(rings: &[Vec<Vec3>], count: usize) -> R<Solid> {
    let (m, n) = (rings.len(), rings[0].len());
    let o = rings[0][0];
    // Six times the volume between, to tell inside from outside.
    let part = |a: Vec3, b: Vec3, c: Vec3| dot(a - o, cross(b - o, c - o));
    let mut vol = 0.0;
    for k in 0..n {
        let l = (k + 1) % n;
        for w in rings.windows(2) { vol += part(w[0][k], w[0][l], w[1][l]) + part(w[0][k], w[1][l], w[1][k]); }
        vol += part(rings[m - 1][0], rings[m - 1][k], rings[m - 1][l]) - part(rings[0][0], rings[0][k], rings[0][l]);
    }
    let pos: Vec<Vec3> = rings.iter().flat_map(|r| (0..n).map(|k| r[if vol < 0.0 { n - 1 - k } else { k }])).collect();
    let (lo, hi) = pos.iter().fold((pos[0], pos[0]), |(a, b), p| (v(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)), v(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z))));
    let long = len(hi - lo);
    if vol.abs() < 1e-9 * long.powi(3) { return Err("loft has no volume; its sections lie in one plane or cancel each other out".into()); }

    // Neighbours that are one place once stored as f32 become one point, which leaves no slivers.
    let far = [lo, hi].iter().map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs())).fold(0.0, f64::max);
    let mut up: Vec<usize> = (0..pos.len()).collect();
    fn root(up: &[usize], mut i: usize) -> usize { while up[i] != i { i = up[i]; } i }
    for i in 0..pos.len() {
        for j in [if i % n + 1 < n { i + 1 } else { i + 1 - n }, i + n] {
            if j < pos.len() && len(pos[i] - pos[j]) <= 4e-7 * far { let (a, b) = (root(&up, i), root(&up, j)); up[a.max(b)] = a.min(b); }
        }
    }
    let id = |i: usize, k: usize| root(&up, i * n + k % n);

    let mut tri = vec![];
    for (i, near, name) in [(0, 1, 1), (m - 1, m - 2, count)] {
        let mut on: Vec<usize> = (0..n).map(|k| id(i, k)).collect();
        on.dedup();
        while on.len() > 1 && on[0] == on[on.len() - 1] { on.pop(); }
        // A tip or an edge closes itself.
        if on.len() < 3 { continue; }
        let r: Vec<Vec3> = on.iter().map(|k| pos[*k]).collect();
        let mid = |i: usize| (0..n).fold(v(0., 0., 0.), |a, k| a + pos[i * n + k]);
        let out = if dot(normal(&r), mid(i) - mid(near)) < 0.0 { -1.0 } else { 1.0 };
        let t = cap(&r, out).ok_or_else(|| format!("the outline of section {name} crosses itself or has no area; list its points in order round, or give one point for a tip"))?;
        tri.extend(t.iter().map(|t| if i == 0 { [on[t[0]], on[t[2]], on[t[1]]] } else { t.map(|k| on[k]) }));
    }
    let centre = |i: usize, k: usize| (pos[id(i, k)] + pos[id(i, k + 1)] + pos[id(i + 1, k)] + pos[id(i + 1, k + 1)]) * 0.25;
    for i in 0..m - 1 {
        for k in 0..n {
            let mut q = vec![id(i, k), id(i, k + 1), id(i + 1, k + 1), id(i + 1, k)];
            q.dedup();
            while q.len() > 1 && q[0] == q[q.len() - 1] { q.pop(); }
            if q.len() == 3 { tri.push([q[0], q[1], q[2]]); }
            // Two corners in one place: it lies folded flat and its edges close each other.
            if q.len() < 4 || q[0] == q[2] || q[1] == q[3] { continue; }
            let p = [pos[q[0]], pos[q[1]], pos[q[2]], pos[q[3]]];
            let (c, d) = (p[2] - p[0], p[3] - p[1]);
            let out = cross(c, d);
            // Whether the surface is hollow here: its neighbours lie further out.
            let c0 = centre(i, k);
            let bow = |a: Vec3, b: Vec3| dot((a + b) * 0.5 - c0, out) / (len(a - c0) + len(b - c0)).max(1e-300);
            let mut hollow = bow(centre(i, k + n - 1), centre(i, k + 1));
            if i > 0 && i + 2 < m { hollow += bow(centre(i - 1, k), centre(i + 1, k)); }
            let hollow = hollow > 1e-6 * len(out);
            // How bad a split is: 2 folds back over itself, 1 makes a needle.
            let flaw = |s: [[usize; 3]; 2]| {
                let n = s.map(|t| cross(p[t[1]] - p[t[0]], p[t[2]] - p[t[0]]));
                let thin = |j: usize| { let e = (0..3).map(|e| len(p[s[j][e]] - p[s[j][(e + 1) % 3]])).fold(0.0, f64::max); len(n[j]) < 1e-3 * e * e };
                if dot(n[0], n[1]) < 0.0 { 2 } else { (thin(0) || thin(1)) as u8 }
            };
            let ways = [[[0, 1, 2], [0, 2, 3]], [[0, 1, 3], [1, 2, 3]]];
            let (f, g, lc, ld) = (flaw(ways[0]), flaw(ways[1]), len(c), len(d));
            // A clearly shorter diagonal is better; else the one that follows the surface, ridge or valley. All of this
            // comes out the same in a mirror.
            let first = if f != g { f < g } else if lc.min(ld) < 0.8 * lc.max(ld) { lc < ld }
                else { (dot(cross(p[1] - p[0], c), p[3] - p[0]) <= 0.0) != hollow };
            tri.extend(ways[!first as usize].map(|t| t.map(|k| q[k])));
        }
    }
    // Only the points still in use.
    let mut map = vec![usize::MAX; pos.len()];
    let mut used = vec![];
    for k in tri.iter_mut().flatten() {
        if map[*k] == usize::MAX { map[*k] = used.len(); used.push(pos[*k]); }
        *k = map[*k];
    }
    from_tris(&used, tri, "loft").map_err(|_| "the sections of this loft do not enclose one body; check that they do not touch in the middle and list their points in the same order round".into())
}
