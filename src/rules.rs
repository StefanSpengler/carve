//! What a script says about the finished model (`expect touching Lid Body`), checked on every build.
//! Rules are judged on the final solids, so it does not matter where they stand or how a surface is cut into triangles.
use crate::app::{self, Failed};
use crate::check::{self, Bx, D, Geo, Node, TOUCH, add, at, d, dot, len, mul, sub};
use crate::lang::{self, nearest, num};
use crate::mesh::{Mesh, Part, Scene};
use crate::shapes::R;
use std::collections::BTreeMap;

/// Name and arguments, for error messages; help.txt says what they do.
pub const RULES: &[(&str, &str)] = &[
    ("symmetric", "x [coord=0] [Part,Part]"),
    ("grounded", "[Part,Part]"),
    ("stable", ""),
    ("touching", "A B"),
    ("apart", "A B [gap]"),
    ("tris", "10000"),
    ("swing", "Lid 0 95 axis=x at=0,2.4,1.8 [ignore=Hinge]"),
];
/// `expect width 6 all` measures the whole model.
pub const SIZES: [&str; 3] = ["width", "height", "depth"];
const AXES: [&str; 3] = ["x", "y", "z"];
/// How far two halves may differ and still count as the same.
const SAME: f64 = 0.02;

type Names = Vec<String>;
#[derive(Clone, Debug, PartialEq)]
pub enum Rule {
    Symmetric { axis: usize, coord: f64, parts: Names },
    Grounded(Names),
    Stable,
    Touching(Names, Names),
    Apart(Names, Names, Option<f64>),
    Tris(f64),
    /// Axis, size, and the part that was asked first and its own size, when the line does not say `all`.
    Size(usize, f64, Option<(String, f64)>),
    Swing { parts: Names, from: f64, to: f64, axis: usize, at: D, ignore: Names },
}

/// The line, the rule, and the file whose own statement asks for it.
pub type Wanted = (usize, Rule, usize);

/// Who made which part. A rule in a used file is about the parts of that file and of those it uses, so that a file
/// that passes alone passes in the whole too.
#[derive(Default)]
pub struct Files {
    pub uses: Vec<(usize, usize)>,
    /// The file of each part.
    pub own: Vec<usize>,
    /// The parts before `check::settle`; only there when a used file has rules.
    pub raw: Vec<Part>,
}
impl Files {
    fn parts(&self, file: usize) -> Vec<usize> {
        let (mut all, mut i) = (vec![file], 0);
        while i < all.len() {
            for u in &self.uses { if u.0 == all[i] && !all.contains(&u.1) { all.push(u.1); } }
            i += 1;
        }
        (0..self.own.len()).filter(|k| all.contains(&self.own[*k])).collect()
    }
}

/// Whether this statement is about the finished model.
pub fn is(t: &[String]) -> bool { t[0] == "expect" && t.get(1).is_some_and(|w| RULES.iter().any(|r| r.0 == w) || SIZES.contains(&w.as_str()) && t.last().unwrap() == "all") }

/// The words behind `expect`.
pub fn parse(t: &[String], eval: &mut dyn FnMut(&str) -> R<f64>) -> R<Rule> {
    if let Some(k) = SIZES.iter().position(|s| *s == t[0]) {
        let [_, n, _] = t else { return Err(format!("expect {0}: can not read this. Usage: expect {0} 6 all", t[0])) };
        return Ok(Rule::Size(k, eval(n)?, None));
    }
    let sig = RULES.iter().find(|r| r.0 == t[0]).unwrap().1;
    let usage = |e: &str| format!("expect {}: {e}. Usage: expect {}", t[0], format!("{} {sig}", t[0]).trim_end());
    let names = |w: &str| w.split(',').filter(|n| !n.is_empty()).map(str::to_string).collect::<Names>();
    let (opts, plain): (Vec<&str>, Vec<&str>) = t[1..].iter().map(|w| w.as_str()).partition(|w| w.contains('='));
    let have: &[&str] = match t[0].as_str() { "symmetric" => &["coord"], "swing" => &["axis", "at", "ignore"], _ => &[] };
    let opts: BTreeMap<&str, &str> = opts.into_iter().map(|o| o.split_once('=').unwrap()).collect();
    if let Some(k) = opts.keys().find(|k| !have.contains(k)) { return Err(usage(&format!("unknown option {k}{}", nearest(k, have.iter().copied())))); }
    Ok(match (t[0].as_str(), plain.as_slice()) {
        ("symmetric", [a, rest @ ..]) if rest.len() < 2 => Rule::Symmetric {
            axis: lang::axis(a).map_err(|e| usage(&e))?, coord: opts.get("coord").map_or(Ok(0.0), |e| eval(e))?, parts: rest.first().map_or(vec![], |w| names(w)),
        },
        ("grounded", []) => Rule::Grounded(vec![]),
        ("grounded", [w]) => Rule::Grounded(names(w)),
        ("stable", []) => Rule::Stable,
        ("touching" | "apart", [a, b, rest @ ..]) if rest.len() <= (t[0] == "apart") as usize => {
            let (a, b) = (names(a), names(b));
            if let Some(n) = a.iter().find(|n| b.contains(n)) { return Err(usage(&format!("{n} is on both sides"))); }
            if t[0] == "touching" { return Ok(Rule::Touching(a, b)); }
            Rule::Apart(a, b, match rest.first() { None => None, Some(e) => match eval(e)? { g if g > 0.0 => Some(g), _ => return Err(usage("gap must be above 0")) } })
        }
        ("tris", [n]) => Rule::Tris(eval(n)?),
        ("swing", [p, a, b]) => {
            let (Some(axis), Some(at)) = (opts.get("axis"), opts.get("at")) else { return Err(usage("needs axis= and at=, a point on the hinge line")) };
            let at = lang::commas(at).into_iter().map(&mut *eval).collect::<R<Vec<f64>>>()?;
            let (from, to) = (eval(a)?, eval(b)?);
            if from == to || (to - from).abs() > 360.0 { return Err(usage("the angles must differ, by 360 at most")); }
            Rule::Swing { parts: names(p), from, to, axis: lang::axis(axis).map_err(|e| usage(&e))?,
                at: at.try_into().map_err(|_| usage("at= is a point x,y,z"))?, ignore: opts.get("ignore").map_or(vec![], |w| names(w)) }
        }
        _ => return Err(usage("can not read this")),
    })
}

/// (line, what is wrong)
type Broken = Vec<(usize, String)>;
pub fn failed(mut b: Broken, scene: Scene, src: &str) -> Failed {
    b.sort_by_key(|b| b.0);
    let mut about: Vec<String> = vec![];
    for w in b.iter().flat_map(|b| b.1.split(|c: char| !c.is_alphanumeric() && c != '_')) {
        if about.len() < 2 && !about.iter().any(|a| a == w) && scene.parts.iter().any(|p| p.name == w) { about.push(w.into()); }
    }
    Failed { geometry: false, errors: b.into_iter().map(|(l, e)| format!("{}: {e}", lang::at(src, l))).collect(), seen: Some((scene, about)) }
}

pub fn counts(rules: &[Wanted]) -> bool { rules.iter().any(|r| matches!(r.1, Rule::Tris(_))) }
/// Triangles are counted once shading has added its own. `before`: how many each part had until then. `budget`: the prop's own tris=.
pub fn count(rules: &[Wanted], all: &[Part], before: &[usize], budget: Option<usize>, files: &Files, src: &str, broken: &mut Broken, notes: &mut Vec<String>) {
    for (line, r, file) in rules {
        let Rule::Tris(max) = r else { continue };
        let own = if *file == 0 { (0..all.len()).collect() } else { files.parts(*file) };
        let parts: Vec<&Part> = own.iter().map(|k| &all[*k]).collect();
        let total: usize = parts.iter().map(|p| p.mesh.tri.len()).sum();
        if total as f64 <= *max { continue; }
        // How much the shading adds depends on what the other files put next to it.
        if *file > 0 && own.iter().map(|k| before[*k]).sum::<usize>() as f64 <= *max {
            notes.push(format!("{}: {total} tris with the shading of the whole model, more than the {} expected", lang::at(src, *line), num(*max)));
            continue;
        }
        let fix = if budget.is_some_and(|b| b as f64 <= *max) { "Use fewer segments there or raise the limit".into() } else { format!("Put tris={} on the prop line to have it lowered for you", num(*max)) };
        let most = top(own.iter().map(|k| (&all[*k], before[*k])).map(|(p, b)| { let n = p.mesh.tri.len(); (n, format!("{} {n}{}", p.name, app::shading(p, n.saturating_sub(b)).map_or(String::new(), |s| format!(" ({s})")))) }).collect());
        broken.push((*line, format!("expected at most {} tris, got {total}, {} too many; most are in {most}. {fix}", num(*max), num((total as f64 - max).ceil()))));
    }
}
/// The parts with the most triangles.
pub fn most(parts: &[Part]) -> String { top(parts.iter().map(|p| (p.mesh.tri.len(), format!("{} {}", p.name, p.mesh.tri.len()))).collect()) }
/// The three with the highest numbers.
pub fn top(mut l: Vec<(usize, String)>) -> String {
    l.sort_by(|a, b| b.0.cmp(&a.0));
    l.into_iter().take(3).map(|m| m.1).collect::<Vec<_>>().join(", ")
}

/// The same, but no rule fails for what `settle` grew: `drawn` holds those parts as the script made them.
/// A size is that of the drawing; any other rule may hold for either.
pub fn judge_drawn(rules: &[Wanted], parts: &[Part], drawn: Vec<(usize, Mesh)>, files: &Files, src: &str, notes: &mut Vec<String>) -> Broken {
    if drawn.is_empty() { return judge(rules, parts, files, src, notes); }
    let mut was = parts.to_vec();
    for (i, m) in drawn { was[i].mesh = m; }
    judge_either(rules, &was, Some(parts), files, src, notes)
}

/// Everything but the triangle count.
pub fn judge(rules: &[Wanted], parts: &[Part], files: &Files, src: &str, notes: &mut Vec<String>) -> Broken { judge_either(rules, parts, None, files, src, notes) }
fn judge_either(rules: &[Wanted], parts: &[Part], grown: Option<&[Part]>, files: &Files, src: &str, notes: &mut Vec<String>) -> Broken {
    if rules.iter().all(|r| matches!(r.1, Rule::Tris(_))) { return vec![]; }
    let solid = solids(parts);
    let m = Model { parts, solid: solid.iter().collect(), whole: true };
    // What is wrong, and whether it counts.
    let ask = |m: &Model, r: &Rule, file: usize| {
        let e = if file == 0 { m.judge(r) } else { m.within(files, file, r) }.err();
        if file > 0 && e.is_none() && matches!(r, Rule::Swing { .. }) { m.judge(r).err().map(|e| (false, e)) } else { e.map(|e| (true, e)) }
    };
    let mut found = app::parallel(rules, |(_, r, file)| ask(&m, r, *file));
    let again = |r: &Rule, e: &Option<(bool, String)>| e.is_some() && !matches!(r, Rule::Size(..));
    if let Some(g) = grown.filter(|_| rules.iter().zip(&found).any(|(r, e)| again(&r.1, e))) {
        let solid = solids(g);
        let m = Model { parts: g, solid: solid.iter().collect(), whole: true };
        for ((_, r, file), e) in rules.iter().zip(&mut found).filter(|(r, e)| again(&r.1, e)) {
            match ask(&m, r, *file) { None => *e = None, Some((false, now)) => *e = Some((false, now)), _ => {} }
        }
    }
    let mut broken = vec![];
    for ((l, r, _), e) in rules.iter().zip(found) {
        match e {
            None => if let Rule::Size(k, n, Some((p, own))) = r {
                notes.push(format!("{}: {} {} is the whole model, not part {p} with {}; clearer: expect {1} {2} all", lang::at(src, *l), SIZES[*k], num(*n), num(*own)));
            }
            Some((true, e)) => broken.push((*l, e)),
            Some((_, e)) => notes.push(format!("{}: free in its own file, but in the whole model {e}", lang::at(src, *l))),
        }
    }
    broken
}
fn solids(parts: &[Part]) -> Vec<Solid> { app::parallel(parts, |p| Solid { geo: Geo::new(&p.mesh), seeds: seeds(&p.mesh) }) }

struct Solid { geo: Geo, seeds: Vec<D> }
struct Model<'a> { parts: &'a [Part], solid: Vec<&'a Solid>, whole: bool }

/// One corner of every loose piece.
fn seeds(m: &Mesh) -> Vec<D> {
    let mut g: Vec<u32> = (0..m.pos.len() as u32).collect();
    fn root(g: &mut [u32], mut i: u32) -> u32 { while g[i as usize] != i { g[i as usize] = g[g[i as usize] as usize]; i = g[i as usize]; } i }
    for t in &m.tri { for k in 1..3 { let (a, b) = (root(&mut g, t[0]), root(&mut g, t[k])); g[a.max(b) as usize] = a.min(b); } }
    (0..g.len()).filter(|i| g[*i] == *i as u32).map(|i| d(m.pos[i])).collect()
}

impl Solid {
    /// The same solid with every corner put elsewhere; keeps the tree and only fits its boxes again.
    fn put(&self, f: impl Fn(D) -> D) -> Solid {
        let g = &self.geo;
        let t: Vec<check::Tri> = g.t.iter().map(|t| t.map(&f)).collect();
        let bx: Vec<Bx> = g.order.iter().map(|i| t[*i as usize].iter().fold(Bx::NONE, |b, p| { let p = p.map(|c| c as f32); b.join(Bx { lo: p, hi: p }) })).collect();
        let mut nodes: Vec<Node> = g.nodes.iter().map(|n| Node { ..*n }).collect();
        for i in (0..nodes.len()).rev() {
            let n = &nodes[i];
            nodes[i].bx = if n.leaf { bx[n.start as usize..n.end as usize].iter().fold(Bx::NONE, |a, b| a.join(*b)) } else { nodes[i + 1].bx.join(nodes[nodes[i + 1].skip as usize].bx) };
        }
        // Normals only tell in from out, and a turn or a shift keeps that.
        let n = t.iter().map(|t| { let (a, b) = (sub(t[1], t[0]), sub(t[2], t[0])); let c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; mul(c, 1.0 / len(c).max(1e-300)) }).collect();
        Solid { geo: Geo { tri: g.tri.clone(), t, n, order: g.order.clone(), bx, nodes }, seeds: self.seeds.iter().map(|p| f(*p)).collect() }
    }
    fn holds(&self, p: D) -> bool {
        let b = self.geo.bounds();
        (0..3).all(|k| p[k] >= b.lo[k] as f64 && p[k] <= b.hi[k] as f64) && self.geo.winding(p, [0.0; 3], 0.0, |_| false).is_some_and(|w| w > 0)
    }
    /// Distance and nearest points if closer than `best`; 0 when one is inside the other.
    fn gap(&self, o: &Solid, best: f64) -> Option<(f64, D, D)> {
        let g = self.geo.gap(&o.geo, best, 1e-9);
        if g.is_some_and(|g| g.0 <= 1e-9) || best <= 0.0 { return g; }
        for (a, b) in [(self, o), (o, self)] { if let Some(p) = a.seeds.iter().find(|p| b.holds(**p)) { return Some((0.0, *p, *p)); } }
        g
    }
    /// Distance from a point to the surface, if below `best`; stops at the first one below `stop`.
    fn near(&self, p: D, best: f64, stop: f64) -> f64 {
        let g = &self.geo;
        let far = |b: &Bx| (0..3).map(|k| (b.lo[k] as f64 - p[k]).max(p[k] - b.hi[k] as f64).max(0.0).powi(2)).sum::<f64>();
        let (mut best, mut i) = (best * best, 0);
        while i < g.nodes.len() && best > stop * stop {
            let n = &g.nodes[i];
            if far(&n.bx) >= best { i = n.skip as usize; continue; }
            if n.leaf { for j in &g.order[n.start as usize..n.end as usize] { let v = sub(p, check::nearest(p, &g.t[*j as usize])); best = best.min(dot(v, v)); } }
            i += 1;
        }
        best.sqrt()
    }
    /// Points spread over the whole surface with their normals, about `step` apart: at least the middle of every
    /// triangle, so no dent or knob is missed.
    fn spread(&self, step: f64) -> Vec<(D, D)> {
        let mut out = vec![];
        for (t, n) in self.geo.t.iter().zip(&self.geo.n) {
            let k = (0..3).max_by(|a, b| len(check::edge(t, *a)).total_cmp(&len(check::edge(t, *b)))).unwrap();
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let base = check::longest(t);
            let area = len({ let (u, v) = (sub(b, a), sub(c, a)); [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]] });
            if area < 1e-12 { continue; }
            let cells = |l: f64| (l / step).ceil().clamp(1.0, 100.0) as usize;
            let (w, h) = (cells(base), cells(area / base));
            for i in 0..w { for j in 0..h {
                let (u, v) = ((i as f64 + 0.5) / w as f64, if h == 1 { 1.0 / 3.0 } else { (j as f64 + 0.5) / h as f64 });
                let q = add(a, mul(sub(b, a), u));
                out.push((add(q, mul(sub(c, q), v)), *n));
            } }
            out.extend(t.iter().map(|p| (*p, *n)));
        }
        out
    }
}

fn list(names: &[String]) -> String { names.join(",") }
fn by(v: D) -> String { v.map(|c| num(c + 0.0)).join(",") }

impl Model<'_> {
    /// Where the parts of these names are. A part that was split for its size is all of its pieces.
    fn find(&self, names: &[String]) -> R<Vec<usize>> {
        let mut out = vec![];
        for n in names {
            let piece = |p: &str| p.strip_prefix(n.as_str()).and_then(|r| r.strip_prefix('_')).is_some_and(|r| !r.is_empty() && r.bytes().all(|c| c.is_ascii_digit()));
            let mut at: Vec<usize> = (0..self.parts.len()).filter(|i| self.parts[*i].name == *n).collect();
            if at.is_empty() { at = (0..self.parts.len()).filter(|i| piece(&self.parts[*i].name)).collect(); }
            if at.is_empty() { return Err(format!("unknown part {n}{}", nearest(n, self.parts.iter().map(|p| p.name.as_str())))); }
            out.extend(at);
        }
        out.sort();
        out.dedup();
        Ok(out)
    }
    fn some(&self, names: &[String]) -> R<Vec<usize>> { if names.is_empty() { Ok((0..self.parts.len()).collect()) } else { self.find(names) } }
    fn pick(&self, names: &[String]) -> R<Vec<&Solid>> { Ok(self.find(names)?.into_iter().map(|i| self.solid[i]).collect()) }

    /// Judge a rule of a used file by the parts of that file and those it names.
    fn within(&self, files: &Files, file: usize, r: &Rule) -> R<()> {
        let mut set = files.parts(file);
        if set.is_empty() { return Err("this file has no parts to expect that of; put the line where they are".into()); }
        let none = vec![];
        let (a, b) = match r {
            Rule::Symmetric { parts: a, .. } | Rule::Grounded(a) => (a, &none),
            Rule::Touching(a, b) | Rule::Apart(a, b, _) | Rule::Swing { parts: a, ignore: b, .. } => (a, b),
            Rule::Stable | Rule::Tris(_) | Rule::Size(..) => (&none, &none),
        };
        for n in [a, b] { set.extend(self.find(n)?); }
        set.sort();
        set.dedup();
        if set.len() == self.parts.len() { return self.judge(r); }
        let pick = |from: &[Part]| set.iter().map(|k| from[*k].clone()).collect::<Vec<Part>>();
        let parts = pick(self.parts);
        Model { parts: &parts, solid: set.iter().map(|k| self.solid[*k]).collect(), whole: false }.judge(r).or_else(|e| {
            // Another file's part may have made `settle` move or grow this one a little; alone it would not have.
            let mut alone = pick(&files.raw);
            check::settle(&mut alone, &[], &check::Seen::default());
            if alone.iter().zip(&parts).all(|(a, b)| a.mesh == b.mesh) { return Err(e); }
            Model { parts: &alone, solid: solids(&alone).iter().collect(), whole: false }.judge(r).map_err(|_| e)
        })
    }

    fn judge(&self, r: &Rule) -> R<()> {
        match r {
            Rule::Symmetric { axis, coord, parts } => self.symmetric(*axis, *coord, parts),
            Rule::Grounded(parts) => self.grounded(parts),
            Rule::Stable => self.stable(),
            Rule::Touching(a, b) => self.touching(a, b),
            Rule::Apart(a, b, gap) => self.apart(a, b, *gap),
            Rule::Swing { parts, from, to, axis, at, ignore } => self.swing(parts, *from, *to, *axis, *at, ignore),
            Rule::Tris(_) => Ok(()),
            Rule::Size(k, n, part) => {
                let b = self.solid.iter().fold(Bx::NONE, |b, s| b.join(s.geo.bounds()));
                let got = d(b.hi)[*k] - d(b.lo)[*k];
                if (got - n).abs() <= 0.01 { return Ok(()); }
                let end = |hi: bool| self.parts.iter().zip(&self.solid).max_by(|a, c| { let f = |s: &Solid| if hi { s.geo.bounds().hi[*k] as f64 } else { -s.geo.bounds().lo[*k] as f64 }; f(a.1).total_cmp(&f(c.1)) }).map_or("", |p| &p.0.name);
                let whole = if self.whole { "the whole model" } else { "the parts of this file" };
                if let Some((p, own)) = part {
                    if self.parts.len() == 1 { return Err(format!("expected {} {}, but part {p} has {0} {}", SIZES[*k], num(*n), num(*own))); }
                    return Err(format!("expected {} {}, but part {p} has {} and {whole} {}; {} reaches lowest on {} and {} highest", SIZES[*k], num(*n), num(*own), num(got), end(false), AXES[*k], end(true)));
                }
                Err(format!("expected {} {} for {whole}, got {}; {} reaches lowest on {} and {} highest", SIZES[*k], num(*n), num(got), end(false), AXES[*k], end(true)))
            }
        }
    }

    fn symmetric(&self, k: usize, c: f64, parts: &[String]) -> R<()> {
        let set = self.some(parts)?;
        let all = set.iter().fold(Bx::NONE, |b, i| b.join(self.solid[*i].geo.bounds()));
        let step = len(sub(d(all.hi), d(all.lo))) / 60.0;
        let flip = |mut p: D, c: f64| { p[k] = 2.0 * c - p[k]; p };
        let off = |p: D, stop: f64, best: f64| set.iter().fold(best, |b, i| if b <= stop { b } else { self.solid[*i].near(p, b, stop) });
        // The worst place of each part.
        let mut bad: Vec<(usize, f64, D)> = app::parallel(&set, |i| {
            self.solid[*i].spread(step).into_iter().filter(|(p, n)| {
                let q = flip(*p, c);
                // A face covered by another part is nobody's outside.
                off(q, SAME * 0.999, SAME) >= SAME && !set.iter().any(|j| j != i && self.solid[*j].holds(add(*p, mul(*n, 1e-3))))
            }).map(|(p, _)| (*i, off(flip(p, c), 0.0, f64::INFINITY), p)).reduce(|a, b| if b.1 > a.1 { b } else { a })
        }).into_iter().flatten().collect();
        if bad.is_empty() { return Ok(()); }
        bad.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        // Whether part i, mirrored in `c` and then shifted, is part j.
        let fits = |i: usize, j: usize, c: f64, by: D| self.solid[i].spread(step).iter().all(|(p, _)| self.solid[j].near(add(flip(*p, c), by), SAME, SAME * 0.999) < SAME);
        let mid = |i: usize| { let b = self.solid[i].geo.bounds(); mul(add(d(b.lo), d(b.hi)), 0.5) };
        let mut done: Vec<usize> = vec![];
        let mut said = vec![];
        for (i, dist, p) in &bad {
            if done.contains(i) { continue; }
            let (i, name) = (*i, &self.parts[*i].name);
            let b = self.solid[i].geo.bounds();
            let m = mid(i);
            let mut fix = String::new();
            if (b.lo[k] as f64) < c && c < b.hi[k] as f64 {
                let mut v = [0.0; 3];
                v[k] = c - m[k];
                if v[k].abs() > SAME / 2.0 && fits(i, i, m[k], [0.0; 3]) { fix = format!("; move {name} by {}", by(v)); }
            } else {
                let twin = bad.iter().map(|b| b.0).filter(|j| *j != i && !done.contains(j)).map(|j| (sub(m, flip(mid(j), c)), j))
                    .filter(|(v, j)| fits(*j, i, c, *v)).min_by(|a, b| len(a.0).total_cmp(&len(b.0)));
                if let Some((v, j)) = twin { done.push(j); fix = format!("; to match {}, move {name} by {}", self.parts[j].name, by(mul(v, -1.0))); }
            }
            done.push(i);
            said.push(format!("{name} at {} has no match at {}, the nearest surface is {} away{fix}", at(*p), at(flip(*p, c)), num(*dist)));
        }
        let more = if said.len() > 3 { format!(" (and {} more parts)", said.len() - 3) } else { String::new() };
        said.truncate(3);
        Err(format!("not symmetric in {} = {}: {}{more}", AXES[k], num(c), said.join(". ")))
    }

    fn floor(&self) -> f64 { self.solid.iter().map(|s| s.geo.bounds().lo[1]).fold(f32::INFINITY, f32::min) as f64 }

    fn grounded(&self, parts: &[String]) -> R<()> {
        if parts.is_empty() {
            // The lowest part is always down there; the rest has to stand on something that is.
            let loose: Vec<String> = check::relations(self.parts).into_iter().filter(|w| w.contains(" floats: ")).collect();
            return if loose.is_empty() { Ok(()) } else { Err(format!("not grounded: {}", loose.join(". "))) };
        }
        let floor = self.floor();
        let mut up = vec![];
        for n in parts {
            let low = self.pick(std::slice::from_ref(n))?.iter().map(|s| s.geo.bounds().lo[1]).fold(f32::INFINITY, f32::min) as f64 - floor;
            if low > TOUCH { up.push(format!("{n} is {} above the lowest level (y = {}); move it by {}", num(low), num(floor), by([0.0, -low, 0.0]))); }
        }
        if up.is_empty() { Ok(()) } else { Err(format!("not grounded: {}", up.join(". "))) }
    }

    fn stable(&self) -> R<()> {
        let mut sum = [0.0; 4];
        for p in self.parts {
            let (m, o) = (app::mass(&p.mesh), d(p.mesh.bounds().0));
            for k in 0..3 { sum[k] += m[k] + o[k] * m[3]; }
            sum[3] += m[3];
        }
        let (c, floor) = ([sum[0] / sum[3], sum[2] / sum[3]], self.floor());
        let on: Vec<&str> = self.parts.iter().filter(|p| p.mesh.bounds().0[1] as f64 <= floor + TOUCH).map(|p| p.name.as_str()).collect();
        let on = format!("Only {}{} touch{} the ground, at y {}", on[..on.len().min(3)].join(", "), if on.len() > 3 { format!(" and {} more", on.len() - 3) } else { String::new() }, if on.len() == 1 { "es" } else { "" }, num(floor));
        let mut feet: Vec<[f64; 2]> = self.parts.iter().flat_map(|p| &p.mesh.pos).map(|p| d(*p)).filter(|p| p[1] <= floor + TOUCH).map(|p| [p[0], p[2]]).collect();
        feet.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        feet.dedup();
        let turn = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
        let half = |pts: &mut dyn Iterator<Item = [f64; 2]>| pts.fold(vec![], |mut h: Vec<[f64; 2]>, p| {
            while h.len() > 1 && turn(h[h.len() - 2], h[h.len() - 1], p) <= 0.0 { h.pop(); }
            h.push(p);
            h
        });
        let (mut hull, mut top) = (half(&mut feet.iter().copied()), half(&mut feet.iter().rev().copied()));
        hull.pop(); top.pop();
        hull.extend(top);
        if hull.is_empty() { hull.push(feet[0]); }
        // Nearest point of the outline, and whether the centre is inside.
        let edges: Vec<_> = (0..hull.len()).map(|i| (hull[i], hull[(i + 1) % hull.len()])).collect();
        let (dist, q) = edges.iter().map(|&(a, b)| {
            let (u, w) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
            let t = ((u[0] * w[0] + u[1] * w[1]) / (u[0] * u[0] + u[1] * u[1]).max(1e-300)).clamp(0.0, 1.0);
            let q = [a[0] + u[0] * t, a[1] + u[1] * t];
            ((c[0] - q[0]).hypot(c[1] - q[1]), q)
        }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        if hull.len() > 2 && dist > 1e-4 && edges.iter().all(|&(a, b)| turn(a, b, c) > 0.0) { return Ok(()); }
        let place = format!("the centre of mass is at x {}, z {}", num(c[0]), num(c[1]));
        if dist <= 1e-4 { return Err(format!("not stable: {place}, right on the edge of what touches the ground; widen the base. {on}")); }
        Err(format!("not stable: {place}, {} outside what touches the ground; its nearest point is x {}, z {}. Move the weight by {} or reach the base further out. {on}", num(dist), num(q[0]), num(q[1]), by([q[0] - c[0], 0.0, q[1] - c[1]])))
    }

    /// Smallest distance between two sets.
    fn between(a: &[&Solid], b: &[&Solid], best: f64) -> Option<(f64, D, D)> {
        let mut r: Option<(f64, D, D)> = None;
        for x in a { for y in b { if let Some(g) = x.gap(y, r.map_or(best, |r| r.0)) { r = Some(g); } } }
        r
    }

    fn touching(&self, a: &[String], b: &[String]) -> R<()> {
        let Some((dist, p, q)) = Self::between(&self.pick(a)?, &self.pick(b)?, f64::INFINITY) else { return Ok(()) };
        if dist <= TOUCH { return Ok(()); }
        let (v, a, b) = (sub(q, p), list(a), list(b));
        let k = (0..3).max_by(|x, y| v[*x].abs().total_cmp(&v[*y].abs())).unwrap();
        let place = if dist - v[k].abs() > 5e-4 { "away from" } else { [["left of", "right of"], ["below", "above"], ["in front of", "behind"]][k][(v[k] < 0.0) as usize] };
        Err(format!("{a} is {} {place} {b}, not touching; move it by {}", num(dist), by(v)))
    }

    fn apart(&self, a: &[String], b: &[String], gap: Option<f64>) -> R<()> {
        let (x, y) = (self.pick(a)?, self.pick(b)?);
        let want = gap.unwrap_or(TOUCH);
        let near = want - f64::min(1e-4, want / 2.0);
        let Some((dist, p, _)) = Self::between(&x, &y, near) else { return Ok(()) };
        // The shortest way out along one axis, tried on the real shapes.
        let whole = |s: &[&Solid]| s.iter().fold(Bx::NONE, |b, s| b.join(s.geo.bounds()));
        let (bx, by_) = (whole(&x), whole(&y));
        let mut best: Option<(f64, D)> = None;
        for k in 0..3 { for up in [true, false] {
            let full = if up { by_.hi[k] as f64 - bx.lo[k] as f64 } else { bx.hi[k] as f64 - by_.lo[k] as f64 } + want + 1e-3;
            let shift = |l: f64| { let mut v = [0.0; 3]; v[k] = if up { l } else { -l }; v };
            let free = |l: f64| { let m: Vec<Solid> = x.iter().map(|s| s.put(|p| add(p, shift(l)))).collect(); Self::between(&m.iter().collect::<Vec<_>>(), &y, near).is_none() };
            let (mut lo, mut hi) = (0.0, full.min(best.map_or(f64::INFINITY, |b| b.0)));
            if hi <= 0.0 || !free(hi) { continue; }
            while hi - lo > 2e-4 { let m = (lo + hi) / 2.0; if free(m) { hi = m; } else { lo = m; } }
            let mut l = (hi * 1000.0).floor() / 1000.0;
            if !free(l) { l += 0.001; }
            if best.is_none_or(|b| l < b.0 - 1e-6) { best = Some((l, shift(l))); }
        } }
        let fix = best.map_or(String::new(), |b| format!("; move {} by {}", list(a), by(b.1)));
        let (a, b) = (list(a), list(b));
        Err(if dist <= 1e-4 { format!("{a} and {b} touch or overlap at {}{}{fix}", at(p), gap.map_or(String::new(), |g| format!(", expected {} apart", num(g)))) }
            else { format!("{a} is {} from {b} at {}, expected {}{fix}", num(dist), at(p), gap.map_or("them apart".into(), num)) })
    }

    fn swing(&self, parts: &[String], from: f64, to: f64, k: usize, c: D, ignore: &[String]) -> R<()> {
        let (own, skip) = (self.find(parts)?, self.find(ignore)?);
        let turn = |deg: f64| {
            let (s, o) = deg.to_radians().sin_cos();
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            own.iter().map(|i| self.solid[*i].put(|p| {
                let (a, b) = (p[u] - c[u], p[v] - c[v]);
                let mut q = p;
                (q[u], q[v]) = (c[u] + a * o - b * s, c[v] + a * s + b * o);
                q
            })).collect::<Vec<Solid>>()
        };
        let start = turn(from);
        let start: Vec<&Solid> = start.iter().collect();
        let others: Vec<usize> = (0..self.parts.len()).filter(|i| !own.contains(i) && !skip.contains(i))
            .filter(|i| Self::between(&start, &[self.solid[*i]], TOUCH * 1.0001).is_none()).collect();
        // No point moves faster than the one farthest from the hinge, so a gap allows a turn that needs no look.
        let reach = own.iter().flat_map(|i| &self.parts[*i].mesh.pos).map(|p| { let v = sub(d(*p), c); v[(k + 1) % 3].hypot(v[(k + 2) % 3]) }).fold(1e-6, f64::max);
        let deg = |l: f64| (l / reach).to_degrees();
        const HIT: f64 = 1e-3;
        let full = (to - from).abs();
        let angle = |a: f64| from + a * (to - from).signum();
        let look = |a: f64, best: f64| {
            let s = turn(angle(a));
            let mut r: Option<(f64, D, usize)> = None;
            // Contact comes before being inside, so surfaces are enough.
            for i in &others { for s in &s { if let Some(g) = s.geo.gap(&self.solid[*i].geo, r.map_or(best, |r| r.0), 0.0) { r = Some((g.0, g.1, *i)); } } }
            r
        };
        let far = reach * 5f64.to_radians();
        let (mut free, mut a) = (0.0, 0.0);
        let hit = loop {
            let g = look(a, far);
            if g.is_some_and(|g| g.0 <= HIT) { break a; }
            if a >= full { return Ok(()); }
            free = a;
            a = (a + deg(g.map_or(far, |g| g.0)).max(0.1)).min(full);
        };
        let (mut lo, mut hi) = (free, hit);
        while hi - lo > 0.005 { let m = (lo + hi) / 2.0; if look(m, HIT).is_some() { hi = m; } else { lo = m; } }
        // Coming to rest against something at the very end is not a collision.
        if hi >= full - deg(TOUCH) { return Ok(()); }
        let (_, p, i) = look(hi, HIT * 1.01).unwrap();
        let (name, who) = (&self.parts[i].name, list(parts));
        Err(format!("{who} hits {name} at {} degrees, near {}; expected free from {} to {}. If {name} belongs to it: expect swing {who},{name}", num((angle(hi) * 100.0).round() / 100.0), at(p), num(from), num(to)))
    }
}
