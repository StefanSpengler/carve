//! Traces warnings back to the lines of the script, and tries changes until one takes the warning away.
//! Runs only when there is something to warn about.
use super::*;
use crate::app::{model, parallel, Model};
use crate::cache::Chunk;
use crate::lang::{self, Edit, Trace};
use crate::mesh::Part;
use std::cell::OnceCell;
use std::collections::HashMap;

/// What a scene was built from.
#[derive(Clone, Copy)]
pub struct Script<'a> { pub src: &'a str, pub params: &'a [(String, f64)], pub chunks: &'a [Chunk], pub early: &'a lang::Ahead }

/// So many warnings get a change of their own.
const SOLVE: usize = 16;

/// A change to the script and how to tell it.
type Idea = (Vec<Edit>, String);

struct Told<'a> { parts: &'a [Part], out: lang::Output, geo: Vec<OnceCell<Geo>> }

impl<'a> Told<'a> {
    fn part(&self, name: &str) -> Option<usize> { self.out.parts.iter().position(|p| p.name == name) }
    fn of(&self, k: usize) -> impl Iterator<Item = &Trace> + '_ { self.out.trace.iter().filter(move |e| e.part == k) }

    /// Statements of part `name` whose surface lies at `p`, facing `n`. Empty when any other thing is there.
    fn at(&self, name: &str, p: D, n: D) -> Vec<&Trace> {
        let Some(k) = self.part(name) else { return vec![] };
        // `settle` may have moved or grown the finished part a little.
        let (Some(s), Some(m)) = (&self.out.parts[k].solid, self.parts.iter().find(|q| q.name == name)) else { return vec![] };
        let ((lo, hi), (a, b)) = (m.mesh.bounds(), crate::shapes::bounds(s));
        let (a, b) = ([a.x, a.y, a.z], [b.x, b.y, b.z]);
        let p: D = std::array::from_fn(|k| {
            let (l, h) = (lo[k] as f64, hi[k] as f64);
            if h - l > 1e-9 { a[k] + (p[k] - l) / (h - l) * (b[k] - a[k]) } else { p[k] }
        });
        let q = p.map(|c| c as f32);
        let mut found: Vec<&Trace> = vec![];
        for (e, geo) in self.out.trace.iter().zip(&self.geo).filter(|(e, _)| e.part == k) {
            let g = geo.get_or_init(|| Geo::new(&crate::shapes::to_mesh(&e.solid)));
            let side = if e.op == "cut" { -1.0 } else { 1.0 };
            let mut hit = false;
            g.query(&Bx { lo: q, hi: q }.grow(0.003), 0, |t| hit |= side * dot(g.n[t], n) > 0.999 && len(sub(nearest(p, &g.t[t]), p)) < 0.003);
            if hit && !found.iter().any(|f| f.stmt == e.stmt) { found.push(e); }
        }
        found
    }
}

/// `d` in the axes that a statement had where it was written, as `move` takes it.
fn moved(e: &Trace, d: D) -> String {
    let r = |x: f64| { let x = (x * 1000.0).round() / 1000.0; num(x) };
    let f = e.frame.map(|f| dot([f.x, f.y, f.z], d));
    format!("move {} {} {}", r(f[0]), r(f[1]), r(f[2]))
}
fn list(l: &[String]) -> String {
    // "line 4", "line 7" -> "lines 4 and 7"
    if l.len() == 1 { return l[0].clone(); }
    let file = l[0].split_once("line ").map_or("", |p| p.0);
    let short: Option<Vec<&str>> = l.iter().map(|s| s.strip_prefix(file)?.strip_prefix("line ")).collect();
    let (head, l) = match short { Some(s) if !file.contains('`') => (format!("{file}lines "), s.into_iter().map(String::from).collect()), _ => (String::new(), l.to_vec()) };
    format!("{head}{} and {}", l[..l.len() - 1].join(", "), l[l.len() - 1])
}
fn lines(src: &str, l: &[usize]) -> String {
    let mut l = l.to_vec();
    l.sort();
    l.dedup();
    if l.is_empty() || l.len() > 3 { String::new() } else { format!(" ({})", list(&l.iter().map(|l| lang::at(src, *l)).collect::<Vec<_>>())) }
}

/// The same words behind each of these statements; None when they would have to differ.
fn behind(es: &[&Trace], d: D) -> Option<Idea> {
    let words = moved(es.first()?, d);
    if es.iter().any(|e| moved(e, d) != words) { return None; }
    let mut es = es.to_vec();
    es.sort_by_key(|e| e.stmt);
    Some((es.iter().map(|e| Edit { at: e.stmt, own_line: false, words: words.clone() }).collect(),
        format!("add `{words}` to {}", list(&es.iter().map(|e| e.place.clone()).collect::<Vec<_>>()))))
}
/// The same line at the end of each of these parts.
fn whole(t: &Told, parts: &[usize], d: D) -> Option<Idea> {
    let words = moved(t.of(*parts.first()?).next()?, d);
    let mut ends: Vec<&(usize, String)> = vec![];
    for k in parts {
        if t.of(*k).any(|e| moved(e, d) != words) { return None; }
        if !ends.contains(&&t.out.ends[*k]) { ends.push(&t.out.ends[*k]); }
    }
    ends.sort();
    if ends.len() > 4 { return None; }
    Some((ends.iter().map(|e| Edit { at: e.0, own_line: true, words: words.clone() }).collect(),
        format!("add the line `{words}` after {}", list(&ends.iter().map(|e| e.1.clone()).collect::<Vec<_>>()))))
}

/// Changes worth trying against two parts sharing planes, the least visible first.
fn apart(t: &Told, spots: &[(D, Vec<D>)], a: &str, b: &str, from: [&[&Trace]; 2]) -> Vec<Idea> {
    // One direction that leaves every plane, if they do not face each other.
    let mut ns: Vec<D> = vec![];
    let mut faced = false;
    for (n, _) in spots {
        if ns.iter().any(|m| dot(*m, *n) < -0.999) { faced = true; } else if !ns.iter().any(|m| dot(*m, *n) > 0.999) { ns.push(*n); }
    }
    let mut ways = vec![ns.iter().fold([0.0; 3], |s, n| add(s, *n))];
    if ns.len() > 1 { ways.push(ns[0]); }
    ways.retain(|w| len(*w) > 0.1);
    for w in &mut ways { let l = len(*w); if ns.len() > 3 { *w = mul(*w, 1.0 / l); } }
    let steps: Vec<D> = [0.02, -0.02, 0.05, -0.05].iter().flat_map(|s| ways.iter().map(move |w| mul(*w, *s))).filter(|d| d.iter().all(|c| c.abs() <= 0.0501)).collect();
    // The smaller shapes are the ones to touch.
    let mut own = from.to_vec();
    own.retain(|f| (1..=4).contains(&f.len()));
    let size = |f: &[&Trace]| f.iter().map(|e| e.solid.volume()).sum::<f64>();
    own.sort_by(|a, b| size(a).total_cmp(&size(b)));
    let mut out = vec![];
    for es in &own {
        let e = es[0];
        let shape = if e.words[0] == "add" { e.words.get(1) } else { e.words.first() };
        let level = (0..3).all(|k| { let f = e.frame[k]; [f.x, f.y, f.z][k] > 0.9999 });
        // Growing works on both sides at once, but only around the middle of the shape.
        let central = shape.is_some_and(|w| ["box", "cyl", "sphere", "capsule", "torus", "wedge", "cone"].contains(&w.as_str()))
            && !e.words.iter().any(|w| ["mirror", "array", "ring", "scatter", "flip", "through"].contains(&w.as_str()));
        if es.len() == 1 && (faced || ns.len() > 2) && level && central && e.op == "add" {
            let (lo, hi) = crate::shapes::bounds(&e.solid);
            let h = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z];
            for s in [0.02, -0.02] {
                let k: [f64; 3] = std::array::from_fn(|k| if spots.iter().any(|(n, _)| n[k].abs() > 0.05) { 1.0 + 2.0 * s / h[k] } else { 1.0 });
                let words = format!("scale {}", k.map(num).join(" "));
                out.push((vec![Edit { at: e.stmt, own_line: false, words: words.clone() }], format!("add `{words}` to {}", e.place)));
            }
        }
        out.extend(steps.iter().filter_map(|d| behind(es, *d)));
    }
    for n in [b, a] {
        let Some(k) = t.part(n) else { continue };
        // With one statement it would be the same thing again.
        if t.of(k).count() > 1 || own.iter().all(|e| e[0].part != k) { out.extend(steps.iter().filter_map(|d| whole(t, &[k], *d))); }
    }
    out
}

/// Ways to move something onto its support: just into it, then deeper, then barely touching.
fn onto(mv: D) -> Vec<D> {
    let l = len(mv).max(1e-9);
    let up = |by: f64| -> D { let d = mul(mv, 1.0 + by / l); d.map(|c| if c.abs() < 1e-6 { 0.0 } else { (c.abs() * 100.0).round() / 100.0 * c.signum() }) };
    let k = (0..3).max_by(|a, b| mv[*a].abs().total_cmp(&mv[*b].abs())).unwrap();
    let mut out = vec![up(0.02), up(0.05), mul(mv, 1.0 + 0.004 / l)];
    if mv.iter().filter(|c| c.abs() > 1e-6).count() > 1 { let mut o = [0.0; 3]; o[k] = up(0.02)[k]; out.push(o); }
    out
}

/// What a changed script would be warned about.
struct After { faults: HashMap<(u8, String, String), usize>, said: usize, parts: HashMap<String, (Part, OnceSound)> }
type OnceSound = std::sync::OnceLock<(usize, Option<usize>, usize)>;

fn key(f: &Fault) -> (u8, String, String) {
    (match f.kind { Kind::Other => 0, Kind::Flicker(_) => 1, Kind::Float(..) => 2, Kind::Piece(..) => 3 }, f.a.clone(), f.b.clone())
}
fn after(s: Script, edits: &[Edit], seen: &Seen) -> Option<After> {
    let Model { scene, said, .. } = model(s.src, s.params, s.chunks, edits, seen).ok()?;
    let faults = related(&scene.parts, true, seen).0.iter().map(|f| (key(f), f.n)).collect();
    Some(After { faults, said, parts: scene.parts.into_iter().map(|p| (p.name.clone(), (p, OnceSound::new()))).collect() })
}
/// Takes this warning away without a new one, and leaves every part as whole as it was.
fn helps(f: &Fault, was: &After, now: &After, mirrored: bool) -> bool {
    let k = key(f);
    let Some(had) = was.faults.get(&k) else { return false };
    let left = now.faults.get(&k).copied().unwrap_or(0);
    if left >= *had || left > 0 && !matches!(f.kind, Kind::Piece(..)) || now.said > was.said { return false; }
    // A part that floats goes by its first part's name, so the others must not carry on under another.
    if now.faults.iter().any(|(k, n)| was.faults.get(k).is_none_or(|m| n > m)) || now.parts.len() != was.parts.len() { return false; }
    let sound = |(p, s): &(Part, OnceSound)| *s.get_or_init(|| { let r = check(&p.mesh); (r.solids, r.holes, r.warnings.iter().filter(|w| !w.contains("sliver")).count()) });
    // Both halves of a mirrored part moved the same way.
    let middle = |p: &Part, k: usize| {
        let (sum, all) = p.mesh.tri.iter().fold((0.0, 0.0), |(s, a), t| {
            let [x, y, z] = t.map(|i| p.mesh.pos[i as usize].map(f64::from));
            let (u, v): (D, D) = (std::array::from_fn(|k| y[k] - x[k]), std::array::from_fn(|k| z[k] - x[k]));
            let area = len([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]);
            (s + area * (x[k] + y[k] + z[k]) / 3.0, a + area)
        });
        sum / all.max(1e-12)
    };
    if mirrored && was.parts.iter().any(|(n, p)| now.parts.get(n).is_some_and(|q| (0..3).any(|k| k != 1 && middle(&p.0, k).abs() < 1e-5 && middle(&q.0, k).abs() > 1e-4))) { return false; }
    was.parts.iter().all(|(n, p)| now.parts.get(n).is_some_and(|q| p.0.mesh == q.0.mesh || {
        let (a, b) = (sound(p), sound(q));
        b.0 <= a.0 && b.2 <= a.2 && (a.1 == b.1 || !matches!(f.kind, Kind::Flicker(_)))
    }))
}

pub(super) fn explain(parts: &[Part], faults: &[Fault], script: Script) -> Vec<String> {
    let seen = Seen::default();
    let (out, mut was) = std::thread::scope(|s| {
        let was = s.spawn(|| after(script, &[], &seen));
        (lang::trace(script.src, script.params, script.early), was.join().unwrap())
    });
    if !out.errors.is_empty() || out.ends.len() != out.parts.len() { return faults.iter().map(|f| f.text("", "", None)).collect(); }
    let geo = out.trace.iter().map(|_| OnceCell::new()).collect();
    let t = Told { parts, out, geo };
    // The finished file is rounded once more, which can tip a face that is just barely shared.
    if let Some(w) = &mut was { for f in faults { let n = w.faults.entry(key(f)).or_insert(0); *n = f.n.max(*n); } }
    let mut tried: HashMap<Vec<Edit>, Option<After>> = HashMap::new();
    let mut left = SOLVE;
    let mut asked = vec![];
    let mut told: Vec<Option<String>> = faults.iter().enumerate().map(|(nth, f)| {
        let start = |n: &str| t.part(n).map(|k| {
            let mut l: Vec<usize> = t.of(k).map(|e| e.line).collect();
            l.dedup();
            if l.len() != 1 { l = vec![t.out.parts[k].line]; }
            lines(script.src, &l)
        }).unwrap_or_default();
        let (la, lb, ideas, none) = match &f.kind {
            Kind::Other => return Some(f.text("", "", None)),
            Kind::Flicker(spots) => {
                // The statements behind all shared spots; none when a spot could come from several.
                let [a, b] = [&f.a, &f.b].map(|x| {
                    let mut l: Vec<&Trace> = vec![];
                    for (n, ps) in spots { for p in ps {
                        let e = t.at(x, *p, *n);
                        if e.len() != 1 { return vec![]; }
                        if !l.iter().any(|x| x.stmt == e[0].stmt) { l.push(e[0]); }
                    } }
                    l
                });
                let nums = |l: &[&Trace]| lines(script.src, &l.iter().map(|e| e.line).collect::<Vec<_>>());
                (nums(&a), nums(&b), apart(&t, spots, &f.a, &f.b, [&a, &b]), "no move up to 0.05 helps, reshape one".to_string())
            }
            Kind::Float(names, mv, sure) => {
                let ks: Vec<usize> = names.iter().filter_map(|n| t.part(n)).collect();
                let mut ideas = vec![];
                if ks.len() == names.len() {
                    let all: Vec<&Trace> = ks.iter().flat_map(|k| t.of(*k)).collect();
                    for d in onto(*mv).into_iter().chain(if mv == sure { vec![] } else { onto(*sure) }) {
                        if all.iter().all(|e| e.stmt == all[0].stmt) { ideas.extend(behind(&all[..1], d)); }
                        // One call that made just these: outside of it the axes are the world's.
                        if let Some(c) = all[0].calls.last() {
                            if all.iter().all(|e| e.calls.last() == Some(c)) && t.out.trace.iter().all(|e| e.calls.last() != Some(c) || ks.contains(&e.part)) {
                                let words = format!("move {}", d.map(num).join(" "));
                                ideas.push((vec![Edit { at: c.0, own_line: false, words: words.clone() }], format!("add `{words}` to {}", c.1)));
                            }
                        }
                        ideas.extend(whole(&t, &ks, d));
                    }
                }
                (start(&f.a), String::new(), ideas, format!("{} away from touching, but no single move helps", at(*mv)))
            }
            Kind::Piece(mv, spots) => {
                let mut from: Vec<&Trace> = vec![];
                for (p, n) in spots { for e in t.at(&f.a, *p, *n) { if e.op != "cut" && !from.iter().any(|x| x.stmt == e.stmt) { from.push(e); } } }
                let ideas = if from.len() > 3 { vec![] } else { onto(*mv).into_iter().filter_map(|d| behind(&from, d)).collect() };
                (lines(script.src, &from.iter().map(|e| e.line).collect::<Vec<_>>()), String::new(), ideas, format!("{} away from touching, but no single move helps", at(*mv)))
            }
        };
        if was.is_none() || left == 0 { return Some(f.text(&la, &lb, None)); }
        left -= 1;
        asked.push((nth, la, lb, ideas, none));
        None
    }).collect();
    // A few for each warning at a time, always taking the first that helps, so the answer never depends on the machine.
    let mut from = 0;
    while let Some(was) = was.as_ref().filter(|_| !asked.is_empty()) {
        let mut new: Vec<&Idea> = vec![];
        for i in asked.iter().flat_map(|a| a.3.iter().skip(from).take(6)) { if !tried.contains_key(&i.0) && !new.iter().any(|n| n.0 == i.0) { new.push(i); } }
        let got = parallel(&new, |i| after(script, &i.0, &seen));
        for (i, g) in new.into_iter().zip(got) { tried.insert(i.0.clone(), g); }
        asked.retain(|(nth, la, lb, ideas, none)| {
            let f = &faults[*nth];
            let found = ideas.iter().skip(from).take(6).find(|i| tried[&i.0].as_ref().is_some_and(|now| helps(f, was, now, script.src.contains(" mirror "))));
            if found.is_none() && ideas.len() > from + 6 { return true; }
            told[*nth] = Some(f.text(la, lb, Some(found.map_or(none, |i| &i.1))));
            false
        });
        from += 6;
    }
    told.into_iter().flatten().collect()
}
