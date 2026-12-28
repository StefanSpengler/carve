//! The script language. One statement per line; see HELP for the whole of it.
use crate::shapes::{self as sh, bounds, get, ok, v, Edges, Solid, R};
use manifold_rust::linalg::Vec3;
use crate::cache::Chunk;
use std::collections::HashMap;

pub struct Built {
    pub name: String,
    pub color: [u8; 3],
    pub pivot: Pivot,
    pub crease: f32,
    pub mat: &'static str,
    /// Width of one stud; None = the prop's, or what suits its size.
    pub stud: Option<f32>,
    pub alpha: Option<f32>,
    /// Baked shading, 0..1; None = the prop's.
    pub shade: Option<f32>,
    pub max_tris: usize,
    pub line: usize,
    /// The file whose own statement made it, through a def of another file or not.
    pub file: usize,
    pub solid: Option<Solid>,
    /// Not done yet. Parts seldom need each other, so this waits until something looks, or runs at the end for all parts at once.
    wait: Vec<Step>,
    /// Which stretch of the script made it, and what is known about it from the last build.
    pub chunk: usize,
    pub known: Option<crate::cache::Geo>,
}

/// One stretch of the script: a `part` line up to the next one.
#[derive(Default)]
pub struct Piece { pub key: Option<u128>, pub lines: u128, pub steps: usize, pub warnings: Vec<(usize, String)>, pub hit: Option<usize> }

/// `add`, `cut` or `keep` with a shape.
/// `after_gap`: a statement before it failed, so what it meets is not what the script means.
struct Step { op: &'static str, s: Solid, through: bool, what: String, line: usize, after_gap: bool, mend: bool }
#[derive(Clone, Copy)]
pub enum Pivot { At([f64; 3]), Side(usize, i8), Center }

impl Pivot {
    pub fn point(&self, (lo, hi): (Vec3, Vec3)) -> Vec3 {
        let c = (lo + hi) * 0.5;
        match *self {
            Pivot::At(p) => v(p[0], p[1], p[2]),
            Pivot::Center => c,
            Pivot::Side(k, s) => {
                let e = if s < 0 { lo } else { hi };
                v(if k == 0 { e.x } else { c.x }, if k == 1 { e.y } else { c.y }, if k == 2 { e.z } else { c.z })
            }
        }
    }
}

#[derive(Default)]
pub struct Output {
    pub name: String,
    /// Baked shading for parts that do not say otherwise; None = the default.
    pub shade: Option<f32>,
    pub stud: Option<f32>,
    /// The most triangles for the whole model.
    pub tris: Option<usize>,
    pub parts: Vec<Built>,
    pub errors: Vec<(usize, String)>,
    pub warnings: Vec<(usize, String)>,
    pub pieces: Vec<Piece>,
    /// Only from `trace`: every statement's finished shape, and per part where a line at its end goes.
    pub trace: Vec<Trace>,
    pub ends: Vec<(usize, String)>,
    /// What the finished model must obey, with line numbers.
    pub rules: Vec<crate::rules::Wanted>,
    /// Which file has a `use` of which.
    pub uses: Vec<(usize, usize)>,
    /// Only from `blame`.
    pub fault: Option<(usize, String)>,
    /// Shapes the helpers built, for `trace` of the same script.
    pub early: Ahead,
}

/// What one statement gave to a part, moved along with everything that happened to the part later.
pub struct Trace {
    pub part: usize, pub stmt: usize, pub line: usize,
    /// add, cut, keep, or "all" when the statement reworked the whole part so far.
    pub op: &'static str,
    pub solid: Solid, pub words: Vec<String>,
    /// Where the statement's own axes ended up.
    pub frame: [Vec3; 3],
    /// How to name the statement, and the calls of part-making defs around it, innermost first.
    pub place: String, pub calls: Vec<(usize, String)>,
}
/// A change to try: words behind statement `at`, or a line of their own before it.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct Edit { pub at: usize, pub own_line: bool, pub words: String }

/// Name and arguments, for error messages; help.txt says what they do.
pub const SHAPES: &[(&str, &str)] = &[
    ("box", "w h d [round=r]"),
    ("cyl", "r h [r2=] [sides=] [axis=y]"),
    ("cone", "r h [sides=] [axis=y]"),
    ("sphere", "r [sides=]"),
    ("capsule", "r h [sides=] [axis=y]"),
    ("torus", "R r [sides=] [ring=] [axis=y]"),
    ("wedge", "w h d"),
    ("extrude", "h x,y x,y x,y.. [axis=z] [twist=deg] [top=scale] [soft=0] [round=0]"),
    ("lathe", "r,h r,h r,h.. [sides=] [axis=y] [angle=360] [soft=0]"),
    ("pipe", "r x,y,z x,y,z.. [r2=] [sides=] [soft=0] [curve=0]"),
    ("hull", "x,y,z x,y,z.."),
    ("loft", "x,y,z,w,h x,y,z,w,h.. | x,y,z,r.. | A B C [sides=8] [turn=0] [curve=0] [outline=] [axis=]"),
];
pub const MODS: &[(&str, &str)] = &[
    ("at", "x y z"),
    ("on", "x y z"),
    ("hang", "x y z"),
    ("snap", "side Part,Part [sink=0]"),
    ("align", "side Part,Part [sink=0]"),
    ("center", "Part,Part [axis=xyz]"),
    ("move", "x y z"),
    ("rot", "x y z"),
    ("scale", "k | x y z"),
    ("bevel", "size [seg=1] [edges=all|top|bottom|x|y|z]"),
    ("round", "r"),
    ("smooth", "levels [keep=180]"),
    ("mirror", "axis [coord=0]"),
    ("flip", "axis [coord=0]"),
    ("array", "n dx dy dz"),
    ("ring", "n [axis=y] [arc=360] [from=0] [c=x,y,z]"),
    ("drop", "x z [on=Part] [sink=0] [tilt=1]"),
    ("scatter", "n [on=Part] [gap=0] [area=w,d] [lean=0] [sink=0] [tilt=1] [seed=1]"),
    ("under", "Part,Part"),
    ("inset", "t"),
    ("shell", "t [open=top|bottom|left|right|front|back]"),
    ("taper", "k [axis=y]"),
    ("twist", "deg [axis=y]"),
    ("bend", "deg [toward=x]"),
    ("jitter", "amount [seed=1]"),
    ("hullall", ""),
    ("through", ""),
];
pub const COLORS: &[(&str, u32)] = &[
    ("white", 0xF2F3F3), ("black", 0x1B2A35), ("grey", 0xA3A2A5), ("gray", 0xA3A2A5), ("lightgrey", 0xC7CBD1),
    ("darkgrey", 0x4C5157), ("red", 0xC4281C), ("darkred", 0x7B2E2F), ("orange", 0xE8792B), ("yellow", 0xF5CD30),
    ("gold", 0xEFB838), ("green", 0x4B974B), ("lime", 0x8FD14F), ("darkgreen", 0x27462D), ("teal", 0x12A594),
    ("cyan", 0x4FD3E8), ("blue", 0x0D69AC), ("navy", 0x20304F), ("purple", 0x6B327C), ("pink", 0xE58BB5),
    ("brown", 0x7C5C46), ("wood", 0x9A6A3F), ("tan", 0xD7C59A), ("steel", 0x8795A6), ("skin", 0xE8BD94),
    ("stone", 0x8A8D91),
];
const PLACE: &[&str] = &["snap", "align", "center"];
const STATEMENTS: &[&str] = &["part", "cut", "keep", "add", "let", "for", "if", "def", "group", "end", "prop", "expect", "use"];
const SIDES: &[(&str, usize, i8)] = &[("left", 0, -1), ("right", 0, 1), ("bottom", 1, -1), ("top", 1, 1), ("front", 2, -1), ("back", 2, 1)];

struct Line { no: usize, toks: Vec<String>, end: usize }
#[derive(Clone)]
struct Def { params: Vec<(String, Option<List>)>, body: (usize, usize), has_parts: bool }

/// A point, or a number as a row of one. A name stands for a list of them; a single point is a list of one.
type Row = Vec<f64>;
type List = Vec<Row>;

struct Exec<'a> {
    lines: &'a [Line],
    /// Lines inside the block that starts at the current statement.
    body: (usize, usize),
    vars: Vec<HashMap<String, f64>>,
    /// Points and lists with the depth of their scope in `vars`; a name is never both in the same scope.
    lists: Vec<(usize, String, std::sync::Arc<List>)>,
    defs: HashMap<String, Def>,
    /// Solids being built by def bodies; empty = working on the last part.
    stack: Vec<Option<Solid>>,
    out: Output,
    steps: usize,
    depth: usize,
    line: usize,
    /// The file of the statement outside any def that runs now.
    file: usize,
    src: &'a str,
    ahead: &'a Ahead,
    /// A helper only builds shapes that nobody has started; everything else it passes over.
    helper: bool,
    /// Shapes met in this piece that can be built apart from the rest, the same count in every run.
    met: usize,
    /// Something here depended on a finished part, which a helper does not have.
    blind: bool,
    halt: bool,
    old: &'a [Chunk],
    force: &'a [usize],
    /// Where pieces start.
    starts: Vec<usize>,
    /// A known piece: only its names, colours and numbers are worked out again.
    skip: bool,
    /// Something needs the solid of this piece after all.
    need: Option<usize>,
    /// The same remark came from two pieces.
    clash: bool,
    trace: bool,
    /// Failed statements of the part, group or def being built, and how many of them would have given it material.
    fails: usize,
    gaps: usize,
    /// Parts, defs and variables that a failed statement would have made.
    lost: Vec<String>,
    /// Work around surfaces that run through themselves or just barely meet.
    mend: bool,
    /// Look for the statement that spoils this part, checking up to so many triangles.
    watch: Option<&'a str>,
    checks: usize,
}

/// Shapes built ahead of time by helper threads. A shape that needs no part gives the same solid whoever builds
/// it, so the real run just picks it up. Anything that went wrong is left to the real run. A shape goes by its
/// piece of the script and its number in there, which stay the same when other pieces are skipped.
#[derive(Default)]
pub struct Ahead { slots: std::sync::Mutex<HashMap<(usize, usize), std::sync::Arc<Slot>>>, stop: std::sync::atomic::AtomicBool }
#[derive(Default)]
struct Slot { taken: std::sync::atomic::AtomicBool, done: std::sync::OnceLock<Option<Early>> }
struct Early { s: Solid, through: bool, warnings: Vec<(usize, String)>, steps: usize }

type Said = (usize, Result<String, String>);

fn run_steps(s: &Option<Solid>, steps: &[Step]) -> (Option<Solid>, Vec<Said>) {
    let (mut s, mut said) = (s.clone(), vec![]);
    for step in steps {
        let mut warnings = vec![];
        match step.run(s.as_ref().unwrap(), &mut warnings) { Ok(r) => s = Some(r), Err(e) => said.push((step.line, Err(if step.after_gap { QUIET.into() } else { e }))) }
        said.extend(warnings.into_iter().map(|w| (step.line, Ok(w))));
    }
    (s, said)
}

impl Step {
    /// Every boolean must visibly do something, or it is an error.
    fn run(&self, old: &Solid, warnings: &mut Vec<String>) -> R<Solid> {
        let Step { op, s, through, what, mend, .. } = self;
        let both = mend.then(|| sh::snapped(vec![old.clone(), s.clone()]));
        let (old, s) = both.as_ref().map_or((old, s), |b| (&b[0], &b[1]));
        let r = match *op { "add" => old.union(s), "cut" => old.difference(s), _ => old.intersection(s) };
        let (was, now) = (old.volume(), r.volume());
        let tiny = 1e-6 * was.min(s.volume());
        let boxes = || format!("{what} spans {}, the part spans {}", span(s), span(old));
        if r.is_empty() && r.status() == manifold_rust::types::Error::NoError {
            return Err(if *op == "cut" { format!("cut removes the whole part: {}", boxes()) } else { format!("keep leaves nothing: {}", boxes()) });
        }
        let r = ok(r, op)?;
        match *op {
            "cut" if was - now <= tiny => return Err(format!("cut removes nothing: {}", boxes())),
            "keep" if was - now <= tiny => warnings.push(format!("keep changes nothing: {}", boxes())),
            "add" if now - was <= tiny => warnings.push(format!("add is fully inside the part and changes nothing: {}", boxes())),
            _ => {}
        }
        if *op == "cut" {
            if *through {
                let (a, b) = (genus(old), genus(&r));
                if b <= a { return Err(format!("cut ... through made no new hole ({a} before, {b} after): {}", boxes())); }
            }
            // A hollow inside is a body of its own, turned inside out; it is not a loose piece.
            let pieces = |s: &Solid| s.decompose().into_iter().filter(|p| sh::signed(p) > 0.0).collect::<Vec<_>>();
            let (a, b) = (pieces(old).len(), pieces(&r));
            if let Some(p) = b.iter().filter(|_| b.len() > a).min_by(|p, q| p.volume().total_cmp(&q.volume())) {
                warnings.push(format!("cut splits the part into {} loose pieces (was {a}); the smallest spans {}", b.len(), span(p)));
            }
        }
        Ok(r)
    }
}

/// Errors that only follow from an earlier one are passed as "" and not shown.
const QUIET: &str = "";

pub fn run(src: &str, params: &[(String, f64)]) -> Output { run_with(src, params, &[]) }

/// The same, leaving out the parts whose result `old` already holds.
pub fn run_with(src: &str, params: &[(String, f64)], old: &[Chunk]) -> Output { run_edited(src, params, old, &[]) }

/// The same without any shortcut, remembering which statement made what.
pub fn trace(src: &str, params: &[(String, f64)], early: &Ahead) -> Output { attempt(src, params, &[], &[], &[], Some(early), false, None).0 }

/// The same as `run_with`, as if the script had been changed.
pub fn run_edited(src: &str, params: &[(String, f64)], old: &[Chunk], edits: &[Edit]) -> Output { run_how(src, params, old, edits, false, None) }

/// Slower and more careful, for parts that failed their check: see `unfold` and `snapped`.
pub fn mend(src: &str, params: &[(String, f64)], old: &[Chunk], edits: &[Edit]) -> Output { run_how(src, params, old, edits, true, None) }

/// The line that spoils a part which even `mend` could not save, and what to do about it.
pub fn blame(src: &str, params: &[(String, f64)], old: &[Chunk], part: &str) -> Option<(usize, String)> { run_how(src, params, old, &[], true, Some(part)).fault }

fn run_how(src: &str, params: &[(String, f64)], old: &[Chunk], edits: &[Edit], mend: bool, watch: Option<&str>) -> Output {
    let mut force = vec![];
    for round in 0..4 {
        let (out, need, clash) = attempt(src, params, if round < 3 { old } else { &[] }, &force, edits, None, mend, watch);
        match need { _ if clash => return attempt(src, params, &[], &[], edits, None, mend, watch).0, Some(k) => force.push(k), None => return out }
    }
    unreachable!()
}

/// Words of a statement that could be names of variables or defs.
fn words(t: &str) -> impl Iterator<Item = &str> {
    t.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).flat_map(|w| [w, w.trim_start_matches(|c: char| c.is_ascii_digit())]).filter(|w| !w.is_empty())
}

/// Where the script starts something that makes parts of its own. A block that may first do something to the part
/// before it (`for i 0..4` with a shape above its `part`) belongs to that part's piece: neither is known without the other.
fn starts(lines: &[Line]) -> Vec<usize> {
    let mut makes: Vec<&str> = vec!["part"];
    // Defs that make parts, and whether they begin with one.
    let mut clean: HashMap<&str, bool> = HashMap::new();
    fn opens(lines: &[Line], from: usize, to: usize, clean: &HashMap<&str, bool>) -> Option<bool> {
        let mut i = from;
        while i < to {
            let l = &lines[i];
            let w = if l.toks[0] == "add" { l.toks.get(1).map_or("", |w| w) } else { l.toks[0].as_str() };
            let me = l.toks.iter().any(|t| words(t).any(|w| w == "me"));
            match w {
                "part" => return Some(!me),
                "let" | "def" | "prop" if !me || w == "def" => {}
                "expect" if crate::rules::is(&l.toks) => {}
                // It may run zero times, so what follows counts too.
                "for" | "if" if !me => if opens(lines, i + 1, l.end, clean) == Some(false) { return Some(false) },
                w => return Some(!me && clean.get(w) == Some(&true)),
            }
            i = l.end + 1;
        }
        None
    }
    let (mut out, mut i) = (vec![], 0);
    while i < lines.len() {
        let l = &lines[i];
        let has = |r: &[Line]| r.iter().any(|l| makes.contains(&l.toks[0].as_str()) || l.toks[0] == "add" && l.toks.get(1).is_some_and(|w| makes.contains(&w.as_str())));
        match l.toks[0].as_str() {
            "def" => if has(&lines[i + 1..l.end]) { if let Some(n) = l.toks.get(1) {
                clean.insert(n, opens(lines, i + 1, l.end, &clean) == Some(true));
                makes.push(n);
            } },
            "for" | "if" => if has(&lines[i + 1..l.end]) && opens(lines, i, l.end + 1, &clean) != Some(false) { out.push(i) },
            "add" if l.toks.get(1).is_some_and(|w| makes.contains(&w.as_str())) => if opens(lines, i, i + 1, &clean) == Some(true) { out.push(i) },
            w => if makes.contains(&w) && opens(lines, i, i + 1, &clean) == Some(true) { out.push(i) },
        }
        i = l.end + 1;
    }
    out
}

/// How to point at statement `i`: its line, and its first words if others follow it there.
fn place(src: &str, lines: &[Line], i: usize) -> String {
    let l = &lines[i];
    if lines.get(i + 1).is_none_or(|n| n.no != l.no) || lines.get(l.end + 1).is_none_or(|n| n.no != l.no) { return at(src, l.no); }
    format!("`{}` in {}", l.toks[..l.toks.len().min(4)].join(" "), at(src, l.no))
}

fn edit(lines: &mut Vec<Line>, edits: &[Edit]) {
    let mut edits: Vec<&Edit> = edits.iter().collect();
    // From the back, so that the places of the others stay right; words go before lines.
    edits.sort_by_key(|e| (e.own_line, std::cmp::Reverse(e.at)));
    for e in edits {
        let toks = e.words.split(' ').map(String::from);
        if !e.own_line { lines[e.at].toks.extend(toks); continue; }
        for l in lines.iter_mut() { if l.end >= e.at { l.end += 1; } }
        let no = lines[e.at - 1].no;
        lines.insert(e.at, Line { no, toks: toks.collect(), end: e.at });
    }
}

fn attempt(src: &str, params: &[(String, f64)], old: &[Chunk], force: &[usize], edits: &[Edit], trace: Option<&Ahead>, mend: bool, watch: Option<&str>) -> (Output, Option<usize>, bool) {
    let mut out = Output { name: "Prop".into(), ..Default::default() };
    let mut lines = match split(src, &mut out.uses) { Ok(l) => l, Err(e) => { out.errors.push(e); return (out, None, false); } };
    edit(&mut lines, edits);
    let ahead = Ahead::default();
    if let Some(e) = trace { *ahead.slots.lock().unwrap() = e.slots.lock().unwrap().clone(); }
    let exec = |helper: bool, out: Output| {
        let mut ex = Exec {
            lines: &lines, body: (0, 0), vars: vec![params.iter().cloned().collect()], lists: vec![], defs: HashMap::new(), stack: vec![],
            out, steps: 0, depth: 0, line: 0, file: 0, src, ahead: &ahead, helper, met: 0, blind: false, halt: false,
            old, force, starts: starts(&lines), skip: false, need: None, clash: false, trace: trace.is_some() && !helper, fails: 0, gaps: 0, lost: vec![], mend, watch, checks: 1_000_000,
        };
        // Values passed on the command line win over `let`.
        ex.vars.push(HashMap::new());
        ex.walk();
        ex
    };
    let mut ex = std::thread::scope(|s| {
        let n = std::thread::available_parallelism().map_or(4, |n| n.get());
        for _ in 1..if watch.is_some() { 1 } else { n } { s.spawn(|| { exec(true, Output::default()); }); }
        let ex = exec(false, out);
        ahead.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        ex
    });
    if ex.need.is_some() { return (ex.out, ex.need, false); }
    // Only finished ones: nobody will ever finish the others.
    ahead.slots.lock().unwrap().retain(|_, s| matches!(s.done.get(), Some(Some(_))));
    let steps: Vec<_> = ex.out.parts.iter_mut().map(|p| (p.solid.clone(), std::mem::take(&mut p.wait))).collect();
    let done = crate::app::parallel(&steps, |(s, w)| if w.is_empty() { (s.clone(), vec![]) } else { run_steps(s, w) });
    for (k, d) in done.into_iter().enumerate() { ex.settled(k, d); }
    if ex.steps > 200_000 && ex.out.errors.is_empty() { return (ex.out, None, true); }
    ex.out.errors.sort_by_key(|e| e.0);
    ex.out.warnings.sort_by_key(|e| e.0);
    // The same remark about many copies is one remark.
    let mut told: Vec<(usize, String, usize)> = vec![];
    for (l, w) in std::mem::take(&mut ex.out.warnings) {
        let same = |a: &str, b: &str| a.split(": ").next() == b.split(": ").next();
        match told.iter_mut().find(|t| t.0 == l && same(&t.1, &w)) { Some(t) => t.2 += 1, None => told.push((l, w, 1)) }
    }
    ex.out.warnings = told.into_iter().map(|(l, w, n)| (l, if n > 1 { format!("{n} times: {w}") } else { w })).collect();
    for i in 0..ex.out.parts.len() {
        if ex.out.parts[i].solid.is_none() && ex.out.parts[i].known.is_none() {
            let (l, n) = (ex.out.parts[i].line, ex.out.parts[i].name.clone());
            if ex.out.errors.is_empty() { ex.out.errors.push((l, format!("part {n} is empty; add a shape under it"))); }
        }
    }
    if ex.out.parts.is_empty() && ex.out.errors.is_empty() {
        ex.out.errors.push((1, "nothing to build; start with: part Name color".into()));
    }
    let (mut out, clash) = (ex.out, ex.clash && !old.is_empty());
    out.early = ahead;
    (out, None, clash)
}

/// Line numbers carry the number of their file above these bits; the main file is 0.
const FILE: usize = 32;
/// Between the files in a text that `gather` put together.
const NEXT: &str = "\n\x01";
/// One file of such a text. `key`: its path as the `use` gives it; `name`: its real one, which tells whether two are the same.
#[derive(Clone, Copy, Default)]
struct File<'a> { key: &'a str, name: &'a str, wrong: &'a str, text: &'a str }

fn files(src: &str) -> impl Iterator<Item = File<'_>> {
    src.split(NEXT).enumerate().map(|(k, s)| {
        if k == 0 { return File { text: s, ..Default::default() }; }
        let (head, text) = s.split_once('\n').unwrap_or((s, ""));
        let mut h = head.split('\x01');
        let mut h = || h.next().unwrap_or("");
        File { key: h(), name: h(), wrong: h(), text }
    })
}
/// How to call a line: `line 12`, or `walls.carve line 12` in a used file.
pub fn at(src: &str, no: usize) -> String {
    let line = no & ((1 << FILE) - 1);
    match no >> FILE { 0 => format!("line {line}"), k => format!("{} line {line}", files(src).nth(k).unwrap_or_default().name) }
}
/// Where `path` in file `from` leads, seen from the main file's folder; None if out of it.
fn within(from: &str, path: &str) -> Option<String> {
    if path.starts_with('/') || path.contains(['\\', ':']) { return None; }
    let mut to: Vec<&str> = from.split('/').collect();
    to.pop();
    for p in path.split('/') { match p { "" | "." => {} ".." => { to.pop()?; } p => to.push(p) } }
    Some(to.join("/"))
}
/// The script with every file it uses behind it, as one text: that is what is built, and what the cache goes by.
pub fn gather(input: &str, src: String) -> String {
    let real = |p: &std::path::Path| std::fs::canonicalize(p).ok();
    let main = real(input.as_ref()).filter(|_| input != "-");
    let dir = main.as_ref().and_then(|_| std::path::Path::new(input).parent()).filter(|d| !d.as_os_str().is_empty()).unwrap_or(".".as_ref());
    let root = real(dir).unwrap_or_default();
    let clean = |s: &str| s.replace('\x01', "\x02");
    let fetch = |key: &str| -> R<(String, String)> {
        let carve = |p: &std::path::Path| p.extension().is_some_and(|e| e == "carve");
        if !carve(key.as_ref()) { return Err("it takes a .carve file, e.g. use walls.carve".into()); }
        let p = real(&root.join(key)).filter(|p| p.is_file()).ok_or("no such file; the path starts at the folder of the file that uses it")?;
        if Some(&p) == main.as_ref() { return Ok(Default::default()); }
        let Some(name) = p.strip_prefix(&root).ok().filter(|_| carve(&p)) else { return Err(OUTSIDE.into()) };
        let text = std::fs::read(&p).map_err(|e| e.to_string()).and_then(|b| String::from_utf8(b).map_err(|_| "it is not text".into()))?;
        Ok((name.to_string_lossy().replace('\\', "/"), clean(&text)))
    };
    let mut all = clean(&src);
    let mut keys: Vec<String> = vec![];
    // Name and text of each file, for the ones that it uses in turn.
    let (mut names, mut texts, mut k) = (vec![String::new()], vec![all.clone()], 0);
    while k < texts.len() {
        let (from, text) = (names[k].clone(), std::mem::take(&mut texts[k]));
        k += 1;
        // This may find a `use` inside a comment too, which `split` then never asks for.
        for s in text.split(['\n', '#', ';']) {
            let mut w = s.split_whitespace();
            if w.next() != Some("use") { continue; }
            let Some(key) = w.next().and_then(|w| within(&from, w)) else { continue };
            if keys.contains(&key) { continue; }
            let (name, wrong, text) = match fetch(&key) { Ok((n, t)) => (n, String::new(), t), Err(e) => (String::new(), e, String::new()) };
            for s in [NEXT, &key, "\x01", &name, "\x01", &wrong, "\n"] { all += s; }
            // The same file by another path: once is enough.
            if !names.contains(&name) { all += &text; names.push(name); texts.push(text); }
            keys.push(key);
        }
    }
    all
}
const OUTSIDE: &str = "only files in the main file's folder and below can be used";

fn split(src: &str, uses: &mut Vec<(usize, usize)>) -> Result<Vec<Line>, (usize, String)> {
    let mut lines = vec![];
    split_file(&files(src).collect::<Vec<_>>(), &mut vec![0], uses, &mut lines)?;
    Ok(lines)
}
/// `path`: the files being read, each used by the one before.
fn split_file(files: &[File], path: &mut Vec<usize>, uses: &mut Vec<(usize, usize)>, lines: &mut Vec<Line>) -> Result<(), (usize, String)> {
    let me = path[path.len() - 1];
    let mut open: Vec<usize> = vec![];
    let mut carry: Option<(usize, String)> = None;
    for (i, raw) in files[me].text.lines().enumerate() {
        let (no, text) = match carry.take() { Some((n, t)) => (n, t + " " + raw), None => (me << FILE | (i + 1), raw.to_string()) };
        // '#' starts a comment unless it is a colour like #aabbcc.
        let b = text.as_bytes();
        let hex = |j: usize| j > 0 && b.len() >= j + 7 && b[j + 1..j + 7].iter().all(|c| c.is_ascii_hexdigit())
            && b.get(j + 7).is_none_or(|c| !c.is_ascii_alphanumeric());
        // `part Name #ffe2a066` is a colour gone wrong, not a remark that hides the rest of the line.
        let typo = |j: usize| text[..j].split_whitespace().collect::<Vec<_>>().first() == Some(&"part") && text[..j].split_whitespace().count() == 2
            && (3..=8).contains(&text[j + 1..].split_whitespace().next().unwrap_or("").len()) && !text[j + 1..].starts_with(' ')
            && text[j + 1..].split_whitespace().next().unwrap().bytes().all(|c| c.is_ascii_hexdigit());
        let cut = (0..b.len()).find(|&j| b[j] == b'#' && !hex(j) && !typo(j)).unwrap_or(b.len());
        let text = text[..cut].trim_end();
        if let Some(t) = text.strip_suffix('\\') { carry = Some((no, t.to_string())); continue; }
        for stmt in text.split(';') {
            let toks = tokens(stmt).map_err(|e| (no, e))?;
            let Some(first) = toks.first() else { continue };
            if first == "use" {
                let [_, file] = &toks[..] else { return Err((no, "use takes one file and nothing else: use walls.carve".into())) };
                let no_use = |e: &str| Err((no, format!("use {file}: {e}")));
                if !open.is_empty() { return no_use("not inside a for, if, def or group; put it on its own line outside"); }
                let Some(key) = within(files[me].name, file) else { return no_use(OUTSIDE) };
                let Some(f) = files[1..].iter().find(|f| f.key == key) else { return no_use("can not be read here; write it as a line of its own") };
                if !f.wrong.is_empty() { return no_use(f.wrong); }
                let k = files.iter().position(|g| g.name == f.name).unwrap();
                if let Some(p) = path.iter().position(|p| *p == k) {
                    path.push(k);
                    let round: Vec<&str> = path[p..].iter().map(|k| if *k == 0 { "the main file" } else { files[*k].name }).collect();
                    return no_use(&format!("files use each other in a circle: {}; put what they share in a file of its own", round.join(" -> ")));
                }
                uses.push((me, k));
                if uses.iter().filter(|u| u.1 == k).count() > 1 { continue; }
                path.push(k);
                split_file(files, path, uses, lines)?;
                path.pop();
                continue;
            }
            // The main file says what the whole is called.
            if me > 0 && first == "prop" { continue; }
            let at = lines.len();
            let first = if ["cut", "keep", "add"].contains(&first.as_str()) { toks.get(1).unwrap_or(first) } else { first };
            match first.as_str() {
                "for" | "def" | "if" | "group" => open.push(at),
                "end" => match open.pop() {
                    Some(o) => {
                        lines[o].end = at;
                        // `end at 0 3 0` places a group as if it stood behind `group`.
                        let group = lines[o].toks[0] == "group" || lines[o].toks.get(1).is_some_and(|t| t == "group");
                        if group { lines[o].toks.extend_from_slice(&toks[1..]); }
                        else if toks.len() > 1 { return Err((no, format!("nothing may follow the end of a {}; remove: {}", lines[o].toks[0], toks[1..].join(" ")))); }
                    }
                    None => return Err((no, "end without a for, if, def or group".into())),
                },
                _ => {}
            }
            lines.push(Line { no, toks, end: at });
        }
    }
    if let Some(o) = open.pop() { return Err((lines[o].no, format!("{} is never closed; add end", lines[o].toks[0]))); }
    Ok(())
}

/// Whitespace-separated; spaces inside brackets do not split.
fn tokens(s: &str) -> R<Vec<String>> {
    let (mut out, mut cur, mut depth, mut gap) = (vec![], String::new(), 0i32, false);
    for c in s.chars() {
        match c { '(' | '{' | '[' => depth += 1, ')' | '}' | ']' => depth -= 1, _ => {} }
        if depth < 0 { return Err("closing bracket without an opening one".into()); }
        if depth > 0 && !c.is_whitespace() && gap && (c.is_ascii_alphanumeric() || c == '_' || c == '.') && cur.ends_with(|c: char| c.is_ascii_alphanumeric() || "_.)]".contains(c)) {
            return Err("two values with only a space between them in brackets; put a comma or a sign there, or name a list first: let a = 1,2,3 4,5,6".into());
        }
        gap = c.is_whitespace();
        if c.is_whitespace() { if depth == 0 { if !cur.is_empty() { out.push(std::mem::take(&mut cur)); } } } else { cur.push(c); }
    }
    if depth != 0 { return Err("bracket is never closed".into()); }
    if !cur.is_empty() { out.push(cur); }
    Ok(out)
}

pub(crate) fn nearest<'b>(word: &str, all: impl Iterator<Item = &'b str>) -> String {
    let dist = |a: &str, b: &str| {
        let (a, b): (Vec<char>, Vec<char>) = (a.to_lowercase().chars().collect(), b.to_lowercase().chars().collect());
        let mut row: Vec<usize> = (0..=b.len()).collect();
        for i in 0..a.len() {
            let mut prev = row[0];
            row[0] = i + 1;
            for j in 0..b.len() {
                let up = row[j + 1];
                row[j + 1] = (prev + (a[i] != b[j]) as usize).min(up + 1).min(row[j] + 1);
                prev = up;
            }
        }
        row[b.len()]
    };
    let alias = match word { "cylinder" => "cyl", "cube" | "block" => "box", "ball" => "sphere", "rotate" => "rot", "translate" => "move",
        "chamfer" | "fillet" => "bevel", "subtract" | "difference" | "diff" => "cut", "intersect" => "keep", "union" => "add",
        "revolve" => "lathe", "sweep" | "tube" => "pipe", "repeat" => "array", "circular" => "ring", "color" => "part", _ => "" };
    if !alias.is_empty() { return format!("; use {alias}"); }
    all.map(|c| (dist(word, c), c)).filter(|(d, c)| *d <= 2 && *d < c.len()).min().map_or(String::new(), |(_, c)| format!("; did you mean {c}?"))
}

/// Which part an unknown name most likely means.
pub fn closest<'b>(word: &str, all: impl Iterator<Item = &'b str>) -> Option<&'b str> {
    let word_low = word.to_lowercase();
    // Letters in a row that both have.
    let shared = |c: &str| {
        let (a, b) = (word_low.as_bytes(), c.to_lowercase());
        let b = b.as_bytes();
        let mut most = 0;
        for i in 0..a.len() { for j in 0..b.len() {
            let mut n = 0;
            while i + n < a.len() && b.get(j + n) == Some(&a[i + n]) { n += 1; }
            most = most.max(n);
        } }
        most
    };
    all.map(|c| (nearest(word, [c].into_iter()).is_empty(), std::cmp::Reverse(shared(c)), c)).filter(|(far, n, _)| !far || n.0 > 2).min().map(|x| x.2)
}

/// Names of the options in a usage line.
fn options(sig: &str) -> impl Iterator<Item = &str> { sig.split(['[', ']', ' ']).filter_map(|w| w.split_once('=').map(|x| x.0)) }

/// Options of a shape may stand anywhere on its line; this brings them back to its sizes. A modifier keeps its own.
fn regroup<'t>(t: &'t [String], own: &[&str]) -> R<std::borrow::Cow<'t, [String]>> {
    let is_mod = |w: &String| MODS.iter().find(|m| m.0 == w);
    let n = t.iter().skip(1).position(|w| is_mod(w).is_some()).map_or(t.len(), |k| k + 1);
    let key = |w: &'t String| w.split_once('=').filter(|(_, v)| !v.starts_with('=')).map(|x| x.0);
    let mut late: Vec<usize> = vec![];
    let mut before: Vec<&(&str, &str)> = vec![];
    for i in n..t.len() {
        if let Some(m) = is_mod(&t[i]) { before.push(m); continue; }
        let Some(k) = key(&t[i]).filter(|k| own.contains(k)) else { continue };
        let has = |m: &&&(&str, &str)| options(m.1).any(|o| o == k);
        if before.last().is_some_and(|m| has(&m)) { continue; }
        if let Some(m) = before.iter().find(has) { return Err(format!("{k}= could be for {} or {}; put it right behind the one you mean", t[0], m.0)); }
        if t[1..n].iter().chain(late.iter().map(|j| &t[*j])).any(|w| key(w) == Some(k)) { return Err(format!("{}: {k} is given twice", t[0])); }
        late.push(i);
    }
    if late.is_empty() { return Ok(t.into()); }
    let rest = (n..t.len()).filter(|i| !late.contains(i));
    Ok((0..n).chain(late.iter().copied()).chain(rest).map(|i| t[i].clone()).collect::<Vec<_>>().into())
}

pub(crate) fn axis(s: &str) -> R<usize> {
    ["x", "y", "z"].iter().position(|a| *a == s).ok_or(format!("axis must be x, y or z, not {s}"))
}

fn color(s: &str) -> R<[u8; 3]> {
    let rgb = |n: u32| [(n >> 16) as u8, (n >> 8) as u8, n as u8];
    if let Some(h) = s.strip_prefix('#') {
        if h.len() == 6 { if let Ok(n) = u32::from_str_radix(h, 16) { return Ok(rgb(n)); } }
        return Err(format!("colour {s} must look like #c4281c; for see-through add alpha=0.4"));
    }
    COLORS.iter().find(|(n, _)| *n == s).map(|(_, c)| rgb(*c)).ok_or_else(||
        format!("unknown colour {s}{}; use #rrggbb or one of: {}", nearest(s, COLORS.iter().map(|c| c.0)),
            COLORS.iter().map(|c| c.0).collect::<Vec<_>>().join(" ")))
}

/// Positional numbers, points and key=value options of one shape or modifier. `all`: what each word gave, in order.
struct Args { name: String, sig: String, nums: Vec<f64>, words: Vec<String>, pts: Vec<Row>, all: Vec<List>, opts: Vec<(String, String, bool)> }

impl Args {
    fn fail<T>(&self, e: impl AsRef<str>) -> R<T> { Err(format!("{}: {}. Usage: {} {}", self.name, e.as_ref(), self.name, self.sig)) }
    fn count(&self, n: usize) -> R<()> {
        if self.nums.len() < n && !self.pts.is_empty() { return self.fail(format!("needs {n} number{}, but got a point; take P.x, P.y or P.z of a point P", if n == 1 { "" } else { "s" })); }
        if self.nums.len() != n { return self.fail(format!("needs {n} number{}, got {}", if n == 1 { "" } else { "s" }, self.nums.len())); }
        Ok(())
    }
    fn positive(&self) -> R<()> {
        match self.nums.iter().find(|x| **x <= 0.0) { Some(x) => self.fail(format!("sizes must be above 0, got {x}")), None => Ok(()) }
    }
    fn word(&mut self, key: &str) -> Option<String> {
        self.opts.iter_mut().find(|o| o.0 == key).map(|o| { o.2 = true; o.1.clone() })
    }
    fn dims<const N: usize>(&self) -> R<Vec<[f64; N]>> {
        self.pts.iter().map(|p| p.as_slice().try_into().or_else(|_| self.fail(format!("points need {N} coordinates")))).collect()
    }
}

impl Exec<'_> {
    fn err(&mut self, e: String) {
        if e != QUIET && self.out.errors.len() < 12 && !self.out.errors.contains(&(self.line, e.clone())) { self.out.errors.push((self.line, e)); }
    }
    /// Run the whole script, piece by piece.
    fn walk(&mut self) {
        let mut from = 0;
        for k in 0..=self.starts.len() {
            let to = self.starts.get(k).copied().unwrap_or(self.lines.len());
            let (steps, parts) = (self.steps, self.out.parts.len());
            self.met = 0;
            self.block(from, to);
            if self.need.is_some() || self.halt { return; }
            if let Some(p) = self.out.pieces.last_mut() {
                match p.hit { Some(h) => self.steps = steps + self.old[h].steps, None => p.steps = self.steps - steps }
                if let Some(h) = p.hit {
                    let c = &self.old[h];
                    let new = &mut self.out.parts[parts..];
                    if c.parts.len() != new.len() { self.need = Some(k - 1); return; }
                    for (b, g) in new.iter_mut().zip(&c.parts) { b.known = Some(g.clone()); }
                    for (l, w) in &c.warnings { self.line = *l; self.warn(w.clone()); }
                }
                // `if` or `for` that made nothing: what follows went to an earlier part.
                if self.out.parts.len() == parts { self.forget(); }
            }
            self.skip = false;
            if k < self.starts.len() { let p = self.piece(k, to); self.skip = p.hit.is_some(); self.out.pieces.push(p); }
            from = to;
        }
    }
    /// Pieces got mixed up, so none of them can be told apart well enough to reuse.
    fn forget(&mut self) { self.clash = true; for p in &mut self.out.pieces { p.key = None; } }

    /// Everything a stretch of the script can depend on, as one number: its own statements, the defs and
    /// variables whose names occur in it (and in those defs), and the earlier parts it mentions.
    fn piece(&mut self, k: usize, from: usize) -> Piece {
        let lines = self.lines;
        let to = self.starts.get(k + 1).copied().unwrap_or(lines.len());
        let mut p = Piece::default();
        let (mut h, mut at) = (crate::cache::Hash::new(), crate::cache::Hash::new());
        let (mut todo, mut used, mut text) = (vec![(from, to)], std::collections::BTreeSet::new(), String::new());
        let (mut inner, mut outer) = (vec![], vec![]);
        while let Some((a, b)) = todo.pop() {
            h.u((b - a) as u64);
            // Inside a def or group nothing runs when the piece is known, so nothing there may matter outside.
            let mut shut = if a == from { 0 } else { usize::MAX };
            for (i, l) in lines[a..b].iter().enumerate() {
                if l.toks[..l.toks.len().min(2)].iter().any(|t| t == "group") { shut = shut.max(a + l.end - a); }
                match l.toks[0].as_str() {
                    "prop" => return p,
                    "let" => { let s = l.toks[1..].concat(); let n = s.split('=').next().unwrap_or("").to_string(); if a + i < shut { inner.push(n) } else { outer.push(n) } }
                    _ => {}
                }
                at.u(l.no as u64);
                // Rules are read again every time, unless nothing runs where they stand.
                if crate::rules::is(&l.toks) { if a + i < shut { continue; } return p; }
                let head = l.toks[0] == "part";
                // `me` in a number would need the half-built solid.
                if ["let", "if", "for", "part"].contains(&l.toks[0].as_str()) && l.toks.iter().any(|t| t.contains("me.")) { return p; }
                for (i, t) in l.toks.iter().enumerate() {
                    // Colour and the like are read again every time; they do not change the shape.
                    if head && i > 1 && (!t.contains('=') || ["color=", "mat=", "alpha=", "shade=", "stud="].iter().any(|o| t.starts_with(o))) { continue; }
                    h.bytes(t.as_bytes());
                    text += t;
                    text.push(' ');
                    for w in words(t) { used.insert(w.to_string()); }
                }
                h.u(u64::MAX);
            }
            for (n, d) in &self.defs {
                if used.contains(n) && used.insert(format!("def {n}")) { todo.push(d.body); }
            }
            // One at a time in a fixed order, as the map has none.
            todo.sort();
        }
        if inner.iter().any(|n| outer.contains(n) || self.vars[1].contains_key(n) || self.lists.iter().any(|l| l.0 == 1 && l.1 == *n)) { return p; }
        for n in &used {
            if let Some(n) = n.strip_prefix("def ") {
                h.bytes(n.as_bytes());
                for (n, v) in &self.defs[n].params { h.bytes(n.as_bytes()); h.u(v.is_some() as u64); hash_list(&mut h, v.iter().flatten()); }
            }
            for (i, m) in self.vars.iter().enumerate() { if let Some(v) = m.get(n) { h.u(i as u64); h.bytes(n.as_bytes()); h.u(v.to_bits()); } }
            // A scope number no variable has, so that a point is never taken for one.
            for l in self.lists.iter().filter(|l| l.1 == *n) { h.u(!(l.0 as u64)); h.bytes(n.as_bytes()); hash_list(&mut h, l.2.iter()); }
        }
        for (i, b) in self.out.parts.iter().enumerate() {
            // `WindowTrim` does not mention a part `Trim`; a name that is no plain word may stand anywhere.
            let plain = b.name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_');
            if !text.contains('{') && !(if plain { used.contains(&b.name) } else { text.contains(&b.name) }) { continue; }
            let Some(key) = self.out.pieces[b.chunk].key else { return p };
            h.bytes(b.name.as_bytes()); h.u(i as u64); h.bytes(&key.to_le_bytes());
        }
        (p.key, p.lines) = (Some(h.done()), at.done());
        if !self.force.contains(&k) { p.hit = self.old.iter().position(|c| Some(c.key) == p.key && (c.warnings.is_empty() || c.lines == p.lines)); }
        p
    }

    /// Bounds of part k, also when only its result is known.
    fn extent(&mut self, k: usize) -> Option<(Vec3, Vec3)> {
        if let Some(b) = self.out.parts[k].known.as_ref().map(|g| g.bounds) { return Some((v(b[0], b[1], b[2]), v(b[3], b[4], b[5]))); }
        if self.skip && self.out.parts[k].chunk + 1 == self.out.pieces.len() { self.need = Some(self.out.parts[k].chunk); return None; }
        self.settle(k);
        self.out.parts[k].solid.as_ref().map(bounds)
    }

    fn warn(&mut self, e: String) {
        let k = self.out.pieces.len().wrapping_sub(1);
        self.warn_in(k, e);
    }
    fn warn_in(&mut self, k: usize, e: String) {
        if self.out.warnings.iter().any(|w| w.1 == e) && !self.out.pieces.get(k).is_some_and(|p| p.warnings.iter().any(|w| w.1 == e)) { self.forget(); }
        if let Some(p) = self.out.pieces.get_mut(k) { if !p.warnings.iter().any(|w| w.1 == e) { p.warnings.push((self.line, e.clone())); } }
        self.say(e);
    }
    fn say(&mut self, e: String) { if !self.out.warnings.iter().any(|w| w.1 == e) { self.out.warnings.push((self.line, e)); } }

    fn block(&mut self, from: usize, to: usize) {
        let mut i = from;
        while i < to && !self.halt {
            if self.helper && self.ahead.stop.load(std::sync::atomic::Ordering::Relaxed) { self.halt = true; return; }
            self.steps += 1;
            if self.need.is_some() { return; }
            if self.steps > 200_000 { if self.steps == 200_001 { self.err("script runs too long (over 200,000 steps)".into()); } return; }
            self.line = self.lines[i].no;
            if self.depth == 0 { self.file = self.line >> FILE; }
            let end = self.lines[i].end;
            let r = self.statement(i, end);
            // What a helper can not know might steer the rest of the script, so it stops there.
            if self.helper && self.stack.is_empty() {
                if self.blind && ["let", "if", "for", "def", "part"].contains(&self.lines[i].toks[0].as_str()) { self.halt = true; }
                self.blind = false;
            }
            if let Err(e) = r { self.err(e); self.missed(i); }
            i = end + 1;
        }
    }

    /// Statement `i` failed: remember what will be missing, so that nobody is told about that as well.
    fn missed(&mut self, i: usize) {
        if self.out.errors.is_empty() { return; }
        let l = &self.lines[i];
        match l.toks[0].as_str() {
            "expect" | "let" | "prop" | "part" | "def" => {}
            "cut" | "keep" => self.fails += 1,
            _ => { self.fails += 1; self.gaps += 1; }
        }
        let body = self.defs.get(&l.toks[0]).filter(|d| d.has_parts).map_or((i, l.end + 1), |d| d.body);
        for l in &self.lines[body.0..body.1.max(body.0)] {
            if !["part", "def", "let"].contains(&l.toks[0].as_str()) { continue; }
            if let Some(n) = l.toks.get(1) { self.lost.push(n.split('=').next().unwrap().into()); }
        }
    }
    fn is_lost(&self, w: &str) -> bool {
        self.lost.iter().any(|n| match n.split_once('{') { Some((a, _)) => !a.is_empty() && w.starts_with(a), None => n == w })
    }
    /// What to say of a part without a shape; nothing if an error before it may be why.
    fn shapeless(&self, what: String) -> String { if self.out.errors.is_empty() { what } else { QUIET.into() } }

    fn statement(&mut self, i: usize, end: usize) -> R<()> {
        let lines = self.lines;
        let t = &lines[i].toks;
        self.body = (i + 1, end);
        match t[0].as_str() {
            "end" => Ok(()),
            "prop" => {
                self.out.name = t.get(1).ok_or("prop needs a name")?.clone();
                for a in &t[2..] {
                    match a.split_once('=') {
                        Some(("shade", e)) => self.out.shade = Some(self.shade(e)?),
                        Some(("stud", e)) => self.out.stud = Some(self.stud(e)?),
                        Some(("tris", e)) => self.out.tris = Some(self.eval(e)?.max(4.0) as usize),
                        _ => return Err(format!("unknown option {a}; prop takes a name, shade= stud= tris=")),
                    }
                }
                Ok(())
            }
            "let" => {
                let s = t[1..].join(" ");
                let Some((name, e)) = s.split_once('=') else { return Err("let looks like: let w = 4   or   let A = 1,2,3".into()) };
                let name = name.trim();
                if !ident(name) { return Err(format!("{name} is not a usable name")); }
                let val = if let Some(v) = self.vars[0].get(name) { Ok(vec![vec![*v]]) } else { self.value(e) };
                // A failed let still defines the name, so it is reported once, not at every use.
                let (keep, r) = match val { Ok(l) => (l, Ok(())), Err(e) => (vec![vec![f64::NAN]], Err(e)) };
                // Update an outer variable (loop accumulators), else define here.
                let depth = self.scope(name).unwrap_or(self.vars.len() - 1);
                self.set(depth, name, keep);
                r
            }
            "if" => {
                if self.eval(&t[1..].concat())? != 0.0 { self.block(i + 1, end); }
                Ok(())
            }
            "for" => {
                let name = t.get(1).filter(|n| ident(n)).ok_or("for looks like: for i 0..6   or   for s -1 1")?.clone();
                let vals: List = match &t[2..] {
                    [r] if range(r).is_some() => {
                        let (a, b) = range(r).unwrap();
                        let (a, b) = (self.eval(a)?, self.eval(b)?);
                        (0..(b - a).ceil().max(0.0) as usize).map(|k| vec![a + k as f64]).collect()
                    }
                    [r, by, n] if by == "by" && range(r).is_some() => {
                        let (a, b) = range(r).unwrap();
                        let (a, b, n) = (self.eval(a)?, self.eval(b)?, self.eval(n)?);
                        if n <= 0.0 { return Err("by must be above 0".into()); }
                        (0..((b - a) / n - 1e-9).ceil().clamp(0.0, 200_000.0) as usize).map(|k| vec![a + k as f64 * n]).collect()
                    }
                    l if l.len() > 1 || l.iter().any(|w| w.contains(',') || words(w).any(|n| self.list(n).is_some())) =>
                        l.iter().map(|e| self.rows(e)).collect::<R<Vec<_>>>()?.concat(),
                    // A name that does not exist says so itself.
                    [w] if ident(w) => { self.eval(w)?; return Err(format!("{w} is one number; for needs a range 0..{w} or a list")); }
                    _ => return Err("for needs a range 0..6 (6 not included), 0..90 by 15, or a list -1 1".into()),
                };
                for x in vals {
                    self.vars.push(HashMap::new());
                    self.set(self.vars.len() - 1, &name, vec![x]);
                    self.block(i + 1, end);
                    self.leave(self.vars.len() - 1);
                    if self.steps > 200_000 { break; }
                }
                Ok(())
            }
            "def" => {
                let name = t.get(1).ok_or("def needs a name")?.clone();
                if !ident(&name) || SHAPES.iter().chain(MODS).any(|s| s.0 == name) || STATEMENTS.contains(&name.as_str()) {
                    return Err(format!("{name} is already taken or not a usable name"));
                }
                let mut params = vec![];
                for p in &t[2..] {
                    params.push(match p.split_once('=') { Some((n, d)) => (n.to_string(), Some(self.rows(d)?)), None => (p.clone(), None) });
                }
                let has_parts = lines[i + 1..end].iter().any(|l| l.toks[0] == "part"
                    || self.defs.get(&l.toks[0]).is_some_and(|d| d.has_parts));
                self.defs.insert(name, Def { params, body: (i + 1, end), has_parts });
                Ok(())
            }
            "part" => {
                if !self.stack.is_empty() { return Err("part can not start inside a shape def".into()); }
                let name = self.interp(t.get(1).ok_or("part needs a name, e.g. part Body red")?)?;
                let mut p = Built { name, color: [163, 162, 165], pivot: Pivot::Center, crease: 37.0, mat: "plastic", stud: None, alpha: None, shade: None,
                    max_tris: crate::check::MAX_TRIS, line: self.line, file: self.file, solid: None, wait: vec![],
                    chunk: self.out.pieces.len() - 1, known: None };
                let mut bad = None;
                if let Some(q) = self.out.parts.iter().find(|q| q.name == p.name) {
                    bad = Some(if q.line >> FILE != p.line >> FILE { format!("part {} is already in {}; rename one of them", p.name, at(self.src, q.line)) } else { format!("part {} already exists; in a loop name it like part {}{{i}}", p.name, p.name) });
                }
                for a in &t[2..] {
                    let r = match a.split_once('=') {
                        None => color(a).map(|c| p.color = c),
                        Some(("color", c)) => color(c).map(|c| p.color = c),
                        Some(("crease", e)) => self.eval(e).map(|x| p.crease = x as f32),
                        Some(("tris", e)) => self.eval(e).map(|x| p.max_tris = (x.max(4.0) as usize).min(crate::check::MAX_TRIS)),
                        Some(("shade", e)) => self.shade(e).map(|x| p.shade = Some(x)),
                        Some(("stud", e)) => self.stud(e).map(|x| p.stud = Some(x)),
                        Some(("alpha", e)) => match self.eval(e) {
                            Ok(x) if (0.0..=1.0).contains(&x) => { p.alpha = Some(x as f32); Ok(()) }
                            Ok(x) => Err(format!("alpha is 0 (invisible) to 1 (solid), not {}", num(x))),
                            Err(e) => Err(e),
                        },
                        Some(("mat", w)) => crate::mesh::MATERIALS.iter().find(|m| m.0 == w).map(|m| p.mat = m.0).ok_or_else(||
                            format!("unknown material {w}{}; have {}", nearest(w, crate::mesh::MATERIALS.iter().map(|m| m.0)),
                                crate::mesh::MATERIALS.iter().map(|m| m.0).collect::<Vec<_>>().join(" "))),
                        Some(("pivot", w)) => self.pivot(w).map(|x| p.pivot = x),
                        Some((k, _)) => Err(format!("unknown option {k}{}; part takes a colour, mat= stud= alpha= shade= pivot= crease= tris=",
                            nearest(k, ["pivot", "crease", "tris", "color", "mat", "alpha", "shade", "stud"].into_iter()))),
                    };
                    if let Err(e) = r { bad = Some(e); }
                }
                if self.trace { let e = self.part_end(i); self.out.ends.push(e); }
                (self.fails, self.gaps) = (0, 0);
                // Register even with a bad header, so the lines below still get checked.
                self.out.parts.push(p);
                bad.map_or(Ok(()), Err)
            }
            "expect" if crate::rules::is(t) => {
                if self.helper { return Ok(()); }
                let t = t[1..].iter().map(|w| match w.strip_prefix("at=") {
                    Some(p) => self.rows(p).map(|l| format!("at={}", l.concat().iter().map(f64::to_string).collect::<Vec<_>>().join(","))),
                    None => self.interp(w),
                }).collect::<R<Vec<_>>>()?;
                let rule = (self.line, crate::rules::parse(&t, &mut |e| self.eval(e))?, self.file);
                if !self.out.rules.contains(&rule) { self.out.rules.push(rule); }
                Ok(())
            }
            "expect" if self.skip || self.helper && self.stack.is_empty() => Ok(()),
            "expect" => self.expect(&t[1..]),
            w => {
                let (op, rest) = match w { "add" | "cut" | "keep" => (w, &t[1..]), _ => ("add", &t[..]) };
                let Some(first) = rest.first() else { return Err(format!("{op} needs a shape")) };
                if let Some(d) = self.defs.get(first).cloned() {
                    if d.has_parts {
                        if op != "add" { return Err(format!("{first} makes whole parts; it can not be used with {op}")); }
                        return self.assembly(&d, rest);
                    }
                }
                if self.skip { return Ok(()); }
                if self.stack.is_empty() && self.out.parts.is_empty() {
                    if !self.is_shape(first) { return Err(self.unknown(first)); }
                    if self.gaps > 0 { return Err(QUIET.into()); }
                    return Err("shape before any part; start with: part Name color".into());
                }
                if op == "add" && MODS.iter().any(|m| m.0 == first) {
                    if self.helper && self.stack.is_empty() { return Ok(()); }
                    let Some(s) = self.current().clone() else { return Err(if self.gaps > 0 { QUIET.into() } else { format!("{first} has nothing to work on yet") }) };
                    let origin = if self.stack.is_empty() { self.out.parts.last().unwrap().pivot.point(bounds(&s)) } else { v(0., 0., 0.) };
                    let (new, _) = self.mods(s.clone(), origin, rest)?;
                    if self.trace && self.stack.is_empty() { self.retrace(i, origin, rest, &s, &new)?; }
                    if self.spoilt(&new) && !self.spoilt(&s) { self.fault(rest); }
                    *self.current() = Some(new);
                    return Ok(());
                }
                let line = self.line;
                let (s, through) = if self.stack.is_empty() && self.apart(i, end, rest) { self.early(rest)? } else {
                    // It changes variables, which a helper would not notice: everything it built from here on could be wrong.
                    if self.helper && self.stack.is_empty() { self.halt = true; return Ok(()); }
                    self.shape(rest)?
                };
                // Building a group or def walked through its lines; what follows is about this statement.
                self.line = line;
                if self.helper && self.stack.is_empty() { return Ok(()); }
                let made = (self.trace && self.stack.is_empty()).then(|| s.clone());
                if self.watch.is_some() && self.spoilt(&s) { self.fault(rest); }
                let was = if self.watch.is_some() && self.out.fault.is_none() { self.current().clone().map(|w| (w, s.clone())) } else { None };
                self.combine(op, s, through, first)?;
                if let Some((was, s)) = was { self.clash(op, &was, &s); }
                if let Some(s) = made { self.record(i, match op { "add" => "add", "cut" => "cut", _ => "keep" }, s); }
                Ok(())
            }
        }
    }

    /// Whether `blame` is on, has found nothing yet, and this solid is beyond saving.
    fn spoilt(&mut self, s: &Solid) -> bool {
        if self.out.fault.is_some() || self.watch.is_none() || self.out.parts.last().map(|p| p.name.as_str()) != self.watch { return false; }
        let n = s.num_tri();
        if n > self.checks { return false; }
        self.checks -= n;
        crate::check::mend(s, crate::check::MAX_TRIS).is_none()
    }
    /// The statement being run folds into itself: which number of it would do.
    fn fault(&mut self, t: &[String]) {
        let found = t.iter().rposition(|w| ["pipe", "loft", "jitter", "bend", "twist"].contains(&w.as_str())).map(|i| (i + 1, if i == 0 { "radius" } else { t[i].as_str() }));
        let (line, body, vars) = (self.line, self.body, self.vars.len());
        let mut told = "runs through itself; build it from simpler shapes that overlap by 0.05".to_string();
        if let Some((i, what)) = found.filter(|f| f.0 < t.len()) {
            told = format!("runs through itself; use a smaller {what}{}", if what == "radius" { " or wider bends" } else { "" });
            // A modifier on its own line has no shape to try it on.
            if let (Ok(now), true) = (self.eval(&t[i]), self.is_shape(&t[0])) {
                for k in [0.8, 0.6, 0.4, 0.25] {
                    let mut t = t.to_vec();
                    t[i] = num((now * k * 1000.0).round() / 1000.0);
                    let shape = self.shape(&t);
                    (self.line, self.body) = (line, body);
                    self.leave(vars);
                    if shape.is_ok_and(|(s, _)| crate::check::mend(&s, crate::check::MAX_TRIS).is_some()) { told = format!("runs through itself; {what} {} works, {} does not", t[i], num(now)); break; }
                }
            }
        }
        self.out.fault = Some((self.line, format!("this {} {told}", t[0])));
    }
    /// Two sound solids that spoil each other: which small move would do.
    fn clash(&mut self, op: &str, was: &Solid, s: &Solid) {
        let Some(new) = self.current().clone() else { return };
        if !self.spoilt(&new) { return; }
        let fine = |d: Vec3| {
            let step = Step { op: match op { "add" => "add", "cut" => "cut", _ => "keep" }, s: s.translate(d), through: false, after_gap: false, what: String::new(), line: 0, mend: true };
            step.run(was, &mut vec![]).is_ok_and(|s| crate::check::mend(&s, crate::check::MAX_TRIS).is_some())
        };
        // In a loop or a def the same words would move what it meets as well.
        let once = self.vars.len() == 2;
        let way = (0..12).map(|i| { let mut d = [0.0; 3]; d[(i + 1) % 3] = [0.02, -0.02, 0.05, -0.05][i / 3]; d }).find(|d| once && fine(v(d[0], d[1], d[2])));
        self.out.fault = Some((self.line, format!("this shape and those before it only just meet; {}",
            way.map_or("overlap them by 0.05 or keep them 0.05 apart".into(), |d| format!("add `move {} {} {}` to this line", num(d[0]), num(d[1]), num(d[2]))))));
    }

    fn record(&mut self, i: usize, op: &'static str, solid: Solid) {
        self.out.trace.push(Trace { part: self.out.parts.len() - 1, stmt: i, line: self.lines[i].no, op, solid, words: self.lines[i].toks.clone(),
            frame: [v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.)], place: place(self.src, self.lines, i), calls: vec![] });
    }
    /// Where a line that acts on the whole part started at `i` goes, and the line before it.
    fn part_end(&self, i: usize) -> (usize, String) {
        let makes = |l: &Line| l.toks[0] == "part" || l.toks.iter().take(2).any(|t| self.defs.get(t).is_some_and(|d| d.has_parts));
        let (mut at, mut k) = (i + 1, i + 1);
        while let Some(l) = self.lines.get(k) {
            if l.toks[0] == "end" || l.toks[0] != "def" && self.lines[k..=l.end].iter().any(makes) { break; }
            k = l.end + 1;
            if !["def", "let", "expect", "prop"].contains(&l.toks[0].as_str()) { at = k; }
        }
        (at, place(self.src, self.lines, at - 1))
    }
    /// Modifiers for the whole part act on what its statements gave as well.
    fn retrace(&mut self, i: usize, origin: Vec3, t: &[String], old: &Solid, new: &Solid) -> R<()> {
        let k = self.out.parts.len() - 1;
        let used: Vec<&str> = t.iter().map(|w| w.as_str()).filter(|w| MODS.iter().any(|m| m.0 == *w)).collect();
        let all = |l: &[&str]| used.iter().all(|w| l.contains(w));
        if all(&["bevel", "round"]) { return Ok(()); }
        if all(&["at", "move", "rot", "scale", "flip", "mirror", "array", "ring"]) { return self.carry(k, origin, t); }
        if used.len() == 1 && all(&["on", "hang"]) {
            let d = bounds(new).0 - bounds(old).0;
            return self.carry(k, origin, &["move".to_string(), d.x.to_string(), d.y.to_string(), d.z.to_string()]);
        }
        // Bent out of shape: from here on this statement is what made it.
        self.out.trace.retain(|e| e.part != k);
        self.record(i, "all", new.clone());
        Ok(())
    }
    /// Apply modifiers to everything recorded for parts from `first` on.
    fn carry(&mut self, first: usize, origin: Vec3, t: &[String]) -> R<()> {
        let mut turn = [v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.)];
        if t.iter().any(|w| w == "rot" || w == "flip") && !t.iter().any(|w| ["scale", "mirror", "array", "ring"].contains(&w.as_str())) {
            let mut mark = |p: Vec3| self.mods_at(Solid::cube(v(1e-3, 1e-3, 1e-3), true).translate(p), origin, t).map(|(s, _)| { let (l, h) = bounds(&s); (l + h) * 0.5 });
            let zero = mark(v(0., 0., 0.))?;
            for e in &mut turn { *e = mark(*e)? - zero; }
        }
        let mut all = std::mem::take(&mut self.out.trace);
        for e in all.iter_mut().filter(|e| e.part >= first) {
            e.solid = self.mods_at(e.solid.clone(), origin, t)?.0;
            e.frame = e.frame.map(|f| turn[0] * f.x + turn[1] * f.y + turn[2] * f.z);
        }
        self.out.trace = all;
        Ok(())
    }

    /// Whether this shape can be built without touching anything outside it: no `let` that changes an outer value.
    fn apart(&self, i: usize, end: usize, t: &[String]) -> bool {
        let bound = |n: &str| self.scope(n).is_some();
        let calm = |a: usize, b: usize| self.lines[a..b.max(a)].iter().all(|l| match l.toks[0].as_str() {
            "def" | "prop" => false,
            "expect" => !crate::rules::is(&l.toks),
            "let" => !l.toks[1..].concat().split_once('=').is_some_and(|(n, _)| bound(n)),
            _ => true,
        });
        calm(i + 1, end) && (t[0] != "group" && !self.defs.contains_key(&t[0]) && i + 1 >= end || self.defs.values().all(|d| calm(d.body.0, d.body.1)))
    }

    fn early(&mut self, t: &[String]) -> R<(Solid, bool)> {
        use std::sync::atomic::Ordering::Relaxed;
        let k = self.met;
        self.met += 1;
        let ahead = self.ahead;
        let slot = ahead.slots.lock().unwrap().entry((self.out.pieces.len(), k)).or_default().clone();
        if slot.taken.swap(true, Relaxed) {
            if self.helper { return Err(QUIET.into()); }
            let Some(e) = slot.done.wait() else { return self.shape(t) };
            let line = self.line;
            for (l, w) in &e.warnings { self.line = *l; self.warn(w.clone()); }
            self.line = line;
            self.steps += e.steps;
            return Ok((e.s.clone(), e.through));
        }
        if !self.helper { return self.shape(t); }
        // The real run must never wait for nothing, not even after a bug in here.
        struct Close<'a>(&'a Slot);
        impl Drop for Close<'_> { fn drop(&mut self) { let _ = self.0.done.set(None); } }
        let close = Close(&slot);
        let (steps, vars, depth) = (self.steps, self.vars.len(), self.depth);
        self.out.errors.clear();
        self.out.warnings.clear();
        self.blind = false;
        let r = self.shape(t);
        let steps = self.steps - steps;
        self.leave(vars);
        self.depth = depth;
        if let (Ok((s, through)), false, true) = (r, self.blind, self.out.errors.is_empty()) {
            let _ = slot.done.set(Some(Early { s, through, warnings: std::mem::take(&mut self.out.warnings), steps }));
        }
        drop(close);
        self.blind = false;
        Err(QUIET.into())
    }

    /// The solid being worked on, up to date.
    fn current(&mut self) -> &mut Option<Solid> {
        if !self.stack.is_empty() { return self.stack.last_mut().unwrap(); }
        let k = self.out.parts.len() - 1;
        self.settle(k);
        &mut self.out.parts[k].solid
    }

    fn settle(&mut self, k: usize) {
        if self.out.parts[k].known.is_some() { self.need = Some(self.out.parts[k].chunk); return; }
        let p = &mut self.out.parts[k];
        let wait = std::mem::take(&mut p.wait);
        if !wait.is_empty() { let r = run_steps(&p.solid, &wait); self.settled(k, r); }
    }
    fn settled(&mut self, k: usize, (s, said): (Option<Solid>, Vec<Said>)) {
        self.out.parts[k].solid = s;
        let line = self.line;
        for (l, r) in said {
            self.line = l;
            match r { Ok(w) => self.warn_in(self.out.parts[k].chunk, w), Err(e) => { self.err(e); if self.stack.is_empty() && k + 1 == self.out.parts.len() { self.fails += 1; } } }
        }
        self.line = line;
    }

    fn combine(&mut self, op: &str, s: Solid, through: bool, what: &str) -> R<()> {
        let op = match op { "add" => "add", "cut" => "cut", _ => "keep" };
        let outside = self.stack.is_empty();
        let slot = match self.stack.last_mut() { Some(s) => s, None => &mut self.out.parts.last_mut().unwrap().solid };
        let Some(old) = slot else {
            if op != "add" && self.gaps > 0 { return Err(QUIET.into()); }
            if op != "add" { return Err(format!("{op} has nothing to work on yet; add a shape first")); }
            *slot = Some(s);
            return Ok(());
        };
        let step = Step { op, s, through, what: what.into(), line: self.line, after_gap: self.gaps > 0, mend: self.mend };
        if outside {
            let k = self.out.parts.len() - 1;
            self.out.parts[k].wait.push(step);
            if self.out.parts[k].wait.len() >= 64 { self.settle(k); }
            return Ok(());
        }
        let mut warnings = vec![];
        *slot = Some(step.run(old, &mut warnings).map_err(|e| if step.after_gap { QUIET.into() } else { e })?);
        for w in warnings { self.warn(w); }
        Ok(())
    }

    fn expect(&mut self, t: &[String]) -> R<()> {
        const HERE: [&str; 5] = ["holes", "solids", "width", "height", "depth"];
        if let Some(w) = t.first().filter(|w| !HERE.contains(&w.as_str())) {
            let all = || HERE.into_iter().chain(crate::rules::RULES.iter().map(|r| r.0));
            return Err(format!("expect knows {}; not {w}{}", all().collect::<Vec<_>>().join(", "), nearest(w, all())));
        }
        let [what, n] = t else { return Err("expect looks like: expect holes 2 (or solids, width, height, depth)".into()) };
        let n = self.eval(n)?;
        if self.stack.is_empty() && self.out.parts.is_empty() { return Err("expect has no part to look at".into()); }
        let s = self.current().clone();
        if self.fails > 0 { return Err(QUIET.into()); }
        let Some(s) = s else { return Err("expect has nothing to look at yet".into()) };
        let (lo, hi) = bounds(&s);
        let d = hi - lo;
        let got = match what.as_str() {
            "holes" => genus(&s) as f64, "solids" => s.decompose().len() as f64,
            "width" => d.x, "height" => d.y, _ => d.z,
        };
        if (got - n).abs() > 1e-3 {
            // Mostly the size of the whole model is meant, which only the end can tell. A reused part would not ask again.
            if let (true, Some(k)) = (self.stack.is_empty(), crate::rules::SIZES.iter().position(|s| s == what)) {
                let rule = (self.line, crate::rules::Rule::Size(k, n, Some((self.out.parts.last().unwrap().name.clone(), got))), self.file);
                if !self.out.rules.contains(&rule) { self.out.rules.push(rule); }
                if let Some(p) = self.out.pieces.last_mut() { p.key = None; }
                return Ok(());
            }
            let of = if self.stack.is_empty() { format!("part {}", self.out.parts.last().unwrap().name) } else { "this group".into() };
            return Err(format!("expected {what} {n}, but {of} has {what} {}", num(got)));
        }
        Ok(())
    }

    fn is_shape(&self, w: &str) -> bool {
        w == "group" || SHAPES.iter().any(|s| s.0 == w) || self.defs.contains_key(w) || self.out.parts.iter().any(|p| p.name == w)
    }
    fn unknown(&self, w: &str) -> String {
        if self.is_lost(w) { return QUIET.into(); }
        let names = SHAPES.iter().chain(MODS).map(|s| s.0).chain(STATEMENTS.iter().copied())
            .chain(self.defs.keys().map(|s| s.as_str())).chain(self.out.parts.iter().map(|p| p.name.as_str()));
        format!("unknown word {w}{}", nearest(w, names))
    }

    /// Collect arguments up to the next modifier keyword. Returns how many tokens were used.
    fn args(&mut self, t: &[String], sig: &str) -> R<(Args, usize)> {
        let mut a = Args { name: t[0].clone(), sig: sig.into(), nums: vec![], words: vec![], pts: vec![], all: vec![], opts: vec![] };
        let allowed: Vec<&str> = options(sig).collect();
        let mut n = 1;
        while n < t.len() && !MODS.iter().any(|m| m.0 == t[n]) {
            let w = &t[n];
            n += 1;
            if let Some((k, val)) = w.split_once('=').filter(|(k, _)| ident(k)) {
                // Defs check their own parameter names.
                if !sig.is_empty() && !allowed.contains(&k) { 
                    let of: Vec<&str> = SHAPES.iter().filter(|s| options(s.1).any(|o| o == k)).map(|s| s.0).collect();
                    let whose = if !of.is_empty() && MODS.iter().any(|m| m.0 == a.name) { format!("; {k}= is for {}, on the line of the shape", of.join(" ")) } else { String::new() };
                    return a.fail(format!("unknown option {k}{}{whose}", nearest(k, allowed.iter().copied())));
                }
                a.opts.push((k.into(), val.into(), false));
            // An axis comes first after these, also inside `for x ..`.
            } else if ["x", "y", "z"].contains(&w.as_str()) && (n == 2 && ["mirror", "flip"].contains(&a.name.as_str()) || !self.vars.iter().any(|m| m.contains_key(w)) && self.list(w).is_none()) {
                a.words.push(w.clone());
            } else {
                match self.rows(w) {
                    Ok(l) => {
                        // `at A` is `at 1 2 3`.
                        let flat = ["at", "on", "hang", "move", "rot", "scale", "array"].contains(&a.name.as_str());
                        for r in &l { if r.len() == 1 || flat { a.nums.extend(r) } else { a.pts.push(r.clone()) } }
                        a.all.push(l);
                    }
                    Err(e) if e.starts_with("unknown name") && self.is_shape(w) => return a.fail(format!("{w} is a shape; put it on its own line")),
                    Err(e) => return Err(e),
                }
            }
        }
        Ok((a, n))
    }
    fn opt(&mut self, a: &mut Args, key: &str, default: f64) -> R<f64> {
        match a.word(key) { Some(e) => self.eval(&e), None => Ok(default) }
    }
    fn sides(&mut self, a: &mut Args, key: &str, r: f64) -> R<i32> {
        let n = self.opt(a, key, sh::auto_sides(r) as f64)?;
        if !(3.0..=256.0).contains(&n) { return a.fail(format!("{key} must be 3 to 256, got {n}")); }
        Ok(n.round() as i32)
    }

    fn shape(&mut self, t: &[String]) -> R<(Solid, bool)> {
        let name = t[0].as_str();
        let origin = v(0., 0., 0.);
        if name == "group" {
            let (from, to) = self.body;
            self.stack.push(None);
            let (before, outside) = (self.out.errors.len(), (std::mem::take(&mut self.fails), std::mem::take(&mut self.gaps)));
            self.block(from, to);
            let s = self.stack.pop().unwrap();
            let failed = self.fails > 0;
            (self.fails, self.gaps) = outside;
            if failed || self.out.errors.len() > before { return Err(QUIET.into()); }
            return self.mods(s.ok_or("group builds nothing")?, origin, &t[1..]);
        }
        if let Some(d) = self.defs.get(name).cloned() {
            let t = &regroup(t, &d.params.iter().map(|p| p.0.as_str()).collect::<Vec<_>>())?[..];
            let (mut a, n) = self.args(t, "")?;
            self.stack.push(None);
            let (before, outside) = (self.out.errors.len(), (std::mem::take(&mut self.fails), std::mem::take(&mut self.gaps)));
            let r = self.call(&d, &mut a);
            let s = self.stack.pop().unwrap();
            let failed = self.fails > 0;
            (self.fails, self.gaps) = outside;
            r?;
            if failed || self.out.errors.len() > before { return Err(QUIET.into()); }
            return self.mods(s.ok_or(format!("def {name} builds nothing"))?, origin, &t[n..]);
        }
        if let Some(k) = self.out.parts.iter().position(|p| p.name == name) {
            self.blind = true;
            self.settle(k);
            let p = &self.out.parts[k];
            let s = p.solid.clone().ok_or(QUIET)?;
            let c = p.pivot.point(bounds(&s));
            return self.mods(s, c, &t[1..]);
        }
        let Some((_, sig)) = SHAPES.iter().find(|s| s.0 == name) else { return Err(self.unknown(name)) };
        let t = &regroup(t, &options(sig).collect::<Vec<_>>())?[..];
        let (mut a, n) = self.args(t, sig)?;
        if a.words.len() > 0 { return a.fail(format!("{} does not belong here (write axis={})", a.words[0], a.words[0])); }
        let flat = a.word("axis").map(|w| axis(&w)).transpose()?;
        let ax = match a.word("axis") { Some(w) => axis(&w)?, None => if name == "extrude" { 2 } else { 1 } };
        let [n0, n1, n2]: [f64; 3] = std::array::from_fn(|k| a.nums.get(k).copied().unwrap_or(0.0));
        let s = match name {
            "box" => {
                a.count(3)?; a.positive()?;
                let r = self.opt(&mut a, "round", 0.0)?;
                if r > 0.0 { self.rounded(r, n0.min(n1).min(n2) / 2.0, &|_| true, &|r| sh::round_box(n0, n1, n2, r, 12))? } else { sh::cuboid(n0, n1, n2)? }
            }
            "cyl" => {
                a.count(2)?; a.positive()?;
                let r2 = self.opt(&mut a, "r2", n0)?;
                if r2 < 0.0 { return a.fail("r2 can not be negative"); }
                let s = self.sides(&mut a, "sides", n0.max(r2))?;
                sh::cyl(n0, r2, n1, s, ax)?
            }
            "cone" => { a.count(2)?; a.positive()?; let s = self.sides(&mut a, "sides", n0)?; sh::cyl(n0, 0.0, n1, s, ax)? }
            "sphere" => { a.count(1)?; a.positive()?; let s = self.sides(&mut a, "sides", n0)?; sh::sphere(n0, s)? }
            "capsule" => { a.count(2)?; a.positive()?; let s = self.sides(&mut a, "sides", n0)?; sh::capsule(n0, n1, s, ax)? }
            "torus" => {
                a.count(2)?; a.positive()?;
                let (s, r) = (self.sides(&mut a, "sides", n0)?, self.sides(&mut a, "ring", n1)?);
                sh::torus(n0, n1, r, s, ax)?
            }
            "wedge" => { a.count(3)?; a.positive()?; sh::wedge(n0, n1, n2)? }
            "extrude" => {
                a.count(1)?; a.positive()?;
                let (tw, top) = (self.opt(&mut a, "twist", 0.0)?, self.opt(&mut a, "top", 1.0)?);
                let soft = self.opt(&mut a, "soft", 0.0)?;
                let p = sh::soften(&a.dims::<2>()?, soft, false);
                let round = self.opt(&mut a, "round", 0.0)?;
                if round > 0.0 && (tw != 0.0 || top != 1.0) { return a.fail("round= does not go with twist= or top="); }
                if round > 0.0 { self.rounded(round, n0 / 2.0, &|r| sh::keeps(&p, r), &|r| sh::round_extrude(&p, n0, ax, r))? } else { sh::extrude(&p, n0, ax, tw, top)? }
            }
            "lathe" => {
                a.count(0)?;
                let p = a.dims::<2>()?;
                let s = self.sides(&mut a, "sides", p.iter().fold(0.0, |m, p| f64::max(m, p[0])))?;
                let ang = self.opt(&mut a, "angle", 360.0)?;
                { let soft = self.opt(&mut a, "soft", 0.0)?; sh::lathe(&sh::soften(&p, soft, true), s, ax, ang)? }
            }
            "pipe" => {
                a.count(1)?; a.positive()?;
                let r2 = self.opt(&mut a, "r2", n0)?;
                if r2 <= 0.0 { return a.fail("r2 must be above 0"); }
                let (s, soft) = (self.sides(&mut a, "sides", n0)?, self.opt(&mut a, "soft", 0.0)?);
                sh::pipe(&a.dims::<3>()?, n0, r2, s as usize, soft, self.opt(&mut a, "curve", 0.0)? != 0.0, self.mend)?
            }
            "loft" => {
                a.count(0)?;
                use crate::loft::{How, Section};
                let plain = a.pts.iter().filter(|p| p.len() == 3).count();
                if plain > 0 && a.all.iter().all(|l| l.len() == 1) { return a.fail("a section needs its size behind the point: x,y,z,r or x,y,z,w,h; or give lists of 3D points as sections"); }
                if plain > 0 && plain < a.pts.len() { return a.fail("sections with sizes (x,y,z,w,h) and sections that are lists of points do not go together; use one kind"); }
                let sections = if plain > 0 {
                    if let Some(o) = ["sides", "turn", "outline", "axis"].iter().find(|o| a.word(o).is_some()) { return a.fail(format!("{o}= is for sections with a size; these have points of their own, so change those")); }
                    a.all.iter().map(|l| Section::Ring(l.iter().map(|p| [p[0], p[1], p[2]]).collect())).collect()
                } else {
                    a.pts.iter().map(|p| match p[..] {
                        [x, y, z, r] => Ok(Section::Sized { p: [x, y, z], w: r, h: r, r: true }),
                        [x, y, z, w, h] => Ok(Section::Sized { p: [x, y, z], w, h, r: false }),
                        _ => a.fail(format!("every section needs its size behind the point: x,y,z,r or x,y,z,w,h, not {} numbers", p.len())),
                    }).collect::<R<Vec<_>>>()?
                };
                let outline = match a.word("outline") {
                    Some(e) => Some(self.rows(&e)?.into_iter().map(|p| <[f64; 2]>::try_from(p)).collect::<Result<Vec<_>, _>>().or_else(|_| a.fail("outline= is a list of 2D points: let shape = 0,0 2,0 2,1 0,1, then outline=shape"))?),
                    None => None,
                };
                let sides = if a.word("sides").is_some() { self.sides(&mut a, "sides", 1.0)? } else { 8 } as usize;
                let (turn, curve) = (self.opt(&mut a, "turn", 0.0)?, self.opt(&mut a, "curve", 0.0)? != 0.0);
                crate::loft::loft(&sections, &How { sides, turn, curve, outline, axis: flat, mend: self.mend }).or_else(|e| a.fail(e))?
            }
            _ => { a.count(0)?; sh::hull(&a.dims::<3>()?)? }
        };
        let s = if self.mend && name == "extrude" { sh::unfold(s) } else { s };
        self.mods(s, origin, &t[n..])
    }

    /// Make something with a rounding of `r`, or the biggest one below `top` that fits.
    fn rounded(&mut self, r: f64, top: f64, keeps: &dyn Fn(f64) -> bool, make: &dyn Fn(f64) -> R<Solid>) -> R<Solid> {
        let e = match make(r) { Err(e) if e.contains("is too big") => e, done => return done };
        // At exactly half the thickness no flat side is left, only slivers.
        let (mut lo, mut hi) = (0.0, r.min(top * 0.95));
        if keeps(hi) { lo = hi; }
        for _ in 0..12 { let m = (lo + hi) / 2.0; if keeps(m) { lo = m } else { hi = m } }
        for _ in 0..20 {
            // Three digits, so that writing the number into the script gives the same shape.
            let k = 10f64.powi(2 - lo.log10().floor().clamp(-9.0, 9.0) as i32);
            let q = (lo * k).floor() / k;
            if q <= 0.0 { break; }
            if let Ok(s) = make(q) {
                self.warn(format!("round {} is too big here; used {q}, about the most that fits", num(r)));
                return Ok(s);
            }
            lo = q * 0.9;
        }
        Err(e)
    }

    fn call(&mut self, d: &Def, a: &mut Args) -> R<()> {
        if self.depth > 40 { return Err(format!("{} calls itself too deeply", a.name)); }
        let mut scope = vec![];
        let show = |l: &List| l.iter().map(|r| r.iter().map(f64::to_string).collect::<Vec<_>>().join(",")).collect::<Vec<_>>().join(" ");
        a.sig = d.params.iter().map(|(n, x)| x.as_ref().map_or(n.clone(), |x| format!("[{n}={}]", show(x)))).collect::<Vec<_>>().join(" ");
        if a.all.len() > d.params.len() { return a.fail("too many values"); }
        for (i, (n, def)) in d.params.iter().enumerate() {
            let val = match (a.all.get(i).cloned(), a.word(n)) {
                (Some(_), Some(_)) => return a.fail(format!("{n} is given twice")),
                (Some(x), None) => x,
                (None, Some(e)) => self.rows(&e)?,
                (None, None) => match def { Some(x) => x.clone(), None => return a.fail(format!("missing {n}")) },
            };
            scope.push((n, val));
        }
        if let Some(o) = a.opts.iter().find(|o| !o.2) { return a.fail(format!("unknown option {}", o.0)); }
        let line = self.line;
        self.vars.push(HashMap::new());
        for (n, l) in scope { self.set(self.vars.len() - 1, n, l); }
        self.depth += 1;
        self.block(d.body.0, d.body.1);
        self.depth -= 1;
        self.leave(self.vars.len() - 1);
        self.line = line;
        Ok(())
    }

    /// A def containing parts: run it, then place everything it made as one group.
    fn assembly(&mut self, d: &Def, t: &[String]) -> R<()> {
        let me = self.body.0 - 1;
        let t = &regroup(t, &d.params.iter().map(|p| p.0.as_str()).collect::<Vec<_>>())?[..];
        let (mut a, n) = self.args(t, "")?;
        let first = self.out.parts.len();
        self.call(d, &mut a)?;
        if self.skip { return Ok(()); }
        let mut i = n;
        let mut origin = v(0., 0., 0.);
        while i < t.len() {
            if PLACE.contains(&t[i].as_str()) {
                for k in first..self.out.parts.len() { self.settle(k); }
                let made: Vec<Solid> = self.out.parts[first..].iter().filter_map(|p| p.solid.clone()).collect();
                if made.is_empty() { return Err(QUIET.into()); }
                let (d, used) = self.place(&t[i..], &Solid::compose(&made))?;
                for p in &mut self.out.parts[first..] {
                    if let Some(s) = &p.solid { p.solid = Some(s.translate(d)); }
                    if let Pivot::At(a) = &mut p.pivot { *a = [a[0] + d.x, a[1] + d.y, a[2] + d.z]; }
                }
                origin = origin + d;
                i += used;
                continue;
            }
            let sig = MODS.iter().find(|m| m.0 == t[i]).map_or("", |m| m.1);
            let (m, used) = self.args(&t[i..], sig)?;
            if !["at", "on", "hang", "snap", "align", "center", "move", "rot", "flip"].contains(&m.name.as_str()) {
                return Err(format!("{} makes whole parts; only at, on, hang, snap, align, center, move, rot and flip work on it", a.name));
            }
            let toks = t[i..i + used].to_vec();
            for k in first..self.out.parts.len() { self.settle(k); }
            let made: Vec<Solid> = self.out.parts[first..].iter().filter_map(|p| p.solid.clone()).collect();
            if made.is_empty() { return Err(QUIET.into()); }
            // Run the modifier once on a stand-in with the group's bounds, `on` depends on them.
            let all = Solid::compose(&made);
            let (lo, hi) = bounds(&all);
            let toks = if m.name == "on" || m.name == "hang" {
                m.count(3)?;
                let d = v(m.nums[0], m.nums[1], m.nums[2]) - v((lo.x + hi.x) / 2., if m.name == "on" { lo.y } else { hi.y }, (lo.z + hi.z) / 2.);
                vec!["move".to_string(), d.x.to_string(), d.y.to_string(), d.z.to_string()]
            } else { toks };
            if self.trace { self.carry(first, origin, &toks)?; }
            let mut next = origin;
            for k in first..self.out.parts.len() {
                let Some(s) = self.out.parts[k].solid.clone() else { continue };
                if let Pivot::At(p) = self.out.parts[k].pivot {
                    // Carry an explicit pivot along by tracking a tiny marker at it.
                    let mark = Solid::cube(v(1e-3, 1e-3, 1e-3), true).translate(v(p[0], p[1], p[2]));
                    let (m, _) = self.mods_at(mark, origin, &toks)?;
                    let (l, h) = bounds(&m);
                    let c = (l + h) * 0.5;
                    self.out.parts[k].pivot = Pivot::At([c.x, c.y, c.z]);
                }
                let (s, o) = self.mods_at(s, origin, &toks)?;
                self.out.parts[k].solid = Some(s);
                next = o;
            }
            origin = next;
            i += used;
        }
        if self.trace { let p = place(self.src, self.lines, me); for e in self.out.trace.iter_mut().filter(|e| e.part >= first) { e.calls.push((me, p.clone())); } }
        Ok(())
    }

    fn mods(&mut self, s: Solid, origin: Vec3, t: &[String]) -> R<(Solid, bool)> {
        self.mods_at(s, origin, t).map(|(s, _)| (s, t.iter().any(|w| w == "through")))
    }

    fn join(&self, all: Vec<Solid>) -> Solid {
        let all = if self.mend { sh::snapped(all) } else { all };
        if let [a, b] = &all[..] { a.union(b) } else { Solid::batch_boolean(&all, manifold_rust::types::OpType::Add) }
    }

    /// Apply modifiers left to right. The origin travels with the shape, so rot and scale
    /// always act in place.
    fn mods_at(&mut self, mut s: Solid, mut o: Vec3, t: &[String]) -> R<(Solid, Vec3)> {
        let (mut i, mut put) = (0, None);
        while i < t.len() {
            if t[i] == "under" {
                let name = t.get(i + 1).ok_or("under needs a part, e.g. box 1 12 1 on 0 0 0 under Roof")?;
                let mut roof = vec![];
                for n in name.split(',') { roof.push(self.named(n)?.ok_or_else(|| self.shapeless(format!("{n} has no shape yet")))?); }
                let roof = if roof.len() == 1 { roof.remove(0) } else { ok(Solid::batch_boolean(&roof, manifold_rust::types::OpType::Add), "under")? };
                s = sh::under(&s, &roof).map_err(|e| format!("under {name}: {e}"))?;
                i += 2;
                continue;
            }
            if PLACE.contains(&t[i].as_str()) {
                let (d, used) = self.place(&t[i..], &s)?;
                (s, o) = (s.translate(d), o + d);
                i += used;
                continue;
            }
            let Some((name, sig)) = MODS.iter().find(|m| m.0 == t[i]) else { return Err(self.unknown(&t[i])) };
            let (mut a, used) = self.args(&t[i..], sig)?;
            i += used;
            if !a.pts.is_empty() { return a.fail(pointed(t[i - used + 1..i].iter().find(|w| self.rows(w).is_ok_and(|l| l[0].len() > 1)).map_or("this", |w| w))); }
            let ax = |a: &mut Args, key: &str, d: usize| match a.word(key).or(a.words.pop()) { Some(w) => axis(&w), None => Ok(d) };
            let xyz = |a: &Args| a.count(3).map(|_| v(a.nums[0], a.nums[1], a.nums[2]));
            let shift = |s: &Solid, o: &mut Vec3, d: Vec3| { *o = *o + d; s.translate(d) };
            if let ("at", Some(p)) = (*name, put) { self.warn(format!("the second at replaces {p}, it does not add to it; use move to shift")); }
            if ["at", "on", "hang"].contains(name) { put = Some(*name); }
            s = match *name {
                "at" => { let p = xyz(&a)?; let d = p - o; shift(&s, &mut o, d) }
                "on" | "hang" => {
                    let p = xyz(&a)?;
                    let (lo, hi) = bounds(&s);
                    shift(&s, &mut o, p - v((lo.x + hi.x) / 2., if *name == "on" { lo.y } else { hi.y }, (lo.z + hi.z) / 2.))
                }
                "move" => { let d = xyz(&a)?; shift(&s, &mut o, d) }
                "rot" => { let r = xyz(&a)?; s.translate(o * -1.0).rotate(r.x, r.y, r.z).translate(o) }
                "scale" => {
                    let k = if a.nums.len() == 1 { v(a.nums[0], a.nums[0], a.nums[0]) } else { xyz(&a)? };
                    a.positive()?;
                    s.translate(o * -1.0).scale(k).translate(o)
                }
                "bevel" => {
                    a.count(1)?;
                    let seg = self.opt(&mut a, "seg", 1.0)?.clamp(1.0, 16.0) as usize;
                    let e = match a.word("edges").as_deref() {
                        None | Some("all") => Edges::All, Some("top") => Edges::Top, Some("bottom") => Edges::Bottom,
                        Some(w) => Edges::Along(axis(w).or_else(|_| a.fail(format!("edges can not be {w}")))?),
                    };
                    let (r, skipped) = sh::bevel(&s, a.nums[0], seg, e)?;
                    if let Some((n, p)) = skipped {
                        // Say what would have worked, so nobody has to try sizes one by one.
                        let fits = (1..=9).rev().map(|k| a.nums[0] * k as f64 / 10.0).find(|r| sh::bevel(&s, *r, seg, e).is_ok_and(|r| r.1.is_none()));
                        let hint = fits.map_or("no smaller size fits either: bevel before cutting; for an extrude use its round=".into(), |r| format!("{} fits; an extrude can take round= instead of bevel, at any size", num(r)));
                        self.warn(format!("bevel {} is too big for {n} short edges, e.g. at ({}, {}, {}), and leaves spikes there; {hint}", a.nums[0], num(p.x), num(p.y), num(p.z)));
                    }
                    r
                }
                "round" => { a.count(1)?; let (lo, hi) = bounds(&s);
                    let d = hi - lo;
                    self.rounded(a.nums[0], d.x.min(d.y).min(d.z) / 2.0, &|_| true, &|r| sh::round(&s, r)).or_else(|e| a.fail(e))? }
                "smooth" => { a.count(1)?; let k = self.opt(&mut a, "keep", 180.0)?;
                    if !(1.0..=5.0).contains(&a.nums[0]) { return a.fail("levels must be 1 to 5"); }
                    sh::smooth(&s, a.nums[0] as usize, k)? }
                "mirror" | "flip" => {
                    if a.words.len() != 1 { return a.fail("needs an axis"); }
                    let k = ax(&mut a, "", 0)?;
                    let c = match (a.word("coord"), a.nums.first()) { (Some(e), _) => self.eval(&e)?, (_, Some(x)) => *x, _ => 0.0 };
                    let e = [v(1., 0., 0.), v(0., 1., 0.), v(0., 0., 1.)][k];
                    let m = s.mirror(e).translate(e * (2.0 * c));
                    if *name == "mirror" { self.join(vec![s, m]) } else { o = o - e * (2.0 * (get(o, k) - c)); m }
                }
                "array" => {
                    a.count(4)?;
                    let n = a.nums[0].round();
                    if !(1.0..=1000.0).contains(&n) { return a.fail("n must be 1 to 1000"); }
                    let d = v(a.nums[1], a.nums[2], a.nums[3]);
                    self.join((0..n as i32).map(|k| s.translate(d * k as f64)).collect())
                }
                "ring" => {
                    a.count(1)?;
                    let n = a.nums[0].round();
                    if !(1.0..=1000.0).contains(&n) { return a.fail("n must be 1 to 1000"); }
                    let k = ax(&mut a, "axis", 1)?;
                    let arc = self.opt(&mut a, "arc", 360.0)?;
                    let c = match a.word("c") { Some(w) => { let p = self.point(&w)?; v(p[0], p[1], p[2]) } None => v(0., 0., 0.) };
                    let from = self.opt(&mut a, "from", 0.0)?;
                    let step = if arc.abs() >= 360.0 { arc / n } else { arc / (n - 1.0).max(1.0) };
                    let base = s.translate(c * -1.0);
                    self.join((0..n as i32).map(|j| {
                        let g = from + step * j as f64;
                        base.rotate(if k == 0 { g } else { 0. }, if k == 1 { g } else { 0. }, if k == 2 { g } else { 0. }).translate(c)
                    }).collect())
                }
                "drop" | "scatter" => {
                    a.count(if *name == "drop" { 2 } else { 1 })?;
                    let (sink, tilt) = (self.opt(&mut a, "sink", 0.0)?, self.opt(&mut a, "tilt", 1.0)?);
                    let on = a.word("on").unwrap_or("me".into());
                    let ground = self.named(&on)?;
                    let Some(ground) = ground else { if !self.out.errors.is_empty() { return Err(QUIET.into()); } return a.fail(format!("{on} has no shape yet to drop onto")) };
                    if *name == "scatter" {
                        let n = a.nums[0].round();
                        if !(1.0..=1000.0).contains(&n) { return a.fail("n must be 1 to 1000"); }
                        let area = match a.word("area") {
                            Some(w) => { let c = self.rows(&w)?.concat();
                                Some(c.try_into().or_else(|_| a.fail("area looks like area=4,2 (width,depth)"))?) }
                            None => None,
                        };
                        let (gap, lean, seed) = (self.opt(&mut a, "gap", 0.0)?, self.opt(&mut a, "lean", 0.0)?, self.opt(&mut a, "seed", 1.0)?);
                        let (r, k) = sh::scatter(&s, &ground, n as usize, gap, area, sink, tilt.clamp(0.0, 1.0), lean, seed).or_else(|e| a.fail(e))?;
                        if k < n as usize { self.warn(format!("scatter found room for only {k} of {n}; use a smaller gap= or a bigger area=")); }
                        s = r;
                        continue;
                    }
                    let (r, p) = sh::drop(&s, &ground, a.nums[0], a.nums[1], sink, tilt.clamp(0.0, 1.0)).or_else(|e| a.fail(e))?;
                    o = p;
                    r
                }
                "inset" => { a.count(1)?; sh::inset(&s, a.nums[0])? }
                "shell" => {
                    a.count(1)?;
                    let open = match a.word("open") {
                        Some(w) => Some(SIDES.iter().find(|x| x.0 == w).map(|x| (x.1, x.2 > 0)).ok_or(()).or_else(|_| a.fail(format!("open can not be {w}")))?),
                        None => None,
                    };
                    sh::shell(&s, a.nums[0], open)?
                }
                "taper" => { a.count(1)?; let k = ax(&mut a, "axis", 1)?; sh::taper(&s, a.nums[0], k)? }
                "twist" => { a.count(1)?; let k = ax(&mut a, "axis", 1)?; sh::twist(&s, a.nums[0], k)? }
                "bend" => { a.count(1)?; let k = ax(&mut a, "toward", 0)?; sh::bend(&s, a.nums[0], k)? }
                "jitter" => { a.count(1)?; let k = self.opt(&mut a, "seed", 1.0)?; sh::jitter(&s, a.nums[0], k as u64)? }
                "hullall" => s.convex_hull(),
                _ => s,
            };
            if !a.words.is_empty() { return a.fail(format!("{} does not belong here", a.words[0])); }
            s = ok(s, name)?;
            if self.mend && ["smooth", "taper", "twist", "bend", "jitter"].contains(name) { s = sh::unfold(s); }
        }
        Ok((s, o))
    }

    /// A part by name, or this one so far.
    /// Where `snap`, `align` and `center` move `s` to, and how many words they are.
    fn place(&mut self, t: &[String], s: &Solid) -> R<(Vec3, usize)> {
        let (what, mut n) = (t[0].as_str(), 1);
        let like = if what == "center" { "center Body, or center PostA,PostB axis=xz".to_string() } else { format!("{what} left Body, with left right top bottom front or back") };
        let side = if what == "center" { None } else {
            n += 1;
            let w = t.get(1).map_or("", |w| w);
            Some(*SIDES.iter().find(|x| x.0 == w).ok_or(format!("{what} needs a side first: {like}"))?)
        };
        let names = t.get(n).filter(|w| !w.contains('=') && !MODS.iter().any(|m| m.0 == *w)).ok_or(format!("{what} needs a part: {like}"))?;
        n += 1;
        let (mut sink, mut axes) = (0.0, "xyz");
        while let Some(w) = t.get(n).filter(|w| !MODS.iter().any(|m| m.0 == *w)) {
            match w.split_once('=') {
                Some(("sink", e)) if what != "center" => sink = self.eval(e)?,
                Some(("axis", a)) if what == "center" && !a.is_empty() && a.chars().all(|c| "xyz".contains(c)) => axes = a,
                _ => return Err(format!("{what}: can not use {w}; like: {like}")),
            }
            n += 1;
        }
        let (lo, hi) = bounds(s);
        let pick = |k: usize, d: f64| v(if k == 0 { d } else { 0. }, if k == 1 { d } else { 0. }, if k == 2 { d } else { 0. });
        if what == "snap" {
            let mut to = vec![];
            for n in names.split(',') { to.push(self.named(n)?.ok_or_else(|| self.shapeless(format!("{n} has no shape yet")))?); }
            let (word, k, way) = side.unwrap();
            let Some(d) = sh::slide(s, &to, k, way as f64) else {
                return Err(format!("snap {word} {names}: it would pass by. It spans {}, {names} spans {}; line it up first with center {names}, align or at", span(s), span(&Solid::compose(&to))));
            };
            return Ok((pick(k, d - sink * way as f64), n));
        }
        // The box around all of them, and the room they leave between or share with each other.
        let (mut all, mut mid): (Option<(Vec3, Vec3)>, Option<(Vec3, Vec3)>) = (None, None);
        let least = |a: Vec3, b: Vec3| v(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z));
        let most = |a: Vec3, b: Vec3| v(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z));
        for n in names.split(',') {
            self.blind = true;
            let b = if n == "me" { self.current().as_ref().map(bounds) } else {
                match self.out.parts.iter().position(|p| p.name == n) { Some(k) => self.extent(k), None => { self.named(n)?; None } }
            };
            let Some(b) = b else { return Err(if self.out.errors.is_empty() { format!("{n} has no shape yet") } else { QUIET.into() }) };
            all = Some(all.map_or(b, |a| (least(a.0, b.0), most(a.1, b.1))));
            mid = Some(mid.map_or(b, |a| (most(a.0, b.0), least(a.1, b.1))));
        }
        let (all, mid) = (all.unwrap(), mid.unwrap());
        Ok((match side {
            Some((_, k, way)) => { let f = |b: (Vec3, Vec3)| get(if way < 0 { b.0 } else { b.1 }, k); pick(k, f(all) - f((lo, hi)) - sink * way as f64) }
            None => {
                let d = (mid.0 + mid.1 - lo - hi) * 0.5;
                v(if axes.contains('x') { d.x } else { 0. }, if axes.contains('y') { d.y } else { 0. }, if axes.contains('z') { d.z } else { 0. })
            }
        }, n))
    }

    fn named(&mut self, name: &str) -> R<Option<Solid>> {
        self.blind = true;
        if name == "me" { return Ok(self.current().clone()); }
        let Some(k) = self.out.parts.iter().position(|p| p.name == name) else {
            if self.is_lost(name) { return Err(QUIET.into()); }
            return Err(format!("unknown part {name}{}", nearest(name, self.out.parts.iter().map(|p| p.name.as_str()))));
        };
        self.settle(k);
        Ok(self.out.parts[k].solid.clone())
    }

    fn point(&mut self, w: &str) -> R<[f64; 3]> {
        let c = <[Row; 1]>::try_from(self.rows(w)?).ok().and_then(|[r]| r.try_into().ok());
        c.ok_or_else(|| format!("{w} should be a point x,y,z"))
    }
    fn stud(&mut self, e: &str) -> R<f32> {
        let x = self.eval(e)?;
        if (0.05..=16.0).contains(&x) { Ok(x as f32) } else { Err(format!("stud is the width of one stud, 0.05 to 16, not {}", num(x))) }
    }
    fn shade(&mut self, e: &str) -> R<f32> {
        let x = self.eval(e)?;
        if (0.0..=1.0).contains(&x) { Ok(x as f32) } else { Err(format!("shade is 0 (off) to 1 (strong), not {}", num(x))) }
    }
    fn pivot(&mut self, w: &str) -> R<Pivot> {
        if w == "center" { return Ok(Pivot::Center); }
        if let Some(s) = SIDES.iter().find(|x| x.0 == w) { return Ok(Pivot::Side(s.1, s.2)); }
        if w.contains(',') || words(w).any(|n| self.list(n).is_some()) { return self.point(w).map(Pivot::At); }
        Err(format!("pivot must be center, top, bottom, left, right, front, back or x,y,z; not {w}"))
    }

    /// Fill in {expr} inside names.
    fn interp(&mut self, w: &str) -> R<String> {
        let mut out = String::new();
        let mut rest = w;
        while let Some((a, b)) = rest.split_once('{') {
            let (e, c) = b.split_once('}').ok_or("missing } in name")?;
            out += a;
            out += &num(self.eval(e)?);
            rest = c;
        }
        Ok(out + rest)
    }

    // ---- names ----
    /// The points a name stands for, unless a number in a nearer scope hides them.
    fn list(&self, n: &str) -> Option<std::sync::Arc<List>> {
        let l = self.lists.iter().filter(|l| l.1 == n).max_by_key(|l| l.0)?;
        self.vars.iter().rposition(|m| m.contains_key(n)).is_none_or(|d| d < l.0).then(|| l.2.clone())
    }
    /// The nearest scope of the script that has this name.
    fn scope(&self, n: &str) -> Option<usize> {
        let l = self.lists.iter().filter(|l| l.1 == n).map(|l| l.0).max();
        l.max(self.vars.iter().rposition(|m| m.contains_key(n)).filter(|d| *d > 0))
    }
    fn set(&mut self, depth: usize, name: &str, l: List) {
        self.vars[depth].remove(name);
        self.lists.retain(|l| l.0 != depth || l.1 != name);
        if let [r] = &l[..] { if let [x] = r[..] { self.vars[depth].insert(name.into(), x); return; } }
        self.lists.push((depth, name.into(), l.into()));
    }
    /// Forget all scopes but the outer `n`.
    fn leave(&mut self, n: usize) {
        self.vars.truncate(n);
        self.lists.retain(|l| l.0 < n);
    }

    // ---- expressions ----
    fn eval(&mut self, e: &str) -> R<f64> {
        let (x, many) = self.solve(e, 0, None)?;
        match (many, x) {
            (Some(n), _) if n > 1 => Err(format!("{e} is a list of {n}; a number goes here, so pick one, like {}[0]", e.split(['.', '[', '+', '-', '*', '/', ',']).next().unwrap_or("P"))),
            (_, Val::Num(x)) => Ok(x),
            (_, Val::Row(_)) => Err(pointed(e)),
        }
    }
    /// The value of `e` with item `k` for every list in it, and how long those are.
    fn solve(&mut self, e: &str, k: usize, many: Option<usize>) -> R<(Val, Option<usize>)> {
        let mut p = Expr { ex: self, s: e.as_bytes(), i: 0, depth: 0, k, many };
        let r = p.level(0)?;
        if p.i < p.s.len() { return Err(format!("can not read {e} from {}", String::from_utf8_lossy(&p.s[p.i..]))); }
        let many = p.many;
        if r.row().iter().any(|x| x.is_nan()) { return Err(self.shapeless(format!("{e} is not a number"))); }
        if r.row().iter().any(|x| x.is_infinite()) { return Err(format!("{e} is infinite (division by zero?)")); }
        Ok((r, many))
    }
    /// What one word stands for: one number or point, or one for each item of the lists in it.
    fn rows(&mut self, w: &str) -> R<List> {
        let parts = commas(w);
        let (mut out, mut many) = (vec![], None);
        while out.len() < many.unwrap_or(1) {
            let mut row = vec![];
            for e in &parts { let (x, m) = self.solve(e, out.len(), many)?; many = m; row.extend(x.row()); }
            out.push(row);
        }
        Ok(out)
    }
    /// Right side of `let`: a sum with spaces in it is one value, words that stand alone are a list.
    fn value(&mut self, e: &str) -> R<List> {
        let mut w: Vec<String> = vec![];
        for t in e.split_whitespace() {
            let open = |c| matches!(c, '+' | '*' | '/' | '%' | '^' | ',' | '<' | '>' | '=' | '!');
            match w.last_mut() {
                Some(l) if t == "-" || t.starts_with(open) || t.starts_with('[') || l.ends_with(|c| open(c) || c == '-') || t.starts_with('(') && FUNCS.contains(&l.rsplit(|c: char| !c.is_ascii_alphanumeric()).next().unwrap()) => l.push_str(t),
                _ => w.push(t.into()),
            }
        }
        // `4 -2` has always been 2.
        if w.len() > 1 && w[1..].iter().all(|t| t.starts_with('-')) && !w.iter().any(|t| commas(t).len() > 1 || words(t).any(|n| self.list(n).is_some())) { w = vec![w.concat()]; }
        if w.is_empty() { return self.rows(""); }
        let l = w.iter().map(|t| self.rows(t)).collect::<R<Vec<_>>>()?.concat();
        if let Some(r) = l.iter().find(|r| r.len() > 6) { return Err(format!("a point has 2 to 6 numbers, not {}; put spaces between the points of a list", r.len())); }
        Ok(l)
    }

    fn name(&mut self, n: &str) -> R<f64> {
        if let Some(x) = self.vars.iter().rev().find_map(|m| m.get(n)) { return Ok(*x); }
        if n == "pi" { return Ok(std::f64::consts::PI); }
        if let Some((part, field)) = n.rsplit_once('.') {
            // A let that failed, or a number.
            if let Some(x) = self.vars.iter().rev().find_map(|m| m.get(part)) { return if x.is_nan() { Ok(*x) } else { Err(format!("{part} is a number and has no .{field}")) }; }
            self.blind = true;
            let s = if part == "me" {
                if self.stack.is_empty() && self.out.parts.is_empty() { return Err("me has no part yet".into()); }
                self.current().as_ref().map(bounds)
            } else {
                match self.out.parts.iter().position(|p| p.name == part) {
                    Some(k) => self.extent(k),
                    None if self.is_lost(part) => return Err(QUIET.into()),
                    None => return Err(format!("unknown part or point {part}{}", nearest(part, self.out.parts.iter().map(|p| p.name.as_str()).chain(self.lists.iter().map(|l| l.1.as_str()))))),
                }
            };
            let Some(s) = s else { return Err(if self.out.errors.is_empty() { format!("{part} has no shape yet") } else { QUIET.into() }) };
            let (lo, hi) = s;
            if let Some(x) = SIDES.iter().find(|x| x.0 == field) { return Ok(get(if x.2 < 0 { lo } else { hi }, x.1)); }
            let (c, d) = ((lo + hi) * 0.5, hi - lo);
            return match field {
                "x" => Ok(c.x), "y" => Ok(c.y), "z" => Ok(c.z), "w" => Ok(d.x), "h" => Ok(d.y), "d" => Ok(d.z),
                _ => Err(format!("{part}.{field}? Parts have left right bottom top front back (faces), x y z (centre), w h d (size)")),
            };
        }
        if self.is_lost(n) { return Err(QUIET.into()); }
        let vars: Vec<&str> = self.vars.iter().flat_map(|m| m.keys().map(|s| s.as_str())).chain(self.lists.iter().map(|l| l.1.as_str())).collect();
        Err(format!("unknown name {n}{}", nearest(n, vars.into_iter())))
    }
}

fn ident(s: &str) -> bool {
    s.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

pub(crate) fn commas(w: &str) -> Vec<&str> {
    let (mut out, mut from, mut depth) = (vec![], 0, 0);
    for (i, c) in w.char_indices() {
        match c { '(' | '[' => depth += 1, ')' | ']' => depth -= 1, ',' if depth == 0 => { out.push(&w[from..i]); from = i + 1; } _ => {} }
    }
    out.push(&w[from..]);
    out
}

/// Both ends of `0..6`; the dots of `tail[1..3]` do not count.
fn range(w: &str) -> Option<(&str, &str)> { w.split_once("..").filter(|(a, _)| a.matches('[').count() == a.matches(']').count()) }

/// Error for a point in the place of a number.
fn pointed(e: &str) -> String {
    if ident(e) { format!("{e} is a point; a number goes here, so take {e}.x, {e}.y or {e}.z") } else { format!("{e} is a point; a number goes here, so take the .x, .y or .z of it") }
}

fn hash_list<'l>(h: &mut crate::cache::Hash, l: impl Iterator<Item = &'l Row>) {
    for r in l { h.u(r.len() as u64); for x in r { h.u(x.to_bits()); } }
}

pub fn genus(s: &Solid) -> i32 { s.decompose().iter().map(|p| p.genus()).sum() }

pub fn num(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}
fn span(s: &Solid) -> String {
    let (lo, hi) = bounds(s);
    format!("x {}..{} y {}..{} z {}..{}", num(lo.x), num(hi.x), num(lo.y), num(hi.y), num(lo.z), num(hi.z))
}

const FUNCS: &[&str] = &["sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sqrt", "abs", "floor", "ceil", "round", "min", "max", "rand", "lerp", "dist"];

enum Val { Num(f64), Row(Row) }
impl Val {
    fn from(r: &[f64]) -> Val { if let [x] = r { Val::Num(*x) } else { Val::Row(r.to_vec()) } }
    fn row(&self) -> &[f64] { match self { Val::Num(x) => std::slice::from_ref(x), Val::Row(r) => r } }
    fn map(self, f: impl Fn(f64) -> f64) -> Val { match self { Val::Num(x) => Val::Num(f(x)), Val::Row(r) => Val::Row(r.into_iter().map(f).collect()) } }
    fn num(self, what: &str) -> R<f64> { match self { Val::Num(x) => Ok(x), Val::Row(_) => Err(format!("{what} works on numbers, not on a point; take its .x .y or .z")) } }
    /// Point with point goes number by number; a number alone may only stretch a point.
    fn with(self, b: Val, op: &str, f: impl Fn(f64, f64) -> f64) -> R<Val> {
        Ok(match (self, b) {
            (Val::Num(a), Val::Num(b)) => Val::Num(f(a, b)),
            // From a let that failed, which said so.
            (Val::Num(a), _) | (_, Val::Num(a)) if a.is_nan() => Val::Num(a),
            // Moves or mirrors a section and keeps its size.
            (Val::Row(a), Val::Row(b)) if a.len() > 3 && b.len() == 3 && ["+", "-", "*"].contains(&op) => Val::Row(a.iter().enumerate().map(|(i, a)| b.get(i).map_or(*a, |b| f(*a, *b))).collect()),
            (Val::Row(a), Val::Row(b)) if a.len() != b.len() => return Err(format!("can not do {op} with points of {} and {} numbers", a.len(), b.len())),
            (Val::Row(a), Val::Row(b)) if !["<", ">", "<=", ">=", "==", "!=", "%"].contains(&op) => Val::Row(a.into_iter().zip(b).map(|(a, b)| f(a, b)).collect()),
            (Val::Row(a), Val::Num(b)) if op == "*" || op == "/" => Val::Row(a.into_iter().map(|a| f(a, b)).collect()),
            (Val::Num(a), Val::Row(b)) if op == "*" => Val::Row(b.into_iter().map(|b| f(a, b)).collect()),
            _ => return Err(format!("can not do {op} with a point here; shift one with +(0,1,0), or take its .x .y or .z")),
        })
    }
}

/// `k`: which item a list stands for; `many`: how long the lists met so far are.
struct Expr<'a, 'b, 'c> { ex: &'a mut Exec<'b>, s: &'c [u8], i: usize, depth: usize, k: usize, many: Option<usize> }
impl Expr<'_, '_, '_> {
    fn eat(&mut self, op: &str) -> bool {
        let hit = self.s[self.i..].starts_with(op.as_bytes());
        if hit { self.i += op.len(); }
        hit
    }
    /// Precedence climbing: comparisons, + -, * / %, unary and power.
    fn level(&mut self, l: usize) -> R<Val> {
        const OPS: [&[&str]; 3] = [&["<=", ">=", "==", "!=", "<", ">"], &["+", "-"], &["*", "/", "%"]];
        if l == 3 { return self.unary(); }
        let mut a = self.level(l + 1)?;
        while let Some(op) = OPS[l].iter().find(|o| self.eat(o)) {
            let b = self.level(l + 1)?;
            let t = |c: bool| c as u8 as f64;
            let nan = |v: &Val| v.row().iter().any(|x| x.is_nan());
            let zero = b.row().contains(&0.0) && !nan(&a) && !nan(&b);
            a = a.with(b, op, |a, b| match *op {
                "+" => a + b, "-" => a - b, "*" => a * b, "/" => a / b, "%" => a.rem_euclid(b),
                "<" => t(a < b), ">" => t(a > b), "<=" => t(a <= b), ">=" => t(a >= b), "==" => t((a - b).abs() < 1e-9), _ => t((a - b).abs() >= 1e-9),
            })?;
            if nan(&a) && zero { return Err("division by zero".into()); }
        }
        Ok(a)
    }
    fn unary(&mut self) -> R<Val> {
        self.depth += 1;
        if self.depth > 100 { return Err("expression is nested too deeply".into()); }
        let r = if self.eat("-") { self.unary().map(|x| x.map(|x| -x)) } else if self.eat("+") { self.unary() } else {
            let a = self.atom()?;
            if self.eat("^") { let b = self.unary()?; Ok(Val::Num(a.num("^")?.powf(b.num("^")?))) } else { Ok(a) }
        };
        self.depth -= 1;
        r
    }
    fn word(&mut self) -> String {
        let from = self.i;
        while self.s.get(self.i).is_some_and(|c| c.is_ascii_alphanumeric() || *c == b'_' || *c == b'.') { self.i += 1; }
        String::from_utf8_lossy(&self.s[from..self.i]).into()
    }
    /// The rest of a word that starts with a list: `[1]` `[1..3]` `.y` `.n`.
    fn item(&mut self, name: &str, mut l: std::sync::Arc<List>, mut field: String) -> R<Val> {
        if field.is_empty() && self.eat("[") {
            let (from, mut deep) = (self.i, 1);
            while deep > 0 { match self.s.get(self.i) { Some(b'[') => deep += 1, Some(b']') => deep -= 1, None => return Err(format!("missing ] after {name}[")), _ => {} } self.i += 1; }
            let e = String::from_utf8_lossy(&self.s[from..self.i - 1]).into_owned();
            let n = l.len() as f64;
            let part = |i: f64| if i < 0.0 { i + n } else { i };
            l = if let Some((a, b)) = range(&e) {
                let mut end = |e: &str, d: f64| if e.is_empty() { Ok(d) } else { self.ex.eval(e).map(|i| part(i).round()) };
                let (a, b) = (end(a, 0.0)?, end(b, n)?);
                if a < 0.0 || b > n || a >= b { return Err(format!("{name}[{e}] takes nothing: {name} has {n}, so 0..{n} is all of it")); }
                l[a as usize..b as usize].to_vec().into()
            } else {
                let i = part(self.ex.eval(&e)?);
                if !(-1e-9..=n - 1.0 + 1e-9).contains(&i) { return Err(format!("{name}[{e}] does not exist: {name} has {n}, so 0 to {} (or -1 for the last)", n - 1.0)); }
                let (a, t) = (i.round(), i - i.round());
                let mut row = l[a as usize].clone();
                // Between two points.
                if t.abs() > 1e-9 {
                    let b = &l[(a + t.signum()) as usize];
                    if b.len() != row.len() { return Err(format!("{name}[{e}] lies between points of {} and {} numbers", row.len(), b.len())); }
                    for (x, y) in row.iter_mut().zip(b) { *x += (y - *x) * t.abs(); }
                }
                vec![row].into()
            };
            if self.eat(".") { field = self.word(); }
        }
        if field == "rev" { l = l.iter().rev().cloned().collect::<List>().into(); field.clear(); }
        if field == "n" { return Ok(Val::Num(l.len() as f64)); }
        if l.len() > 1 {
            if let Some(m) = self.many.filter(|m| *m != l.len()) { return Err(format!("lists of {m} and {} do not go together", l.len())); }
            self.many = Some(l.len());
        }
        let row = &l[if l.len() > 1 { self.k } else { 0 }];
        if field.is_empty() { return Ok(Val::from(row)); }
        let k = ["x", "y", "z"].iter().position(|f| *f == field).filter(|k| row.len() > 1 && *k < row.len());
        k.map(|k| Val::Num(row[k])).ok_or_else(|| format!("{name}.{field}? A point has .x .y .z, a list .n (how many) and .rev (last first)"))
    }
    fn atom(&mut self) -> R<Val> {
        let v = self.term()?;
        // (A+B).y, lerp(A,B,0.5).x
        if !matches!(v, Val::Row(_)) || !self.eat(".") { return Ok(v); }
        let f = self.word();
        let k = ["x", "y", "z"].iter().position(|n| *n == f).filter(|k| *k < v.row().len());
        k.map(|k| Val::Num(v.row()[k])).ok_or_else(|| format!("a point has .x .y .z, not .{f}"))
    }
    fn term(&mut self) -> R<Val> {
        if self.eat("(") {
            let mut x = self.level(0)?;
            // (0,1,0) is a point, and so is (A,0.5) with one number more.
            while self.eat(",") { let mut r = x.row().to_vec(); r.extend(self.level(0)?.row()); x = Val::Row(r); }
            return if self.eat(")") { Ok(x) } else { Err("missing )".into()) };
        }
        let w = self.word();
        if w.is_empty() && self.s.len() == 1 && b"+-*/%".contains(&self.s[0]) { return Err(format!("a {0} on its own; write it without spaces, like A{0}B", self.s[0] as char)); }
        if w.is_empty() { return Err(format!("can not read number or name in {}", String::from_utf8_lossy(self.s))); }
        if w.starts_with(|c: char| c.is_ascii_digit() || c == '.') { return w.parse().map(Val::Num).map_err(|_| format!("{w} is not a number")); }
        let (base, field) = w.split_once('.').unwrap_or((&w, ""));
        if let Some(l) = self.ex.list(base) { return self.item(base, l, field.into()); }
        if self.s.get(self.i) == Some(&b'[') {
            let x = self.ex.name(&w)?;
            // Said already, where the list went wrong.
            if x.is_nan() { self.i = self.s.len(); return Ok(Val::Num(x)); }
            return Err(format!("{w} is a number, not a list"));
        }
        if !self.eat("(") { return self.ex.name(&w).map(Val::Num); }
        let mut a = vec![];
        while !self.eat(")") {
            a.push(self.level(0)?);
            if !self.eat(",") && self.s.get(self.i) != Some(&b')') { return Err(format!("missing ) after {w}(")); }
        }
        if w == "lerp" && a.len() == 3 {
            let t = a.pop().unwrap().num("the last value of lerp")?;
            let b = a.pop().unwrap();
            return a.pop().unwrap().with(b, "lerp", |a, b| a + (b - a) * t);
        }
        if w == "dist" && a.len() == 2 {
            let b = a.pop().unwrap();
            return Ok(Val::Num(a.pop().unwrap().with(b, "dist", |a, b| a - b)?.row().iter().map(|d| d * d).sum::<f64>().sqrt()));
        }
        let a = a.into_iter().map(|x| x.num(&w)).collect::<R<Vec<f64>>>()?;
        Ok(Val::Num(match (w.as_str(), a.as_slice()) {
            ("sin", [x]) => x.to_radians().sin(), ("cos", [x]) => x.to_radians().cos(), ("tan", [x]) => x.to_radians().tan(),
            ("atan" | "atan2", [y, x]) => y.atan2(*x).to_degrees(), ("atan", [x]) => x.atan().to_degrees(),
            // Rounding may put a cosine a hair past 1.
            ("asin", [x]) if x.abs() <= 1.0 + 1e-9 => x.clamp(-1.0, 1.0).asin().to_degrees(), ("acos", [x]) if x.abs() <= 1.0 + 1e-9 => x.clamp(-1.0, 1.0).acos().to_degrees(),
            ("asin" | "acos", [x]) => return Err(format!("{w}({}): it takes -1 to 1", num(*x))),
             ("sqrt", [x]) if *x >= 0.0 => x.sqrt(), ("abs", [x]) => x.abs(),
            ("floor", [x]) => x.floor(), ("ceil", [x]) => x.ceil(), ("round", [x]) => x.round(),
            ("min", [_, ..]) => a.iter().copied().fold(f64::INFINITY, f64::min), ("max", [_, ..]) => a.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            ("rand", [x]) => sh::rand(*x, 0.0), ("rand", [x, y]) => sh::rand(*x, *y),
            _ => return Err(format!("{w}() with {} values is not a function; have sin cos tan asin acos atan atan2 (degrees) sqrt abs floor ceil round min max rand(seed) lerp(A,B,0.5) dist(A,B)", a.len())),
        }))
    }
}
