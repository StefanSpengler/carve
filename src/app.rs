//! Script -> checked scene -> receipt. The CLI is a thin wrapper around this.
use crate::check::{self, Report};
use crate::mesh::{MATERIALS, Mesh, Part, Scene, V3};
use crate::cache::{Chunk, Geo, Work};
use crate::{lang, rules, shade, shapes};
use std::fmt::Write;

/// A scene that passed every check, with what happened on the way.
pub struct Done { pub scene: Scene, pub notes: Vec<String>,
    /// Triangles that shading added to each part.
    pub added: Vec<usize> }

pub struct Failed {
    pub geometry: bool, pub errors: Vec<String>,
    /// A sound model that broke a rule, worth a look, and the parts the rule is about.
    pub seen: Option<(Scene, Vec<String>)>,
}

/// Baked shading when a script does not say.
const SHADE: f32 = 0.8;

/// Run a script. Err lists every problem found, one per line, with line numbers.
pub fn build(src: &str, params: &[(String, f64)]) -> Result<Done, Failed> { build_with(src, params, &mut Work::default()) }

/// The same, using what the last build left in `work` and leaving this one's results there.
pub fn build_with(src: &str, params: &[(String, f64)], work: &mut Work) -> Result<Done, Failed> {
    let Model { mut scene, mut notes, plans, mut chunks, rules: wanted, files, drawn, tris, early, .. } = model(src, params, &work.chunks, &[], &Default::default())?;
    let mut broken = rules::judge_drawn(&wanted, &scene.parts, drawn, &files, src, &mut notes);
    if !broken.is_empty() && !rules::counts(&wanted) { return Err(rules::failed(broken, scene, src)); }
    let mut cut = vec![];
    for p in scene.parts.iter().filter(|p| p.mat == "studs") {
        let (lo, hi) = p.mesh.bounds();
        for k in 0..3 {
            let (size, two) = (hi[k] - lo[k], 2.0 * p.stud);
            let fit = (size / two).round() * two;
            if size > 0.9 * p.stud && (size - fit).abs() > 0.1 * p.stud { cut.push(format!("{} {} {} (try {})", p.name, ["x", "y", "z"][k], n(size), n(fit.max(two)))); }
        }
    }
    if cut.len() > 6 { let more = cut.len() - 6; cut.truncate(6); cut.push(format!("and {more} more")); }
    if !cut.is_empty() { notes.push(format!("studs are cut off at the ends of: {}. They start in the middle of the whole part, so sizes that are an even number of studs keep them whole (stud= sets their width)", cut.join(", "))); }
    let before: Vec<usize> = scene.parts.iter().map(|p| p.mesh.tri.len()).collect();
    shade::bake_with(&mut scene, &plans, tris.unwrap_or(usize::MAX), &mut work.shade);
    let more: Vec<usize> = scene.parts.iter().zip(&before).map(|(p, b)| p.mesh.tri.len().saturating_sub(*b)).collect();
    rules::count(&wanted, &scene.parts, &before, tris, &files, src, &mut broken, &mut notes);
    if !broken.is_empty() { return Err(rules::failed(broken, scene, src)); }
    chunks.retain(|c| c.key != 0);
    work.chunks = chunks;
    work.early = early;
    let total: usize = scene.parts.iter().map(|p| p.mesh.tri.len()).sum();
    if let Some(b) = tris.filter(|b| total > *b) {
        notes.push(format!("warn tris={b} not reached: {total} is the lowest count that looks the same; most are in {}. Use fewer segments there or raise it", rules::most(&scene.parts)));
    }
    let added: Vec<(usize, String)> = scene.parts.iter().zip(&more).map(|(p, k)| (*k, format!("{} {k}", p.name))).collect();
    let sum: usize = added.iter().map(|a| a.0).sum();
    if total > 10_000 && sum * 3 > total {
        notes.push(format!("shading added {sum} of the {total} triangles, most in {}; to save some, put tris= on the prop line or give a part shade=0 (a weaker shade= saves nothing)", rules::top(added)));
    }
    Ok(Done { scene, notes, added: more })
}

/// A script's parts before shading.
pub(crate) struct Model { pub scene: Scene, pub notes: Vec<String>, pub said: usize, plans: Vec<shade::Plan>, chunks: Vec<Chunk>, early: lang::Ahead, pub rules: Vec<rules::Wanted>, files: rules::Files, drawn: Vec<(usize, Mesh)>, tris: Option<usize> }

pub(crate) fn model(src: &str, params: &[(String, f64)], old: &[Chunk], edits: &[lang::Edit], seen: &check::Seen) -> Result<Model, Failed> {
    let out = lang::run_edited(src, params, old, edits);
    let mut errors: Vec<String> = out.errors.iter().map(|(l, e)| format!("{}: {e}", lang::at(src, *l))).collect();
    let mut notes: Vec<String> = out.warnings.iter().map(|(l, e)| format!("{}: {e}", lang::at(src, *l))).collect();
    if !errors.is_empty() { return Err(Failed { geometry: false, errors, seen: None }); }
    let mut done: Vec<_> = parallel(&out.parts, |b| {
        if let Some(g) = &b.known { return Ok((g.meshes.clone(), g.did.clone(), g.left)); }
        let s = b.solid.as_ref().unwrap();
        let (lo, hi) = shapes::bounds(s);
        let d = hi - lo;
        // Sweep up boolean crumbs far below anything visible.
        let m = shapes::to_mesh(&s.simplify((d.x.max(d.y).max(d.z) * 1e-5).min(1e-3)));
        let r = check::check(&m);
        if r.errors.is_empty() && r.tris <= b.max_tris { return Ok((vec![m], vec![], check::CONSENT as f32)); }
        check::fix_left(&m, b.max_tris).map_err(|e| (e, r.errors))
    });
    for (k, r) in mended(src, params, old, edits, &out, &done) { done[k] = Ok(r); }
    // Too much even before shading: simplify. What is remembered for the next build is the part before this.
    let mut thin: Vec<Option<Mesh>> = vec![];
    if let Some(max) = out.tris {
        let all: Vec<(&[Mesh], f32)> = done.iter().flatten().map(|d| (&d.0[..], d.2)).collect();
        let had: usize = all.iter().flat_map(|p| p.0).map(|m| m.tri.len()).sum();
        if had > max && all.len() == done.len() {
            // The parts as the rules and warnings see them, each in one piece.
            let was: Vec<Part> = out.parts.iter().zip(&all).map(|(b, p)| Part { name: b.name.clone(), color: b.color, pivot: [0.0; 3], mesh: check::join(p.0), crease: b.crease,
                mat: b.mat, stud: 1.0, alpha: b.alpha.unwrap_or(if b.mat == "glass" { 0.5 } else { 1.0 }), shade: vec![] }).collect();
            let sketch = |thin: &[Option<Mesh>]| { let mut now = was.clone(); for (p, t) in now.iter_mut().zip(thin) { if let Some(m) = t { p.mesh = m.clone(); } } now };
            let sum = |now: &[Part]| now.iter().map(|p| p.mesh.tri.len()).sum::<usize>();
            let own: Vec<usize> = out.parts.iter().map(|b| b.file).collect();
            let judge = |p: &[Part]| rules::judge(&out.rules, p, &rules::Files { uses: out.uses.clone(), own: own.clone(), raw: p.to_vec() }, src, &mut vec![]);
            let (fine, known) = (judge(&was), check::Seen::default());
            let mut keep = vec![false; all.len()];
            thin = check::thin(&all, &keep, max);
            let mut now = sketch(&thin);
            // A part that would come loose, flicker or break a rule stays as it was, if the others can make up for it. Rules come before the budget.
            for round in 0..5 {
                let mut about = String::new();
                for (l, e) in judge(&now) { if !fine.iter().any(|f| f.0 == l) { about += &e; about.push(' '); } }
                let broken = !about.is_empty();
                about += &check::upset(&was, &now, &known);
                let words: Vec<&str> = about.split(|c: char| !c.is_alphanumeric() && c != '_').collect();
                let next: Vec<bool> = was.iter().zip(&keep).map(|(p, k)| *k || words.contains(&p.name.as_str())).collect();
                if next == keep || round == 4 {
                    if broken { thin.fill(None); now = was; }
                    break;
                }
                let other = check::thin(&all, &next, max);
                let then = sketch(&other);
                if !broken && sum(&now) <= max && sum(&then) > max { break; }
                (keep, thin, now) = (next, other, then);
            }
            let most: Vec<(usize, String)> = all.iter().zip(&thin).zip(&out.parts).filter_map(|((p, t), b)| {
                let (was, is) = (p.0.iter().map(|m| m.tri.len()).sum::<usize>(), t.as_ref()?.tri.len());
                Some((was - is, format!("{} {was} -> {is}", b.name)))
            }).collect();
            if !most.is_empty() {
                notes.push(format!("tris={max}: simplified {} part{}, {had} -> {} triangles before shading; most in {}", most.len(), if most.len() == 1 { "" } else { "s" }, now.iter().map(|p| p.mesh.tri.len()).sum::<usize>(), rules::top(most)));
            }
        }
    }
    let mut thin = thin.into_iter();
    let mut scene = Scene { name: out.name.clone(), parts: vec![] };
    let mut plans = vec![];
    let mut files = rules::Files { uses: out.uses, ..Default::default() };
    let mut chunks: Vec<Chunk> = out.pieces.iter().map(|p| Chunk { key: p.key.unwrap_or(0), lines: p.lines, steps: p.hit.map_or(p.steps, |h| old[h].steps), warnings: p.warnings.clone(), parts: vec![] }).collect();
    for (b, r) in out.parts.iter().zip(done) {
        match r {
            Err((e, r)) => {
                let who = if r.is_empty() || !edits.is_empty() || errors.len() > 3 { None } else { lang::blame(src, params, old, &b.name) };
                let (l, e) = who.unwrap_or((b.line, if r.is_empty() { e } else { r.join("; ") }));
                errors.push(format!("{}: part {}: {e}", lang::at(src, l), b.name));
            }
            Ok((meshes, did, left)) => {
                notes.extend(did.iter().filter(|d| !d.starts_with("dropped") && !d.starts_with("turned")).map(|d| check::about(&b.name, d)));
                let g = b.known.clone().unwrap_or_else(|| {
                    let (lo, hi) = shapes::bounds(b.solid.as_ref().unwrap());
                    let p = b.pivot.point((lo, hi));
                    Geo { bounds: [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z], pivot: [p.x as f32, p.y as f32, p.z as f32], meshes: meshes.clone(), did, left }
                });
                let pivot = g.pivot;
                chunks[b.chunk].parts.push(g);
                let meshes = thin.next().flatten().map_or(meshes, |m| vec![m]);
                let n = meshes.len();
                for (i, mesh) in meshes.into_iter().enumerate() {
                    scene.parts.push(Part {
                        name: if n == 1 { b.name.clone() } else { format!("{}_{}", b.name, i + 1) },
                        color: b.color, pivot, mesh, crease: b.crease,
                        mat: b.mat, stud: b.stud.or(out.stud).unwrap_or(0.0), alpha: b.alpha.unwrap_or(if b.mat == "glass" { 0.5 } else { 1.0 }), shade: vec![],
                    });
                    // Neon glows evenly, so shading would only add triangles.
                    let strength = b.shade.or(out.shade).unwrap_or(if b.mat == "neon" { 0.0 } else { SHADE });
                    files.own.push(b.file);
                    plans.push(shade::Plan { strength, max_tris: b.max_tris });
                }
            }
        }
    }
    if !errors.is_empty() { return Err(Failed { geometry: true, errors, seen: None }); }
    let names: Vec<(&str, String)> = out.parts.iter().map(|b| (b.name.as_str(), lang::at(src, b.line))).collect();
    if out.rules.iter().any(|r| r.2 > 0) { files.raw = scene.parts.clone(); }
    let (did, drawn) = check::settle(&mut scene.parts, &names, seen);
    notes.extend(did);
    // Studs suit the size of the whole prop: a house gets full ones, a parcel small ones.
    let (lo, hi) = scene.parts.iter().map(|p| p.mesh.bounds()).fold(([f32::MAX; 3], [f32::MIN; 3]), |a, b| (std::array::from_fn(|k| a.0[k].min(b.0[k])), std::array::from_fn(|k| a.1[k].max(b.1[k]))));
    let long = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f32::max);
    let auto = if long >= 6.0 { 1.0 } else if long >= 3.0 { 0.5 } else if long >= 1.5 { 0.25 } else { 0.125 };
    for p in &mut scene.parts { if p.stud == 0.0 { p.stud = auto; } }
    Ok(Model { scene, notes, said: out.warnings.len(), plans, chunks, rules: out.rules, files, drawn, tris: out.tris, early: out.early })
}

type Made = (Vec<Mesh>, Vec<String>, f32);
/// Parts whose surface failed the check, built once more with care. Only what passes every check comes back.
fn mended(src: &str, params: &[(String, f64)], old: &[Chunk], edits: &[lang::Edit], out: &lang::Output, done: &[Result<Made, (String, Vec<String>)>]) -> Vec<(usize, Made)> {
    let bad: Vec<usize> = (0..done.len()).filter(|k| done[*k].as_ref().is_err_and(|e| !e.1.is_empty())).collect();
    if bad.is_empty() { return vec![]; }
    // Parts the last build knew are still known; a part that fails never is.
    let new = lang::mend(src, params, old, edits);
    if !new.errors.is_empty() || new.parts.len() != out.parts.len() { return vec![]; }
    bad.into_iter().filter_map(|k| Some((k, check::mend(new.parts[k].solid.as_ref()?, out.parts[k].max_tris)?))).collect()
}

/// Order-preserving parallel map.
pub fn parallel<T: Sync, U: Send>(items: &[T], f: impl Fn(&T) -> U + Sync) -> Vec<U> {
    let n = std::thread::available_parallelism().map_or(4, |n| n.get()).min(items.len());
    if n < 2 { return items.iter().map(f).collect(); }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let step = (items.len() / (n * 16)).max(1);
    let work = || {
        let mut got = vec![];
        loop {
            let i = next.fetch_add(step, std::sync::atomic::Ordering::Relaxed);
            if i >= items.len() { return got; }
            got.push((i, items[i..(i + step).min(items.len())].iter().map(&f).collect::<Vec<U>>()));
        }
    };
    let mut all: Vec<(usize, Vec<U>)> = std::thread::scope(|s| {
        let hs: Vec<_> = (1..n).map(|_| s.spawn(work)).collect();
        let mine = work();
        hs.into_iter().flat_map(|h| h.join().unwrap()).chain(mine).collect()
    });
    all.sort_unstable_by_key(|x| x.0);
    all.into_iter().flat_map(|x| x.1).collect()
}

fn n(x: f32) -> String { lang::num(((x as f64) * 100.0).round() / 100.0) }
fn v3(p: V3) -> String { format!("{},{},{}", n(p[0]), n(p[1]), n(p[2])) }

/// One line per part plus warnings. Second value: number of parts that failed.
pub fn receipt(scene: &Scene, notes: &[String], old: Option<&Scene>, full: bool) -> (String, usize) {
    receipt_of(scene, notes, &[], old, full, &checked(scene))
}
/// What is wrong with each part, and between them.
pub fn checked(scene: &Scene) -> (Vec<Report>, Vec<String>) { checked_with(scene, None) }
/// The same, naming lines of the script it was built from and changes that help.
pub fn checked_with(scene: &Scene, script: Option<check::Script>) -> (Vec<Report>, Vec<String>) {
    std::thread::scope(|s| {
        let r = s.spawn(|| check::relations_with(&scene.parts, script));
        (parallel(&scene.parts, |p| check::check(&p.mesh)), r.join().unwrap())
    })
}
/// What shading cost a part, where taking it away would save something.
pub(crate) fn shading(p: &Part, added: usize) -> Option<String> { (added >= 200 && added * 10 >= p.mesh.tri.len()).then(|| format!("shading +{added}")) }
pub fn receipt_of(scene: &Scene, notes: &[String], added: &[usize], old: Option<&Scene>, full: bool, (reports, near): &(Vec<Report>, Vec<String>)) -> (String, usize) {
    let (lo, hi) = scene.bounds();
    let size = |a: V3, b: V3| format!("{}x{}x{}", n(b[0] - a[0]), n(b[1] - a[1]), n(b[2] - a[2]));
    let mut o = String::new();
    let tris: usize = reports.iter().map(|r| r.tris).sum();
    let _ = writeln!(o, "{}: {} part{}, {tris} tris, {} studs, y {}..{}", scene.name, scene.parts.len(),
        if scene.parts.len() == 1 { "" } else { "s" }, size(lo, hi), n(lo[1]), n(hi[1]));
    let w = scene.parts.iter().map(|p| p.name.chars().count()).max().unwrap_or(4).max(4);
    let _ = writeln!(o, "{:w$} {:>5} {:>6} {:>5} {:>6} {:>8} {:>16} {:>18} {:>18}  color   material", "part", "tris", "closed", "holes", "solids", "volume", "size", "center", "pivot");
    let mut bad = 0;
    let diff = old.map(|o| changes(o, scene));
    let mut same = 0;
    for (i, (p, r)) in scene.parts.iter().zip(reports).enumerate() {
        bad += !r.errors.is_empty() as usize;
        // A rebuild shows what moved; the rest is as the reader last saw it.
        // A new triangle count shows as a row: it may be a budget, or only shading from a neighbour.
        let count = old.and_then(|o| o.parts.iter().find(|q| q.name == p.name)).map_or(0, |q| q.mesh.tri.len());
        if diff.as_ref().is_some_and(|d| r.errors.is_empty() && !d.iter().any(|c| c.0 == p.name)) && r.tris * 10 >= count * 9 && r.tris <= count + 1000 { same += 1; continue; }
        let c = [0, 1, 2].map(|k| (r.min[k] + r.max[k]) / 2.0);
        let _ = writeln!(o, "{:w$} {:>5} {:>6} {:>5} {:>6} {:>8} {:>16} {:>18} {:>18}  #{:02x}{:02x}{:02x} {}{}", p.name, r.tris,
            if r.closed { "yes" } else { "NO" }, r.holes.map_or("?".into(), |h| h.to_string()), r.solids, n(r.volume as f32),
            size(r.min, r.max), v3(c), v3(p.pivot), p.color[0], p.color[1], p.color[2],
            if p.alpha < 1.0 { format!("{} alpha {}", p.mat, n(p.alpha)) } else if p.mat == "studs" && p.stud != 1.0 { format!("studs {}", n(p.stud)) } else { p.mat.into() },
            added.get(i).and_then(|a| shading(p, *a)).map_or(String::new(), |s| format!(", {s}")));
    }
    if let Some(d) = diff {
        if same > 0 { let _ = writeln!(o, "{same} part{} as before", if same == 1 { "" } else { "s" }); }
        let more = if d.len() > 12 { format!("; and {} more", d.len() - 12) } else { String::new() };
        let list: Vec<&str> = d.iter().take(12).map(|c| c.1.as_str()).collect();
        let _ = writeln!(o, "changed since last build: {}{more}", if d.is_empty() { "nothing".into() } else { list.join("; ") });
    }
    for x in notes { let _ = writeln!(o, "{}{x}", if x.starts_with("warn ") { "" } else { "note: " }); }
    for (p, r) in scene.parts.iter().zip(reports) {
        for e in &r.errors { let _ = writeln!(o, "ERROR {}: {e}", p.name); }
        for e in r.warnings.iter().filter(|w| (full || !w.contains("sliver")) && (p.alpha >= 1.0 || !w.contains("nobody can see"))) { let _ = writeln!(o, "warn {}: {e}", p.name); }
    }
    for e in near { let _ = writeln!(o, "warn {e}"); }
    (o, bad)
}

/// What the Carve module needs to know about each part: name, colour, material, size, centre and the pivot if it is elsewhere.
struct Look { name: String, color: String, mat: String, size: String, mid: String, pivot: String }
fn looks(scene: &Scene) -> impl Iterator<Item = Look> + '_ {
    let v = |p: V3| p.map(|x| lang::num((x as f64 * 1000.0).round() / 1000.0 + 0.0)).join(",");
    scene.parts.iter().map(move |p| {
        let (a, b) = p.mesh.bounds();
        let [r, g, l] = p.color;
        let mid = [0, 1, 2].map(|k| (a[k] + b[k]) / 2.0);
        let mat = if p.mat == "studs" { &*if p.stud == 1.0 { "Studs".to_string() } else { format!("Studs{}", p.stud) } } else { MATERIALS.iter().find(|m| m.0 == p.mat).map_or("Plastic", |m| m.1) };
        let mat = if p.alpha < 1.0 { format!("{mat}:{}", lang::num(((1.0 - p.alpha) as f64 * 100.0).round() / 100.0)) } else { mat.to_string() };
        let far = (0..3).any(|k| (p.pivot[k] - mid[k]).abs() > 5e-4);
        Look { name: p.name.to_string(), color: format!("{r:02x}{g:02x}{l:02x}"), mat, size: v([0, 1, 2].map(|k| b[k] - a[k])), mid: v(mid), pivot: if far { v(p.pivot) } else { String::new() } }
    })
}

/// Mesh names that carry all of it, so the call that places the model stays short. Roblox keeps mesh names, up to 100
/// letters; None if one would be longer, and then the call lists the parts.
pub fn mesh_names(scene: &Scene) -> Option<Vec<String>> {
    looks(scene).map(|l| {
        let s = [&l.name, &l.color, &l.mat, &l.size, &l.mid, &l.pivot].map(|s| s.as_str()).join("|");
        (s.chars().count() <= 100 && !l.name.contains('|')).then_some(s)
    }).collect()
}

fn studio_args(scene: &Scene, asset: &str) -> String {
    let mut o = format!(".v4({:?},{asset},nil,{{", scene.name);
    for (i, l) in looks(scene).enumerate() {
        let _ = write!(o, "{}{{{:?},\"{}\",\"{}\",{},{}", if i > 0 { "," } else { "" }, l.name, l.color, l.mat, l.size, l.mid);
        if !l.pivot.is_empty() { let _ = write!(o, ",{}", l.pivot); }
        o.push('}');
    }
    o + "})"
}

/// One line for a place that has the Carve module; ID is the uploaded asset, or nil for a model already in Workspace.
pub fn studio_call(scene: &Scene) -> String {
    let args = if mesh_names(scene).is_some() { format!(".v4({:?},ID,nil)", scene.name) } else { studio_args(scene, "ID") };
    format!("return require(game.ServerStorage.Carve){args}")
}

/// The same as a script that needs nothing installed.
pub fn studio_script(scene: &Scene) -> String {
    format!("-- Made by carve. Import the GLB into Workspace, then run this once.\nlocal carve = (function()\n{STUDIO}end)()\nreturn carve{}\n", studio_args(scene, "nil"))
}

/// Luau that puts the Carve module into a place, or updates it.
pub fn studio_install() -> String {
    format!("-- With an MCP: run this once per place. Then for each model upload out.glb and run the line from `carve studio out.glb`,\n-- with ID = the asset id (nil if it is already in Workspace) and the next nil = a Vector3 to put it at. It sets sizes, places,\n-- colours, materials, pivots and anchoring, and waits until it shows. By hand: import out.glb, run out.luau in the command bar.\nlocal s = game:GetService(\"ServerStorage\")\nlocal old = s:FindFirstChild(\"Carve\")\nif old then\n\tassert(old:IsA(\"ModuleScript\") and old.Source:find(\"^%s*%-%- Carve:\"), \"ServerStorage has something else called Carve\")\n\told:Destroy()\nend\nlocal m = Instance.new(\"ModuleScript\")\nm.Name = \"Carve\"\nm.Source = [==[\n{STUDIO}]==]\nm.Parent = s\nreturn \"carve: installed\"\n")
}

const STUDIO: &str = include_str!("studio.luau");

/// Volume (last) and its first moments, which stay put however the surface is cut into triangles.
pub(crate) fn mass(m: &Mesh) -> [f64; 4] {
    let o = m.bounds().0;
    (0..m.tri.len()).fold([0.0; 4], |mut s, t| {
        let [a, b, c] = m.corners(t).map(|p| [0, 1, 2].map(|k| p[k] as f64 - o[k] as f64));
        let v = (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
        for k in 0..3 { s[k] += v * (a[k] + b[k] + c[k]) / 4.0; }
        s[3] += v;
        s
    })
}

/// (part, what is different about it)
fn changes(old: &Scene, new: &Scene) -> Vec<(String, String)> {
    let mut c: Vec<(String, String)> = new.parts.iter().filter_map(|p| match old.parts.iter().find(|q| q.name == p.name) {
        None => Some((p.name.clone(), format!("+{}", p.name))),
        Some(q) => {
            let (a, b) = (q.mesh.bounds(), p.mesh.bounds());
            let far = |a: V3, b: V3| (0..3).any(|k| (a[k] - b[k]).abs() > 1e-3);
            let dim = |b: (V3, V3)| [0, 1, 2].map(|k| b.1[k] - b.0[k]);
            let mut d = vec![];
            // Shading splits triangles depending on what stands nearby, so then only the solid itself counts.
            let baked = !q.shade.is_empty() && !p.shade.is_empty();
            let (was, is) = (q.mesh.tri.len(), p.mesh.tri.len());
            if was != is && !baked { d.push(format!("tris {}->{}", q.mesh.tri.len(), p.mesh.tri.len())); }
            if far(a.0, b.0) || far(a.1, b.1) {
                let mid = |b: (V3, V3)| [0, 1, 2].map(|k| (b.0[k] + b.1[k]) / 2.0);
                // Too small to show in the numbers still counts as a change of shape.
                for (what, x, y) in [("size", v3(dim(a)), v3(dim(b))), ("center", v3(mid(a)), v3(mid(b)))] {
                    if x != y { d.push(format!("{what} {x}->{y}")); }
                }
                if d.is_empty() { d.push("shape".into()); }
            }
            if q.color != p.color { d.push("color".into()); }
            if q.mat != p.mat || q.mat == "studs" && q.stud != p.stud || q.alpha != p.alpha { d.push("material".into()); }
            if far(q.pivot, p.pivot) { d.push("pivot".into()); }
            if d.is_empty() && baked {
                let (a, b, size) = (mass(&q.mesh), mass(&p.mesh), dim(b));
                let slack = 1e-5 * b[3].abs().max(1e-6);
                let wide = size.iter().fold(1.0f64, |w, s| w.max(*s as f64));
                if (a[3] - b[3]).abs() > slack || (0..3).any(|k| (a[k] - b[k]).abs() > slack * wide) { d.push("shape".into()); }
            } else if d.is_empty() && q.mesh.tri.len() == p.mesh.tri.len()
                && q.mesh.pos.iter().zip(&p.mesh.pos).any(|(a, b)| far(*a, *b)) { d.push("shape".into()); }
            if d.is_empty() { None } else { Some((p.name.clone(), format!("{} ({})", p.name, d.join(", ")))) }
        }
    }).collect();
    c.extend(old.parts.iter().filter(|q| !new.parts.iter().any(|p| p.name == q.name)).map(|q| (q.name.clone(), format!("-{}", q.name))));
    c
}

pub fn help() -> String {
    include_str!("help.txt").replace("MATERIALS", &MATERIALS.iter().map(|m| m.0).collect::<Vec<_>>().join(" "))
        .replace("COLORNAMES", &lang::COLORS.iter().map(|c| c.0).filter(|c| *c != "gray").collect::<Vec<_>>().join(" "))
}
