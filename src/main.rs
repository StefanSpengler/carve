use carve::{app, cache, check, glb, lang, mesh::Scene, render::{self, compare}, send, shade};
use std::process::exit;

fn die(code: i32, msg: &str) -> ! {
    eprintln!("{msg}");
    exit(code)
}

/// Print, and carry on when nobody listens any more, as in `carve build .. | head -3`: the files still get written.
fn say(text: &str) { let _ = std::io::Write::write_all(&mut std::io::stdout(), text.as_bytes()); }

fn read(path: &str) -> Vec<u8> {
    let r = if path == "-" {
        let mut b = vec![];
        std::io::Read::read_to_end(&mut std::io::stdin(), &mut b).map(|_| b)
    } else { std::fs::read(path) };
    r.unwrap_or_else(|e| die(3, &format!("ERROR can not read {path}: {e}")))
}

/// Write beside the target, then rename, so a crash never leaves half a file.
fn save(path: &str, bytes: &[u8]) {
    let tmp = format!("{path}.tmp{}", std::process::id());
    std::fs::write(&tmp, bytes).and_then(|_| std::fs::rename(&tmp, path)).unwrap_or_else(|e| {
        let _ = std::fs::remove_file(&tmp);
        die(3, &format!("ERROR can not write {path}: {e}"))
    });
}

fn main() {
    let start = std::time::Instant::now();
    std::panic::set_hook(Box::new(|i| eprintln!("ERROR internal bug in carve, nothing was written: {i}")));
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or("help".into());
    if cmd == "send" { return send::run(args).map_or_else(|(code, m)| die(code, &format!("ERROR {m}")), |t| say(&t)); }
    let (mut input, mut out, mut png, mut only) = (None, None, None, None);
    let (mut views, mut close): (Option<String>, Option<String>) = (None, None);
    let (mut tile, mut cut, mut params, mut scale, mut tris) = (None, None, vec![], 1.0f32, check::MAX_TRIS);
    let (mut refs, mut fits) = (vec![], vec![]);
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| die(3, &format!("ERROR {a} needs a value")));
        let number = |s: &str| s.parse::<f64>().unwrap_or_else(|_| die(3, &format!("ERROR {s} is not a number")));
        match a.as_str() {
            "-o" => out = Some(val()),
            "-p" => png = Some(val()),
            "--views" => views = Some(val()),
            "--close" => close = Some(val()),
            "--only" => only = Some(val()),
            "--ref" => refs.push(val()),
            "--fit" => fits.push(val()),
            "--tile" => tile = Some((number(&val()) as usize).clamp(64, 2048)),
            "--tris" => tris = (number(&val()) as usize).clamp(4, check::MAX_TRIS),
            "--cut" => {
                let v = val();
                let ax = v.split_once('=').and_then(|(k, n)| ["x", "y", "z"].iter().position(|a| *a == k).map(|k| (k, number(n) as f32)));
                cut = Some(ax.unwrap_or_else(|| die(3, "ERROR --cut looks like y=1.5")));
            }
            "--set" => {
                let v = val();
                let (k, n) = v.split_once('=').unwrap_or_else(|| die(3, "ERROR --set looks like w=4"));
                params.push((k.to_string(), number(n)));
            }
            "--unit" => scale = match val().as_str() { "stud" => 1.0, "meter" => 0.28, _ => die(3, "ERROR --unit is stud or meter") },
            _ if input.is_none() && (a == "-" || !a.starts_with('-')) => input = Some(a),
            _ => die(3, &format!("ERROR unknown option {a}; see: carve help")),
        }
    }
    if ["help", "-h", "--help"].contains(&cmd.as_str()) { return say(&app::help()); }
    if cmd == "studio" {
        let Some(f) = input else { return say(&app::studio_install()) };
        return say(&(app::studio_call(&glb::read(&read(&f)).unwrap_or_else(|e| die(3, &format!("ERROR {f}: {e}")))) + "\n"));
    }
    if !["build", "view", "check", "fix"].contains(&cmd.as_str()) { die(3, &format!("ERROR unknown command {cmd}; have build view check fix send studio help")); }
    let input = input.unwrap_or_else(|| die(3, &format!("ERROR {cmd} needs a file")));
    if (cmd == "view" && png.is_none()) || (cmd == "fix" && out.is_none()) { die(3, &format!("ERROR {cmd} needs {}", if cmd == "view" { "-p out.png" } else { "-o out.glb" })); }

    if png.is_none() && !(refs.is_empty() && fits.is_empty()) { die(3, "ERROR --ref needs -p out.png for the picture it makes"); }
    let tile = tile.unwrap_or(if refs.is_empty() { 256 } else { 384 });
    let asked_refs = compare::asked(&refs, &fits).unwrap_or_else(|e| die(3, &format!("ERROR {e}")));
    let mut bytes = read(&input);
    if !bytes.starts_with(b"glTF") { bytes = String::from_utf8(bytes).map_or_else(|e| e.into_bytes(), |s| lang::gather(&input, s).into_bytes()); }
    // The last build of the same output: known to be right only while every file is as it left it.
    let slot = out.clone().filter(|_| cmd == "build" && std::env::var_os("CARVE_NO_CACHE").is_none());
    let mut h = cache::Hash::new();
    h.bytes(&bytes); h.u(scale.to_bits() as u64);
    for (k, v) in &params { h.bytes(k.as_bytes()); h.u(v.to_bits()); }
    let key = h.done();
    let mut h = cache::Hash::new();
    h.bytes(format!("{views:?}{close:?}{only:?}{tile}{cut:?}{refs:?}{fits:?}").as_bytes());
    for r in &asked_refs { h.bytes(&r.file); }
    let look = h.done();
    if let (Some(o), Some(t)) = (&slot, slot.as_ref().and_then(|s| cache::Top::load(s)).filter(|t| t.key == key)) {
        let is = |p: &std::path::Path, h: u128| std::fs::read(p).ok().filter(|b| cache::of(b) == h).map(|b| b.len());
        let lua = std::path::Path::new(o).with_extension("luau");
        if let (Some(size), Some(_), true) = (is(o.as_ref(), t.glb), is(&lua, t.lua), png.as_ref().is_none_or(|p| t.png.0 == look && is(p.as_ref(), t.png.1).is_some())) {
            say(&t.text);
            if png.is_some() { say(&t.refs); }
            if let Some(p) = &png { say(&format!("preview {p}\n")); }
            say(&format!("wrote {o} ({:.1} KB) and {}; into Roblox: carve studio {o}\n", size as f64 / 1024.0, lua.display()));
            return say(&format!("ok in {:.0} ms\n", start.elapsed().as_secs_f64() * 1000.0));
        }
    }
    // Before the build, so that a bad picture does not cost one.
    let pics = compare::load(asked_refs).unwrap_or_else(|e| die(3, &format!("ERROR {e}")));
    let mut work = slot.as_ref().and_then(|s| cache::Work::load(s)).unwrap_or_default();
    let not_written = |out: &Option<String>| match out {
        Some(o) if std::path::Path::new(o).exists() => format!("\n{o} NOT updated; the file there is from an earlier build"),
        Some(o) => format!("\n{o} not written"),
        None => String::new(),
    };
    let mut script = None;
    let (mut scene, mut notes, added) = if bytes.starts_with(b"glTF") {
        let s = glb::read(&bytes).unwrap_or_else(|e| die(3, &format!("ERROR {input}: {e}")));
        (s, vec![], vec![])
    } else {
        if cmd == "check" || cmd == "fix" { die(3, &format!("ERROR {input} is not a GLB file")); }
        let src = String::from_utf8(bytes).unwrap_or_else(|_| die(3, &format!("ERROR {input} is neither a GLB nor text")));
        match app::build_with(&src, &params, &mut work) {
            Ok(d) => { script = Some(src); (d.scene, d.notes, d.added) }
            Err(e) => {
                // The model itself is sound, so show what broke the rule.
                if let (Some(p), Some((scene, about))) = (&png, &e.seen) {
                    let views = if views.is_some() { views.iter().flat_map(|v| v.split(',')).map(str::to_string).collect() } else { ["iso", "back", "front", "top"].map(String::from).to_vec() };
                    if let Ok(pic) = render::render(scene, &render::ViewOpts { views, tile, cut, auto: about.is_empty(), close: about.clone() }) {
                        save(p, &pic);
                        say(&format!("preview {p} shows the model that breaks the rule\n"));
                    }
                }
                die(if e.geometry { 2 } else { 1 }, &format!("ERROR {}{}", e.errors.join("\nERROR "), not_written(&out)))
            }
        }
    };
    if cmd == "fix" {
        let plans: Vec<_> = scene.parts.iter().map(|p| if p.shade.is_empty() { 0.0 } else { 0.8 }).collect();
        let mut todo = vec![];
        let mut parts = vec![];
        for (p, plan) in scene.parts.iter().zip(plans) {
            let (ms, did, _) = check::fix_left(&p.mesh, tris).unwrap_or_else(|e| die(2, &format!("ERROR {}: {e}{}", p.name, not_written(&out))));
            for d in &did { notes.push(check::about(&p.name, d)); }
            let n = ms.len();
            for (i, mesh) in ms.into_iter().enumerate() {
                let name = if n == 1 { p.name.clone() } else { format!("{}_{}", p.name, i + 1) };
                // A new mesh needs new shading, but no more triangles than were asked for.
                todo.push(shade::Plan { strength: plan, max_tris: mesh.tri.len() });
                parts.push(carve::mesh::Part { name, mesh, ..p.clone() });
            }
        }
        scene.parts = parts;
        shade::bake(&mut scene, &todo);
    }

    // Judge what is really in the file: encode, decode, then check the decoded copy.
    let mut file = vec![];
    if cmd == "build" || cmd == "fix" {
        glb::merge(&mut scene, scale);
        file = glb::write(&scene, scale);
        let mut back = glb::read(&file).unwrap_or_else(|e| die(2, &format!("ERROR exported file does not read back: {e}")));
        if scale != 1.0 {
            for p in &mut back.parts { for q in p.mesh.pos.iter_mut().chain([&mut p.pivot]) { *q = q.map(|c| c / scale); } }
        }
        let differs = |what: String| die(2, &format!("ERROR bug in carve: the exported file does not match the model: {what}{}", not_written(&out)));
        for (a, b) in back.parts.iter().zip(&scene.parts) {
            let look = |p: &carve::mesh::Part| [("name", p.name.clone()), ("tris", p.mesh.tri.len().to_string()), ("color", format!("{:?}", p.color)), ("mat", p.mat.into()),
                ("stud", p.stud.to_string()), ("alpha", p.alpha.to_string()), ("shaded tris", p.shade.len().to_string())];
            if let Some((g, w)) = look(a).into_iter().zip(look(b)).find(|(g, w)| g != w) { differs(format!("part {} has {} {}, not {}", b.name, g.0, g.1, w.1)); }
        }
        if back.parts.len() != scene.parts.len() { differs(format!("{} parts, not {}", back.parts.len(), scene.parts.len())); }
        scene = back;
    }
    let old: Option<Scene> = out.as_ref().filter(|_| cmd == "build").and_then(|o| std::fs::read(o).ok()).and_then(|b| glb::read(&b).ok());
    let list = |s: &Option<String>| s.iter().flat_map(|s| s.split(',')).map(str::to_string).collect::<Vec<_>>();
    let (mut some, mut near, mut asked) = (vec![], vec![], vec![]);
    let mut few = Scene::default();
    if png.is_some() {
        // The picture is only for looking at, so a wrong name costs a note and not the build.
        for (flag, names, found) in [("--only", list(&only), &mut some), ("--close", list(&close), &mut near)] {
            for x in names {
                let parts = || scene.parts.iter().map(|p| p.name.as_str());
                // A part that was split goes by the name in the script too.
                let is = |p: &str| p == x || !parts().any(|q| q == x) && p.strip_prefix(x.as_str()).and_then(|r| r.strip_prefix('_')).is_some_and(|r| !r.is_empty() && r.bytes().all(|c| c.is_ascii_digit()));
                if !parts().any(is) { asked.push(format!("{flag}: no part {x}{}", carve::lang::closest(&x, parts()).map_or(String::new(), |c| format!("; closest is {c}")))); }
                for p in parts().filter(|p| is(p)) { if !found.iter().any(|f| f == p) { found.push(p.to_string()); } }
            }
        }
        if !pics.is_empty() {
            for (flag, given) in [("--views", views.is_some()), ("--close", close.is_some())] { if given { asked.push(format!("{flag} does nothing with --ref")); } }
            near.clear();
        }
        if near.len() > 6 { asked.push(format!("--close takes 6 parts at most; left out {}", near.split_off(6).join(","))); }
        if !some.is_empty() {
            let hidden: Vec<String> = near.iter().filter(|n| !some.contains(n)).cloned().collect();
            if !hidden.is_empty() { asked.push(format!("--close: {} not in --only; drawn as well", hidden.join(","))); some.extend(hidden); }
            few.name = scene.name.clone();
            few.parts = scene.parts.iter().filter(|p| some.contains(&p.name)).cloned().collect();
        }
    }
    let shown = if !some.is_empty() { &few } else { &scene };
    // The picture and the checks look at the same finished scene, so neither waits for the other.
    let pics = &pics;
    let (picture, told) = std::thread::scope(|s| {
        let (auto, part) = (views.is_none() && near.is_empty(), !few.parts.is_empty());
        let views = if views.is_some() { list(&views) } else { ["iso", "back", "front", "top"].map(String::from).to_vec() };
        let opts = render::ViewOpts { views, tile, cut, close: near, auto };
        let p = png.as_ref().map(|_| s.spawn(move || if pics.is_empty() { render::render(shown, &opts).map(|p| (p, String::new())) }
            else { compare::compare(shown, pics, tile, cut, part) }));
        let told = (cmd != "view").then(|| {
            let c = app::checked_with(&scene, script.as_deref().map(|src| check::Script { src, params: &params, chunks: &work.chunks, early: &work.early }));
            let (text, bad) = app::receipt_of(&scene, &notes, &added, old.as_ref(), cmd != "build", &c);
            (text, bad, if slot.is_some() && bad == 0 { app::receipt_of(&scene, &notes, &added, Some(&scene), false, &c).0 } else { String::new() })
        });
        (p.map(|p| p.join().unwrap()), told)
    });
    let mut ok = true;
    let mut top = cache::Top { key, ..Default::default() };
    if let Some((text, bad, again)) = told {
        say(&text);
        ok = bad == 0;
        top.text = again;
    }
    if let (Some(p), Some(r)) = (&png, picture) {
        let (pic, refs) = r.unwrap_or_else(|e| die(3, &format!("ERROR preview: {e}")));
        // With something to say about the picture, the next run has to say it again.
        if asked.is_empty() { top.png = (look, cache::of(&pic)); }
        save(p, &pic);
        say(&refs);
        top.refs = refs;
        for a in &asked { say(&format!("note: {a}\n")); }
        say(&format!("preview {p}\n"));
    }
    if !ok { die(2, &format!("FAILED{}", not_written(&out))); }
    if let Some(o) = &out {
        let lua = std::path::Path::new(o).with_extension("luau").display().to_string();
        save(o, &file);
        let code = app::studio_script(&scene);
        save(&lua, code.as_bytes());
        if let Some(s) = &slot {
            (top.glb, top.lua) = (cache::of(&file), cache::of(code.as_bytes()));
            top.store(s);
            work.store(s);
        }
        say(&format!("wrote {o} ({:.1} KB) and {lua}; into Roblox: carve studio {o}\n", file.len() as f64 / 1024.0));
    }
    say(&format!("ok in {:.0} ms\n", start.elapsed().as_secs_f64() * 1000.0));
}
