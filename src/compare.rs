//! `--ref`: a picture beside the model from the same side at the same scale, and where the two differ.
//!
//! Three kinds of coordinates: pixels of the full picture; studs on screen from the model's middle, y down
//! (what `Cam` gives at scale 1); and world axes, which are all the user ever hears about.
use super::*;

/// One `--ref` as asked for, with the file still packed. World 0 lies at pixel `fit[0], fit[1]`; `fit[2]` is pixels per stud.
pub struct Ask { view: usize, path: String, crop: Option<[i64; 4]>, fit: Option<[f32; 3]>, pub file: Vec<u8> }

/// The part of a picture to compare with; `at` is its first pixel in the full picture.
pub struct Pic { view: usize, fit: Option<[f32; 3]>, at: [usize; 2], w: usize, h: usize, px: Vec<[u8; 4]>, seen: Option<Seen> }

/// What stands out from the background, one cell for `n` x `n` pixels. The box is in cells, its end not included.
/// `maybe` is a small spot in the background's colour: a hole or paint, so whatever the model has there is right.
struct Seen { n: usize, w: usize, on: Vec<bool>, maybe: Vec<bool>, area: usize, lo: [usize; 2], hi: [usize; 2] }

const MAX_FILE: u64 = 256 << 20;

/// Reads what `--ref` and `--fit` say, and the files.
pub fn asked(refs: &[String], fits: &[String]) -> Result<Vec<Ask>, String> {
    let view = |flag: &str, s: &str| {
        let (v, rest) = s.split_once('=').ok_or_else(|| format!("{flag} looks like {}", if flag == "--ref" { "left=sheet.png or left=sheet.png@x,y,w,h" } else { "left=px,py,scale" }))?;
        let i = VIEWS.iter().position(|w| w.0 == v).ok_or_else(|| format!("{flag}: unknown view '{v}'; valid: {}", VIEWS.map(|v| v.0).join(" ")))?;
        Ok::<_, String>((i, rest.to_string()))
    };
    if refs.len() > 8 { return Err("--ref: 8 pictures at most".into()); }
    let mut out = vec![];
    for r in refs {
        let (view, mut path) = view("--ref", r)?;
        let mut crop = None;
        // Names like icon@2x.png have an @ of their own.
        if let Some((p, c)) = path.rsplit_once('@').filter(|(_, c)| c.contains(',') && c.bytes().all(|c| b"0123456789,.- ".contains(&c))) {
            let n: Vec<i64> = c.split(',').filter_map(|n| n.trim().parse::<f64>().ok()).map(|n| n.round() as i64).collect();
            let n: [i64; 4] = n.try_into().ok().filter(|n: &[i64; 4]| n[2] > 0 && n[3] > 0 && c.split(',').count() == 4).ok_or_else(|| format!("--ref: the crop @{c} should be @x,y,w,h in pixels"))?;
            (crop, path) = (Some(n), p.to_string());
        }
        // Shells leave the ~ alone behind a =.
        if let (Some(rest), Some(home)) = (path.strip_prefix("~/"), std::env::var_os("HOME")) { path = std::path::Path::new(&home).join(rest).to_string_lossy().into(); }
        let long = std::fs::metadata(&path).is_ok_and(|m| m.len() > MAX_FILE);
        if long { return Err(format!("{path} is over 256 MB; make it smaller")); }
        let file = std::fs::read(&path).map_err(|e| format!("can not read {path}: {e}"))?;
        out.push(Ask { view, path, crop, fit: None, file });
    }
    for f in fits {
        let (view, v) = view("--fit", f)?;
        let n: Vec<f32> = v.split(',').filter_map(|n| n.trim().parse().ok()).filter(|n: &f32| n.abs() < 1e7).collect();
        let n: [f32; 3] = n.try_into().ok().filter(|n: &[f32; 3]| n[2] > 1e-4 && v.split(',').count() == 3)
            .ok_or_else(|| format!("--fit {f}: want px,py,scale: the pixel where world 0 lies and the pixels per stud, as in left=430,263,10"))?;
        // Two pictures of one side take their fits in order.
        out.iter_mut().find(|r| r.view == view && r.fit.is_none()).ok_or_else(|| format!("--fit {f}: no --ref {} for it", VIEWS[view].0))?.fit = Some(n);
    }
    Ok(out)
}

pub fn load(refs: Vec<Ask>) -> Result<Vec<Pic>, String> {
    refs.into_iter().map(|r| {
        let (at, w, h, px) = decode(&r.file, r.crop).map_err(|e| format!("{}: {e}", r.path))?;
        let seen = find(w, h, &px);
        let name = VIEWS[r.view].0;
        match (seen, r.fit) {
            (Err(why), None) => Err(format!("ref {name}: {why} in {}, so crop it closer with @x,y,w,h, or say where the model lies: --fit {name}=px,py,scale (the pixel of world 0, pixels per stud)", r.path)),
            (seen, fit) => Ok(Pic { view: r.view, fit, at, w, h, px, seen: seen.ok() }),
        }
    }).collect()
}

/// One row for each picture: picture, model, picture with the model's outline. Also what to say about them.
/// `part`: only some of the model is shown, so what else the picture has is no surprise.
pub fn compare(scene: &Scene, pics: &[Pic], t: usize, cut: Option<(usize, f32)>, part: bool) -> Result<(Vec<u8>, String), String> {
    let m = Model::new(scene, cut)?;
    let done = parallel(pics, |p| {
        let (name, f, up) = VIEWS[p.view];
        let cam = Cam::new(f, up, m.mid);
        let b = extent(&m, &cam);
        let fit = p.fit.unwrap_or_else(|| p.seen.as_ref().map_or([0.0, 0.0, 1.0], |s| auto(&m, &cam, b, p, s)));
        let cam = Cam { s: fit[2], ox: fit[0] + dot(m.mid, cam.r) * fit[2], oy: fit[1] - dot(m.mid, cam.u) * fit[2], ..cam };
        let (text, frame) = judge(&m, &cam, b, p, fit, part);
        (Tile::new(&m, &Shot { name, f, up, spot: None, frame: Some(frame), hidden: false }, t), cam, text)
    });
    let (mut tiles, mut cams, mut text) = (vec![], vec![], String::new());
    for (tile, cam, say) in done { tiles.push(tile); cams.push(cam); text += &say; }
    let (_, h, model) = paint(&tiles, 1, t);
    let w = t * 3;
    let mut out = vec![255u8; w * h * 3];
    for (row, line) in out.chunks_exact_mut(w * 3).zip(model.chunks_exact(t * 3)) { row[t * 3..t * 6].copy_from_slice(line); }
    for (i, tile) in tiles.iter().enumerate() {
        let plain = picture(tile, &pics[i], &cams[i]);
        let on = shape(&m, &tile.cam, t, t).0;
        for (col, what) in [" PICTURE", " MODEL", " BOTH"].into_iter().enumerate() {
            let at = i * t * w + col * t;
            if col != 1 {
                for y in 0..t { out[(at + y * w) * 3..][..t * 3].copy_from_slice(&plain[y * t * 3..][..t * 3]); }
            }
            if col == 2 {
                let thick = t.div_ceil(512);
                let set = |x: usize, y: usize| x < t && y < t && on[y * t + x];
                for y in 1..t { for x in 1..t {
                    if set(x, y) && (1..=thick).any(|d| !set(x - d.min(x), y) || !set(x + d, y) || !set(x, y - d.min(y)) || !set(x, y + d)) {
                        out[(at + y * w + x) * 3..][..3].copy_from_slice(&[255, 40, 40]);
                    }
                } }
            }
            tile.overlay(&mut Image { t: t as i32, at, w, px: &mut out }, what);
        }
    }
    Ok((png(w, h, &out), text))
}

// ---------------------------------------------------------------- model against picture

/// Which pixels the model covers, with what is in front there: depth and part.
fn shape(m: &Model, cam: &Cam, w: usize, h: usize) -> (Vec<bool>, Vec<(f32, u32)>) {
    let flat = projected(m, cam);
    let mut b = raster(m, cam, &flat, w, h, 0, h, false);
    if m.alpha.iter().any(|a| *a < 1.0) {
        let g = raster(m, cam, &flat, w, h, 0, h, true);
        for i in 0..w * h { if g.z[i] < b.z[i] { (b.z[i], b.code[i]) = (g.z[i], g.code[i]); } }
    }
    let part = |c: u32| if c == NONE { c } else if c & BACK == 0 && c & CAP != 0 { c & !CAP } else { m.tris[(c & !BACK) as usize].part };
    (b.code.iter().map(|c| *c != NONE).collect(), b.z.iter().zip(&b.code).map(|(z, c)| (*z, part(*c))).collect())
}

/// Box of what a section cut leaves of the model.
fn extent(m: &Model, cam: &Cam) -> Box2 {
    let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
    let mut add = |p: V3| { let q = cam.project(p); for k in 0..2 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); } };
    for t in &m.tris { for i in 0..3 {
        let (p, q) = (t.p[i], t.p[(i + 1) % 3]);
        let Some((a, v)) = m.cut else { add(p); continue };
        if p[a] <= v { add(p); }
        if (p[a] < v) != (q[a] < v) { let f = (v - p[a]) / (q[a] - p[a]); add(std::array::from_fn(|k| p[k] + (q[k] - p[k]) * f)); }
    } }
    [lo, hi]
}

impl Pic {
    /// Box of the object, in pixels of the full picture.
    fn bounds(&self, s: &Seen) -> Box2 { [s.lo, s.hi].map(|c| [0, 1].map(|k| (self.at[k] + c[k] * s.n) as f32)) }
}

/// The scale and place where model and object cover each other best, starting from their boxes.
/// Boxes alone would be thrown off by one missing horn.
fn auto(m: &Model, cam: &Cam, [lo, hi]: Box2, p: &Pic, seen: &Seen) -> [f32; 3] {
    let size = [0, 1].map(|k| (hi[k] - lo[k]).max(m.diag * 1e-3));
    let k = 400.0 / size[0].max(size[1]);
    let (w, h) = ((size[0] * k) as usize + 3, (size[1] * k) as usize + 3);
    let on = shape(m, &Cam { s: k, ox: 1.0 - lo[0] * k, oy: 1.0 - lo[1] * k, ..*cam }, w, h).0;
    let model = on.iter().filter(|o| **o).count() as f32 / (k * k);
    let [a, b] = p.bounds(seen);
    let wide = [b[0] - a[0], b[1] - a[1]];
    // Some 20000 samples are plenty.
    let skip = ((seen.area as f32 / 20000.0).sqrt() as usize).max(1);
    let cell = (skip * seen.n) as f32;
    let mut dots = vec![];
    for y in (seen.lo[1]..seen.hi[1]).step_by(skip) { for x in (seen.lo[0]..seen.hi[0]).step_by(skip) {
        if seen.on[y * seen.w + x] { dots.push([x, y].map(|c| (c as f32 + 0.5) * seen.n as f32)); }
    } }
    let mid = [0, 1].map(|k| (a[k] + b[k]) * 0.5);
    // `v` is the studs that lie at the middle of the object, and the scale.
    let score = |v: [f32; 3]| {
        let f = k / v[2];
        let o = [0, 1].map(|i| 1.0 + (v[i] - lo[i]) * k + (p.at[i] as f32 - mid[i]) * f);
        let both = dots.iter().filter(|d| {
            let (x, y) = (d[0] * f + o[0], d[1] * f + o[1]);
            x >= 0.0 && y >= 0.0 && (x as usize) < w && (y as usize) < h && on[y as usize * w + x as usize]
        }).count() as f32 * cell * cell;
        both / (dots.len() as f32 * cell * cell + model * v[2] * v[2] - both)
    };
    let mut best = (-1.0, [0.0; 3]);
    let better = |v: [f32; 3], best: &mut (f32, [f32; 3])| { let s = score(v); let b = s > best.0 + 1e-6; if b { *best = (s, v); } b };
    let (sx, sy) = (wide[0] / size[0], wide[1] / size[1]);
    for s in [(sx * sy).sqrt(), sx, sy] { for i in 0..9 {
        // Middle on middle first, then side on side.
        let at = |k: usize, e: usize| { let slack = (size[k] - wide[k] / s) * 0.5; (lo[k] + hi[k]) * 0.5 + [0.0, -slack, slack][e] };
        better([at(0, i % 3), at(1, i / 3), s], &mut best);
    } }
    let mut d = 0.05;
    while d > 2e-4 {
        let v = best.1;
        let far = d * size[0].max(size[1]);
        let mut moved = false;
        for (k, by) in [(0, far), (0, -far), (1, far), (1, -far), (2, v[2] * d), (2, -v[2] * d)] {
            let mut to = best.1;
            to[k] += by;
            moved |= better(to, &mut best);
        }
        if !moved { d *= 0.5; }
    }
    // Rounded before use, so the printed numbers give the very same result.
    let [x, y, s] = best.1;
    let s = num(s).parse().ok().filter(|s| *s > 1e-4).unwrap_or(s);
    let tenth = |v: f32| (v * 10.0).round() / 10.0 + 0.0;
    [tenth(mid[0] - (x + dot(m.mid, cam.r)) * s), tenth(mid[1] - (y - dot(m.mid, cam.u)) * s), s]
}

/// How well they match and the biggest differences, in words, and which box the tiles should show.
fn judge(m: &Model, cam: &Cam, b: Box2, p: &Pic, fit: [f32; 3], part: bool) -> (String, Box2) {
    let name = VIEWS[p.view].0;
    let fits = format!("fits with --fit {name}={},{},{}", fit[0], fit[1], fit[2]);
    let studs = |q: Box2| q.map(|c| [(c[0] - cam.ox) / cam.s, (c[1] - cam.oy) / cam.s]);
    let grow = |[lo, hi]: Box2, by: f32| { let d = (hi[0] - lo[0]).max(hi[1] - lo[1]) * by; [lo.map(|c| c - d), hi.map(|c| c + d)] };
    let Some(seen) = &p.seen else { return (format!("ref {name}: no background to tell apart, so no match and differences; {fits}\n"), grow(b, 0.25)) };
    let o = studs(p.bounds(seen));
    let all: Box2 = [[0, 1].map(|k| b[0][k].min(o[0][k])), [0, 1].map(|k| b[1][k].max(o[1][k]))];
    let long = |b: Box2| (b[1][0] - b[0][0]).max(b[1][1] - b[0][1]);

    // Cells about the size of a pixel, but never too few or too many.
    let s = (long(all) * cam.s).clamp(256.0, 768.0) / long(all);
    let pad = 12.0;
    let [w, h] = [0, 1].map(|k| ((all[1][k] - all[0][k]) * s + 2.0 * pad) as usize + 1);
    let c = Cam { s, ox: pad - all[0][0] * s, oy: pad - all[0][1] * s, ..*cam };
    let (on, front) = shape(m, &c, w, h);
    let drawn: Vec<bool> = (0..w * h).map(|i| {
        let q = [((i % w) as f32 + 0.5 - c.ox) / s * cam.s + cam.ox, ((i / w) as f32 + 0.5 - c.oy) / s * cam.s + cam.oy];
        let q = [0, 1].map(|k| (q[k] - p.at[k] as f32) / seen.n as f32);
        q[0] >= 0.0 && q[1] >= 0.0 && (q[0] as usize) < seen.w && {
            let k = q[1] as usize * seen.w + q[0] as usize;
            seen.on.get(k) == Some(&true) && (!seen.maybe[k] || on[i])
        }
    }).collect();
    let count = |f: &dyn Fn(usize) -> bool| (0..w * h).filter(|i| f(*i)).count();
    let (own, theirs, both) = (count(&|i| on[i]), count(&|i| drawn[i]), count(&|i| on[i] && drawn[i]));
    // With a fit that was given, a model much smaller than the object is a part of it.
    let only = part;
    let part = part || p.fit.is_some() && own * 2 < theirs;
    let mut text = if part { format!("ref {name}: {}% of these parts lie on the picture; {fits}\n", both * 100 / own.max(1)) } else {
        let rate = both * 100 / (own + theirs - both).max(1);
        format!("ref {name}: {rate}% match; {fits}{}\n", if rate < 60 && p.fit.is_none() { " (a guess; if the model is only a part of the picture or looks the other way, give --fit or another view)" } else { "" })
    };

    // Thin seams along the outline are only the picture's soft edge.
    let r = (0.01 * long(if part { b } else { o }) * s).max(1.2 * s / cam.s * seen.n as f32).round().clamp(1.0, pad - 2.0) as usize;
    let list = |f: &dyn Fn(usize) -> bool| {
        let d: Vec<bool> = (0..w * h).map(|i| !f(i)).collect();
        pieces_of(&spread(&spread(&d, w, r).iter().map(|v| !v).collect::<Vec<_>>(), w, r), w)
    };
    let mut found: Vec<(bool, Piece)> = list(&|i| on[i] && !drawn[i]).into_iter().map(|d| (true, d)).collect();
    // Next to parts picked with --only the rest of the object is not missing; a model still being built hears of it last.
    if !only { found.extend(list(&|i| drawn[i] && !on[i]).into_iter().map(|d| (false, d))); }
    found.sort_by_key(|(extra, d)| (part && !extra, std::cmp::Reverse(d.cells.len())));
    found.truncate(3);
    let digits = (1.0 - (long(all) / 10.0).log10().floor()).clamp(0.0, 4.0) as usize;
    let short = |v: f32| { let s = format!("{v:.digits$}"); if s.trim_start_matches('-').bytes().all(|c| c == b'0' || c == b'.') { s.trim_start_matches('-').into() } else { s } };
    for (extra, d) in &found {
        let n = d.cells.len() as f32;
        let mean = [0, 1].map(|k| d.cells.iter().map(|i| [i % w, i / w][k] as f32).sum::<f32>() / n);
        // The middle of a crescent lies outside of it.
        let away = |i: usize| ((i % w) as f32 - mean[0]).powi(2) + ((i / w) as f32 - mean[1]).powi(2);
        let i = *d.cells.iter().min_by(|a, b| away(**a).total_cmp(&away(**b))).unwrap();
        let (x, y) = ((i % w) as f32 + 0.5, (i / w) as f32 + 0.5);
        let mut axes = vec![major(c.r), major(c.u)];
        let mut z = 0.0;
        if c.f.iter().filter(|c| **c != 0.0).count() > 1 {
            // A slanted view tells no depth, so take that of the model there, or of the nearest bit of it.
            axes = vec![0, 1, 2];
            let to = |j: usize| (j % w).abs_diff(i % w).pow(2) + (j / w).abs_diff(i / w).pow(2);
            z = (0..w * h).filter(|j| on[*j]).min_by_key(|j| to(*j)).map_or(0.0, |j| front[j].0);
        }
        let at: Vec<String> = axes.iter().map(|&k| format!("{} {}", ["x", "y", "z"][k], short(m.mid[k] + c.world(k, x, y, z)))).collect();
        text += &format!("ref {name}: {} {}x{} {} {}", if *extra { "extra" } else { "missing" }, short((d.hi[0] - d.lo[0]) as f32 / s), short((d.hi[1] - d.lo[1]) as f32 / s),
            if axes.len() > 2 { "near" } else { "at" }, at.join(" "));
        if *extra {
            let mut of = vec![0usize; m.names.len()];
            for &i in &d.cells { of[front[i].1 as usize] += 1; }
            text += &format!(" ({})", m.names[(0..of.len()).rev().max_by_key(|p| of[*p]).unwrap()]);
        }
        text += "\n";
    }
    (text, if part { grow(b, 0.25) } else { grow(all, 0.01) })
}

/// The picture as the tile's camera would see it, with the grid over it.
fn picture(tile: &Tile, p: &Pic, cam: &Cam) -> Vec<u8> {
    let (t, c) = (tile.t, &tile.cam);
    let mut out: Vec<u8> = BG.repeat(t * t);
    // Pixels of the picture for one of the tile, and samples enough to miss none.
    let k = cam.s / c.s;
    let n = (k.ceil() as usize).clamp(1, 8);
    let get = |x: i64, y: i64| {
        let q = p.px[y.clamp(0, p.h as i64 - 1) as usize * p.w + x.clamp(0, p.w as i64 - 1) as usize];
        let a = q[3] as f32 / 255.0;
        std::array::from_fn::<f32, 3, _>(|i| q[i] as f32 * a + BG[i] as f32 * (1.0 - a))
    };
    let rows: Vec<_> = out.chunks_exact_mut(t * 3).enumerate().map(|(y, r)| (y, Mutex::new(r))).collect();
    parallel(&rows, |(y, row)| for (x, o) in row.lock().unwrap().chunks_exact_mut(3).enumerate() {
        let (sx, sy) = (x as f32 + 0.5, *y as f32 + 0.5);
        if x == 0 || *y == 0 { o.copy_from_slice(&[150, 154, 162]); continue; }
        if sx < tile.plot[0] || sx > tile.plot[2] || sy < tile.plot[1] || sy > tile.plot[3] { continue; }
        let mut sum = [0.0; 3];
        for i in 0..n * n {
            let off = |i: usize| (i as f32 + 0.5) / n as f32 - 0.5;
            let u = (sx + off(i % n) - c.ox) * k + cam.ox - p.at[0] as f32;
            let v = (sy + off(i / n) - c.oy) * k + cam.oy - p.at[1] as f32;
            let q = if u < 0.0 || v < 0.0 || u >= p.w as f32 || v >= p.h as f32 { [222.0, 224.0, 228.0] } else {
                let (u, v) = (u - 0.5, v - 0.5);
                let (x, y, fx, fy) = (u.floor() as i64, v.floor() as i64, u - u.floor(), v - v.floor());
                let (a, b, c, d) = (get(x, y), get(x + 1, y), get(x, y + 1), get(x + 1, y + 1));
                std::array::from_fn(|k| (a[k] * (1.0 - fx) + b[k] * fx) * (1.0 - fy) + (c[k] * (1.0 - fx) + d[k] * fx) * fy)
            };
            for k in 0..3 { sum[k] += q[k] / (n * n) as f32; }
        }
        // White lines on dark and black ones on light; the world's zero lines are stronger.
        let on = |v: f32, px: f32| if v.abs() < 0.6 * px { 0.4 } else if (v - (v / tile.step).round() * tile.step).abs() < 0.5 * px { 0.18 } else { 0.0f32 };
        let line = match &tile.ground {
            None => [major(c.r), major(c.u)].iter().map(|&k| on(tile.m.mid[k] + c.world(k, sx, sy, 0.0), 1.0 / c.s)).fold(0.0, f32::max),
            Some(g) => {
                let z = (g.y - c.world(1, sx, sy, 0.0)) / c.f[1];
                let q = [c.world(0, sx, sy, z), c.world(2, sx, sy, z)];
                if (0..2).any(|k| q[k] < g.lo[k] || q[k] > g.hi[k]) { 0.0 } else { on(q[0] + tile.m.mid[0], 2.0 / c.s).max(on(q[1] + tile.m.mid[2], 2.0 / c.s)) }
            }
        };
        let to = if sum[0] * 0.3 + sum[1] * 0.6 + sum[2] * 0.1 < 128.0 { 255.0 } else { 0.0 };
        for k in 0..3 { o[k] = (sum[k] + (to - sum[k]) * line + 0.5) as u8; }
    });
    drop(rows);
    out
}

// ---------------------------------------------------------------- finding the object

/// Cells that hang together, corners included, with their box; the end is not included.
struct Piece { cells: Vec<usize>, lo: [usize; 2], hi: [usize; 2] }

fn pieces_of(on: &[bool], w: usize) -> Vec<Piece> {
    let h = on.len() / w;
    let mut todo = on.to_vec();
    let mut out = vec![];
    for i in 0..on.len() {
        if !std::mem::take(&mut todo[i]) { continue; }
        let mut p = Piece { cells: vec![i], lo: [w, h], hi: [0; 2] };
        let mut next = 0;
        while let Some(&i) = p.cells.get(next) {
            next += 1;
            let (x, y) = (i % w, i / w);
            (p.lo, p.hi) = ([p.lo[0].min(x), p.lo[1].min(y)], [p.hi[0].max(x + 1), p.hi[1].max(y + 1)]);
            for ny in y.saturating_sub(1)..(y + 2).min(h) { for nx in x.saturating_sub(1)..(x + 2).min(w) {
                if std::mem::take(&mut todo[ny * w + nx]) { p.cells.push(ny * w + nx); }
            } }
        }
        out.push(p);
    }
    out
}

/// Everything within `r` cells across and down of a cell that is set.
fn spread(on: &[bool], w: usize, r: usize) -> Vec<bool> {
    let line = |src: &[bool], from: usize, step: usize, n: usize, out: &mut [bool]| {
        let mut last = None;
        for i in 0..n + r {
            if i < n && src[from + i * step] { last = Some(i); }
            if i >= r && last.is_some_and(|l| l + 2 * r >= i) { out[from + (i - r) * step] = true; }
        }
    };
    let (mut a, mut b) = (vec![false; on.len()], vec![false; on.len()]);
    for y in 0..on.len() / w { line(on, y * w, 1, w, &mut a); }
    for x in 0..w { line(&a, x, w, on.len() / w, &mut b); }
    b
}

/// Tells the object from the background: whatever unlike the rim of the picture hangs together and is biggest.
fn find(w: usize, h: usize, px: &[[u8; 4]]) -> Result<Seen, &'static str> {
    const NO: &str = "no background to tell the object apart";
    if w < 8 || h < 8 { return Err(NO); }
    let n = w.max(h).div_ceil(1536);
    let (gw, gh) = (w / n, h / n);
    if gw < 4 || gh < 4 { return Err(NO); }
    let c: Vec<[f32; 4]> = (0..gw * gh).map(|i| {
        let mut s = [0u32; 4];
        for y in 0..n { for q in &px[((i / gw) * n + y) * w + i % gw * n..][..n] { for k in 0..4 { s[k] += q[k] as u32; } } }
        s.map(|v| v as f32 / (n * n) as f32)
    }).collect();
    let (rows, cols) = (|x: usize| (0..gh).map(move |y| y * gw + x), |y: usize| y * gw..(y + 1) * gw);
    let rim: Vec<usize> = cols(0).chain(cols(gh - 1)).chain(rows(0)).chain(rows(gw - 1)).collect();
    let share = |f: &dyn Fn(usize) -> bool| rim.iter().filter(|i| f(**i)).count() as f32 / rim.len() as f32;
    let mut on: Vec<bool>;
    if share(&|i| c[i][3] < 128.0) > 0.5 { on = c.iter().map(|c| c[3] >= 128.0).collect(); }
    else {
        let median = |at: Vec<usize>| std::array::from_fn::<f32, 3, _>(|k| { let mut v: Vec<f32> = at.iter().map(|i| c[*i][k]).collect(); v.sort_by(f32::total_cmp); v[v.len() / 2] });
        // One colour all over, or an even gradient that the middles of the four sides give away.
        let flat = median(rim.clone());
        let [t, b, l, r] = [median(cols(0).collect()), median(cols(gh - 1).collect()), median(rows(0).collect()), median(rows(gw - 1).collect())];
        let back = |i: usize, slope: bool| -> [f32; 3] {
            if !slope { return flat; }
            let (u, v) = ((i % gw) as f32 / (gw - 1) as f32 - 0.5, (i / gw) as f32 / (gh - 1) as f32 - 0.5);
            std::array::from_fn(|k| (t[k] + b[k] + l[k] + r[k]) * 0.25 + (r[k] - l[k]) * u + (b[k] - t[k]) * v)
        };
        let off = |a: &[f32], b: &[f32]| (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f32::max);
        let like = |slope: bool| share(&|i| off(&c[i], &back(i, slope)) < 12.0);
        let slope = like(true) > like(false) + 0.02;
        if share(&|i| off(&c[i], &back(i, slope)) < 28.0) < 0.6 { return Err(NO); }
        let mut noise: Vec<f32> = rim.iter().map(|&i| off(&c[i], &back(i, slope))).filter(|d| *d < 28.0).collect();
        noise.sort_by(f32::total_cmp);
        let noise = noise[noise.len() * 9 / 10];
        let tol = (noise * 1.5 + 6.0).min(32.0);
        let far: Vec<f32> = (0..c.len()).map(|i| off(&c[i], &back(i, slope))).collect();
        on = far.iter().map(|d| *d > tol).collect();
        // A soft shadow is the background, only darker, and starts without an edge.
        let light = |c: &[f32]| (c[0] + c[1] + c[2]).max(1.0);
        let mut todo: Vec<usize> = (0..c.len()).filter(|i| !on[*i]).collect();
        while let Some(i) = todo.pop() {
            let (x, y) = (i % gw, i / gw);
            for j in [(x > 0).then(|| i - 1), (x + 1 < gw).then_some(i + 1), (y > 0).then(|| i - gw), (y + 1 < gh).then_some(i + gw)].into_iter().flatten() {
                if !on[j] { continue; }
                let b = back(j, slope);
                let dim = light(&c[j]) / light(&b);
                if (0.35..1.1).contains(&dim) && off(&c[j], &c[i]) <= light(&b) / 3.0 * 0.02 + noise * 0.5 && off(&c[j], &b.map(|v| v * dim)) < 4.0 + noise { on[j] = false; todo.push(j); }
            }
        }
        // A pixel on the edge belongs to the object when at least half of it does.
        let all = on.clone();
        for y in 1..gh - 1 { for x in 1..gw - 1 {
            let i = y * gw + x;
            let round = || (0..9).map(|k| i - gw - 1 + k % 3 + k / 3 * gw);
            if all[i] && round().any(|j| !all[j]) && far[i] < 0.5 * round().map(|j| far[j]).fold(0.0, f32::max) { on[i] = false; }
        } }
    }
    let inside = |p: &Piece| p.lo[0] > 0 && p.lo[1] > 0 && p.hi[0] < gw && p.hi[1] < gh;
    let all = pieces_of(&on, gw);
    // Title bars and neighbours run into the rim, the object does so only when there is nothing else.
    let Some(big) = all.iter().max_by_key(|p| (inside(p) && p.cells.len() * 1000 > gw * gh, p.cells.len())).filter(|p| p.cells.len() >= 12) else { return Err("nothing but background") };
    let (mut lo, mut hi) = (big.lo, big.hi);
    // Loose pieces between its outer edges are its own, others are neighbours.
    let mut on = vec![false; gw * gh];
    for p in all.iter().filter(|p| (0..2).all(|k| { let m = (p.lo[k] + p.hi[k]) / 2; m >= big.lo[k] && m < big.hi[k] }) && (inside(p) || !inside(big)) && p.cells.len() * 2000 > big.cells.len()) {
        for &i in &p.cells { on[i] = true; }
        for k in 0..2 { lo[k] = lo[k].min(p.lo[k]); hi[k] = hi[k].max(p.hi[k]); }
    }
    let mut maybe = vec![false; on.len()];
    let area = on.iter().filter(|o| **o).count();
    for p in pieces_of(&on.iter().map(|o| !o).collect::<Vec<_>>(), gw) { if inside(&p) && p.cells.len() * 50 < area { for i in p.cells { (on[i], maybe[i]) = (true, true); } } }
    Ok(Seen { n, w: gw, area: on.iter().filter(|o| **o).count(), on, maybe, lo, hi })
}

// ---------------------------------------------------------------- PNG

type Pixels = ([usize; 2], usize, usize, Vec<[u8; 4]>);

/// Reads a PNG, or only `crop` = x, y, w, h of it. Gives the first pixel's place, width, height and pixels.
fn decode(file: &[u8], crop: Option<[i64; 4]>) -> Result<Pixels, String> {
    const HOW: &str = "on a Mac, make it one with: sips -s format png in.jpg --out in.png";
    let broken = || "the PNG file is broken or cut off; save it again".to_string();
    if !file.starts_with(b"\x89PNG\r\n\x1a\n") { return Err(format!("not a PNG picture; {HOW}")); }
    let be = |b: &[u8]| u32::from_be_bytes([b[0], b[1], b[2], b[3]]) as usize;
    let (mut head, mut colors, mut clear, mut data) = (None, &[][..], &[][..], vec![]);
    let mut rest = &file[8..];
    while rest.len() >= 12 {
        let (n, kind) = (be(rest), &rest[4..8]);
        let body = rest.get(8..8usize.saturating_add(n)).ok_or_else(broken)?;
        match kind {
            b"IHDR" if n == 13 => head = Some(body),
            b"PLTE" => colors = body,
            b"tRNS" => clear = body,
            b"IDAT" => data.extend_from_slice(body),
            b"IEND" => break,
            _ => {}
        }
        rest = rest.get(12 + n..).unwrap_or(&[]);
    }
    let head = head.ok_or_else(broken)?;
    let (w, h, bits, kind) = (be(head), be(&head[4..]), head[8] as usize, head[9]);
    let channels = match (kind, bits) { (0, 1 | 2 | 4 | 8 | 16) | (3, 1 | 2 | 4 | 8) => 1, (2, 8 | 16) => 3, (4, 8 | 16) => 2, (6, 8 | 16) => 4, _ => return Err(broken()) };
    if head[12] == 1 { return Err(format!("interlaced PNG files are not supported; {}", HOW.replace("in.jpg", "in.png").replace("out in.png", "out plain.png"))); }
    if w == 0 || h == 0 || head[10..13] != [0; 3] { return Err(broken()); }
    let line = w.saturating_mul(channels * bits).div_ceil(8);
    let size = line.saturating_add(1).saturating_mul(h);
    if size > 256 << 20 || w.saturating_mul(h) > 64 << 20 { return Err(format!("{w}x{h} is too big a picture; make it smaller, on a Mac with: sips -Z 2048 in.png --out small.png")); }
    let [x, y, cw, ch] = crop.unwrap_or([0, 0, w as i64, h as i64]);
    let cut = |a: i64, n: i64, max: usize| (a.clamp(0, max as i64) as usize, a.saturating_add(n).clamp(0, max as i64) as usize);
    let ((x0, x1), (y0, y1)) = (cut(x, cw, w), cut(y, ch, h));
    if x0 >= x1 || y0 >= y1 { return Err(format!("the crop @{x},{y},{cw},{ch} lies outside the picture, which is {w}x{h}")); }
    let mut raw = miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(&data, size).map_err(|_| broken())?;
    if raw.len() != size { return Err(broken()); }

    let bpp = (channels * bits).div_ceil(8);
    let mut px = Vec::with_capacity((x1 - x0) * (y1 - y0));
    let mut above = vec![0u8; line];
    for (row, l) in raw.chunks_exact_mut(line + 1).enumerate().take(y1) {
        let (filter, l) = l.split_first_mut().unwrap();
        for i in 0..line {
            let (a, b, c) = (if i >= bpp { l[i - bpp] } else { 0 }, above[i], if i >= bpp { above[i - bpp] } else { 0 });
            l[i] = l[i].wrapping_add(match *filter {
                0 => 0, 1 => a, 2 => b, 3 => ((a as u16 + b as u16) / 2) as u8,
                4 => {
                    let (pa, pb, pc) = ((b as i32 - c as i32).abs(), (a as i32 - c as i32).abs(), (a as i32 + b as i32 - 2 * c as i32).abs());
                    if pa <= pb && pa <= pc { a } else if pb <= pc { b } else { c }
                }
                _ => return Err(broken()),
            });
        }
        above.copy_from_slice(l);
        if row < y0 { continue; }
        for x in x0..x1 {
            // As stored; 16 bits only matter for the one see-through colour.
            let v = |k: usize| match bits {
                16 => { let i = (x * channels + k) * 2; (l[i] as usize) << 8 | l[i + 1] as usize }
                8 => l[x * channels + k] as usize,
                _ => l[x * bits / 8] as usize >> (8 - bits - x * bits % 8) & ((1 << bits) - 1),
            };
            let to8 = |v: usize| if bits == 16 { (v >> 8) as u8 } else { (v * 255 / ((1 << bits) - 1)) as u8 };
            let keyed = |n: usize| if clear.len() >= n * 2 && (0..n).all(|k| v(k) == (clear[k * 2] as usize) << 8 | clear[k * 2 + 1] as usize) { 0 } else { 255 };
            px.push(match kind {
                0 => { let g = to8(v(0)); [g, g, g, keyed(1)] }
                2 => [to8(v(0)), to8(v(1)), to8(v(2)), keyed(3)],
                3 => { let i = v(0); let c = colors.get(i * 3..i * 3 + 3).ok_or_else(broken)?; [c[0], c[1], c[2], clear.get(i).copied().unwrap_or(255)] }
                4 => { let g = to8(v(0)); [g, g, g, to8(v(1))] }
                _ => [to8(v(0)), to8(v(1)), to8(v(2)), to8(v(3))],
            });
        }
    }
    Ok(([x0, y0], x1 - x0, y1 - y0, px))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A PNG of `rows`, each with its filter byte in front, not filtered yet; row i then gets filter i % 5.
    fn file(w: usize, bits: u8, kind: u8, rows: &[Vec<u8>], extra: &[(&[u8; 4], &[u8])]) -> Vec<u8> {
        let bpp = (bits as usize * [1, 0, 3, 1, 2, 0, 4][kind as usize]).div_ceil(8);
        let mut raw = vec![];
        for (y, r) in rows.iter().enumerate() {
            raw.push(y as u8 % 5);
            for i in 0..r.len() {
                let up = |i: usize| if y > 0 { rows[y - 1][i] as i32 } else { 0 };
                let (a, b, c) = (if i >= bpp { r[i - bpp] as i32 } else { 0 }, up(i), if i >= bpp { up(i - bpp) } else { 0 });
                let p = a + b - c;
                let paeth = [a, b, c].into_iter().min_by_key(|v| (p - v).abs()).unwrap();
                raw.push(r[i].wrapping_sub([0, a, b, (a + b) / 2, paeth][y % 5] as u8));
            }
        }
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        let mut chunk = |k: &[u8], d: &[u8]| { out.extend((d.len() as u32).to_be_bytes()); out.extend(k); out.extend(d); out.extend([0; 4]); };
        let mut head = vec![0, 0, (w >> 8) as u8, w as u8, 0, 0, 0, rows.len() as u8, bits, kind, 0, 0, 0];
        if extra.iter().any(|e| e.0 == b"lace") { head[12] = 1; }
        chunk(b"IHDR", &head);
        for (k, d) in extra { chunk(*k, d); }
        let z = miniz_oxide::deflate::compress_to_vec_zlib(&raw, 6);
        // In two pieces, as big files have it.
        for d in z.chunks(z.len() / 2 + 1) { chunk(b"IDAT", d); }
        chunk(b"IEND", &[]);
        out
    }

    #[test]
    fn every_png_kind_reads_right() {
        let (w, h) = (13usize, 11);
        let v = |x: usize, y: usize, k: usize| (x * 29 + y * 53 + k * 101 + x * y * 7) % 256;
        let palette: Vec<u8> = (0..768).map(|i| (i * 37 % 256) as u8).collect();
        for (kind, bits) in [(0, 1usize), (0, 2), (0, 4), (0, 8), (0, 16), (2, 8), (2, 16), (3, 1), (3, 2), (3, 4), (3, 8), (4, 8), (4, 16), (6, 8), (6, 16)] {
            let n = [1, 0, 3, 1, 2, 0, 4][kind];
            let max = (1usize << bits.min(8)) - 1;
            let val = |x, y, k| v(x, y, k) & max;
            let rows: Vec<Vec<u8>> = (0..h).map(|y| {
                let mut r = vec![0u8; (w * n * bits).div_ceil(8)];
                for x in 0..w { for k in 0..n { match bits {
                    16 => (r[(x * n + k) * 2], r[(x * n + k) * 2 + 1]) = (val(x, y, k) as u8, 77),
                    8 => r[x * n + k] = val(x, y, k) as u8,
                    _ => r[x * bits / 8] |= (val(x, y, k) << (8 - bits - x * bits % 8)) as u8,
                } } }
                r
            }).collect();
            let key: Vec<u8> = (0..n).flat_map(|k| { let v = val(3, 2, k) as u8; if bits == 16 { [v, 77] } else { [0, v] } }).collect();
            let extra: Vec<(&[u8; 4], &[u8])> = match kind { 3 => vec![(b"PLTE", &palette), (b"tRNS", &[9, 8])], 0 | 2 => vec![(b"tRNS", &key)], _ => vec![] };
            let f = file(w, bits as u8, kind as u8, &rows, &extra);
            for (crop, want) in [(None, [0, 0, w, h]), (Some([2, 1, 5, 4]), [2, 1, 5, 4]), (Some([-3, 8, 6, 99]), [0, 8, 3, 3])] {
                let (at, cw, ch, px) = decode(&f, crop).unwrap();
                assert_eq!([at[0], at[1], cw, ch], want);
                for (i, q) in px.iter().enumerate() {
                    let c = |k| val(at[0] + i % cw, at[1] + i / cw, k);
                    let g = (c(0) * 255 / max) as u8;
                    let seen = |n: usize| if (0..n).all(|k| c(k) == val(3, 2, k)) { 0 } else { 255u8 };
                    assert_eq!(*q, match kind {
                        0 => [g, g, g, seen(1)], 2 => [c(0) as u8, c(1) as u8, c(2) as u8, seen(3)], 4 => [g, g, g, c(1) as u8],
                        3 => { let p = &palette[c(0) * 3..]; [p[0], p[1], p[2], [9, 8].get(c(0)).copied().unwrap_or(255)] }
                        _ => [c(0) as u8, c(1) as u8, c(2) as u8, c(3) as u8],
                    }, "kind {kind} bits {bits} pixel {i}");
                }
            }
        }
    }

    #[test]
    fn broken_pictures_are_errors_and_never_panics() {
        let rows: Vec<Vec<u8>> = (0..9).map(|y| (0..27).map(|x| (x * y) as u8).collect()).collect();
        let good = file(9, 8, 2, &rows, &[]);
        assert!(decode(&good, None).is_ok());
        for n in 0..good.len() - 16 { assert!(decode(&good[..n], None).is_err(), "cut at {n}"); }
        for i in 0..good.len() { for v in [0, 1, 3, 127, 255] { let mut b = good.clone(); b[i] = v; let _ = decode(&b, Some([1, 1, 4, 4])); } }
        let e = |f: &[u8], c| decode(f, c).unwrap_err();
        assert!(e(b"\xff\xd8\xff\xe0 jpeg", None).contains("sips -s format png in.jpg --out in.png"));
        assert!(e(&file(9, 8, 2, &rows, &[(b"lace", &[])]), None).contains("interlaced"));
        assert!(e(&good, Some([9, 0, 4, 4])).contains("which is 9x9"));
        // A small file that claims to be huge.
        let mut b = good.clone();
        b[16..24].fill(0x7f);
        assert!(e(&b, None).contains("too big"));
        // A palette that is too short.
        assert!(decode(&file(27, 8, 3, &rows, &[(b"PLTE", &[1, 2, 3])]), None).is_err());
    }

    /// 200 x 150 pixels, 4 samples each: `back` where `on` says no, `front` where it says yes.
    fn draw(back: impl Fn(f32, f32) -> [f32; 3], front: [f32; 3], on: impl Fn(f32, f32) -> bool) -> Vec<[u8; 4]> {
        (0..200 * 150).map(|i| {
            let mut s = [0.0; 3];
            for k in 0..4 {
                let (x, y) = ((i % 200) as f32 + 0.25 + (k % 2) as f32 * 0.5, (i / 200) as f32 + 0.25 + (k / 2) as f32 * 0.5);
                let c = if on(x, y) { front } else { back(x, y) };
                for k in 0..3 { s[k] += c[k] / 4.0; }
            }
            [s[0] as u8, s[1] as u8, s[2] as u8, 255]
        }).collect()
    }

    #[test]
    fn objects_stand_out_from_plain_shaded_and_shadowed_grounds() {
        let ring = |x: f32, y: f32| { let r = (x - 90.0).hypot(y - 70.0); (20.0..40.0).contains(&r) };
        let shadow = |x: f32, y: f32| 1.0 - 0.5 * (-((x - 90.0) / 45.0).powi(2) - ((y - 112.0) / 14.0).powi(2)).exp();
        let grounds: [(&str, Box<dyn Fn(f32, f32) -> [f32; 3]>); 4] = [
            ("plain", Box::new(|_, _| [240.0; 3])),
            ("slope", Box::new(|x, y| [120.0 + x * 0.4, 150.0 + y * 0.5, 200.0])),
            ("shadow", Box::new(move |x, y| [240.0 * shadow(x, y); 3])),
            ("noise", Box::new(|x, y| [235.0 + (x as i32 * 7919 + y as i32 * 104729) as f32 % 9.0; 3])),
        ];
        for (name, g) in grounds {
            let s = find(200, 150, &draw(g, [60.0, 40.0, 50.0], ring)).unwrap();
            for (got, want) in s.lo.iter().chain(&s.hi).zip([50, 30, 130, 110]) { assert!(got.abs_diff(want) <= 1, "{name}: {:?} {:?}", s.lo, s.hi); }
            let want = std::f32::consts::PI * 1200.0;
            assert!((s.area as f32 - want).abs() < want * 0.04 && !s.on[70 * 200 + 90], "{name}: {} not {want}", s.area);
        }
        // See-through ground, whatever its hidden colour.
        let px: Vec<_> = (0..200 * 150).map(|i| { let on = ring((i % 200) as f32, (i / 200) as f32); [if on { 9 } else { i as u8 }, 9, 9, if on { 255 } else { 0 }] }).collect();
        assert!(find(200, 150, &px).unwrap().lo[0].abs_diff(50) <= 1);
        let wild = |x: f32, y: f32| [(x * 13.0) % 255.0, (y * 17.0) % 255.0, (x * y) % 255.0];
        assert!(find(200, 150, &draw(wild, [0.0; 3], ring)).is_err());
        assert!(find(200, 150, &draw(|_, _| [9.0; 3], [0.0; 3], |_, _| false)).is_err());
    }
}
