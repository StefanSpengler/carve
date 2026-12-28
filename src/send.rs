//! `carve send`: uploads a GLB through Roblox Open Cloud with the system's curl, so no TLS code ends up in the binary.
use crate::glb::{self, quote, J};
use crate::{app, lang};
use std::io::Write;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Exit code and message.
type Fail = (i32, String);
const MAX_BYTES: usize = 20_000_000;

fn env(name: &str) -> Option<String> { std::env::var(name).ok().map(|v| v.trim().to_string()).filter(|v| !v.is_empty()) }

/// A double-quoted value in a curl config file.
fn conf(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' | '\\' => { o.push('\\'); o.push(c) }
            '\n' => o.push_str("\\n"),
            '\r' => o.push_str("\\r"),
            '\t' => o.push_str("\\t"),
            c => o.push(c),
        }
    }
    o + "\""
}

/// One word for the user's shell.
fn word(s: &str) -> String {
    if !s.is_empty() && s.chars().all(|c| c.is_ascii_alphanumeric() || "/._-,".contains(c)) { s.into() } else { format!("'{}'", s.replace('\'', "'\\''")) }
}

/// Tests may point at this machine, nothing else.
fn is_local(url: &str) -> bool {
    ["http://127.0.0.1", "http://localhost"].iter().filter_map(|h| url.strip_prefix(h))
        .any(|r| r.is_empty() || r.strip_prefix(':').is_some_and(|p| p.parse::<u16>().is_ok()))
}

struct Cloud { base: String, local: bool, key: String }

enum Trouble {
    /// curl's exit code and message; the request may or may not have arrived.
    Net(i32, String),
    Http(u32, String),
}
impl Trouble {
    fn text(&self) -> String {
        match self {
            Trouble::Net(_, m) => m.clone(),
            Trouble::Http(s, m) => format!("Roblox said {s}: {m}"),
        }
    }
}

impl Cloud {
    /// One short line, and never the key, even if a server repeats it.
    fn line(&self, s: &str) -> String {
        let s = s.replace(&self.key, "***");
        s.split(|c: char| c.is_whitespace() || c.is_control()).filter(|w| !w.is_empty()).collect::<Vec<_>>().join(" ").chars().take(300).collect()
    }

    /// The key travels over stdin: arguments show up in the process list.
    fn call(&self, path: &str, seconds: f64, more: &str) -> Result<J, Trouble> {
        let net = |code: i32, m: &str| Trouble::Net(code, self.line(m));
        let config = format!("silent\nshow-error\nurl = {}\nproto = \"={}\"\nconnect-timeout = 10\nmax-time = {seconds:.1}\nheader = {}\nheader = \"Expect:\"\nwrite-out = \"\\n%{{http_code}}\"\n{}{more}",
            conf(&format!("{}/assets/v1/{path}", self.base)), if self.local { "http" } else { "https" }, conf(&format!("x-api-key: {}", self.key)),
            if self.local { "noproxy = \"*\"\n" } else { "" });
        // -q: a ~/.curlrc could log the key.
        let mut c = Command::new("curl").args(["-q", "--config", "-"]).env_remove("ROBLOX_API_KEY")
            .stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn()
            .map_err(|e| net(-1, &format!("can not run curl: {e}")))?;
        let _ = c.stdin.take().unwrap().write_all(config.as_bytes());
        let o = c.wait_with_output().map_err(|e| net(0, &format!("curl: {e}")))?;
        if !o.status.success() { return Err(net(o.status.code().unwrap_or(0), &String::from_utf8_lossy(&o.stderr))); }
        let out = String::from_utf8_lossy(&o.stdout);
        let (body, status) = out.rsplit_once('\n').unwrap_or(("", &out));
        let status = status.parse().unwrap_or(0);
        let json = glb::parse(body);
        if (200..300).contains(&status) { return json.map_err(|_| Trouble::Http(status, format!("not JSON: {}", self.line(body)))); }
        let said = json.ok().and_then(|j| j.str("message").or_else(|| j.arr("errors").ok()?.first()?.str("message")).map(str::to_string));
        Err(Trouble::Http(status, self.line(&said.unwrap_or(body.to_string()))))
    }
}

/// Ids go into URLs and commands, so nothing but plain characters.
fn plain(s: &str) -> bool { !s.is_empty() && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_') }

fn asset_id(j: &J) -> Option<String> {
    let id = j.str("assetId").map(str::to_string).or_else(|| j.get("assetId")?.num().map(|n| format!("{n}")))?;
    id.bytes().all(|b| b.is_ascii_digit()).then_some(id).filter(|i| !i.is_empty())
}

pub fn run(mut args: impl Iterator<Item = String>) -> Result<String, Fail> {
    let usage = |m: String| (3, m);
    let (mut input, mut at, mut name, mut resume) = (None, None, None, None);
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| usage(format!("{a} needs a value")));
        match a.as_str() {
            "--at" => {
                let v = val()?;
                let p: Vec<f64> = v.split(',').filter_map(|n| n.trim().parse().ok()).filter(|n: &f64| n.is_finite()).collect();
                if p.len() != 3 || v.split(',').count() != 3 { return Err(usage("--at looks like 0,5,0".into())); }
                at = Some(p.into_iter().map(lang::num).collect::<Vec<_>>().join(","));
            }
            "--name" => name = Some(val()?),
            "--resume" => resume = Some(val()?).filter(|r| plain(r)).map(Some).ok_or_else(|| usage("--resume needs the operation id that carve send printed".into()))?,
            _ if a.starts_with('-') => return Err(usage(format!("unknown option {}; see: carve help", a.split('=').next().unwrap()))),
            _ if input.is_some() => return Err(usage("send takes one file".into())),
            _ => input = Some(a),
        }
    }
    let input = input.ok_or_else(|| usage("send needs a file".into()))?;

    let bytes = std::fs::read(&input).map_err(|e| usage(format!("can not read {input}: {e}")))?;
    let mut scene = glb::read(&bytes).map_err(|e| usage(format!("{input}: {e}")))?;
    let (reports, _) = app::checked(&scene);
    let mut bad: Vec<String> = scene.parts.iter().zip(&reports).flat_map(|(p, r)| r.errors.iter().map(move |e| format!("{}: {e}", p.name))).collect();
    if scene.parts.is_empty() { bad.push(format!("{input} has no parts")); }
    if bytes.len() > MAX_BYTES { bad.push(format!("{input} is {:.1} MB, Roblox takes 20", bytes.len() as f64 / 1e6)); }
    if !bad.is_empty() { return Err((2, format!("{}\nnothing uploaded", bad.join("\nERROR ")))); }
    if let Some(n) = &name { scene.name = n.clone(); }

    let (user, group) = (env("ROBLOX_USER_ID"), env("ROBLOX_GROUP_ID"));
    let key = env("ROBLOX_API_KEY");
    let mut missing = vec![];
    if key.is_none() { missing.push("ROBLOX_API_KEY"); }
    if resume.is_none() && user.is_none() && group.is_none() { missing.push("ROBLOX_USER_ID or ROBLOX_GROUP_ID"); }
    if !missing.is_empty() { return Err(usage(format!("missing environment variable {}; the key needs asset:read and asset:write", missing.join(" and ")))); }
    let key = key.unwrap();
    if key.chars().any(|c| c.is_control()) { return Err(usage("ROBLOX_API_KEY has a line break or control character in it".into())); }
    let mut cloud = Cloud { base: "https://apis.roblox.com".into(), local: false, key };
    let mut wait = 60.0;
    if let Some(u) = env("CARVE_ROBLOX_URL") {
        if !is_local(&u) { return Err(usage("CARVE_ROBLOX_URL is for tests: only http://127.0.0.1:PORT or http://localhost:PORT".into())); }
        (cloud.base, cloud.local) = (u, true);
        wait = env("CARVE_ROBLOX_WAIT").and_then(|w| w.parse().ok()).unwrap_or(wait);
    }

    let operation = match resume {
        Some(r) => r,
        None => {
            let (kind, id) = match (user, group) {
                (Some(_), Some(_)) => return Err(usage("ROBLOX_USER_ID and ROBLOX_GROUP_ID are both set; keep the one that should own the model".into())),
                (Some(u), _) => ("userId", u),
                (_, g) => ("groupId", g.unwrap()),
            };
            if !id.bytes().all(|b| b.is_ascii_digit()) { return Err(usage(format!("{} must be a number", if kind == "userId" { "ROBLOX_USER_ID" } else { "ROBLOX_GROUP_ID" }))); }
            let title = if scene.name.trim().is_empty() { "Model" } else { &scene.name };
            let request = format!("{{\"assetType\":\"Model\",\"displayName\":{},\"description\":\"Made with Carve\",\"creationContext\":{{\"creator\":{{\"{kind}\":\"{id}\"}}}}}}", quote(title));
            // Quoted once for the form, where , and ; mean something, and once more for the config file.
            let file = format!("fileContent=@\"{}\";filename=\"model.glb\";type=model/gltf-binary", input.replace('\\', "\\\\").replace('"', "\\\""));
            let unsure = "it may have arrived all the same: look in your Roblox inventory before sending again";
            let r = cloud.call("assets", 180.0, &format!("form-string = {}\nform = {}\n", conf(&format!("request={request}")), conf(&file)))
                .map_err(|t| usage(match &t {
                    // Not started, no such host, refused, file unreadable, no TLS: certainly nothing sent.
                    Trouble::Net(-1 | 5 | 6 | 7 | 26 | 35 | 60, _) | Trouble::Http(400..=499, _) => format!("not uploaded: {}", t.text()),
                    _ => format!("{}; {unsure}", t.text()),
                }))?;
            r.str("operationId").or_else(|| r.str("path")?.strip_prefix("operations/")).filter(|o| plain(o)).map(str::to_string)
                .ok_or_else(|| usage(format!("Roblox gave no operation id; {unsure}")))?
        }
    };

    let mut again = format!("continue with: carve send --resume {operation}");
    if let Some(a) = &at { again += &format!(" --at {a}"); }
    if let Some(n) = &name { again += &format!(" --name {}", word(n)); }
    again += &format!(" {}", word(&input));
    let (start, mut pause) = (Instant::now(), 0.5f64);
    let mut path = format!("operations/{operation}");
    let mut last = String::new();
    let asset = loop {
        let left = wait - start.elapsed().as_secs_f64();
        if left <= 0.0 { return Err(usage(format!("operation {operation} is not finished after {wait:.0} s{last}; {again}"))); }
        std::thread::sleep(Duration::from_secs_f64(pause.min(left)));
        pause = (pause * 1.5).min(5.0);
        let r = match cloud.call(&path, (wait - start.elapsed().as_secs_f64()).clamp(1.0, 15.0), "") {
            Ok(r) => r,
            // Worth another try; anything else will not get better.
            Err(t @ (Trouble::Net(0.., _) | Trouble::Http(429 | 500..=599, _))) => { last = format!(" ({})", t.text()); continue }
            Err(t) => return Err(usage(format!("{}; {again}", t.text()))),
        };
        last.clear();
        if let Some(e) = r.get("error").filter(|e| !matches!(e, J::Null)) {
            return Err(usage(format!("Roblox could not make the asset: {}", cloud.line(e.str("message").unwrap_or("no reason given")))));
        }
        // An operation wraps the asset; the asset itself comes bare.
        let done = if path.starts_with("assets/") { &r } else {
            match (r.get("done"), r.get("response")) { (Some(J::Bool(true)), Some(a)) => a, (Some(J::Bool(true)), None) => return Err(usage(format!("operation {operation} finished without an asset"))), _ => continue }
        };
        let id = asset_id(done).ok_or_else(|| usage(format!("operation {operation} finished without an asset id")))?;
        let state = done.get("moderationResult").and_then(|m| m.str("moderationState")).unwrap_or("").to_ascii_lowercase();
        if state.ends_with("approved") { break id; }
        if state.ends_with("rejected") { return Err(usage(format!("Roblox moderation rejected asset {id}"))); }
        // The finished operation no longer changes, but the asset's review does.
        last = format!(" (asset {id} is still in review)");
        path = format!("assets/{id}");
    };

    let call = app::studio_call(&scene);
    // Past the name, which may contain anything.
    let (head, tail) = call.split_at(call.find(".v4(").unwrap() + 4 + format!("{:?}", scene.name).len());
    let at = at.map_or("nil".into(), |a| format!("Vector3.new({a})"));
    Ok(format!("asset {asset}\n{head}{}\n", tail.replacen(",ID,nil", &format!(",{asset},{at}"), 1)))
}

#[cfg(test)]
mod tests {
    #[test]
    fn only_this_machine() {
        for u in ["http://127.0.0.1:80", "http://localhost", "http://localhost:9"] { assert!(super::is_local(u), "{u}"); }
        for u in ["https://apis.roblox.com", "http://127.0.0.1.evil.com", "http://localhost:80@evil.com", "http://localhost@evil.com", "http://localhost:80/x"] { assert!(!super::is_local(u), "{u}"); }
    }
}
