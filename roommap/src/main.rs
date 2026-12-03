//! `p3c-roommap`: build, relocalize against, and apply a persistent room map.
//!
//! ```text
//! p3c-roommap build     --frames DIR --tracking CSV --calib JSON --out DIR
//!                       [--min-dist 0.20] [--min-angle 15]
//! p3c-roommap relocalize --frames DIR --tracking CSV --calib JSON --map DIR --out FILE
//! p3c-roommap apply     --result FILE [--pid N] [--dry-run]
//! p3c-roommap stage-bounds --width W --depth D [--pid N] [--file PATH]
//! p3c-roommap setup     capture --map DIR --calib JSON [--apply] [--floor Y] [--width W --depth D]
//! p3c-roommap setup     show|clear --map DIR
//! p3c-roommap live-apply --map DIR --calib JSON [--frames shm:PATH] [--ring PATH] [--apply] [--pid N]
//! p3c-roommap live-build --out DIR --calib JSON [--seconds 60] [--min-dist M] [--min-angle DEG]
//! p3c-roommap info      <map.bin|dir>
//! p3c-roommap export    <map.bin|dir> [out.json]
//! ```

use p3c_roommap::map::RoomMap;
use p3c_roommap::{applycmd, boundscmd, buildcmd, livebuildcmd, livecmd, reloccmd, setupcmd};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

fn usage() -> ! {
    eprintln!(
        "usage:\n  p3c-roommap build --frames DIR --tracking CSV --calib JSON --out DIR [--min-dist M] [--min-angle DEG]\n  p3c-roommap relocalize --frames DIR --tracking CSV --calib JSON --map DIR --out FILE\n  p3c-roommap apply --result FILE [--pid N] [--dry-run]\n  p3c-roommap stage-bounds --width W --depth D [--pid N] [--file PATH]\n  p3c-roommap setup capture --map DIR --calib JSON [--apply] [--floor Y] [--width W --depth D] [--seconds 20] [--min-frames 3] [--stand-seconds 5]\n  p3c-roommap setup show|clear --map DIR\n  p3c-roommap live-apply --map DIR --calib JSON [--frames shm:PATH] [--ring PATH] [--apply] [--seconds 6] [--min-frames 3]\n  p3c-roommap live-build --out DIR --calib JSON [--seconds 60]\n  p3c-roommap info <map.bin|dir>\n  p3c-roommap export <map.bin|dir> [out.json]"
    );
    std::process::exit(2);
}

fn flags(args: &[String]) -> (Vec<String>, HashMap<String, String>) {
    let mut pos = Vec::new();
    let mut map = HashMap::new();
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if let Some(k) = a.strip_prefix("--") {
            if let Some((k, v)) = k.split_once('=') {
                map.insert(k.to_string(), v.to_string());
            } else if i + 1 < args.len() && !args[i + 1].starts_with("--") {
                map.insert(k.to_string(), args[i + 1].clone());
                i += 1;
            } else {
                map.insert(k.to_string(), "1".to_string());
            }
        } else {
            pos.push(a.clone());
        }
        i += 1;
    }
    (pos, map)
}

fn req(m: &HashMap<String, String>, k: &str) -> String {
    m.get(k).cloned().unwrap_or_else(|| {
        eprintln!("missing --{k}");
        usage();
    })
}

fn num(m: &HashMap<String, String>, k: &str, default: f64) -> f64 {
    m.get(k)
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn load(path: &str) -> RoomMap {
    match RoomMap::load(Path::new(path)) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = args.first().cloned().unwrap_or_else(|| usage());
    let rest = &args[1..];
    match cmd.as_str() {
        "build" => {
            let (_, f) = flags(rest);
            let a = buildcmd::Args {
                frames: req(&f, "frames"),
                tracking: PathBuf::from(req(&f, "tracking")),
                calib: PathBuf::from(req(&f, "calib")),
                out: PathBuf::from(req(&f, "out")),
                min_dist: num(&f, "min-dist", 0.20),
                min_angle: num(&f, "min-angle", 15.0),
            };
            if let Err(e) = buildcmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "relocalize" => {
            let (_, f) = flags(rest);
            let a = reloccmd::Args {
                frames: req(&f, "frames"),
                tracking: PathBuf::from(req(&f, "tracking")),
                calib: PathBuf::from(req(&f, "calib")),
                map: PathBuf::from(req(&f, "map")),
                out: PathBuf::from(req(&f, "out")),
            };
            if let Err(e) = reloccmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "apply" => {
            let (_, f) = flags(rest);
            let a = applycmd::Args {
                result: PathBuf::from(req(&f, "result")),
                pid: f.get("pid").and_then(|v| v.parse().ok()),
                dry_run: f.contains_key("dry-run"),
            };
            if let Err(e) = applycmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "stage-bounds" => {
            let (_, f) = flags(rest);
            let a = boundscmd::Args {
                width: num(&f, "width", 2.0),
                depth: num(&f, "depth", 2.0),
                pid: f.get("pid").and_then(|v| v.parse().ok()),
                file: f.get("file").map(PathBuf::from),
            };
            if let Err(e) = boundscmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "setup" => {
            let (pos, f) = flags(rest);
            let sub = pos.first().map(String::as_str).unwrap_or("");
            match sub {
                "capture" => {
                    let a = setupcmd::CaptureArgs {
                        map: PathBuf::from(req(&f, "map")),
                        calib: PathBuf::from(req(&f, "calib")),
                        frames: f.get("frames").map(PathBuf::from),
                        ring: f.get("ring").map(PathBuf::from),
                        apply: f.contains_key("apply"),
                        floor: f.get("floor").and_then(|v| v.parse().ok()),
                        width: f.get("width").and_then(|v| v.parse().ok()),
                        depth: f.get("depth").and_then(|v| v.parse().ok()),
                        seconds: num(&f, "seconds", 20.0),
                        min_frames: num(&f, "min-frames", 3.0) as usize,
                        stand_seconds: num(&f, "stand-seconds", 5.0),
                        pid: f.get("pid").and_then(|v| v.parse().ok()),
                    };
                    if let Err(e) = setupcmd::capture(&a) {
                        eprintln!("error: {e}");
                        std::process::exit(1);
                    }
                }
                "show" => {
                    let dir = PathBuf::from(req(&f, "map"));
                    if let Err(e) = setupcmd::show(&dir) {
                        eprintln!("error: {e}");
                        std::process::exit(1);
                    }
                }
                "clear" => {
                    let dir = PathBuf::from(req(&f, "map"));
                    if let Err(e) = setupcmd::clear(&dir) {
                        eprintln!("error: {e}");
                        std::process::exit(1);
                    }
                }
                _ => usage(),
            }
        }
        "live-build" => {
            let (_, f) = flags(rest);
            let a = livebuildcmd::Args {
                out: PathBuf::from(req(&f, "out")),
                calib: PathBuf::from(req(&f, "calib")),
                frames: f.get("frames").map(PathBuf::from),
                ring: f.get("ring").map(PathBuf::from),
                seconds: num(&f, "seconds", 60.0),
                min_dist: num(&f, "min-dist", 0.20),
                min_angle: num(&f, "min-angle", 15.0),
            };
            if let Err(e) = livebuildcmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "live-apply" => {
            let (_, f) = flags(rest);
            let a = livecmd::Args {
                map: PathBuf::from(req(&f, "map")),
                calib: PathBuf::from(req(&f, "calib")),
                frames: f.get("frames").map(PathBuf::from),
                ring: f.get("ring").map(PathBuf::from),
                apply: f.contains_key("apply"),
                seconds: num(&f, "seconds", 6.0),
                min_frames: num(&f, "min-frames", 3.0) as usize,
                pid: f.get("pid").and_then(|v| v.parse().ok()),
            };
            if let Err(e) = livecmd::run(&a) {
                eprintln!("error: {e}");
                std::process::exit(1);
            }
        }
        "info" => {
            let (pos, _) = flags(rest);
            let path = pos.first().cloned().unwrap_or_else(|| usage());
            let m = load(&path);
            println!("device:    {}", m.device_uid);
            println!("cameras:   {:?}", m.cams);
            println!("sessions:  {}", m.sessions);
            println!("keyframes: {}", m.keyframes.len());
            println!("points:    {}", m.points());
            println!("anchors:   {}", m.anchors.len());
        }
        "export" => {
            let (pos, _) = flags(rest);
            let path = pos.first().cloned().unwrap_or_else(|| usage());
            let m = load(&path);
            let json = m.export_json();
            match pos.get(1) {
                Some(p) => {
                    if let Err(e) = std::fs::write(p, json) {
                        eprintln!("error: {e}");
                        std::process::exit(1);
                    }
                    println!("wrote {p}");
                }
                None => println!("{json}"),
            }
        }
        _ => usage(),
    }
}
