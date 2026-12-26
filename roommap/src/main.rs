//! Command-line interface for room-map construction, relocalization, and runtime application.

use p3c_roommap::map::RoomMap;
use p3c_roommap::{
    applycmd, boundscmd, buildcmd, livebuildcmd, livecmd, migratecmd, reloccmd, runtime, setupcmd,
};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

fn usage() -> ! {
    eprintln!(
        "usage:\n  p3c-roommap build --frames DIR --tracking CSV --calib JSON --out DIR [--min-dist M] [--min-angle DEG]\n  p3c-roommap relocalize --frames DIR --tracking CSV --calib JSON --map DIR --out FILE\n  p3c-roommap apply --result FILE [--pid N] [--dry-run]\n  p3c-roommap stage-bounds --width W --depth D [--pid N] [--file PATH]\n  p3c-roommap setup capture --map DIR --calib JSON [--apply] [--floor Y] [--width W --depth D] [--seconds 20] [--min-frames 3] [--stand-seconds 5]\n  p3c-roommap setup show|clear --map DIR\n  p3c-roommap live-apply --map DIR --calib JSON [--frames shm:PATH] [--ring PATH] [--apply] [--pid N] [--seconds 6] [--min-frames 3] [--min-correction-cm CM --min-correction-deg DEG] [--max-correction-cm CM] [--max-correction-deg DEG]\n  p3c-roommap live-build --out DIR --calib JSON [--seconds 60] [--min-points 100]\n  p3c-roommap migrate --map DIR --calib JSON\n  p3c-roommap info <map.bin|dir>\n  p3c-roommap export <map.bin|dir> [out.json]"
    );
    std::process::exit(2);
}

#[derive(Default)]
struct Parsed {
    pos: Vec<String>,
    flags: HashMap<String, String>,
}

/// Strict option parsing: every option is declared, values are mandatory, duplicates are errors.
fn flags(
    args: &[String],
    valued: &[&str],
    switches: &[&str],
    positional: std::ops::RangeInclusive<usize>,
) -> Result<Parsed, String> {
    let valued: HashSet<&str> = valued.iter().copied().collect();
    let switches: HashSet<&str> = switches.iter().copied().collect();
    let mut out = Parsed::default();
    let mut i = 0;
    while i < args.len() {
        let arg = &args[i];
        if let Some(raw) = arg.strip_prefix("--") {
            let (key, inline) = raw
                .split_once('=')
                .map_or((raw, None), |(k, v)| (k, Some(v)));
            let is_switch = switches.contains(key);
            if !valued.contains(key) && !is_switch {
                return Err(format!("unknown option `--{key}`"));
            }
            if out.flags.contains_key(key) {
                return Err(format!("duplicate option `--{key}`"));
            }
            let value = if is_switch {
                if inline.is_some() {
                    return Err(format!("switch `--{key}` does not take a value"));
                }
                "1".to_string()
            } else if let Some(v) = inline {
                if v.is_empty() {
                    return Err(format!("--{key} requires a non-empty value"));
                }
                v.to_string()
            } else {
                i += 1;
                let v = args
                    .get(i)
                    .ok_or_else(|| format!("--{key} requires a value"))?;
                if v.starts_with("--") {
                    return Err(format!("--{key} requires a value"));
                }
                v.clone()
            };
            out.flags.insert(key.to_string(), value);
        } else {
            out.pos.push(arg.clone());
        }
        i += 1;
    }
    if !positional.contains(&out.pos.len()) {
        return Err(format!(
            "unexpected positional arguments (got {}, expected {:?})",
            out.pos.len(),
            positional
        ));
    }
    Ok(out)
}

fn req(f: &Parsed, key: &str) -> Result<String, String> {
    f.flags
        .get(key)
        .cloned()
        .ok_or_else(|| format!("missing --{key}"))
}

fn finite(f: &Parsed, key: &str, default: Option<f64>) -> Result<f64, String> {
    let value = match f.flags.get(key) {
        Some(v) => v
            .parse::<f64>()
            .map_err(|e| format!("--{key}: invalid number: {e}"))?,
        None => default.ok_or_else(|| format!("missing --{key}"))?,
    };
    if !value.is_finite() {
        return Err(format!("--{key} must be finite"));
    }
    Ok(value)
}

fn optional_finite(f: &Parsed, key: &str) -> Result<Option<f64>, String> {
    f.flags
        .get(key)
        .map(|v| {
            let value = v
                .parse::<f64>()
                .map_err(|e| format!("--{key}: invalid number: {e}"))?;
            if !value.is_finite() {
                return Err(format!("--{key} must be finite"));
            }
            Ok(value)
        })
        .transpose()
}

fn integer(f: &Parsed, key: &str, default: Option<usize>) -> Result<usize, String> {
    let value = match f.flags.get(key) {
        Some(v) => v
            .parse::<usize>()
            .map_err(|e| format!("--{key}: invalid non-negative integer: {e}"))?,
        None => default.ok_or_else(|| format!("missing --{key}"))?,
    };
    if value == 0 {
        return Err(format!("--{key} must be non-zero"));
    }
    Ok(value)
}

fn pid(f: &Parsed) -> Result<Option<u32>, String> {
    f.flags
        .get("pid")
        .map(|v| {
            let p = v
                .parse::<u32>()
                .map_err(|e| format!("--pid: invalid integer: {e}"))?;
            if p == 0 {
                return Err("--pid must be non-zero".to_string());
            }
            Ok(p)
        })
        .transpose()
}

fn ranged(value: f64, name: &str, lo: f64, hi: f64, include_zero: bool) -> Result<f64, String> {
    if value < lo || value > hi || (!include_zero && value == 0.0) {
        let left = if include_zero { "[" } else { "(" };
        return Err(format!("--{name} must be in {left}{lo}, {hi}]"));
    }
    Ok(value)
}

fn load(path: &str) -> Result<RoomMap, String> {
    RoomMap::load(Path::new(path))
}

fn run(args: &[String]) -> Result<(), String> {
    let cmd = args.first().map(String::as_str).unwrap_or("");
    let rest = &args[1..];
    match cmd {
        "build" => {
            let f = flags(
                rest,
                &[
                    "frames",
                    "tracking",
                    "calib",
                    "out",
                    "min-dist",
                    "min-angle",
                ],
                &[],
                0..=0,
            )?;
            let a = buildcmd::Args {
                frames: req(&f, "frames")?,
                tracking: PathBuf::from(req(&f, "tracking")?),
                calib: PathBuf::from(req(&f, "calib")?),
                out: PathBuf::from(req(&f, "out")?),
                min_dist: ranged(
                    finite(&f, "min-dist", Some(0.20))?,
                    "min-dist",
                    0.0,
                    100.0,
                    true,
                )?,
                min_angle: ranged(
                    finite(&f, "min-angle", Some(15.0))?,
                    "min-angle",
                    0.0,
                    180.0,
                    true,
                )?,
            };
            buildcmd::run(&a)
        }
        "relocalize" => {
            let f = flags(
                rest,
                &["frames", "tracking", "calib", "map", "out"],
                &[],
                0..=0,
            )?;
            reloccmd::run(&reloccmd::Args {
                frames: req(&f, "frames")?,
                tracking: PathBuf::from(req(&f, "tracking")?),
                calib: PathBuf::from(req(&f, "calib")?),
                map: PathBuf::from(req(&f, "map")?),
                out: PathBuf::from(req(&f, "out")?),
            })
        }
        "apply" => {
            let f = flags(rest, &["result", "pid"], &["dry-run"], 0..=0)?;
            applycmd::run(&applycmd::Args {
                result: PathBuf::from(req(&f, "result")?),
                pid: pid(&f)?,
                dry_run: f.flags.contains_key("dry-run"),
            })
        }
        "stage-bounds" => {
            let f = flags(rest, &["width", "depth", "pid", "file"], &[], 0..=0)?;
            boundscmd::run(&boundscmd::Args {
                width: finite(&f, "width", None)?,
                depth: finite(&f, "depth", None)?,
                pid: pid(&f)?,
                file: f.flags.get("file").map(PathBuf::from),
            })
        }
        "setup" => {
            // Parse the subcommand separately so option allow-lists cannot be bypassed.
            let sub = rest.first().map(String::as_str).unwrap_or("");
            match sub {
                "capture" => {
                    let f = flags(
                        &rest[1..],
                        &[
                            "map",
                            "calib",
                            "frames",
                            "ring",
                            "floor",
                            "width",
                            "depth",
                            "seconds",
                            "min-frames",
                            "stand-seconds",
                            "pid",
                        ],
                        &["apply"],
                        0..=0,
                    )?;
                    let width = f
                        .flags
                        .get("width")
                        .map(|_| finite(&f, "width", None))
                        .transpose()?;
                    let depth = f
                        .flags
                        .get("depth")
                        .map(|_| finite(&f, "depth", None))
                        .transpose()?;
                    if width.is_some() != depth.is_some() {
                        return Err("--width and --depth must be supplied together".into());
                    }
                    let seconds = ranged(
                        finite(&f, "seconds", Some(20.0))?,
                        "seconds",
                        0.0,
                        3600.0,
                        false,
                    )?;
                    let stand_seconds = ranged(
                        finite(&f, "stand-seconds", Some(5.0))?,
                        "stand-seconds",
                        0.0,
                        300.0,
                        false,
                    )?;
                    setupcmd::capture(&setupcmd::CaptureArgs {
                        map: PathBuf::from(req(&f, "map")?),
                        calib: PathBuf::from(req(&f, "calib")?),
                        frames: f.flags.get("frames").map(PathBuf::from),
                        ring: f.flags.get("ring").map(PathBuf::from),
                        apply: f.flags.contains_key("apply"),
                        floor: f
                            .flags
                            .get("floor")
                            .map(|_| finite(&f, "floor", None))
                            .transpose()?,
                        width,
                        depth,
                        seconds,
                        min_frames: integer(&f, "min-frames", Some(3))?,
                        stand_seconds,
                        pid: pid(&f)?,
                    })
                }
                "show" | "clear" => {
                    let f = flags(&rest[1..], &["map"], &[], 0..=0)?;
                    let dir = PathBuf::from(req(&f, "map")?);
                    if sub == "show" {
                        setupcmd::show(&dir)
                    } else {
                        setupcmd::clear(&dir)
                    }
                }
                _ => Err("expected setup capture, setup show, or setup clear".into()),
            }
        }
        "live-build" => {
            let f = flags(
                rest,
                &[
                    "out",
                    "calib",
                    "frames",
                    "ring",
                    "seconds",
                    "min-dist",
                    "min-angle",
                    "min-points",
                ],
                &[],
                0..=0,
            )?;
            livebuildcmd::run(&livebuildcmd::Args {
                out: PathBuf::from(req(&f, "out")?),
                calib: PathBuf::from(req(&f, "calib")?),
                frames: f.flags.get("frames").map(PathBuf::from),
                ring: f.flags.get("ring").map(PathBuf::from),
                seconds: ranged(
                    finite(&f, "seconds", Some(60.0))?,
                    "seconds",
                    0.0,
                    3600.0,
                    false,
                )?,
                min_dist: ranged(
                    finite(&f, "min-dist", Some(0.20))?,
                    "min-dist",
                    0.0,
                    100.0,
                    true,
                )?,
                min_angle: ranged(
                    finite(&f, "min-angle", Some(15.0))?,
                    "min-angle",
                    0.0,
                    180.0,
                    true,
                )?,
                min_points: integer(&f, "min-points", Some(100))?,
            })
        }
        "live-apply" => {
            let f = flags(
                rest,
                &[
                    "map",
                    "calib",
                    "frames",
                    "ring",
                    "seconds",
                    "min-frames",
                    "pid",
                    "min-correction-cm",
                    "min-correction-deg",
                    "max-correction-cm",
                    "max-correction-deg",
                ],
                &["apply"],
                0..=0,
            )?;
            let min_correction_cm = optional_finite(&f, "min-correction-cm")?;
            let min_correction_deg = optional_finite(&f, "min-correction-deg")?;
            for (value, key) in [(min_correction_cm, "min-correction-cm"), (min_correction_deg, "min-correction-deg")] {
                if let Some(value) = value {
                    ranged(value, key, 0.0, 100000.0, true)?;
                }
            }
            let max_correction_cm = finite(&f, "max-correction-cm", Some(300.0))?;
            let max_correction_deg = finite(&f, "max-correction-deg", Some(45.0))?;
            ranged(max_correction_cm, "max-correction-cm", 0.0, 100000.0, false)?;
            ranged(max_correction_deg, "max-correction-deg", 0.0, 180.0, false)?;
            if min_correction_cm.is_some_and(|v| v > max_correction_cm) {
                return Err("--min-correction-cm cannot exceed --max-correction-cm".into());
            }
            if min_correction_deg.is_some_and(|v| v > max_correction_deg) {
                return Err("--min-correction-deg cannot exceed --max-correction-deg".into());
            }
            livecmd::run(&livecmd::Args {
                map: PathBuf::from(req(&f, "map")?),
                calib: PathBuf::from(req(&f, "calib")?),
                frames: f.flags.get("frames").map(PathBuf::from),
                ring: f.flags.get("ring").map(PathBuf::from),
                apply: f.flags.contains_key("apply"),
                seconds: ranged(
                    finite(&f, "seconds", Some(6.0))?,
                    "seconds",
                    0.0,
                    3600.0,
                    false,
                )?,
                min_frames: integer(&f, "min-frames", Some(3))?,
                pid: pid(&f)?,
                min_correction_cm,
                min_correction_deg,
                max_correction_cm,
                max_correction_deg,
            })
        }
        "migrate" => {
            let f = flags(rest, &["map", "calib"], &[], 0..=0)?;
            migratecmd::run(&migratecmd::Args {
                map: PathBuf::from(req(&f, "map")?),
                calib: PathBuf::from(req(&f, "calib")?),
            })
        }
        "info" => {
            let f = flags(rest, &[], &[], 1..=1)?;
            let m = load(&f.pos[0])?;
            println!("device:    {}", m.device_uid);
            println!("cameras:   {:?}", m.cams);
            println!("sessions:  {}", m.sessions);
            println!("keyframes: {}", m.keyframes.len());
            println!("points:    {}", m.points());
            println!("anchors:   {}", m.anchors.len());
            Ok(())
        }
        "export" => {
            let f = flags(rest, &[], &[], 1..=2)?;
            let json = load(&f.pos[0])?.export_json();
            match f.pos.get(1) {
                Some(p) => {
                    runtime::atomic_write(Path::new(p), json)?;
                    println!("wrote {p}");
                }
                None => println!("{json}"),
            }
            Ok(())
        }
        _ => Err("missing or unknown command (use no arguments for usage)".into()),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        usage();
    }
    if let Err(e) = run(&args) {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn strict_flags_reject_unknown_duplicate_and_missing_values() {
        assert!(flags(&args(&["--widht", "2"]), &["width"], &[], 0..=0).is_err());
        assert!(flags(&args(&["--width"]), &["width"], &[], 0..=0).is_err());
        assert!(flags(
            &args(&["--width", "2", "--width=3"]),
            &["width"],
            &[],
            0..=0
        )
        .is_err());
        assert!(flags(&args(&["--apply=true"]), &[], &["apply"], 0..=0).is_err());
    }

    #[test]
    fn numeric_values_never_fall_back_or_accept_nonfinite() {
        let f = flags(&args(&["--width", "nope"]), &["width"], &[], 0..=0).unwrap();
        assert!(finite(&f, "width", Some(2.0)).is_err());
        for bad in ["NaN", "inf", "-inf"] {
            let f = flags(&args(&["--width", bad]), &["width"], &[], 0..=0).unwrap();
            assert!(finite(&f, "width", Some(2.0)).is_err());
        }
        assert!(finite(&Parsed::default(), "width", None).is_err());
    }
}
