//! `p3c-roommap` command line: inspect and export a saved room map.
//!
//! Map building and live relocalization come next; this binary is the first runnable piece.

use p3c_roommap::map::RoomMap;
use std::path::Path;

fn usage() -> ! {
    eprintln!(
        "usage:\n  p3c-roommap info   <map.bin>\n  p3c-roommap export <map.bin> [out.json]"
    );
    std::process::exit(2);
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
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or_else(|| usage());
    match cmd.as_str() {
        "info" => {
            let path = args.next().unwrap_or_else(|| usage());
            let m = load(&path);
            println!("device:    {}", m.device_uid);
            println!("cameras:   {:?}", m.cams);
            println!("sessions:  {}", m.sessions);
            println!("keyframes: {}", m.keyframes.len());
            println!("points:    {}", m.points());
            println!("anchors:   {}", m.anchors.len());
        }
        "export" => {
            let path = args.next().unwrap_or_else(|| usage());
            let out = args.next();
            let m = load(&path);
            let json = m.export_json();
            match out {
                Some(p) => {
                    if let Err(e) = std::fs::write(&p, json) {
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
