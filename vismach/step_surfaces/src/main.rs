//! `step-surfaces FILE...`: reads STEP parts (ISO 10303-21) into exact B-reps, keeps them, and
//! answers requests for their surfaces. The Vismach scenes run it as a child process
//! (`vismach/step_scene.py`): the graphics card can only draw triangles, so each part is made
//! into triangles as fine as the picture needs at that moment, and nothing is stored.
//!
//! Requests on stdin, one per line: `<index of the file> <chord in mm>`. Answers on stdout, in the
//! order they are ready, little endian:
//!
//! ```text
//! u32 index, f32 chord, u32 vertices, u32 corners, u32 edge points, u32 length of the error text
//! vertices     × 6 f32  normal, position (OpenGL's GL_N3F_V3F): points on the exact surface with
//!                       its exact normal
//! corners      × u32    three per triangle, counter-clockwise seen from outside
//! edge points  × 3 f32  two per line: the B-rep's edges, without seams and smooth joins
//! error text   × u8     UTF-8; empty when the part was read whole
//! ```

use std::io::{BufRead, Write};
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex, OnceLock};

use intuicam_geom::DVec3;
use intuicam_io::step::{surface_of, Brep};

/// The solids of a file, or why it could not be read.
type Part = Result<Vec<Brep>, String>;

/// Reads a file as IntuiCAM does.
fn read(path: &str) -> Part {
    let solids = intuicam_io::load_step_breps(std::path::Path::new(path))?;
    Ok(solids.into_iter().map(|(_, brep)| brep).collect())
}

/// What an answer holds.
#[derive(Default)]
struct Surfaces {
    vertices: Vec<[f32; 6]>,
    corners: Vec<u32>,
    edges: Vec<[f32; 3]>,
    error: String,
}

#[allow(clippy::cast_possible_truncation)]
fn surfaces(solids: &[Brep], chord: f64) -> Surfaces {
    let mesh = match surface_of(solids, chord) {
        Ok(m) => m,
        Err(error) => {
            return Surfaces {
                error,
                ..Surfaces::default()
            }
        }
    };
    let f32s = |p: DVec3| p.to_array().map(|v| v as f32);
    let vertex = |(p, n): (&DVec3, &DVec3)| {
        let ([x, y, z], [a, b, c]) = (f32s(*p), f32s(*n));
        [a, b, c, x, y, z]
    };
    Surfaces {
        vertices: mesh
            .positions
            .iter()
            .zip(&mesh.normals)
            .map(vertex)
            .collect(),
        corners: mesh.triangles.into_flattened(),
        edges: mesh
            .edges
            .iter()
            .flat_map(|e| e.windows(2).flatten())
            .map(|p| f32s(*p))
            .collect(),
        error: String::new(),
    }
}

fn answer(index: u32, chord: f32, s: &Surfaces) -> std::io::Result<()> {
    let mut b =
        Vec::with_capacity(24 + 24 * s.vertices.len() + 4 * s.corners.len() + 12 * s.edges.len());
    b.extend(index.to_le_bytes());
    b.extend(chord.to_le_bytes());
    #[allow(clippy::cast_possible_truncation)]
    for n in [
        s.vertices.len(),
        s.corners.len(),
        s.edges.len(),
        s.error.len(),
    ] {
        b.extend((n as u32).to_le_bytes());
    }
    b.extend(s.vertices.iter().flatten().flat_map(|v| v.to_le_bytes()));
    b.extend(s.corners.iter().flat_map(|v| v.to_le_bytes()));
    b.extend(s.edges.iter().flatten().flat_map(|v| v.to_le_bytes()));
    b.extend(s.error.as_bytes());
    let mut to = std::io::stdout().lock();
    to.write_all(&b)?;
    to.flush()
}

fn main() {
    let files: Vec<String> = std::env::args().skip(1).collect();
    let parts: Arc<Vec<OnceLock<Part>>> = Arc::new(files.iter().map(|_| OnceLock::new()).collect());
    let files = Arc::new(files);
    let (ask, asked) = channel::<(usize, f32)>();
    let asked = Arc::new(Mutex::new(asked));
    let threads = std::thread::available_parallelism().map_or(4, std::num::NonZero::get);
    let workers: Vec<_> = (0..threads)
        .map(|_| {
            let (asked, parts, files) = (asked.clone(), parts.clone(), files.clone());
            std::thread::spawn(move || loop {
                let Ok((i, chord)) = asked.lock().expect("no worker panics here").recv() else {
                    return;
                };
                let s = match parts[i].get_or_init(|| read(&files[i])) {
                    Ok(solids) => surfaces(solids, f64::from(chord)),
                    Err(e) => Surfaces {
                        error: e.clone(),
                        ..Surfaces::default()
                    },
                };
                #[allow(clippy::cast_possible_truncation)]
                if answer(i as u32, chord, &s).is_err() {
                    std::process::exit(0); // the scene is gone
                }
            })
        })
        .collect();
    for line in std::io::stdin().lock().lines().map_while(Result::ok) {
        let mut words = line.split_whitespace();
        let request = (
            words.next().and_then(|w| w.parse().ok()),
            words.next().and_then(|w| w.parse::<f32>().ok()),
        );
        match request {
            (Some(i), Some(chord)) if i < files.len() && chord > 0.0 => {
                let _ = ask.send((i, chord));
            }
            _ => eprintln!("step-surfaces: {line:?} is not '<index> <chord>'"),
        }
    }
    drop(ask);
    for w in workers {
        let _ = w.join();
    }
}
