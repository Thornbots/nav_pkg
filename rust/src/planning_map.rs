// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License

//! Nav2's map_server format, limited to the grey PGM images the planning maps use.

use std::fs;
use std::path::{Path, PathBuf};

use yaml_rust2::{Yaml, YamlLoader};

const OCCUPIED: i8 = 100;
const FREE: i8 = 0;
const UNKNOWN: i8 = -1;

pub struct PlanningMap {
    pub width: usize,
    pub height: usize,
    /// m. The occupancy grid message carries it as f32, and planning uses that value.
    pub resolution: f32,
    /// x, y in m, yaw in rad
    pub origin: [f64; 3],
    /// Row-major from the lowest corner, as in an occupancy grid.
    pub cells: Vec<i8>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Trinary,
    Scale,
    Raw,
}

#[derive(Debug, PartialEq)]
struct Metadata {
    image: String,
    resolution: f64,
    origin: [f64; 3],
    free_thresh: f64,
    occupied_thresh: f64,
    mode: Mode,
    negate: bool,
}

struct Image {
    width: usize,
    height: usize,
    grey: Vec<u8>,
}

impl PlanningMap {
    /// A leading `~/` is the home directory, as in Nav2's loader.
    pub fn load(file: &Path) -> Result<Self, String> {
        let home = std::env::var_os("HOME").map(PathBuf::from);
        let file = &match (file.strip_prefix("~"), home) {
            (Ok(rest), Some(home)) => home.join(rest),
            _ => file.to_path_buf(),
        };
        let text = fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
        let metadata = Metadata::parse(&text).map_err(|e| format!("{}: {e}", file.display()))?;
        let path = file.with_file_name(&metadata.image);
        let image = fs::read(&path)
            .map_err(|e| e.to_string())
            .and_then(|bytes| Image::parse(&bytes))
            .map_err(|e| format!("{}: {e}", path.display()))?;
        let rows = image.grey.chunks_exact(image.width).rev();
        Ok(Self {
            width: image.width,
            height: image.height,
            resolution: metadata.resolution as f32,
            origin: metadata.origin,
            cells: rows.flatten().map(|&g| metadata.occupancy(g)).collect(),
        })
    }
}

impl Metadata {
    fn parse(text: &str) -> Result<Self, String> {
        let documents = YamlLoader::load_from_str(text).map_err(|e| e.to_string())?;
        let map = documents.first().ok_or("no metadata")?;
        let number = |key: &str| number(&map[key]).ok_or(format!("{key} must be a number"));
        let image = map["image"].as_str().filter(|image| !image.is_empty());
        let origin = map["origin"]
            .as_vec()
            .and_then(|values| values.iter().map(self::number).collect::<Option<Vec<_>>>())
            .and_then(|values| values.try_into().ok());
        Ok(Self {
            image: image.ok_or("image must name a file")?.into(),
            resolution: number("resolution")?,
            origin: origin.ok_or("origin must have 3 numbers")?,
            free_thresh: number("free_thresh")?,
            occupied_thresh: number("occupied_thresh")?,
            mode: mode(&map["mode"]).ok_or("mode must be trinary, scale or raw")?,
            negate: flag(&map["negate"]).ok_or("negate must be 0 or 1")?,
        })
    }

    fn occupancy(&self, grey: u8) -> i8 {
        if self.mode == Mode::Raw {
            return Some(grey as i8)
                .filter(|cell| (FREE..=OCCUPIED).contains(cell))
                .unwrap_or(UNKNOWN);
        }
        // map_server compares in f32.
        let (free, occupied) = (self.free_thresh as f32, self.occupied_thresh as f32);
        let lightness = f32::from(grey) / 255.0;
        let darkness = if self.negate {
            lightness
        } else {
            1.0 - lightness
        };
        if darkness <= free {
            FREE
        } else if darkness >= occupied {
            OCCUPIED
        } else if self.mode == Mode::Scale {
            let range = (self.occupied_thresh - self.free_thresh) as f32;
            ((darkness - free) / range * 100.0).round() as i8
        } else {
            UNKNOWN
        }
    }
}

fn number(value: &Yaml) -> Option<f64> {
    match value {
        Yaml::Integer(i) => Some(*i as f64),
        Yaml::String(text) => text.parse().ok(),
        _ => value.as_f64(),
    }
}

fn flag(value: &Yaml) -> Option<bool> {
    match value {
        Yaml::Integer(i) => Some(*i != 0),
        Yaml::Boolean(flag) => Some(*flag),
        Yaml::String(text) => match text.to_lowercase().as_str() {
            "y" | "yes" | "on" | "true" => Some(true),
            "n" | "no" | "off" | "false" => Some(false),
            _ => None,
        },
        _ => None,
    }
}

fn mode(value: &Yaml) -> Option<Mode> {
    if value.is_badvalue() {
        return Some(Mode::Trinary);
    }
    match value.as_str()?.to_lowercase().as_str() {
        "trinary" => Some(Mode::Trinary),
        "scale" => Some(Mode::Scale),
        "raw" => Some(Mode::Raw),
        _ => None,
    }
}

impl Image {
    /// 8-bit PGM, binary (P5) or text (P2).
    fn parse(bytes: &[u8]) -> Result<Self, String> {
        let binary = match bytes.get(..2) {
            Some(b"P5") => true,
            Some(b"P2") => false,
            _ => return Err("not a PGM image".into()),
        };
        let mut rest = &bytes[2..];
        let mut header = || integer(&mut rest).ok_or("bad PGM header");
        let (width, height, white) = (header()?, header()?, header()?);
        if white != 255 {
            return Err(format!("PGM white level must be 255, got {white}"));
        }
        let size = width.checked_mul(height).filter(|&size| size > 0);
        let size = size.ok_or("bad PGM size")?;
        let grey = if binary {
            // One whitespace byte ends the header.
            rest.get(1..)
                .and_then(|pixels| pixels.get(..size))
                .map(<[u8]>::to_vec)
        } else {
            std::iter::from_fn(|| integer(&mut rest))
                .take(size)
                .map(|value| u8::try_from(value).ok())
                .collect::<Option<Vec<u8>>>()
                .filter(|grey| grey.len() == size)
        };
        Ok(Self {
            width,
            height,
            grey: grey.ok_or("PGM pixels are missing or above 255")?,
        })
    }
}

/// Takes the next integer, past whitespace and `#` comments.
fn integer(bytes: &mut &[u8]) -> Option<usize> {
    loop {
        *bytes = bytes.trim_ascii_start();
        if bytes.first() != Some(&b'#') {
            break;
        }
        let end = bytes.iter().position(|&b| b == b'\n')?;
        *bytes = &bytes[end..];
    }
    let digits = bytes.iter().take_while(|b| b.is_ascii_digit()).count();
    let (number, rest) = bytes.split_at(digits);
    *bytes = rest;
    std::str::from_utf8(number).ok()?.parse().ok()
}

#[cfg(test)]
mod tests;
