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

use super::*;

const METADATA: &str = "image: a.pgm\nresolution: 0.02\norigin: [-6.5, -4.25, 0]\nnegate: 0\n\
                        occupied_thresh: 0.65\nfree_thresh: 0.196\n";

fn parse(text: &str) -> Metadata {
    Metadata::parse(text).unwrap()
}

#[test]
fn reads_metadata_with_map_servers_defaults_and_spellings() {
    let expected = Metadata {
        image: "a.pgm".into(),
        resolution: 0.02,
        origin: [-6.5, -4.25, 0.0],
        free_thresh: 0.196,
        occupied_thresh: 0.65,
        mode: Mode::Trinary,
        negate: false,
    };
    assert_eq!(parse(METADATA), expected);
    let changed = parse(&(METADATA.replace("negate: 0", "negate: yes") + "mode: Scale\n"));
    assert!(changed.negate);
    assert_eq!(changed.mode, Mode::Scale);
}

#[test]
fn rejects_bad_metadata() {
    for (from, to) in [
        ("image: a.pgm", "image: ''"),
        ("0.02", "fine"),
        (", 0]", "]"),
        ("negate: 0\n", ""),
        ("negate: 0", "negate: maybe"),
        ("negate: 0", "mode: grey\nnegate: 0"),
        ("[", "{"),
    ] {
        let text = METADATA.replacen(from, to, 1);
        assert!(Metadata::parse(&text).is_err(), "{text}");
    }
    assert!(Metadata::parse("").is_err());
}

#[test]
fn grey_becomes_occupancy_as_in_map_server() {
    let trinary = parse(METADATA);
    let cells = [0, 89, 90, 204, 205, 206, 254, 255].map(|grey| trinary.occupancy(grey));
    assert_eq!(cells, [100, 100, -1, -1, -1, 0, 0, 0]);
    let negated = parse(&METADATA.replace("negate: 0", "negate: 1"));
    assert_eq!(
        [0, 49, 50, 255].map(|g| negated.occupancy(g)),
        [0, 0, -1, 100]
    );
    let scale = parse(&format!("{METADATA}mode: scale\n"));
    assert_eq!([0, 128, 254].map(|g| scale.occupancy(g)), [100, 67, 0]);
    let raw = parse(&format!("{METADATA}mode: raw\n"));
    assert_eq!(
        [0, 100, 101, 255].map(|g| raw.occupancy(g)),
        [0, 100, -1, -1]
    );
}

#[test]
fn reads_binary_and_text_images() {
    let binary = Image::parse(b"P5\n# made by hand\n3 2\n255\n\x0a\x20\x00\xfe\xff\x01").unwrap();
    assert_eq!((binary.width, binary.height), (3, 2));
    assert_eq!(binary.grey, [10, 32, 0, 254, 255, 1]);
    let text = Image::parse(b"P2\n3 2\n255\n10 32 0\n254 255 1\n").unwrap();
    assert_eq!(text.grey, binary.grey);
}

#[test]
fn rejects_bad_images() {
    for bytes in [
        &b""[..],
        b"P6 1 1 255 \x00\x00\x00",
        b"P5 2 2 255 \x00\x00\x00",
        b"P5 0 2 255 ",
        b"P5 1 1 65535 \x00\x00",
        b"P2 2 1 255 1",
        b"P2 2 1 255 1 256",
    ] {
        assert!(Image::parse(bytes).is_err(), "{bytes:?}");
    }
}

#[test]
fn a_missing_map_is_an_error() {
    assert!(PlanningMap::load(Path::new("/nonexistent/planning_red.yaml")).is_err());
}
