use dbd_core::Blueprint;
use std::fs;
use std::path::Path;

fn main() {
    let out_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fixtures");
    fs::create_dir_all(&out_dir).expect("create fixtures dir");

    let presets = [
        ("yard_skate.json", Blueprint::preset_yard_skate()),
        ("stilt_tower.json", Blueprint::preset_stilt_tower()),
        ("half_track.json", Blueprint::preset_half_track()),
        ("doom_dozer.json", Blueprint::preset_doom_dozer()),
        ("sidecar_weirdo.json", Blueprint::preset_sidecar_weirdo()),
        ("cantilever_noodle.json", Blueprint::preset_cantilever_noodle()),
    ];

    for (filename, bp) in presets {
        bp.validate_for_drive().expect("valid preset");
        let json = serde_json::to_string_pretty(&bp).expect("serialize preset");
        let parsed: Blueprint = serde_json::from_str(&json).expect("round-trip parse");
        assert_eq!(bp, parsed);
        fs::write(out_dir.join(filename), json + "\n").expect("write fixture");
    }
    println!("Wrote 6 validated portable JSON vehicle fixtures to {}", out_dir.display());
}
