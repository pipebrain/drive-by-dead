use dbd_core::Blueprint;
use std::fs;
use std::path::Path;

fn main() {
    let out_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fixtures");
    fs::create_dir_all(&out_dir).expect("create fixtures dir");

    let mut presets = Blueprint::all_presets();
    presets.extend(Blueprint::grid_starter_presets());
    let count = presets.len();

    for (slug, _category, bp) in presets {
        let filename = format!("{slug}.json");
        bp.validate_for_drive().expect("valid preset");
        let json = serde_json::to_string_pretty(&bp).expect("serialize preset");
        let parsed: Blueprint = serde_json::from_str(&json).expect("round-trip parse");
        assert_eq!(bp, parsed);
        fs::write(out_dir.join(filename), json + "\n").expect("write fixture");
    }
    println!("Wrote {count} validated portable JSON vehicle fixtures to {}", out_dir.display());
}
