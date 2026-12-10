use std::path::PathBuf;

fn main() {
    // protoc comes from the project's pixi environment (no system protoc needed).
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    if std::env::var_os("PROTOC").is_none() {
        let pixi_protoc = root.join(".pixi/envs/default/bin/protoc");
        if pixi_protoc.exists() {
            std::env::set_var("PROTOC", pixi_protoc);
        }
    }
    let proto_dir = root.join("protocol/proto");
    let files: Vec<PathBuf> = ["common", "vehicle", "fleet", "mission", "events", "dev", "targets", "routes", "console"]
        .iter()
        .map(|n| proto_dir.join(format!("rs/v1/{n}.proto")))
        .collect();
    for f in &files {
        println!("cargo:rerun-if-changed={}", f.display());
    }
    tonic_build::configure()
        .build_server(false)
        .type_attribute(".", "#[derive(serde::Serialize)]")
        .compile_protos(&files, &[proto_dir])
        .expect("protobuf codegen failed");
    tauri_build::build()
}
