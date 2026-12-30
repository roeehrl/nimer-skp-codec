//! Command-line interface for `nimer-skp-codec`.

use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Parser, Subcommand, ValueEnum};

use nimer_skp_codec::error::{Result, SkpError};
use nimer_skp_codec::export::{export_glb, export_ifc4, export_svg};
use nimer_skp_codec::model::CanonicalDocument;
use nimer_skp_codec::writer::write_skp_vff;
use nimer_skp_codec::{inspect_skp, read_skp};

#[derive(Parser, Debug)]
#[command(
    name = "nimer-skp-codec",
    version,
    about = "Clean-room .skp reader, tessellator, floor-plan extractor, exporter, and VFF writer"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// Inspect container header, format version, entries, and geometry counts
    Inspect {
        /// Path to input .skp file
        input: PathBuf,
        /// Emit structured JSON output
        #[arg(long)]
        json: bool,
    },
    /// Read and extract a .skp file into canonical JSON
    Read {
        /// Path to input .skp file
        input: PathBuf,
        /// Write canonical JSON to this path
        #[arg(long)]
        out: Option<PathBuf>,
        /// Print JSON summary/document to stdout
        #[arg(long)]
        json: bool,
    },
    /// Convert a .skp file to GLB, IFC4 STEP, or 2D floor-plan SVG
    Convert {
        /// Path to input .skp file
        input: PathBuf,
        /// Output format
        #[arg(long, value_enum)]
        format: ExportFormat,
        /// Destination file path
        #[arg(long)]
        out: PathBuf,
        /// Optional storey ID filter (for SVG export)
        #[arg(long)]
        storey: Option<String>,
    },
    /// Write a clean VFF .skp file from canonical JSON
    Write {
        /// Path to canonical JSON file
        input: PathBuf,
        /// Destination .skp file path
        #[arg(long)]
        out: PathBuf,
    },
}

#[derive(ValueEnum, Clone, Copy, Debug)]
enum ExportFormat {
    Glb,
    Ifc4,
    Svg,
}

fn run(cli: Cli) -> Result<bool> {
    let mut want_json_err = false;
    match cli.command {
        Commands::Inspect { input, json } => {
            want_json_err = json;
            let bytes = fs::read(&input)?;
            let report = inspect_skp(&bytes)?;
            if json {
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else {
                println!("Container : {:?}", report.container_kind);
                println!("Version   : {}", report.format_version);
                println!("GUID      : {}", report.guid);
                println!("Entries   : {}", report.entry_count);
                println!("Layers    : {}", report.layer_count);
                println!("Materials : {}", report.material_count);
                println!("Defs      : {}", report.definition_count);
                println!(
                    "Faces     : {} ({} inner hole loops)",
                    report.face_count, report.inner_hole_loop_count
                );
                println!("Instances : {}", report.instance_count);
            }
        }
        Commands::Read { input, out, json } => {
            want_json_err = json;
            let bytes = fs::read(&input)?;
            let doc = read_skp(&bytes)?;
            let serialized = serde_json::to_string_pretty(&doc)?;
            if let Some(out_path) = out {
                if let Some(parent) = out_path.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent)?;
                    }
                }
                fs::write(&out_path, &serialized)?;
                if json {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&serde_json::json!({
                            "ok": true,
                            "out": out_path,
                            "storeys": doc.building.storeys.len(),
                            "walls": doc.building.walls.len(),
                            "openings": doc.building.openings.len(),
                            "slabs": doc.building.slabs.len(),
                            "roofs": doc.building.roofs.len(),
                            "stairs": doc.building.stairs.len(),
                            "fixtures": doc.building.fixtures.len(),
                            "spaces": doc.building.spaces.len(),
                            "orphaned_storey_refs": doc.file_report.orphaned_storey_refs
                        }))?
                    );
                }
            } else {
                println!("{serialized}");
            }
        }
        Commands::Convert {
            input,
            format,
            out,
            storey,
        } => {
            let bytes = fs::read(&input)?;
            let doc = read_skp(&bytes)?;
            if let Some(parent) = out.parent() {
                if !parent.as_os_str().is_empty() {
                    fs::create_dir_all(parent)?;
                }
            }
            match format {
                ExportFormat::Glb => {
                    let glb = export_glb(&doc)?;
                    fs::write(&out, glb)?;
                }
                ExportFormat::Ifc4 => {
                    let ifc = export_ifc4(&doc)?;
                    fs::write(&out, ifc)?;
                }
                ExportFormat::Svg => {
                    let svg = export_svg(&doc, storey.as_deref())?;
                    fs::write(&out, svg)?;
                }
            }
        }
        Commands::Write { input, out } => {
            let raw = fs::read_to_string(&input)?;
            let doc: CanonicalDocument = serde_json::from_str(&raw)?;
            let bytes = write_skp_vff(&doc)?;
            if let Some(parent) = out.parent() {
                if !parent.as_os_str().is_empty() {
                    fs::create_dir_all(parent)?;
                }
            }
            fs::write(&out, bytes)?;
        }
    }
    Ok(want_json_err)
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let json_flag = matches!(
        &cli.command,
        Commands::Inspect { json: true, .. } | Commands::Read { json: true, .. }
    );
    match run(cli) {
        Ok(_) => ExitCode::SUCCESS,
        Err(err) => emit_err(&err, json_flag),
    }
}

fn emit_err(err: &SkpError, as_json: bool) -> ExitCode {
    if as_json {
        eprintln!("{}", err.to_json_string());
    } else {
        eprintln!("Error [{:?}]: {}", err.code, err.message_en);
        eprintln!("שגיאה: {}", err.message_he);
        if let Some(detail) = &err.detail {
            eprintln!("Detail: {detail}");
        }
    }
    ExitCode::FAILURE
}
