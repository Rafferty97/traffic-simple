//! The scenarios to choose from: the scripts in the repository's `scenarios`
//! directory and its folders, in JavaScript or TypeScript, that name
//! themselves on their first line, `// name: …`; others, such as those the
//! scenarios import, aren't scenarios. Only names and paths are kept: a script
//! is read afresh each time it is loaded.

use std::path::{Path, PathBuf};

/// Where the scenarios are.
pub(crate) const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../scenarios");

/// A scenario's script.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ScenarioFile {
    pub name: String,
    /// Its path from the scenarios' directory, folders and all, without its
    /// extension, such as `melbourne/flinders-spencer`, by which the command
    /// line names it.
    pub key: String,
    pub path: PathBuf,
}

impl ScenarioFile {
    /// The folder it is in, from the scenarios' directory, if it isn't at the
    /// top.
    pub(crate) fn folder(&self) -> Option<&str> {
        self.key.rsplit_once('/').map(|(folder, _)| folder)
    }
}

/// The scenarios in `dir` and its folders, but hidden ones: those at the top
/// first, then each folder's, each by path; or why they couldn't be listed.
pub(crate) fn list(dir: &Path) -> Result<Vec<ScenarioFile>, String> {
    let mut files = Vec::new();
    collect(dir, dir, &mut files)?;
    files.sort_by(|a, b| (a.folder().is_some(), &a.path).cmp(&(b.folder().is_some(), &b.path)));
    Ok(files)
}

/// Adds the scenarios in `dir` and its folders, under `root`, to `files`.
fn collect(root: &Path, dir: &Path, files: &mut Vec<ScenarioFile>) -> Result<(), String> {
    let entries = std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    for path in entries.filter_map(Result::ok).map(|entry| entry.path()) {
        let file_name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
        if file_name.starts_with('.') {
            continue;
        }
        if path.is_dir() {
            collect(root, &path, files)?;
        } else if is_script(&path) && path.is_file() {
            let source = std::fs::read_to_string(&path).unwrap_or_default();
            let relative = path.strip_prefix(root).unwrap_or(&path).with_extension("");
            let parts: Vec<_> = relative.iter().map(|p| p.to_string_lossy()).collect();
            let key = parts.join("/");
            let Some(name) = name(&source) else {
                continue;
            };
            files.push(ScenarioFile { name, key, path });
        }
    }
    Ok(())
}

/// Whether `path` is a script: JavaScript or TypeScript, but not
/// declarations.
fn is_script(path: &Path) -> bool {
    let name = path.file_name().and_then(|n| n.to_str()).unwrap_or_default();
    (name.ends_with(".js") || name.ends_with(".ts")) && !name.ends_with(".d.ts")
}

/// The name a script gives itself on its first line, `// name: …`.
fn name(source: &str) -> Option<String> {
    let first = source.lines().next()?;
    let name = first.strip_prefix("// name:")?.trim();
    (!name.is_empty()).then(|| name.to_string())
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn a_script_s_first_line_names_it() {
        assert_eq!(
            name("// name: A straight road\nconst x = 1;"),
            Some("A straight road".into())
        );
        assert_eq!(name("const x = 1;\n// name: Not here"), None);
        assert_eq!(name("// name:   \n"), None);
        assert_eq!(name(""), None);
    }

    #[test]
    fn the_repository_s_scenarios_are_listed() {
        let files = list(Path::new(DIR)).unwrap();
        assert!(!files.is_empty());
        assert!(files.iter().all(|f| is_script(&f.path)));
        assert!(
            !files.iter().any(|f| f.key == "api.d"),
            "declarations aren't scenarios"
        );
    }

    #[test]
    fn scenarios_in_folders_are_listed_after_those_at_the_top_by_their_paths() {
        let dir = std::env::temp_dir().join(format!("scenarios-{}", std::process::id()));
        let write = |path: &str, source: &str| {
            let path = dir.join(path);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, source).unwrap();
        };
        write(
            "melbourne/flinders-spencer.ts",
            "// name: Flinders and Spencer\n",
        );
        write("melbourne/shared.ts", "export const car = 1;\n");
        write("melbourne/cbd/bourke.js", "// name: Bourke\n");
        write("melbourne/types.d.ts", "// name: Types\n");
        write(".hidden/secret.ts", "// name: Secret\n");
        write("ring.ts", "// name: Ring\n");
        let files = list(&dir);
        std::fs::remove_dir_all(&dir).unwrap();
        let listed: Vec<_> = files
            .unwrap()
            .into_iter()
            .map(|f| (f.key.clone(), f.folder().map(str::to_string), f.name))
            .collect();
        let folder = |f: &str| Some(f.to_string());
        assert_eq!(
            listed,
            [
                ("ring".into(), None, "Ring".into()),
                (
                    "melbourne/cbd/bourke".into(),
                    folder("melbourne/cbd"),
                    "Bourke".into()
                ),
                (
                    "melbourne/flinders-spencer".into(),
                    folder("melbourne"),
                    "Flinders and Spencer".into()
                ),
            ]
        );
    }
}
